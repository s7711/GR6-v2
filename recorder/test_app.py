"""The recorder's tick logic against fake feeds - never connects to a real
feed socket, camera segment or service, and writes only into a temporary
folder (app.RECORDINGS_DIR is replaced in setUp)."""

import json
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

import app
import frames
import recording
from shared.nav_buffer import NavBuffer
from trigger import RecordingTrigger

TIME_OFFSET = 1.48e9


class FakeFeed:
    def __init__(self, payload):
        self.payload = payload

    def latest(self):
        return self.payload


def nav_payload(mono, lat=52.0, lon=-1.0, heading=90.0):
    gps = mono + TIME_OFFSET
    minutes = int(gps // 60)
    return {
        "nav": {"Lat": lat, "Lon": lon, "Alt": 100.0, "Heading": heading, "Pitch": 1.0, "Roll": 2.0,
                "GpsSeconds": gps - minutes * 60, "Vn": 0.0, "Ve": 0.2, "Vd": 0.0},
        "status": {"GpsMinutes": minutes, "NorthAcc": 0.01, "EastAcc": 0.01, "GnssPosMode": 5},
        "connection": {"timeOffset": TIME_OFFSET},
    }


class RecorderTestCase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.saved = {k: getattr(app, k) for k in (
            "RECORDINGS_DIR", "nav_client", "drive_client", "navigate_client", "nav_buffer", "trigger",
            "frame_writer", "_camera_settings")}
        app.RECORDINGS_DIR = Path(self.tmp.name) / "recordings"
        app.nav_client = FakeFeed(nav_payload(time.monotonic()))
        app.drive_client = FakeFeed({})
        app.navigate_client = FakeFeed({"state": "idle"})
        app.nav_buffer = NavBuffer(status_fields=app.FRAME_STATUS_FIELDS)
        app.trigger = RecordingTrigger(linger_s=10.0)
        app.frame_writer = recording.FrameWriter()  # not started: writes synchronously
        app._camera_settings = lambda: {"fps": 5, "exposure_value": 0.0, "ae_exposure_mode": "Short"}  # never ask the live camera
        app._current = None
        app._manual = False
        app._guard_tripped = False
        app._pending_frames.clear()
        app._last_navigate.clear()

    def tearDown(self):
        if app._current is not None:
            app._stop_recording("test")
        for k, v in self.saved.items():
            setattr(app, k, v)
        self.tmp.cleanup()

    def only_recording(self):
        folders = list(app.RECORDINGS_DIR.iterdir())
        self.assertEqual(len(folders), 1)
        return folders[0]

    def lines(self, folder, name):
        path = folder / name
        return [json.loads(l) for l in path.read_text().splitlines()] if path.exists() else []


class TestStartStop(RecorderTestCase):
    def test_navigate_running_starts_a_recording(self):
        app.navigate_client.payload = {"state": "running", "path_name": "P"}
        app._tick()
        self.assertIsNotNone(app._current)
        meta = recording.read_meta(self.only_recording())
        self.assertEqual(meta["started_by"], "navigate")
        self.assertIsNone(meta["end_wall"])
        self.assertIsNotNone(meta["start_gps_s"])

    def test_meta_keeps_the_running_cameras_exposure_settings(self):
        app.navigate_client.payload = {"state": "running", "path_name": "P"}
        app._tick()
        settings = recording.read_meta(self.only_recording())["camera"]["settings"]
        self.assertEqual(settings, {"fps": 5, "exposure_value": 0.0, "ae_exposure_mode": "Short"})

    def test_recording_ends_after_linger_with_counts_in_meta(self):
        app.trigger = RecordingTrigger(linger_s=0.0)
        app.navigate_client.payload = {"state": "running", "path_name": "P"}
        app._tick()
        app.navigate_client.payload = {"state": "stopped_ok", "path_name": "P"}
        app._tick()
        self.assertIsNone(app._current)
        meta = recording.read_meta(self.only_recording())
        self.assertEqual(meta["stopped_by"], "idle")
        self.assertIsNotNone(meta["end_wall"])
        self.assertIn("frames", meta)

    def test_manual_switch_records_without_navigate(self):
        app.set_manual(True)
        app._tick()
        self.assertEqual(recording.read_meta(self.only_recording())["started_by"], "manual")

    def test_disk_guard_stops_the_recording(self):
        app.set_manual(True)
        app._tick()
        app._guard_tripped = True
        app._tick()
        self.assertIsNone(app._current)
        self.assertEqual(recording.read_meta(self.only_recording())["stopped_by"], "disk_guard")


class TestWhatGetsRecorded(RecorderTestCase):
    def start(self):
        app.set_manual(True)
        app._tick()
        return app._current["folder"]

    def test_drive_rows_are_written_once_per_feed_sample_with_both_clocks(self):
        folder = self.start()
        mono = time.monotonic()
        app.drive_client.payload = {"FV_timestamp": mono, "LM_out": 10, "tuning_Kp_L": 1.0, "firmware_version": "x"}
        app._tick()
        app._tick()  # same sample again - no second row
        rows = self.lines(folder, "drive.jsonl")
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["mono"], mono)
        self.assertAlmostEqual(rows[0]["gps_s"], mono + TIME_OFFSET)
        self.assertEqual(rows[0]["LM_out"], 10)
        self.assertNotIn("tuning_Kp_L", rows[0])
        self.assertNotIn("firmware_version", rows[0])

    def test_navigate_changes_become_events(self):
        folder = self.start()
        app.navigate_client.payload = {"state": "running", "path_name": "P", "abort_reason": None, "gnss_hold": None}
        app._tick()
        app._tick()
        app.navigate_client.payload = {**app.navigate_client.payload, "gnss_hold": "GnssPosReject 4"}
        app._tick()
        nav_events = [e for e in self.lines(folder, "events.jsonl") if e["event"] == "navigate"]
        self.assertEqual([(e["state"], e["gnss_hold"]) for e in nav_events],
                         [("idle", None), ("running", None), ("running", "GnssPosReject 4")])
        self.assertTrue(all("gps_s" in e and "mono" in e for e in nav_events))

    def test_a_frame_waits_for_nav_then_is_written_with_the_interpolated_pose(self):
        folder = self.start()
        t = time.monotonic()
        app.nav_buffer.add(**self._nav_args(t - 0.05, heading=90.0))
        jpeg = frames.encode_jpeg(np.zeros((960, 1280, 3), np.uint8), 640, 480, 85)
        meta = {"sequence": 7, "exposure_us": 2000, "gain": 1.0, "width": 1280, "height": 960, "timestamp": t}
        app._pending_frames.append((meta, jpeg, app.stamp(t, TIME_OFFSET, time.time())))
        app._flush_pending_frames()
        self.assertEqual(len(app._pending_frames), 1, "no nav after the frame yet - must wait")
        app.nav_buffer.add(**self._nav_args(t + 0.05, heading=92.0))
        app._flush_pending_frames()
        self.assertEqual(app._pending_frames, [])
        rows = self.lines(folder, "frames.jsonl")
        self.assertEqual(len(rows), 1)
        self.assertAlmostEqual(rows[0]["nav"]["Heading"], 91.0, places=3)
        self.assertAlmostEqual(rows[0]["gps_s"], t + TIME_OFFSET)
        self.assertEqual(rows[0]["calibration"], app._current["camera"]["calibration"])
        self.assertTrue((folder / rows[0]["file"]).exists())

    def test_a_frame_with_no_nav_is_kept_when_the_recording_ends(self):
        folder = self.start()
        t = time.monotonic()
        jpeg = frames.encode_jpeg(np.zeros((480, 640, 3), np.uint8), 640, 480, 85)
        meta = {"sequence": 1, "exposure_us": 2000, "gain": 1.0, "width": 640, "height": 480, "timestamp": t}
        app._pending_frames.append((meta, jpeg, app.stamp(t, TIME_OFFSET, time.time())))
        app._stop_recording("test")
        rows = self.lines(folder, "frames.jsonl")
        self.assertEqual(len(rows), 1)
        self.assertIsNone(rows[0]["nav"])
        self.assertEqual(recording.read_meta(folder)["frames_without_nav"], 1)

    @staticmethod
    def _nav_args(mono, heading):
        p = nav_payload(mono, heading=heading)
        return {"nav": p["nav"], "status": p["status"], "time_offset": TIME_OFFSET}


class TestNcomDue(unittest.TestCase):
    def test_due_only_once_ended_delayed_and_not_yet_copied(self):
        base = {"start_wall": 0.0, "end_wall": 100.0, "start_gps_s": 1.0, "end_gps_s": 2.0}
        delay = app.service_cfg["ncom_copy_delay_s"]
        self.assertTrue(app._ncom_due(base, 100.0 + delay + 1))
        self.assertFalse(app._ncom_due(base, 100.0 + delay - 1))
        self.assertFalse(app._ncom_due({**base, "end_wall": None}, 1e12))
        self.assertFalse(app._ncom_due({**base, "ncom": {}}, 1e12))
        self.assertFalse(app._ncom_due({**base, "start_gps_s": None}, 1e12))


class TestSummaryDue(unittest.TestCase):
    def test_due_once_ended_and_settled_and_not_yet_written(self):
        base = {"end_wall": 100.0}
        self.assertTrue(app._summary_due(base, 100.0 + app.SUMMARY_DELAY_S + 1))
        self.assertFalse(app._summary_due(base, 100.0 + app.SUMMARY_DELAY_S - 1))
        self.assertFalse(app._summary_due({"end_wall": None}, 1e12))
        self.assertFalse(app._summary_due({**base, "summary": {}}, 1e12))


class TestPages(unittest.TestCase):
    def test_home_page_renders_with_the_r_badge(self):
        client = app.app.test_client()
        html = client.get("/").get_data(as_text=True)
        self.assertIn('id="sys-recorder"', html)
        self.assertIn("/ws/recorder", html)



class TestFrameColour(unittest.TestCase):
    """The camera's frames are BGR (picamera2's "RGB888" is BGR in memory).
    A red scene must come out red - before 2026-12-06 it came out blue."""

    def test_red_stays_red(self):
        import cv2
        bgr = np.zeros((960, 1280, 3), np.uint8)
        bgr[:, :, 2] = 220                        # red, in BGR order
        out = cv2.imdecode(np.frombuffer(frames.encode_jpeg(bgr, 640, 480, 85), np.uint8), cv2.IMREAD_COLOR)
        b, g, r = out.reshape(-1, 3).mean(axis=0)
        self.assertGreater(r, 200)
        self.assertLess(b, 20)

    def test_new_recordings_say_not_swapped(self):
        self.assertFalse(frames.rb_swapped({"rb_swapped": False}))
        self.assertTrue(frames.rb_swapped({}))     # older recordings have no key


if __name__ == "__main__":
    unittest.main()
