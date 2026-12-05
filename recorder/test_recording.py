import os
import tempfile
import time
import unittest
from pathlib import Path

import ncom_copy
import recording


class TestRecordingFolders(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_two_recordings_in_the_same_second_get_different_folders(self):
        now = time.time()
        first = recording.new_recording_dir(self.root, now)
        first.mkdir()
        second = recording.new_recording_dir(self.root, now)
        self.assertNotEqual(first, second)
        self.assertTrue(second.name.startswith(first.name))

    def test_meta_round_trips_and_lists_newest_first(self):
        recording.write_meta(self.root / "261201_100000", {"start_wall": 1.0})
        recording.write_meta(self.root / "261202_100000", {"start_wall": 2.0})
        names = [m["name"] for m in recording.list_recordings(self.root)]
        self.assertEqual(names, ["261202_100000", "261201_100000"])
        self.assertEqual(recording.read_meta(self.root / "261201_100000")["start_wall"], 1.0)

    def test_set_flag_only_accepts_known_flags_and_real_recordings(self):
        recording.write_meta(self.root / "261201_100000", {"start_wall": 1.0})
        self.assertTrue(recording.set_flag(self.root, "261201_100000", "pinned", True)["pinned"])
        self.assertTrue(recording.read_meta(self.root / "261201_100000")["pinned"])
        with self.assertRaises(ValueError):
            recording.set_flag(self.root, "261201_100000", "curated", True)
        with self.assertRaises(FileNotFoundError):
            recording.set_flag(self.root, "nope", "pinned", True)
        with self.assertRaises(FileNotFoundError):
            recording.set_flag(self.root, "../261201_100000", "pinned", True)

    def test_close_interrupted_gives_an_open_recording_an_end(self):
        folder = self.root / "261201_100000"
        recording.write_meta(folder, {"start_wall": 100.0, "end_wall": None})
        (folder / "frames.jsonl").write_text("{}\n")
        recording.close_interrupted(self.root)
        meta = recording.read_meta(folder)
        self.assertEqual(meta["stopped_by"], "interrupted")
        self.assertIsNotNone(meta["end_wall"])
        self.assertNotIn("name", meta)

    def test_close_interrupted_leaves_finished_recordings_alone(self):
        folder = self.root / "261201_100000"
        recording.write_meta(folder, {"start_wall": 100.0, "end_wall": 200.0, "stopped_by": "idle"})
        recording.close_interrupted(self.root)
        self.assertEqual(recording.read_meta(folder)["stopped_by"], "idle")


class TestSummariseEvents(unittest.TestCase):
    def test_names_in_order_only_from_busy_services(self):
        events = [
            {"event": "job", "state": "idle", "job_name": "Last night's job"},
            {"event": "mission", "state": "running", "mission_name": "M"},
            {"event": "job", "state": "running", "job_name": "J"},
            {"event": "navigate", "state": "running", "path_name": "P1"},
            {"event": "navigate", "state": "stopped_ok", "path_name": "P1"},
            {"event": "navigate", "state": "running", "path_name": "P2"},
        ]
        s = recording.summarise_events(events)
        self.assertEqual((s["missions"], s["jobs"], s["paths"]), (["M"], ["J"], ["P1", "P2"]))
        self.assertEqual(s["problems"], [])

    def test_an_abort_seen_by_all_three_services_is_one_problem(self):
        reason = "stall cutoff: left wheel jammed"
        events = [{"event": k, "state": "aborted", "abort_reason": reason} for k in ("navigate", "job", "mission")]
        self.assertEqual(recording.summarise_events(events)["problems"], [f"aborted: {reason}"])

    def test_a_gnss_hold_counts_once_per_spell(self):
        holds = [None, "rejecting", "settling 30s", "settling 29s", None, "rejecting", None]
        events = [{"event": "navigate", "state": "running", "path_name": "P", "gnss_hold": h} for h in holds]
        self.assertEqual(recording.summarise_events(events)["problems"], ["GNSS hold x2"])

    def test_an_unusual_end_is_a_problem_and_idle_is_not(self):
        self.assertEqual(recording.summarise_events([], "disk_guard")["problems"], ["ended by disk guard"])
        self.assertEqual(recording.summarise_events([], "idle")["problems"], [])

    def test_summarise_recording_skips_a_torn_last_line(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "261201_100000"
            recording.write_meta(folder, {"stopped_by": "idle"})
            (folder / "events.jsonl").write_text('{"event": "navigate", "state": "running", "path_name": "P"}\n{"event": "nav')
            self.assertEqual(recording.summarise_recording(folder)["paths"], ["P"])


class TestFrameWriter(unittest.TestCase):
    def test_writes_before_start_synchronously(self):
        with tempfile.TemporaryDirectory() as tmp:
            w = recording.FrameWriter()
            path = Path(tmp) / "frames" / "1.000.jpg"
            self.assertTrue(w.put(path, b"jpeg"))
            self.assertEqual(path.read_bytes(), b"jpeg")

    def test_drops_and_counts_when_the_queue_is_full(self):
        w = recording.FrameWriter(max_queued=1)
        w._started = True  # queue without a thread draining it
        self.assertTrue(w.put(Path("unused/a.jpg"), b"a"))
        self.assertFalse(w.put(Path("unused/b.jpg"), b"b"))
        self.assertEqual(w.dropped, 1)


class TestNcomFileSelection(unittest.TestCase):
    def test_picks_only_files_overlapping_the_span(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)
            base = time.mktime(time.strptime("261205_100000", "%y%m%d_%H%M%S"))
            for hour in range(3):
                p = raw / time.strftime("%y%m%d_%H%M%S.ncom", time.localtime(base + hour * 3600))
                p.write_bytes(b"")
                os.utime(p, (base + hour * 3600 + 3599, base + hour * 3600 + 3599))
            (raw / "not-a-log.ncom").write_bytes(b"")
            picked = ncom_copy.overlapping_files(raw, base + 3600 + 600, base + 3600 + 1200, slack_s=10)
            self.assertEqual([p.name for p in picked], ["261205_110000.ncom"])
            spanning = ncom_copy.overlapping_files(raw, base + 3000, base + 4000, slack_s=10)
            self.assertEqual([p.name for p in spanning], ["261205_100000.ncom", "261205_110000.ncom"])


if __name__ == "__main__":
    unittest.main()
