"""End-to-end tests against the Flask app — routes, page rendering,
recording flow, control wiring. Never makes a real HTTP call to drive or
a real socket connection to oxts-nav: `app.nav_client` is replaced with a
fake exposing `.latest()`, and `app.runner` with a fresh PathRunner built
over recording send_velocity/send_pump stubs (see test_control.py for
PathRunner's own behaviour). `app.PATHS_DIR` points at a temp directory
so tests never touch this robot's real recorded paths.
"""

import json
import math
import os
import queue
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import requests

import app
import paths as paths_module
from control import PathRunner
from turn_control import TurnRunner

SAMPLE_POINTS = [
    {"lat": 52.2, "lon": -1.5, "speed_mps": 0.5, "pump": False, "clearance_m": 0.5},
    {"lat": 52.2005, "lon": -1.5, "speed_mps": 0.5, "pump": True, "clearance_m": 0.5},
]


class FakeNavClient:
    def __init__(self):
        self.payload = {"nav": {}, "status": {}, "connection": {}}
        self._sequence = None
        self._sequence_index = 0

    def latest(self):
        if self._sequence is not None:
            payload = self._sequence[min(self._sequence_index, len(self._sequence) - 1)]
            self._sequence_index += 1
            return payload
        return self.payload

    def queue_sequence(self, payloads):
        """Return each payload in order on successive .latest() calls
        (repeating the last one once exhausted) — for simulating the
        robot's position/heading changing partway through a maneuver,
        which a single static `self.payload` can't do."""
        self._sequence = payloads
        self._sequence_index = 0


class Recorder:
    def __init__(self):
        self.velocity_calls = []
        self.pump_calls = []

    def send_velocity(self, left, right):
        self.velocity_calls.append((left, right))

    def send_pump(self, on):
        self.pump_calls.append(on)


class RecordingPost:
    """Stand-in for requests.post that just records every call (url,
    kwargs) and returns a fake 204 response - for asserting on calls to
    oxts-nav's /gnss/... routes without a real oxts-nav to hit."""

    def __init__(self):
        self.calls = []

    def __call__(self, url, **kwargs):
        self.calls.append((url, kwargs))
        resp = requests.Response()
        resp.status_code = 204
        return resp


class SyncDebugLogQueue:
    """Stand-in for app._debug_log_queue that writes synchronously on
    put() instead of queuing for _debug_log_writer_loop (which these
    tests never start as a background thread) — keeps
    _append_debug_log()/_control_tick()'s effects on disk immediately
    observable, matching the old inline-write behaviour these tests
    were written against. See app.py's 2026-09-09 fix."""

    def put(self, item):
        app._write_debug_log_line(*item)


class NavigateAppTestCase(unittest.TestCase):
    def setUp(self):
        app.PATHS_DIR = Path(tempfile.mkdtemp())
        # LOGS_DIR is computed once from PATHS_DIR at import time, not
        # re-derived when PATHS_DIR is reassigned above — redirect it too,
        # so tests never touch this robot's real debug logs.
        app.LOGS_DIR = app.PATHS_DIR / "logs"
        app._debug_log_path = None
        app._debug_log_queue = SyncDebugLogQueue()
        self.recorder = Recorder()
        app.runner = PathRunner(app.CONTROL_CONFIG, self.recorder.send_velocity, self.recorder.send_pump)
        app.turn_runner = TurnRunner(app.TURN_CONFIG, self.recorder.send_velocity)
        app._current_path_name = None
        app._active_kind = "path"
        app._aruco_priority_active_for_run = False
        app._control_loop_last_state = "idle"
        # Module-level, like runner - a test that leaves it mid-event
        # would otherwise hold (or abort) every later test's run.
        app.gnss_hold = app.GnssHold(12, 30.0)
        app._gnss_hold_event = {}
        app.nav_client = FakeNavClient()
        self.client = app.app.test_client()

    def _set_position(self, lat_deg, lon_deg, heading_deg, north_acc=0.05, east_acc=0.05):
        app.nav_client.payload = {
            "nav": {"Lat": math.radians(lat_deg), "Lon": math.radians(lon_deg), "Heading": heading_deg},
            "status": {"NorthAcc": north_acc, "EastAcc": east_acc},
            "connection": {},
        }

    def test_list_paths_empty(self):
        self.assertEqual(self.client.get("/api/paths").get_json(), [])

    def test_get_and_delete_path(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)

        names = [p["name"] for p in self.client.get("/api/paths").get_json()]
        self.assertEqual(names, ["loop"])

        self.assertEqual(self.client.get("/api/paths/loop").get_json(), SAMPLE_POINTS)

        resp = self.client.delete("/api/paths/loop")
        self.assertEqual(resp.status_code, 204)
        self.assertEqual(self.client.get("/api/paths").get_json(), [])

    def test_get_missing_path_404(self):
        self.assertEqual(self.client.get("/api/paths/does-not-exist").status_code, 404)

    def test_save_path_creates_new_file(self):
        resp = self.client.post("/api/paths/new-loop", json={"points": SAMPLE_POINTS})
        self.assertEqual(resp.status_code, 204)
        self.assertEqual(self.client.get("/api/paths/new-loop").get_json(), SAMPLE_POINTS)

    def test_save_path_overwrites_existing_file(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        edited = [dict(p) for p in SAMPLE_POINTS]
        edited[0]["speed_mps"] = 0.2
        resp = self.client.post("/api/paths/loop", json={"points": edited})
        self.assertEqual(resp.status_code, 204)
        self.assertEqual(self.client.get("/api/paths/loop").get_json()[0]["speed_mps"], 0.2)

    def test_save_path_rejects_fewer_than_two_points(self):
        resp = self.client.post("/api/paths/too-short", json={"points": SAMPLE_POINTS[:1]})
        self.assertEqual(resp.status_code, 400)

    def test_project_endpoint_matches_geometry_module(self):
        import geometry
        resp = self.client.post(
            "/api/project", json={"lat": 52.2, "lon": -1.5, "bearing_deg": 0, "distance_m": 0.1}
        )
        expected_lat, expected_lon = geometry.project_forward(52.2, -1.5, 0, 0.1)
        result = resp.get_json()
        self.assertAlmostEqual(result["lat"], expected_lat)
        self.assertAlmostEqual(result["lon"], expected_lon)

    def test_drop_point_without_position_fix_is_conflict(self):
        resp = self.client.post("/record/drop", json={"speed_mps": 0.5, "pump": False, "clearance_m": 0.5})
        self.assertEqual(resp.status_code, 409)

    def test_record_new_drop_current_save(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/record/new")
        resp = self.client.post("/record/drop", json={"speed_mps": 0.5, "pump": False, "clearance_m": 0.5})
        self.assertEqual(resp.get_json()["point_count"], 1)

        self._set_position(52.2005, -1.5, 0)
        self.client.post("/record/drop", json={"speed_mps": 0.6, "pump": True, "clearance_m": 1.0})

        self.assertEqual(len(self.client.get("/record/current").get_json()), 2)

        resp = self.client.post("/record/save", json={"name": "test-path"})
        self.assertEqual(resp.status_code, 204)
        self.assertEqual([p["name"] for p in self.client.get("/api/paths").get_json()], ["test-path"])

    def test_record_new_clears_in_progress_points(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/record/drop", json={"speed_mps": 0.5, "pump": False, "clearance_m": 0.5})
        self.client.post("/record/new")
        self.assertEqual(self.client.get("/record/current").get_json(), [])

    def test_record_save_rejects_fewer_than_two_points(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/record/new")
        self.client.post("/record/drop", json={"speed_mps": 0.5, "pump": False, "clearance_m": 0.5})
        resp = self.client.post("/record/save", json={"name": "too-short"})
        self.assertEqual(resp.status_code, 400)

    def test_record_forward_without_position_fix(self):
        resp = self.client.post("/record/forward", json={"distance_m": 1.0, "speed_mps": 0.5})
        self.assertEqual(resp.get_json(), {"ok": False, "reason": "no position fix yet"})

    def test_record_forward_drives_then_times_out_and_stops(self):
        # The fake nav client's position never actually moves in this
        # test (no real robot to simulate), so the maneuver can never
        # reach path_complete on its own — force a short timeout so the
        # test exercises the "still running, force-stop" path quickly
        # rather than waiting the real MOVE_FORWARD_TIMEOUT_S out. Also
        # patch send_velocity/send_pump directly: /record/forward's
        # ephemeral nudge_runner uses the real module-level functions
        # (correct in production — it really does need to reach drive),
        # not self.recorder, so those must be patched here rather than
        # relying on app.runner's wiring from setUp.
        self._set_position(52.2, -1.5, 0)
        with patch.object(app, "MOVE_FORWARD_TIMEOUT_S", 0.05), \
             patch.object(app, "send_velocity", self.recorder.send_velocity), \
             patch.object(app, "send_pump", self.recorder.send_pump):
            resp = self.client.post("/record/forward", json={"distance_m": 1.0, "speed_mps": 0.5})
        result = resp.get_json()
        self.assertEqual(result["state"], "idle")  # forced stop, not "aborted"
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        # At least one real forward command was sent before the timeout —
        # confirms the loop actually stepped the controller, not just
        # immediately timing out without ever driving.
        self.assertTrue(any(left > 0 for left, _right in self.recorder.velocity_calls))

    def test_record_forward_does_not_overwrite_a_real_abort_with_forced_stop(self):
        def payload_for(heading):
            return {
                "nav": {"Lat": math.radians(52.2), "Lon": math.radians(-1.5), "Heading": heading},
                "status": {"NorthAcc": 0.05, "EastAcc": 0.05},
                "connection": {},
            }

        # The route's initial read (used to build the synthetic path and
        # to call start()) sees heading 0 — the path points due north.
        # Every later read (inside the step loop) sees heading 170 —
        # wildly misaligned with that path — forcing a real heading-
        # error abort well within the timeout. The final result must
        # reflect that real abort, not get clobbered by the "timed out"
        # force-stop path (which resets state to "idle").
        app.nav_client.queue_sequence([payload_for(0)] + [payload_for(170)] * 5)

        with patch.object(app, "send_velocity", self.recorder.send_velocity), \
             patch.object(app, "send_pump", self.recorder.send_pump):
            resp = self.client.post("/record/forward", json={"distance_m": 1.0, "speed_mps": 0.5})
        result = resp.get_json()
        self.assertEqual(result["state"], "aborted")
        self.assertIn("heading error", result["abort_reason"])

    def test_control_load_start_stop(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.assertEqual(self.client.post("/control/load/loop").get_json(), {"ok": True})

        self._set_position(52.2, -1.5, 0)  # at the first point, facing along the path
        resp = self.client.post("/control/start")
        self.assertEqual(resp.get_json(), {"ok": True})

        self.assertEqual(self.client.post("/control/stop").status_code, 204)
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))

    def test_control_load_refused_while_a_path_is_already_running(self):
        # Found live 2026-07-31: a second caller (jobs, another
        # browser tab) loading a different path mid-run used to reset
        # straight to idle with no explicit stop, abandoning the run.
        other_points = [
            {"lat": 53.0, "lon": -2.0, "speed_mps": 0.5, "pump": False, "clearance_m": 0.5},
            {"lat": 53.0005, "lon": -2.0, "speed_mps": 0.5, "pump": False, "clearance_m": 0.5},
        ]
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        paths_module.save_path(app.PATHS_DIR, "other", other_points)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")

        resp = self.client.post("/control/load/other")
        self.assertEqual(resp.get_json(), {"ok": False, "reason": "another path is already running - stop it first"})
        self.assertEqual(app.runner.status()["state"], "running")  # untouched

    def test_control_load_allowed_again_once_stopped(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        paths_module.save_path(app.PATHS_DIR, "other", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        self.client.post("/control/stop")

        resp = self.client.post("/control/load/other")
        self.assertEqual(resp.get_json(), {"ok": True})

    def test_snapshot_reports_the_currently_loaded_path_name(self):
        # So the Run page can stay in sync with a path loaded a
        # different way - the Paths page's own Run button, or a job
        # driving navigate directly - neither of which go through this
        # page's own Load button. See navigate-prd.md's "Path entry".
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.assertIsNone(app._snapshot()["path_name"])
        self.client.post("/control/load/loop")
        self.assertEqual(app._snapshot()["path_name"], "loop")

    def test_snapshot_path_name_unchanged_by_a_refused_load(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        paths_module.save_path(app.PATHS_DIR, "other", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")

        self.client.post("/control/load/other")  # refused - a path is already running
        self.assertEqual(app._snapshot()["path_name"], "loop")

    def test_pump_manual_turns_pump_on_and_off(self):
        with patch.object(app, "send_pump", self.recorder.send_pump):
            resp_on = self.client.post("/pump/manual", json={"on": True})
            resp_off = self.client.post("/pump/manual", json={"on": False})
        self.assertEqual(resp_on.get_json(), {"ok": True})
        self.assertEqual(resp_off.get_json(), {"ok": True})
        self.assertEqual(self.recorder.pump_calls, [True, False])

    def test_pump_manual_refused_while_a_path_is_running(self):
        # jobs' "water" step sends this between path steps - it must
        # not be able to race an interactively-started path's own
        # per-tick pump commands (see navigate/control.py's step()).
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")

        with patch.object(app, "send_pump", self.recorder.send_pump):
            resp = self.client.post("/pump/manual", json={"on": True})
        self.assertEqual(resp.get_json(), {"ok": False, "reason": "a path is already running"})
        self.assertEqual(self.recorder.pump_calls, [])

    def test_successful_start_creates_a_fresh_debug_log(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        self.assertIsNotNone(app._debug_log_path)
        self.assertEqual(app._debug_log_path.read_text(), "")

    def test_start_does_not_touch_the_disk_itself(self):
        # The file is created by the writer thread, not the request
        # handler - a slow SD card must not delay the reply jobs waits on.
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        app._debug_log_queue = queue.Queue()  # a real queue, nothing draining it
        self.client.post("/control/start")
        self.assertFalse(app._debug_log_path.exists())
        app._drain_debug_log_queue()
        self.assertTrue(app._debug_log_path.exists())

    def test_two_starts_before_the_writer_runs_get_different_logs(self):
        # The collision check can't rely on exists() alone once creation
        # is queued - the first file may not be on disk yet.
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        app._debug_log_queue = queue.Queue()
        self.client.post("/control/start")
        first = app._debug_log_path
        self.client.post("/control/stop")
        self.client.post("/control/start")
        self.assertNotEqual(first, app._debug_log_path)

    def test_failed_start_does_not_create_a_debug_log(self):
        # No path loaded -> entry_check fails -> start() returns ok: False
        self.client.post("/control/start", json={})
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        self.assertIsNone(app._debug_log_path)

    # --- Aruco priority (path flags + GNSS mode calls) ---

    def test_path_flags_default_to_aruco_priority_false(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        resp = self.client.get("/api/paths/loop/flags")
        self.assertEqual(resp.get_json(), {"aruco_priority": False})

    def test_path_flags_save_and_load_round_trip(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/api/paths/loop/flags", json={"aruco_priority": True})
        resp = self.client.get("/api/paths/loop/flags")
        self.assertEqual(resp.get_json(), {"aruco_priority": True})

    def test_starting_an_aruco_priority_path_enters_aruco_priority_mode(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        paths_module.save_flags(app.PATHS_DIR, "loop", {"aruco_priority": True})
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        post = RecordingPost()
        with patch.object(app.requests, "post", post):
            self.client.post("/control/start")
        urls = [url for url, kwargs in post.calls]
        self.assertIn(f"{app.OXTSNAV_BASE_URL}/gnss/aruco-priority", urls)
        self.assertTrue(app._aruco_priority_active_for_run)

    def test_starting_an_ordinary_path_does_not_touch_gnss_mode(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        post = RecordingPost()
        with patch.object(app.requests, "post", post):
            self.client.post("/control/start")
        urls = [url for url, kwargs in post.calls]
        self.assertNotIn(f"{app.OXTSNAV_BASE_URL}/gnss/aruco-priority", urls)
        self.assertFalse(app._aruco_priority_active_for_run)

    def test_stopping_an_aruco_priority_run_restores_normal_gnss(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        paths_module.save_flags(app.PATHS_DIR, "loop", {"aruco_priority": True})
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        with patch.object(app.requests, "post", RecordingPost()):
            self.client.post("/control/start")
        post = RecordingPost()
        with patch.object(app.requests, "post", post):
            self.client.post("/control/stop")
        urls = [url for url, kwargs in post.calls]
        self.assertIn(f"{app.OXTSNAV_BASE_URL}/gnss/normal", urls)
        self.assertFalse(app._aruco_priority_active_for_run)

    def test_stopping_an_ordinary_run_does_not_call_gnss_normal(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        post = RecordingPost()
        with patch.object(app.requests, "post", post):
            self.client.post("/control/stop")
        self.assertEqual(post.calls, [])

    def test_control_tick_restores_gnss_when_run_aborts_on_its_own(self):
        # No /control/stop call at all - runner.step() aborts internally
        # (heading error breach), which _control_tick's own edge
        # detection must catch since there's no HTTP call marking the
        # moment otherwise.
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        paths_module.save_flags(app.PATHS_DIR, "loop", {"aruco_priority": True})
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        with patch.object(app.requests, "post", RecordingPost()):
            self.client.post("/control/start")
        self.assertTrue(app._aruco_priority_active_for_run)
        # The real control loop always ticks at least once while state
        # is genuinely "running" before anything else can happen to it
        # (that's how _control_loop_last_state gets to "running" in the
        # first place) - one clean tick first, matching that, rather
        # than jumping straight from start() to an abort on tick one.
        app._control_tick()
        self.assertEqual(app._control_loop_last_state, "running")

        self._set_position(52.2, -1.5, 170)  # a huge heading error -> abort
        post = RecordingPost()
        with patch.object(app.requests, "post", post):
            app._control_tick()
        urls = [url for url, kwargs in post.calls]
        self.assertIn(f"{app.OXTSNAV_BASE_URL}/gnss/normal", urls)
        self.assertFalse(app._aruco_priority_active_for_run)
        self.assertEqual(app.runner.status()["state"], "aborted")

    def test_control_tick_aborts_a_running_path_when_the_nav_feed_goes_stale(self):
        # Regression test: oxts-nav going stale (xNAV disconnected/
        # rebooting) used to make _current_position() return None, which
        # _control_tick() just silently returned on - a run in progress
        # stayed "running" forever with drive still holding whatever
        # velocity was last commanded, since drive has no watchdog of its
        # own for "auto" commands. It must abort instead, same as any
        # other in-run failure.
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        app._control_tick()  # one clean tick while genuinely "running"
        self.assertEqual(app._control_loop_last_state, "running")

        app.nav_client.payload = {"nav": {}, "status": {}, "connection": {}}  # feed gone stale
        app._control_tick()
        status = app.runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertIn("stale", status["abort_reason"])
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))

    def test_control_tick_aborts_a_running_turn_when_the_nav_feed_goes_stale(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/turn", json={"heading_deg": 90})
        app._control_tick()
        self.assertEqual(app._control_loop_last_state, "running")

        app.nav_client.payload = {"nav": {}, "status": {}, "connection": {}}
        app._control_tick()
        status = app.turn_runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertIn("stale", status["abort_reason"])
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))

    def _set_drive_state(self, state):
        original = app.drive_client

        class FakeDriveClient:
            def latest(self):
                return state

        app.drive_client = FakeDriveClient()
        self.addCleanup(setattr, app, "drive_client", original)

    def test_control_tick_aborts_a_running_path_on_drives_stall_cutoff(self):
        # Found live 2026-11-29: long grass jammed the left wheel, the
        # Pico's stall cutoff stopped the motors, and navigate only
        # noticed 5 s later ("moved only 0.01m ... - stuck?").
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        self._set_drive_state({"LM_stall_fault": 0, "RM_stall_fault": 0})
        app._control_tick()
        self.assertEqual(app.runner.status()["state"], "running")

        self._set_drive_state({"LM_stall_fault": 1, "RM_stall_fault": 0})
        app._control_tick()
        status = app.runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertEqual(status["abort_reason"], "stall cutoff: left wheel jammed, drive cut the motors")
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))

    def test_control_tick_aborts_a_running_turn_on_drives_stall_cutoff(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/turn", json={"heading_deg": 90})
        self._set_drive_state({"LM_stall_fault": 1, "RM_stall_fault": 1})
        app._control_tick()
        status = app.turn_runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertIn("both wheels", status["abort_reason"])

    def test_no_stall_fault_in_drives_feed_means_no_abort(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/turn", json={"heading_deg": 90})
        self._set_drive_state({})  # feed not up yet, or firmware before 261128
        app._control_tick()
        self.assertEqual(app.turn_runner.status()["state"], "running")

    def test_debug_log_stops_after_a_short_tail_once_a_run_ends_on_its_own(self):
        # Regression test (found live 2026-08-31): a run that ends by
        # finishing/aborting on its own (not an operator Stop) used to
        # keep appending forever - state landed on "stopped_ok"/
        # "aborted", neither of which is "idle", and nothing else ever
        # moved it back to idle. One real file grew to 689k lines/~19
        # hours overnight. LOG_TAIL_AFTER_STOP_S bounds it to a short,
        # deliberate tail instead.
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        app._control_tick()  # one clean tick while genuinely "running"
        self.assertEqual(app._control_loop_last_state, "running")

        self._set_position(52.2, -1.5, 170)  # a huge heading error -> abort
        with patch.object(app.time, "time", return_value=1000.0):
            app._control_tick()
        self.assertEqual(app.runner.status()["state"], "aborted")
        lines_at_abort = app._debug_log_path.read_text().splitlines()

        # 3s later - still within the tail (LOG_TAIL_AFTER_STOP_S=5.0), keeps logging.
        with patch.object(app.time, "time", return_value=1003.0):
            app._control_tick()
        lines_in_tail = app._debug_log_path.read_text().splitlines()
        self.assertEqual(len(lines_in_tail), len(lines_at_abort) + 1)

        # 6s after the abort - past the tail, stops logging.
        with patch.object(app.time, "time", return_value=1006.0):
            app._control_tick()
        lines_after_tail = app._debug_log_path.read_text().splitlines()
        self.assertEqual(len(lines_after_tail), len(lines_in_tail))

    def test_two_successful_starts_leave_both_logs_on_disk(self):
        # Each run gets its own retained file, unlike the old
        # single-overwritten-file behaviour — see navigate-prd.md.
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        first_log_path = app._debug_log_path
        self.client.post("/control/stop")
        self.client.post("/control/start")
        second_log_path = app._debug_log_path
        self.assertNotEqual(first_log_path, second_log_path)
        self.assertTrue(first_log_path.exists())
        self.assertTrue(second_log_path.exists())

    def test_append_debug_log_writes_one_json_line_with_position_and_status(self):
        app._start_new_debug_log()
        app._append_debug_log({"lat": 52.2, "lon": -1.5, "heading_deg": 0, "horizontal_accuracy_m": 0.1})
        lines = app._debug_log_path.read_text().splitlines()
        self.assertEqual(len(lines), 1)
        entry = json.loads(lines[0])
        self.assertEqual(entry["lat"], 52.2)
        self.assertIn("state", entry)  # from runner.status()
        self.assertIn("t", entry)

    def test_debug_log_filename_and_lines_include_the_loaded_path_name(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")
        self.assertIn("loop", app._debug_log_path.name)
        app._append_debug_log({"lat": 52.2, "lon": -1.5, "heading_deg": 0, "horizontal_accuracy_m": 0.1})
        entry = json.loads(app._debug_log_path.read_text().splitlines()[-1])
        self.assertEqual(entry["path_name"], "loop")

    def test_append_debug_log_before_any_run_is_a_no_op(self):
        app._append_debug_log({"lat": 52.2, "lon": -1.5, "heading_deg": 0, "horizontal_accuracy_m": 0.1})
        self.assertFalse(app.LOGS_DIR.exists())

    def test_sweep_old_debug_logs_deletes_only_files_past_retention(self):
        app.LOGS_DIR.mkdir(parents=True)
        old_file = app.LOGS_DIR / "250101_000000.jsonl"
        new_file = app.LOGS_DIR / "260101_000000.jsonl"
        old_file.write_text("{}\n")
        new_file.write_text("{}\n")
        old_time = time.time() - (app.service_cfg["log_retention_days"] + 1) * 86400
        os.utime(old_file, (old_time, old_time))

        app._sweep_old_debug_logs()

        self.assertFalse(old_file.exists())
        self.assertTrue(new_file.exists())

    def test_control_start_without_position_fix(self):
        resp = self.client.post("/control/start")
        self.assertEqual(resp.get_json(), {"ok": False, "reason": "no position fix yet"})

    def test_control_turn_start_stop(self):
        self._set_position(52.2, -1.5, 0)
        resp = self.client.post("/control/turn", json={"heading_deg": 90, "tolerance_deg": 10})
        self.assertEqual(resp.get_json(), {"ok": True})
        self.assertEqual(app.turn_runner.status()["state"], "running")

        self.assertEqual(self.client.post("/control/stop").status_code, 204)
        self.assertEqual(app.turn_runner.status()["state"], "idle")
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))

    def test_control_turn_defaults_tolerance_from_config(self):
        self._set_position(52.2, -1.5, 85)  # within the configured default tolerance of 90
        self.client.post("/control/turn", json={"heading_deg": 90})
        app._control_tick()
        self.assertEqual(app.turn_runner.status()["state"], "stopped_ok")

    def test_control_turn_without_position_fix(self):
        resp = self.client.post("/control/turn", json={"heading_deg": 90})
        self.assertEqual(resp.get_json(), {"ok": False, "reason": "no position fix yet"})

    def test_control_turn_refused_while_a_path_is_running(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/start")

        resp = self.client.post("/control/turn", json={"heading_deg": 90})
        self.assertEqual(resp.get_json(), {"ok": False, "reason": "a path is already running - stop it first"})
        self.assertEqual(app.turn_runner.status()["state"], "idle")

    def test_control_start_refused_while_a_turn_is_running(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/turn", json={"heading_deg": 90, "tolerance_deg": 1})

        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        resp = self.client.post("/control/start")
        self.assertEqual(resp.get_json(), {"ok": False, "reason": "a turn is already running - stop it first"})
        self.assertEqual(app.runner.status()["state"], "idle")

    def test_snapshot_reports_turn_status_while_a_turn_is_active(self):
        self._set_position(52.2, -1.5, 0)
        self.client.post("/control/turn", json={"heading_deg": 90, "tolerance_deg": 10})
        snapshot = app._snapshot()
        self.assertEqual(snapshot["state"], "running")
        self.assertIsNone(snapshot["path_name"])

    def test_snapshot_reports_the_current_heading(self):
        # jobs' own "water" step sweep needs this - see _snapshot's
        # comment.
        self.assertIsNone(app._snapshot()["heading_deg"])
        self._set_position(52.2, -1.5, 123)
        self.assertEqual(app._snapshot()["heading_deg"], 123)

    def test_control_entry_check(self):
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")
        self._set_position(52.2, -1.5, 0)
        self.assertEqual(self.client.get("/control/entry-check").get_json()["ok"], True)

    def test_jog_manual_proxies_to_drive(self):
        fake_response = requests.Response()
        fake_response.status_code = 200
        fake_response._content = b'{"accepted": true}'
        with patch.object(app.requests, "post", return_value=fake_response) as mock_post:
            resp = self.client.post("/jog/manual", json={"left_mps": 0.3, "right_mps": -0.3})
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json(), {"accepted": True})
        mock_post.assert_called_once_with(
            f"{app.DRIVE_BASE_URL}/command/manual",
            json={"left_mps": 0.3, "right_mps": -0.3},
            timeout=app.DRIVE_TIMEOUT_S,
        )

    def test_jog_manual_returns_502_if_drive_unreachable(self):
        with patch.object(app.requests, "post", side_effect=requests.exceptions.ConnectionError):
            resp = self.client.post("/jog/manual", json={"left_mps": 0.0, "right_mps": 0.0})
        self.assertEqual(resp.status_code, 502)

    def test_pages_render(self):
        for path in ["/", "/pages/create-path", "/pages/paths", "/pages/config", "/pages/edit-path"]:
            resp = self.client.get(path)
            self.assertEqual(resp.status_code, 200, path)


class GnssHoldTestCase(unittest.TestCase):
    """The GNSS-rejection hold, end to end through _control_tick() - see
    gnss_hold.py for the state machine itself. Borrows
    NavigateAppTestCase's setup without inheriting (and re-running) its
    tests."""

    _set_position = NavigateAppTestCase._set_position

    def setUp(self):
        NavigateAppTestCase.setUp(self)
        self.clock = 1000.0
        self.runner_clock = [0.0]
        app.runner = PathRunner(app.CONTROL_CONFIG, self.recorder.send_velocity, self.recorder.send_pump,
                                now=lambda: self.runner_clock[0])
        paths_module.save_path(app.PATHS_DIR, "loop", SAMPLE_POINTS)
        self.client.post("/control/load/loop")

    def _tick(self, reject, dt=0.1, lat=52.2, lon=-1.5, heading=0):
        self.clock += dt
        self.runner_clock[0] += dt
        self._set_position(lat, lon, heading)
        app.nav_client.payload["status"]["GnssPosReject"] = reject
        with patch.object(app.time, "monotonic", return_value=self.clock):
            app._control_tick()

    def _events(self):
        path = app.PATHS_DIR / app.GNSS_HOLD_LOG_NAME
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []

    def _start_run(self):
        self._set_position(52.2, -1.5, 0)
        self.assertTrue(self.client.post("/control/start").get_json()["ok"])
        self._tick(0)
        self.assertEqual(app.runner.status()["state"], "running")

    def test_rejecting_holds_a_path_run_stopped_but_still_running(self):
        self._start_run()
        self.assertNotEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        self._tick(12)
        status = app.runner.status()
        self.assertEqual(status["state"], "running")  # jobs just waits
        self.assertIn("rejecting GNSS", status["gnss_hold"])
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        self.assertEqual(self.recorder.pump_calls[-1], False)
        [start] = self._events()
        self.assertEqual(start["event"], "start")
        self.assertEqual(start["running"], "path")
        self.assertEqual(start["path_name"], "loop")

    def test_resumes_settle_s_after_the_reject_count_resets(self):
        self._start_run()
        self._tick(12)
        self._tick(20, dt=5.0)
        self._tick(0)            # reset - the settle timer starts here
        self._tick(0, dt=29.0)
        self.assertIn("settling", app.runner.status()["gnss_hold"])
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        self._tick(0, dt=1.5)
        status = app.runner.status()
        self.assertEqual(status["state"], "running")
        self.assertIsNone(status["gnss_hold"])
        self.assertNotEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        start, end = self._events()
        self.assertEqual(end["event"], "end")
        self.assertTrue(end["held_run"])
        self.assertEqual(end["peak_reject"], 20)
        self.assertGreater(end["duration_s"], 30)

    def test_a_hold_longer_than_the_stall_window_is_not_taken_for_being_stuck(self):
        self._start_run()
        self._tick(12)
        for _ in range(6):
            self._tick(12, dt=app.CONTROL_CONFIG["stall_check_window_s"])
        self._tick(0)
        self._tick(0, dt=31.0)
        self._tick(0)
        self.assertEqual(app.runner.status()["state"], "running")

    def test_a_hold_that_never_settles_aborts_after_gnss_hold_max_s(self):
        self._start_run()
        self._tick(12)
        self._tick(15, dt=app.GNSS_HOLD_MAX_S + 1)
        status = app.runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertIn("not settled", status["abort_reason"])
        self.assertEqual([e["event"] for e in self._events()], ["start", "gave_up"])

    def _start_turn(self):
        self._set_position(52.2, -1.5, 0)
        self.assertTrue(self.client.post("/control/turn", json={"heading_deg": 90}).get_json()["ok"])
        self._tick(0)
        self.assertEqual(app.turn_runner.status()["state"], "running")
        self.assertNotEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))

    def test_rejecting_holds_a_turn_stopped_but_still_running(self):
        # 2026-12-04 10:33: the xNAV rejected attitude as well as
        # position, and an unheld turn finished 8.7deg off.
        self._start_turn()
        self._tick(12)
        status = app.turn_runner.status()
        self.assertEqual(status["state"], "running")  # jobs just waits
        self.assertIn("rejecting GNSS", status["gnss_hold"])
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        [start] = self._events()
        self.assertEqual(start["running"], "turn")

    def test_a_held_turn_resumes_and_is_not_taken_for_being_stuck(self):
        self._start_turn()
        self._tick(12)
        for _ in range(6):
            self._tick(12, dt=app.CONTROL_CONFIG["stall_check_window_s"])
        self._tick(0)
        self._tick(0, dt=31.0)
        self._tick(0)
        status = app.turn_runner.status()
        self.assertEqual(status["state"], "running")
        self.assertIsNone(status["gnss_hold"])
        self.assertNotEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        start, end = self._events()
        self.assertTrue(end["held_run"])

    def test_a_turn_hold_that_never_settles_aborts_after_gnss_hold_max_s(self):
        self._start_turn()
        self._tick(12)
        self._tick(15, dt=app.GNSS_HOLD_MAX_S + 1)
        status = app.turn_runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertIn("not settled", status["abort_reason"])
        self.assertEqual([e["event"] for e in self._events()], ["start", "gave_up"])

    def test_an_event_while_idle_is_logged_too(self):
        self._tick(13)
        self._tick(0)
        self._tick(0, dt=31.0)
        start, end = self._events()
        self.assertIsNone(start["running"])
        self.assertFalse(end["held_run"])

    def test_gnss_pos_reject_is_in_the_debug_log(self):
        self._start_run()
        self._tick(3)
        last = json.loads(app._debug_log_path.read_text().splitlines()[-1])
        self.assertEqual(last["gnss_pos_reject"], 3)


class ObstacleStopTestCase(unittest.TestCase):
    """The obstacle stop, end to end through _control_tick() - see
    obstacle_stop.py. Borrows GnssHoldTestCase's helpers."""

    _set_position = NavigateAppTestCase._set_position
    _start_turn = GnssHoldTestCase._start_turn

    def setUp(self):
        GnssHoldTestCase.setUp(self)
        app.obstacle_stop = app.ObstacleStop(True, 0.5, 1.0, app.ROBOT_FOOTPRINT, 0.2)

    def tearDown(self):
        app.obstacle_stop = app.ObstacleStop(False, 0.5, 1.0, app.ROBOT_FOOTPRINT, 0.2)

    def _tick(self, ahead_m, age_s=0.1, dt=0.1):
        self.clock += dt
        self.runner_clock[0] += dt
        app.obstacle_stop.report(ahead_m, age_s, self.clock)
        self._set_position(52.2, -1.5, 0)
        with patch.object(app.time, "monotonic", return_value=self.clock):
            app._control_tick()

    def _start_run(self):
        self._set_position(52.2, -1.5, 0)
        self.assertTrue(self.client.post("/control/start").get_json()["ok"])
        self._tick(None)
        self.assertEqual(app.runner.status()["state"], "running")

    def _events(self):
        path = app.PATHS_DIR / app.OBSTACLE_STOP_LOG_NAME
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []

    def test_an_obstacle_inside_stop_m_aborts_the_run(self):
        self._start_run()
        self._tick(0.8)
        self.assertEqual(app.runner.status()["state"], "running")
        self._tick(0.45)
        status = app.runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertIn("obstacle 0.45 m ahead", status["abort_reason"])
        self.assertEqual(self.recorder.velocity_calls[-1], (0.0, 0.0))
        [stop] = self._events()
        self.assertEqual((stop["event"], stop["ahead_m"], stop["path_name"]), ("stop", 0.45, "loop"))

    def test_off_means_no_stop(self):
        app.obstacle_stop.enabled = False
        self._start_run()
        self._tick(0.2)
        self.assertEqual(app.runner.status()["state"], "running")

    def test_a_stale_report_is_ignored(self):
        self._start_run()
        self._tick(0.2, age_s=1.5)
        self.assertEqual(app.runner.status()["state"], "running")
        self._tick(None, age_s=None)  # obstacle-geometry not answering
        self.assertEqual(app.runner.status()["state"], "running")
        self.assertEqual(self._events(), [])

    def test_turns_dont_stop_for_whats_ahead_only_for_what_they_sweep(self):
        self._start_turn()                 # 0 -> 90 deg
        self._tick(0.2)                    # ahead, but no "near" cells: the turn check has nothing
        self.assertEqual(app.turn_runner.status()["state"], "running")
        self.clock += 0.1
        app.obstacle_stop.report(None, 0.1, self.clock, [[-0.161, -0.443]])  # 0.21 m off the left side: turning right swings the back-left corner into it
        self._set_position(52.2, -1.5, 0)
        with patch.object(app.time, "monotonic", return_value=self.clock):
            app._control_tick()
        status = app.turn_runner.status()
        self.assertEqual(status["state"], "aborted")
        self.assertIn("would pass", status["abort_reason"])
        [ev] = self._events()
        self.assertEqual((ev["event"], ev["running"]), ("turn", "turn"))

    def test_switch_on_and_off_over_http(self):
        r = self.client.post("/control/obstacle-stop", json={"enabled": False, "stop_m": 0.7}).get_json()
        self.assertEqual((r["enabled"], r["stop_m"]), (False, 0.7))
        self.assertTrue(self.client.post("/control/obstacle-stop", json={"enabled": True}).get_json()["enabled"])
        self.assertEqual(self.client.post("/control/obstacle-stop", json={"stop_m": 9}).status_code, 400)
        self.assertTrue(self.client.get("/control/obstacle-stop").get_json()["enabled"])

    def test_obstacle_stop_is_in_the_feed(self):
        self.assertIn("obstacle_stop", app._snapshot())


if __name__ == "__main__":
    unittest.main()
