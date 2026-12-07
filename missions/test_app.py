"""End-to-end tests against the Flask app — routes, mission control
wiring. Never makes a real HTTP call to jobs: app.runner is replaced
with a fresh MissionRunner built over stub callables (see
test_control.py for MissionRunner's own behaviour). app.MISSIONS_DIR
points at a temp directory so tests never touch this robot's real
saved missions.
"""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import requests

import app
import missions as missions_module
from control import MissionRunner

SAMPLE_STEPS = [
    {"type": "run_job", "job": "Water kitchen bed"},
    {"type": "run_job", "job": "Water stable bed"},
]


class JobsStub:
    def __init__(self):
        self.started = []
        self.start_indexes = []  # the job's own start step, per start_job call
        self.stop_calls = 0
        self.start_result = {"ok": True}
        self._status = {"state": "idle", "abort_reason": None}

    def start_job(self, name, start_index=0):
        self.started.append(name)
        self.start_indexes.append(start_index)
        return self.start_result

    def stop_job(self):
        self.stop_calls += 1

    def job_status(self):
        return self._status

    def set_status(self, state, abort_reason=None, current_step_index=None):
        self._status = {"state": state, "abort_reason": abort_reason, "current_step_index": current_step_index}


class MissionsAppTestCase(unittest.TestCase):
    def setUp(self):
        app.MISSIONS_DIR = Path(tempfile.mkdtemp())
        app.LOGS_DIR = app.MISSIONS_DIR / "logs"
        self.stub = JobsStub()
        app.runner = MissionRunner(self.stub.start_job, self.stub.stop_job, self.stub.job_status)
        self.client = app.app.test_client()

    def test_list_missions_empty(self):
        self.assertEqual(self.client.get("/api/missions").get_json(), [])

    def test_save_get_delete_mission(self):
        resp = self.client.post("/api/missions/flowerbeds", json={"steps": SAMPLE_STEPS})
        self.assertEqual(resp.get_json(), {"warnings": []})

        loaded = self.client.get("/api/missions/flowerbeds").get_json()
        self.assertEqual(loaded["steps"], SAMPLE_STEPS)

        self.assertEqual(self.client.delete("/api/missions/flowerbeds").status_code, 204)
        self.assertEqual(self.client.get("/api/missions").get_json(), [])

    def test_get_missing_mission_404(self):
        self.assertEqual(self.client.get("/api/missions/does-not-exist").status_code, 404)

    def test_control_start_starts_first_step(self):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        resp = self.client.post("/control/start", json={"name": "flowerbeds"})
        self.assertEqual(resp.get_json()["state"], "running")
        self.assertEqual(self.stub.started, ["Water kitchen bed"])

    def test_control_start_missing_mission_404(self):
        resp = self.client.post("/control/start", json={"name": "does-not-exist"})
        self.assertEqual(resp.status_code, 404)

    def test_control_start_with_no_steps_refuses(self):
        missions_module.save_mission(app.MISSIONS_DIR, "empty", [])
        resp = self.client.post("/control/start", json={"name": "empty"})
        data = resp.get_json()
        self.assertFalse(data["ok"])
        self.assertIn("no steps", data["reason"])

    def test_control_start_can_resume_from_a_later_step(self):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        resp = self.client.post("/control/start", json={"name": "flowerbeds", "start_index": 1})
        self.assertEqual(resp.get_json()["current_step_index"], 1)
        self.assertEqual(self.stub.started, ["Water stable bed"])

    def test_control_start_invalid_start_index_refuses(self):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        resp = self.client.post("/control/start", json={"name": "flowerbeds", "start_index": 5})
        data = resp.get_json()
        self.assertFalse(data["ok"])
        self.assertIn("invalid start_index", data["reason"])

    def test_control_stop(self):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        self.client.post("/control/start", json={"name": "flowerbeds"})
        resp = self.client.post("/control/stop")
        self.assertEqual(resp.status_code, 204)
        self.assertEqual(self.stub.stop_calls, 1)
        self.assertEqual(app.runner.status()["state"], "idle")

    def test_control_status(self):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        self.client.post("/control/start", json={"name": "flowerbeds"})
        resp = self.client.get("/control/status")
        self.assertEqual(resp.get_json()["state"], "running")


class ResumeTestCase(MissionsAppTestCase):
    """POST /control/resume - see control.py's resume_point."""

    def _abort_in_second_job_at_step(self, job_step_index):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        self.client.post("/control/start", json={"name": "flowerbeds", "start_index": 1})
        self.stub.set_status("running", current_step_index=job_step_index)
        app.runner.tick()
        self.stub.set_status("aborted", "stuck?", current_step_index=job_step_index)
        app.runner.tick()

    def test_control_start_passes_the_first_jobs_start_step_to_jobs(self):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        self.client.post("/control/start", json={"name": "flowerbeds", "start_index": 1, "job_start_index": 7})
        self.assertEqual(self.stub.started, ["Water stable bed"])
        self.assertEqual(self.stub.start_indexes, [7])

    def test_control_start_negative_job_start_index_refuses(self):
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", SAMPLE_STEPS)
        data = self.client.post("/control/start", json={"name": "flowerbeds", "job_start_index": -1}).get_json()
        self.assertFalse(data["ok"])
        self.assertEqual(self.stub.started, [])

    def test_status_shows_the_resume_point(self):
        self._abort_in_second_job_at_step(7)
        point = self.client.get("/control/status").get_json()["resume_point"]
        self.assertEqual(point, {"step_index": 1, "job": "Water stable bed", "job_step_index": 7})

    def test_resume_restarts_the_failed_job_at_the_failed_step(self):
        self._abort_in_second_job_at_step(7)
        data = self.client.post("/control/resume").get_json()
        self.assertEqual(data["state"], "running")
        self.assertEqual(data["current_step_index"], 1)
        self.assertEqual(self.stub.started, ["Water stable bed", "Water stable bed"])
        self.assertEqual(self.stub.start_indexes, [0, 7])

    def test_nothing_to_resume(self):
        data = self.client.post("/control/resume").get_json()
        self.assertFalse(data["ok"])
        self.assertIn("nothing to resume", data["reason"])

    def test_resume_refuses_while_running(self):
        self._abort_in_second_job_at_step(7)
        self.client.post("/control/resume")
        data = self.client.post("/control/resume").get_json()
        self.assertFalse(data["ok"])
        self.assertIn("already running", data["reason"])

    def test_resume_refuses_if_the_mission_was_edited_since(self):
        self._abort_in_second_job_at_step(7)
        missions_module.save_mission(app.MISSIONS_DIR, "flowerbeds", list(reversed(SAMPLE_STEPS)))
        data = self.client.post("/control/resume").get_json()
        self.assertFalse(data["ok"])
        self.assertIn("edited", data["reason"])
        self.assertEqual(len(self.stub.started), 1)


class FakeJobsResponse:
    """Stand-in for requests.post's return value - just enough for
    start_job()'s resp.json() call."""

    def __init__(self, data):
        self._data = data

    def json(self):
        return self._data


class StartJobTestCase(unittest.TestCase):
    """Tests app.start_job() itself - the thin wrapper around jobs'
    /control/start that MissionRunner is built over in production (the
    tests above replace it with JobsStub, so never exercise the real
    thing). Found live 2026-09-03: a single-step job whose only step is
    legitimately skipped (e.g. a "fill" refused by waterbutt) finishes
    synchronously inside jobs' own go() call, so jobs' /control/start
    response already carries state "stopped_ok" rather than "running" -
    this used to be treated as a failed start, aborting the whole
    mission over what jobs itself considers a normal, non-fatal outcome.
    """

    def test_running_is_a_successful_start(self):
        with patch.object(app.requests, "post", return_value=FakeJobsResponse({"state": "running"})):
            self.assertEqual(app.start_job("Water kitchen bed"), {"ok": True})

    def test_stopped_ok_is_a_successful_start_not_a_failure(self):
        with patch.object(app.requests, "post", return_value=FakeJobsResponse({"state": "stopped_ok"})):
            self.assertEqual(app.start_job("Fill with water"), {"ok": True})

    def test_aborted_surfaces_the_jobs_abort_reason_as_a_failure(self):
        response = FakeJobsResponse({"state": "aborted", "abort_reason": "couldn't reach navigate"})
        with patch.object(app.requests, "post", return_value=response):
            self.assertEqual(
                app.start_job("Water kitchen bed"),
                {"ok": False, "reason": "couldn't reach navigate"},
            )

    def test_refused_before_starting_is_passed_through(self):
        response = FakeJobsResponse({"ok": False, "reason": "no such job"})
        with patch.object(app.requests, "post", return_value=response):
            self.assertEqual(app.start_job("nonexistent"), {"ok": False, "reason": "no such job"})

    def test_unreachable_jobs_is_a_failure(self):
        with patch.object(app.requests, "post", side_effect=requests.exceptions.ConnectionError):
            self.assertEqual(app.start_job("Water kitchen bed"), {"ok": False, "reason": "couldn't reach jobs"})

    def test_start_index_is_passed_to_jobs(self):
        with patch.object(app.requests, "post", return_value=FakeJobsResponse({"state": "running"})) as post:
            app.start_job("Water kitchen bed", 7)
        self.assertEqual(post.call_args.kwargs["json"], {"name": "Water kitchen bed", "start_index": 7})


class GoToStartTestCase(unittest.TestCase):
    """The Run page's Go to start: picks the job, hands it to jobs."""

    def setUp(self):
        MissionsAppTestCase.setUp(self)
        self.client.post("/api/missions/flowerbeds", json={"steps": SAMPLE_STEPS})

    def _go(self, **body):
        reply = MagicMock(content=b'{"ok": true, "ran": true}', status_code=200)
        with patch.object(app.requests, "post", return_value=reply) as post:
            r = self.client.post("/go-to-start", json={"name": "flowerbeds", **body})
        return r, post

    def test_first_job(self):
        r, post = self._go()
        self.assertTrue(r.get_json()["ran"])
        self.assertTrue(post.call_args[0][0].endswith("/control/go-to-start"))
        self.assertEqual(post.call_args[1]["json"], {"job": SAMPLE_STEPS[0]["job"], "confirmed": False})

    def test_chosen_start_job_and_confirm_passed_on(self):
        r, post = self._go(start_index=1, confirmed=True)
        self.assertEqual(post.call_args[1]["json"], {"job": SAMPLE_STEPS[1]["job"], "confirmed": True})

    def test_unknown_mission(self):
        r = self.client.post("/go-to-start", json={"name": "nope"})
        self.assertFalse(r.get_json()["ok"])


if __name__ == "__main__":
    unittest.main()
