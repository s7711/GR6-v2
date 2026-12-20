"""GR6-AI's own logic, with no robot and no Anthropic: the boundary
check, the spend sums, and an incident driven by a scripted fake Claude
against a fake robot."""
import datetime
import json
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import agent as agent_module
import ledger as ledger_module
import robot_io

# a 10 m x 6 m rectangle near nowhere in particular, with a 2 m x 2 m keep-out in it
LAT0, LON0 = 10.0, 20.0
DLAT = 1 / 111320.0                       # ~1 m of latitude
DLON = 1 / (111320.0 * 0.98481)           # ~1 m of longitude at 10 deg


def ll(n, e):
    return [LAT0 + n * DLAT, LON0 + e * DLON]


BOUNDARY = {"keep_in": [ll(-3, -5), ll(3, -5), ll(3, 5), ll(-3, 5)],
            "keep_out": [[ll(-1, 2), ll(1, 2), ll(1, 4), ll(-1, 4)]]}


class BoundaryTest(unittest.TestCase):
    def setUp(self):
        self.b = robot_io.Boundary(BOUNDARY)

    def test_local_frame_round_trips(self):
        n, e = self.b.ne(*self.b.ll(1.5, -2.0))
        self.assertAlmostEqual(n, 1.5, places=3)
        self.assertAlmostEqual(e, -2.0, places=3)

    def test_clearance(self):
        self.assertAlmostEqual(self.b.clear_m([0, -2]), 3.0, delta=0.02)   # nearest edge: north/south, 3 m
        self.assertLess(self.b.clear_m([0, 3]), 0)                        # in the keep-out
        self.assertLess(self.b.clear_m([4, 0]), 0)                        # outside

    def test_moves(self):
        self.assertIsNone(self.b.check_move([0, -4], [0, 0]))
        self.assertIn("refused", self.b.check_move([0, -3], [5, -3]))
        self.assertIn("from the boundary", self.b.check_move([0, 0], [0, 3]))      # stopped short of the keep-out
        self.assertIn("from the boundary", self.b.check_move([0, 0], [2.85, 0]))   # ends 0.15 m from the edge
        # starting close to an edge is allowed, as long as the move heads inside
        self.assertIsNone(self.b.check_move([2.9, 0], [1.5, 0]))


class LedgerTest(unittest.TestCase):
    def test_cost(self):
        u = {"input_tokens": 1_000_000, "output_tokens": 1_000_000, "cache_creation_input_tokens": 0,
             "cache_read_input_tokens": 1_000_000}
        self.assertAlmostEqual(ledger_module.call_cost_usd(u, 0.10, 0.50), 0.10 + 0.50 + 0.01)

    def test_summary_and_credits(self):
        led = ledger_module.Ledger(Path(tempfile.mkdtemp()), {"m": [1.0, 5.0]})
        led.add_credit(10)
        led.record("m", {"input_tokens": 100_000, "output_tokens": 10_000}, "x")
        s = led.summary()
        self.assertAlmostEqual(s["total_usd"], 0.15, places=4)
        self.assertAlmostEqual(s["remaining_usd"], 9.85, places=4)
        self.assertEqual(s["by_model"]["m"]["calls"], 1)

    def test_expiry_levels(self):
        d = datetime.date(2027, 5, 10)
        self.assertEqual(ledger_module.expiry_status("2027-06-01", d)["level"], "warn")
        self.assertEqual(ledger_module.expiry_status("2027-06-01", datetime.date(2027, 5, 28))["level"], "alert")
        self.assertEqual(ledger_module.expiry_status("2027-06-01", datetime.date(2027, 6, 2))["level"], "expired")
        self.assertEqual(ledger_module.expiry_status("2027-06-01", datetime.date(2026, 12, 20))["level"], "ok")


class FakeRobot:
    boundary = robot_io.Boundary(BOUNDARY)

    def __init__(self):
        self.calls = []
        self.job = {"job_name": "Mow", "state": "aborted", "abort_reason": "obstacle 0.45 m ahead",
                    "resume_point": {"step_index": 3, "step": {"type": "run_path", "path": "Mow 2"}}}

    def job_status(self): return self.job
    def mission_status(self): return {"state": "idle"}
    def job_steps(self, name): return [{"type": "turn_to_heading", "heading_deg": 0}, {"type": "run_path", "path": "Mow 1"},
                                       {"type": "turn_to_heading", "heading_deg": 90}, {"type": "run_path", "path": "Mow 2"}]
    def path_points(self, name): return [[0, 0], [0, 2]]
    def pose(self): return {"n": 0.0, "e": 0.0, "heading_deg": 90.0, "accuracy_m": 0.02, "lat": LAT0, "lon": LON0}
    def battery_v(self): return 13.1
    def obstacle_stop(self): return {"enabled": False}
    def grid(self): return {"ahead_m": 0.45, "cells": [[0, 45, 1, 10]]}
    def camera_jpeg(self): return b"\xff\xd8fake\xff\xd9"
    def map_png(self, path): return b"\x89PNGfake"

    def back_up(self, d):
        self.calls.append(("back_up", d)); return "back up done."

    def resume_job(self, name, i):
        self.calls.append(("resume", name, i)); self.job = {**self.job, "state": "running"}
        return True, f"'{name}' is running again"


def block(type_, **kw):
    return NS(type=type_, **kw)


class FakeClient:
    """Plays back a script of responses; records each request."""

    def __init__(self, script):
        self.script, self.requests = list(script), []
        self.messages = NS(create=self._create)

    def _create(self, **kw):
        self.requests.append(kw)
        content, stop = self.script.pop(0)
        usage = NS(model_dump=lambda: {"input_tokens": 2000, "output_tokens": 200,
                                       "cache_creation_input_tokens": 0, "cache_read_input_tokens": 0})
        return NS(content=content, stop_reason=stop, usage=usage)


class IncidentTest(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        (self.dir / "ROBOT.md").write_text("# test brief")
        self.robot = FakeRobot()
        self.ledger = ledger_module.Ledger(self.dir, {"claude-haiku-5-5": [0.10, 0.50]})
        cfg = {"model": "claude-haiku-5-5", "effort": "medium", "max_actions_per_incident": 2,
               "daily_spend_limit_usd": 1.0, "max_incidents_per_job": 3}
        self.agent = agent_module.Agent(cfg, self.robot, self.ledger, self.dir, self.dir / "ROBOT.md", self.dir / "site.md")

    def _run(self, script, **kw):
        self.agent._client = FakeClient(script)
        self.assertTrue(self.agent.start_incident(**kw))
        for _ in range(200):
            if self.agent.incident is None:
                break
            time.sleep(0.02)
        return self.agent.incidents()[0]

    def test_back_up_resume_finish(self):
        s = self._run([
            ([block("thinking", thinking="box ahead"), block("tool_use", id="1", name="back_up", input={"distance_m": 0.5})], "tool_use"),
            ([block("tool_use", id="2", name="resume_job", input={"start_step": 2})], "tool_use"),
            ([block("tool_use", id="3", name="finish", input={"outcome": "recovered", "report": "backed up, resumed"})], "tool_use"),
        ], job=self.robot.job)
        self.assertEqual(s["outcome"], "recovered")
        self.assertEqual(self.robot.calls, [("back_up", 0.5), ("resume", "Mow", 2)])
        req = self.agent._client.requests
        self.assertEqual(req[0]["model"], "claude-haiku-5-5")
        first = req[0]["messages"][0]["content"]
        self.assertIn("aborted at step 3", first[0]["text"])
        self.assertEqual([c["type"] for c in first[1:]], ["image", "image"])
        self.assertAlmostEqual(s["usd"], 3 * (2000 * 0.10 + 200 * 0.50) / 1e6, places=7)
        kinds = [e["kind"] for e in self.agent.incident_events(s["id"])]
        self.assertEqual(kinds[0], "start")
        self.assertIn("thinking", kinds)
        self.assertEqual(kinds[-1], "finish")

    def test_incidents_go_on_the_map_layer_but_tests_dont(self):
        self._run([([block("tool_use", id="f", name="finish", input={"outcome": "gave_up", "report": "box"})], "tool_use")],
                  job=self.robot.job)
        time.sleep(1.05)                                 # incident ids are to the second
        self._run([([block("tool_use", id="g", name="finish", input={"outcome": "nothing_to_do", "report": "lawn"})], "tool_use")],
                  test_note="look")
        time.sleep(0.1)
        lines = [json.loads(x) for f in (self.dir / "layers" / "incidents").glob("*.jsonl") for x in f.read_text().splitlines()]
        self.assertEqual(len(lines), 1)
        self.assertEqual((lines[0]["outcome"], lines[0]["lat"], lines[0]["lon"]), ("gave_up", LAT0, LON0))
        # a fresh Agent with no layer files rebuilds them from the saved incidents
        for f in (self.dir / "layers" / "incidents").glob("*.jsonl"):
            f.unlink()
        agent_module.Agent(self.agent.cfg, self.robot, self.ledger, self.dir, self.dir / "ROBOT.md", self.dir / "site.md")
        again = [json.loads(x) for f in (self.dir / "layers" / "incidents").glob("*.jsonl") for x in f.read_text().splitlines()]
        self.assertEqual([x["id"] for x in again], [lines[0]["id"]])

    def test_action_limit(self):
        s = self._run([([block("tool_use", id=str(i), name="back_up", input={"distance_m": 0.1})], "tool_use") for i in range(3)]
                      + [([block("tool_use", id="f", name="finish", input={"outcome": "gave_up", "report": "stuck"})], "tool_use")],
                      job=self.robot.job)
        self.assertEqual(len(self.robot.calls), 2)       # the third was refused: limit 2
        self.assertEqual(s["outcome"], "gave_up")

    def test_tests_get_no_move_tools(self):
        s = self._run([([block("text", text="I see a lawn."), block("tool_use", id="f", name="finish",
                                                                 input={"outcome": "nothing_to_do", "report": "lawn"})], "tool_use")],
                      test_note="what can you see?")
        names = {t["name"] for t in self.agent._client.requests[0]["tools"]}
        self.assertEqual(names, {"look", "status", "wait", "finish"})
        self.assertTrue(s["test"])

    def test_daily_limit_stops_before_calling(self):
        self.ledger.record("claude-haiku-5-5", {"input_tokens": 20_000_000}, "old")   # $2
        s = self._run([], job=self.robot.job)
        self.assertEqual(s["outcome"], "gave_up")
        self.assertIn("Daily spend limit", s["report"])

    def test_watcher_counts_incidents_per_job(self):
        self.agent._client = FakeClient([])
        self.agent.cfg["max_incidents_per_job"] = 1
        self.agent._recent = [(time.time(), "Mow")]
        self.agent._maybe_start(self.robot.job)
        self.assertIsNone(self.agent.incident)


if __name__ == "__main__":
    unittest.main()
