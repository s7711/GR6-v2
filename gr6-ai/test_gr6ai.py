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


EVENTS = [
    {"seq": 1, "t": "2027-01-01T09:00:00", "kind": "begin", "id": "a", "parent": None, "source": "planner", "who": "Ben", "text": "Start: water 2 plants"},
    {"seq": 2, "t": "2027-01-01T09:05:00", "kind": "begin", "id": "b", "parent": "a", "source": "planner", "who": "Planner", "text": "Trip to Pool daisy 3"},
    {"seq": 3, "t": "2027-01-01T09:09:00", "kind": "end", "id": "b", "source": "planner", "outcome": "stall cutoff", "ok": False},
    {"seq": 4, "t": "2027-01-01T09:20:00", "kind": "note", "id": "c", "parent": "a", "source": "wheelspeed", "who": "User", "text": "wheelspeed GAD off"},
    {"seq": 5, "t": "2027-01-01T09:30:00", "kind": "begin", "id": "d", "parent": "a", "source": "planner", "who": "Planner", "text": "Trip to Heather pot 1"},
    {"seq": 6, "t": "2027-01-01T09:40:00", "kind": "end", "id": "d", "source": "planner", "outcome": "watered", "ok": True},
]


class EventsTextTest(unittest.TestCase):
    NOW = datetime.datetime(2027, 1, 1, 10, 0)

    def test_nested_and_ordered(self):
        t = robot_io.events_text([("270101", EVENTS)], 24, None, self.NOW).splitlines()
        self.assertEqual(len(t), 6)
        self.assertIn("Ben [planner]: Start: water 2 plants", t[0])
        self.assertTrue(t[1].split(" ", 3)[3].startswith("  Planner"))          # inside the Start section
        self.assertIn("end of 'Trip to Pool daisy 3': stall cutoff (FAILED)", t[2])

    def test_contains_keeps_context(self):
        t = robot_io.events_text([("270101", EVENTS)], 24, "daisy 3", self.NOW)
        self.assertIn("Start: water 2 plants", t)       # the section it sits in
        self.assertIn("stall cutoff", t)                # its end
        self.assertNotIn("Heather", t)
        self.assertNotIn("wheelspeed", t)

    def test_window_and_empty(self):
        self.assertIn("Heather pot 1", robot_io.events_text([("270101", EVENTS)], 0.5, None, self.NOW))
        self.assertNotIn("Start", robot_io.events_text([("270101", EVENTS)], 0.5, None, self.NOW))
        self.assertEqual(robot_io.events_text([("270101", [])], 24, "x", self.NOW), "No events in the last 24 h mentioning 'x'.")

    def test_long_logs_keep_the_newest(self):
        many = [{"seq": i, "t": f"2027-01-01T09:{i // 60:02d}:{i % 60:02d}", "kind": "note", "id": f"n{i}", "parent": None,
                 "source": "jobs", "who": "User", "text": f"note {i}"} for i in range(200)]
        t = robot_io.events_text([("270101", many)], 24, None, self.NOW).splitlines()
        self.assertEqual(len(t), robot_io.EVENTS_MAX_LINES + 1)
        self.assertIn("120 older lines left out", t[0])
        self.assertIn("note 199", t[-1])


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
    def events(self, day): return EVENTS if day == '270101' else []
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

    def test_stands_down_when_the_planner_has_started_its_own_job(self):
        aborted = self.robot.job
        self.robot.job = {"job_name": "planner leave", "state": "running"}
        s = self._run([], job=aborted)                   # no Claude call at all
        self.assertEqual(s["outcome"], "nothing_to_do")
        self.assertIn("planner leave", s["report"])
        self.assertEqual(self.robot.calls, [])

    def test_stands_down_before_moving_if_taken_over_mid_incident(self):
        robot = self.robot
        client = FakeClient([([block("tool_use", id="1", name="back_up", input={"distance_m": 0.3})], "tool_use")])
        create = client._create

        def planner_starts_while_claude_thinks(**kw):
            robot.job = {"job_name": "planner leave", "state": "running"}
            return create(**kw)
        client.messages = NS(create=planner_starts_while_claude_thinks)
        self.agent._client = client
        self.assertTrue(self.agent.start_incident(job=robot.job))
        for _ in range(200):
            if self.agent.incident is None:
                break
            time.sleep(0.02)
        s = self.agent.incidents()[0]
        self.assertEqual(s["outcome"], "nothing_to_do")
        self.assertEqual(robot.calls, [])                # the back-up never happened
        self.assertEqual(len(client.requests), 1)

    def test_someone_else_resuming_the_same_job_is_a_take_over(self):
        aborted = self.robot.job
        self.robot.job = {**aborted, "state": "running"}
        s = self._run([], job=aborted)
        self.assertEqual(s["outcome"], "nothing_to_do")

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



class BeforeFramesTest(unittest.TestCase):
    """Frames from just before the stop: copied into the incident, offered to Claude."""

    def _recording(self, root, name, start, times):
        d = root / name
        (d / "frames").mkdir(parents=True)
        (d / "meta.json").write_text(json.dumps({"start_wall": start}))
        with open(d / "frames.jsonl", "w") as f:
            for t in times:
                (d / "frames" / f"{t:.3f}.jpg").write_bytes(b"\xff\xd8" + str(t).encode())
                f.write(json.dumps({"t": t, "file": f"frames/{t:.3f}.jpg"}) + "\n")
            f.write('{"t": 12')            # a line still being written
        return d

    def test_save_and_pick(self):
        import before_frames
        root = Path(tempfile.mkdtemp())
        self._recording(root / "rec", "261220_100000", 1000.0, [1001.0])
        self._recording(root / "rec", "261220_100100", 1060.0, [1060 + 0.2 * i for i in range(50)])   # 1060-1069.8
        frames = before_frames.save(root / "rec", 1070.0, root / "inc")
        self.assertEqual(len(frames), 20)                # 1066.0 .. 1069.8 at 5 Hz
        self.assertEqual(frames[-1]["dt"], 0.2)
        meta = json.loads((root / "inc" / "before" / "frames.json").read_text())
        self.assertEqual(meta["recording"], "261220_100100")
        self.assertEqual(len(list((root / "inc" / "before").glob("*.jpg"))), 20)
        picked = before_frames.pick(frames)
        self.assertEqual([f["file"] for f in (picked[0], picked[-1])], [frames[0]["file"], frames[-1]["file"]])
        self.assertEqual(before_frames.save(root / "rec", 900.0, root / "inc2"), [])     # before any recording
        self.assertEqual(before_frames.save(None, 1070.0, root / "inc3"), [])

    def test_incident_offers_before_stop(self):
        root = Path(tempfile.mkdtemp())
        now = time.time()
        self._recording(root / "rec", "261220_100100", now - 30, [now - 3 + 0.2 * i for i in range(10)])
        (root / "ROBOT.md").write_text("# test brief")
        robot = FakeRobot()
        ledger = ledger_module.Ledger(root, {"claude-haiku-5-5": [0.10, 0.50]})
        cfg = {"model": "claude-haiku-5-5", "effort": "medium", "max_actions_per_incident": 2,
               "daily_spend_limit_usd": 1.0, "max_incidents_per_job": 3}
        ag = agent_module.Agent(cfg, robot, ledger, root, root / "ROBOT.md", root / "site.md", recordings_dir=root / "rec")
        ag._client = FakeClient([
            ([block("tool_use", id="1", name="before_stop", input={})], "tool_use"),
            ([block("tool_use", id="2", name="finish", input={"outcome": "gave_up", "report": "box"})], "tool_use")])
        self.assertTrue(ag.start_incident(job=robot.job))
        for _ in range(200):
            if ag.incident is None:
                break
            time.sleep(0.02)
        s = ag.incidents()[0]
        self.assertEqual(s["frames_before"], 10)
        req = ag._client.requests
        self.assertIn("before_stop", [t["name"] for t in req[0]["tools"]])
        result = req[1]["messages"][2]["content"][0]["content"]   # user tool_result after the first reply
        self.assertEqual([c["type"] for c in result], ["text", "image"] * 3)

if __name__ == "__main__":
    unittest.main()
