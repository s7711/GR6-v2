"""Tests for manager/events.py - the hierarchical event log."""

import datetime
import json
import tempfile
import unittest
from pathlib import Path

from events import NO_RESULT, EventLog


class SyncWriter:
    def put(self, path, line):
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "a") as f:
            f.write(line)


class Clock:
    def __init__(self):
        self.t = datetime.datetime(2026, 12, 29, 16, 1, 0)

    def __call__(self):
        self.t += datetime.timedelta(seconds=1)
        return self.t


class EventLogTestCase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name) / "events"
        self.clock = Clock()
        self.log = EventLog(self.dir, SyncWriter(), now=self.clock)

    def begin(self, sid, source="jobs", text="x"):
        return self.log.add({"kind": "begin", "id": sid, "source": source, "who": "User", "text": text})

    def entries(self):
        return self.log.get()["entries"]

    def test_sections_and_notes_nest_inside_the_innermost_open_section(self):
        self.begin("a", "planner", "water all")
        self.begin("b", "gr6-ai", "route to bucket")
        self.log.add({"kind": "note", "source": "wheelspeed", "who": "Wheelspeed", "text": "GAD off"})
        self.log.add({"kind": "end", "id": "b", "source": "gr6-ai", "outcome": "arrived", "ok": True})
        self.log.add({"kind": "note", "source": "waterbutt", "text": "QC refused", "ok": False})
        e = self.entries()
        self.assertEqual([(x["kind"], x.get("parent")) for x in e],
                         [("begin", None), ("begin", "a"), ("note", "b"), ("end", None), ("note", "a")])
        self.assertEqual(self.log.get()["open"], ["a"])
        self.assertEqual([x["seq"] for x in e], [1, 2, 3, 4, 5])

    def test_closing_a_section_closes_what_the_same_service_left_open_inside_it(self):
        self.begin("a")
        self.begin("b", "navigate")
        self.begin("c", "jobs")
        r = self.log.add({"kind": "end", "id": "a", "source": "jobs", "outcome": "stopped"})
        self.assertTrue(r["ok"])
        ends = [(x["id"], x["outcome"]) for x in self.entries() if x["kind"] == "end"]
        self.assertEqual(ends, [("c", NO_RESULT), ("a", "stopped")])
        self.assertEqual(self.log.get()["open"], ["b"])       # navigate's run carries on

    def test_a_job_resumed_by_gr6_ai_outlives_the_incident(self):
        self.begin("trip", "planner")
        self.begin("incident", "gr6-ai")
        self.begin("job", "jobs")
        self.log.add({"kind": "end", "id": "incident", "source": "gr6-ai", "outcome": "recovered", "ok": True})
        self.assertEqual(self.log.get()["open"], ["trip", "job"])
        self.log.add({"kind": "note", "source": "navigate", "text": "obstacle"})
        self.assertEqual(self.entries()[-1]["parent"], "job")
        self.assertTrue(self.log.add({"kind": "end", "id": "job", "source": "jobs", "outcome": "finished"})["ok"])

    def test_only_the_opening_service_can_close_a_section(self):
        self.begin("a", "jobs")
        r = self.log.add({"kind": "end", "id": "a", "source": "gr6-ai", "outcome": "x"})
        self.assertFalse(r["ok"])
        self.assertEqual(self.log.get()["open"], ["a"])
        self.assertFalse(self.log.add({"kind": "end", "id": "zz", "source": "jobs"})["ok"])
        self.assertFalse(self.begin("a")["ok"])          # an id already open

    def test_a_restarted_service_closes_what_it_left_open(self):
        self.begin("a", "planner")
        self.begin("b", "jobs")
        self.begin("c", "navigate")
        self.log.add({"kind": "restarted", "source": "jobs"})
        self.assertEqual(self.log.get()["open"], ["a", "c"])
        ends = [x["id"] for x in self.entries() if x["kind"] == "end"]
        self.assertEqual(ends, ["b"])
        self.log.add({"kind": "restarted", "source": "wheelspeed"})     # nothing open: no entries
        self.assertEqual(len(self.entries()), 4)

    def test_a_manager_restart_remembers_open_sections_and_after_filters(self):
        self.begin("a")
        self.begin("b")
        self.log.add({"kind": "end", "id": "b", "source": "jobs", "outcome": "ok"})
        again = EventLog(self.dir, SyncWriter(), now=self.clock)
        self.assertEqual(again.get()["open"], ["a"])
        self.assertEqual([x["seq"] for x in again.get(after=2)["entries"]], [3])
        self.begin_on(again, "c")
        self.assertEqual(again.get()["entries"][-1]["parent"], "a")

    def begin_on(self, log, sid):
        log.add({"kind": "begin", "id": sid, "source": "jobs", "text": "y"})

    def test_other_days_are_read_from_their_files(self):
        self.begin("a")
        self.clock.t += datetime.timedelta(days=1)
        self.log.add({"kind": "note", "source": "jobs", "text": "next day"})
        self.assertEqual(self.log.days(), ["261230", "261229"])
        old = self.log.get("261229")
        self.assertFalse(old["today"])
        self.assertEqual(len(old["entries"]), 1)
        new = self.log.get()
        self.assertEqual([x["seq"] for x in new["entries"]], [1])
        self.assertEqual(new["entries"][0]["parent"], "a")     # still inside yesterday's open section
        line = json.loads((self.dir / "261230.jsonl").read_text())
        self.assertEqual(line["text"], "next day")

    def test_bad_events_are_refused(self):
        self.assertFalse(self.log.add({"kind": "nonsense"})["ok"])
        self.assertFalse(self.log.add({"kind": "begin", "source": "jobs"})["ok"])


if __name__ == "__main__":
    unittest.main()
