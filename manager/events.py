"""The robot's event log (2026-12-29, Ben): what was being done, by whom, and
what happened, as a hierarchy. See manager-prd.md "Events" and
shared/events.py (how services send to it).

Entries are kept one file per day, data/events/YYMMDD.jsonl, one JSON line
per entry, appended through a QueuedWriter. Each entry is

  {"seq", "t", "kind": begin|end|note, "id", "parent", "source", "who",
   "text", "outcome", "ok", "link"}

The log keeps one stack of open sections. A begin or note goes inside the
innermost open section (the robot does one thing at a time, so nobody has to
pass parent ids around). end closes a section, and anything the same service
left open inside it ("ended without a result"); sections other services
opened inside it carry on - GR6-AI finishes its incident while the job it
resumed is still running. Only the service that opened a section can close
it. A service that restarts closes whatever it left open.
"""

import datetime
import json
import threading
from pathlib import Path

NO_RESULT = "ended without a result"


def _now():
    return datetime.datetime.now()


class EventLog:
    def __init__(self, directory: Path, writer, now=_now):
        self.dir = Path(directory)
        self.writer = writer            # .put(path, line) - shared/queued_writer.py
        self.now = now
        self.lock = threading.Lock()
        self.day = None
        self.entries = []               # today's
        self.stack = []                 # open sections: [{"id", "source"}], innermost last
        self._load_today()

    # --- reading ---

    def path(self, day: str) -> Path:
        return self.dir / f"{day}.jsonl"

    def _today(self) -> str:
        return self.now().strftime("%y%m%d")

    def _load_today(self):
        """Rebuilds today's entries and the open-section stack from the file,
        so a manager restart doesn't forget what's still going on."""
        self.day = self._today()
        self.entries = self._read(self.day)
        self.stack = []
        for e in self.entries:
            if e["kind"] == "begin":
                self.stack.append({"id": e["id"], "source": e["source"]})
            elif e["kind"] == "end":
                self.stack = [s for s in self.stack if s["id"] != e["id"]]

    def _read(self, day: str) -> list:
        try:
            lines = self.path(day).read_text().splitlines()
        except OSError:
            return []
        out = []
        for ln in lines:
            try:
                out.append(json.loads(ln))
            except ValueError:
                pass
        return out

    def days(self) -> list:
        """Days with a log, newest first."""
        found = {p.stem for p in self.dir.glob("[0-9]" * 6 + ".jsonl")}
        with self.lock:
            found.add(self.day)
        return sorted(found, reverse=True)

    def get(self, day: str | None = None, after: int = 0) -> dict:
        with self.lock:
            self._roll()
            if day in (None, self.day):
                return {"day": self.day, "entries": [e for e in self.entries if e["seq"] > after],
                        "open": [s["id"] for s in self.stack], "today": True}
        return {"day": day, "entries": [e for e in self._read(day) if e["seq"] > after],
                "open": [], "today": False}

    # --- writing ---

    def _roll(self):
        """A new day starts a new file; sections still open carry on."""
        if self._today() != self.day:
            self.day, self.entries = self._today(), []

    def _append(self, e: dict) -> dict:
        e = {"seq": len(self.entries) + 1, "t": self.now().isoformat(timespec="seconds"),
             **{k: v for k, v in e.items() if v is not None}}
        self.entries.append(e)
        self.writer.put(self.path(self.day), json.dumps(e) + "\n")
        return e

    def _close_from(self, index: int, source: str, reason: str):
        """Closes `source`'s sections in stack[index:], innermost first, as
        `reason`; other services' sections stay open."""
        for s in reversed(self.stack[index:]):
            if s["source"] == source:
                self._append({"kind": "end", "id": s["id"], "source": source, "outcome": reason, "ok": None})
        self.stack = self.stack[:index] + [s for s in self.stack[index:] if s["source"] != source]

    def add(self, ev: dict) -> dict:
        """One event from a service (shared/events.py). Returns {"ok", ...}."""
        kind, source = ev.get("kind"), ev.get("source") or "?"
        fields = {k: ev.get(k) for k in ("who", "text", "link")}
        with self.lock:
            self._roll()
            parent = self.stack[-1]["id"] if self.stack else None
            if kind == "begin":
                sid = str(ev.get("id") or "")
                if not sid or any(s["id"] == sid for s in self.stack):
                    return {"ok": False, "reason": "missing or repeated id"}
                self._append({"kind": "begin", "id": sid, "parent": parent, "source": source, **fields})
                self.stack.append({"id": sid, "source": source})
            elif kind == "note":
                self._append({"kind": "note", "parent": parent, "source": source, "ok": ev.get("ok"), **fields})
            elif kind == "end":
                idx = next((i for i, s in enumerate(self.stack) if s["id"] == ev.get("id")), None)
                if idx is None:
                    return {"ok": False, "reason": "no such open section"}
                if self.stack[idx]["source"] != source:
                    return {"ok": False, "reason": "only the service that opened a section can close it"}
                self._close_from(idx + 1, source, NO_RESULT)
                self.stack.pop(idx)
                self._append({"kind": "end", "id": ev["id"], "source": source,
                              "outcome": ev.get("outcome") or "done", "ok": ev.get("ok")})
            elif kind == "restarted":
                idx = next((i for i, s in enumerate(self.stack) if s["source"] == source), None)
                if idx is not None:
                    self._close_from(idx, source, f"{NO_RESULT} ({source} restarted)")
            else:
                return {"ok": False, "reason": f"unknown kind {kind!r}"}
        return {"ok": True}
