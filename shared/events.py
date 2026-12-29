"""Tells the manager's event log what the robot is doing (2026-12-29, Ben).

The log is a hierarchy: a *section* is something being done ("User started
job 'Fill with water'"), opened with begin() and closed with end() and an
outcome; a *note* is a one-off ("wheelspeed GAD off"). The manager nests
each new section or note inside whatever section is innermost when it
arrives - the robot does one thing at a time - so callers never pass
parent ids around. See manager/events.py and manager-prd.md "Events".

Sending is fire-and-forget from one background thread, in order, with a
short timeout: a busy or restarting manager must never slow a drive (the
SD-card stalls of 2026-10-01 / 12-10 are why). An event that can't be
sent is dropped.

Nothing is sent until start() - like shared/queued_writer.py, so unit
tests (which never run __main__) don't write into the real robot's log.
Before start(), events are kept in `sent` for tests to look at.
"""

import logging
import queue
import threading
import uuid

import requests

from shared.machines import peer_url

TIMEOUT_S = 1.0

_queue = queue.Queue()
_started = False
sent = []           # before start(): what would have been sent (for tests)


def start(source: str | None = None):
    """Call from a service's __main__. With `source`, also tells the manager
    the service has (re)started, which closes any section it left open."""
    global _started
    if not _started:
        _started = True
        threading.Thread(target=_loop, daemon=True, name="events-sender").start()
    if source:
        _send({"kind": "restarted", "source": source})


def begin(source: str, who: str, text: str, link: str | None = None) -> str:
    """Opens a section; returns its id for end(). `source` is the service
    (only it can close the section), `who` the actor shown: User, Claude,
    GR6-AI, Planner, Jobs, Navigate... `link` is "service:/path" (e.g.
    "jobs:/pages/run"); the events page turns it into that service's URL."""
    sid = uuid.uuid4().hex[:12]
    _send({"kind": "begin", "id": sid, "source": source, "who": who, "text": text, "link": link})
    return sid


def end(sid: str | None, source: str, outcome: str, ok: bool = True):
    """Closes section `sid` (and anything still open inside it)."""
    if sid:
        _send({"kind": "end", "id": sid, "source": source, "outcome": outcome, "ok": bool(ok)})


def note(source: str, who: str, text: str, ok: bool | None = None, link: str | None = None):
    """A one-off event, put inside the innermost open section. ok=False shows
    it as a problem, True as good news, None as plain."""
    _send({"kind": "note", "source": source, "who": who, "text": text, "ok": ok, "link": link})


def _send(ev: dict):
    if _started:
        _queue.put(ev)
    else:
        sent.append(ev)


def _loop():
    url = None
    while True:
        ev = _queue.get()
        try:
            url = url or peer_url("manager") + "/api/events"
            requests.post(url, json=ev, timeout=TIMEOUT_S)
        except Exception as e:      # never let the log break the service
            logging.debug("[events] couldn't send %s: %s", ev.get("kind"), e)
