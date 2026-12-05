"""When to record - see recorder-prd.md's "When it records".

A recording starts with the first "active" tick (navigate running a path
or a turn, or the manual switch on) and ends `linger_s` after the last
one, so a job's steps and the pauses between them land in one recording
rather than dozens. The disk guard overrides everything: while it's
tripped nothing records, and a recording in progress ends at once.

Pure logic, no clock of its own - the caller passes `now` - so it's
tested without waiting.
"""


class RecordingTrigger:
    def __init__(self, linger_s: float):
        self.linger_s = linger_s
        self.recording = False
        self._last_active = None

    def update(self, active: bool, now: float, blocked: bool = False):
        """Returns "start", "stop" or None for this tick. `blocked` is
        the disk guard: it stops a recording in progress and prevents a
        new one, whatever `active` says."""
        if blocked:
            self._last_active = None
            if self.recording:
                self.recording = False
                return "stop"
            return None
        if active:
            self._last_active = now
            if not self.recording:
                self.recording = True
                return "start"
            return None
        if self.recording and (self._last_active is None or now - self._last_active >= self.linger_s):
            self.recording = False
            return "stop"
        return None


def navigate_active(navigate_status: dict) -> bool:
    """navigate's feed reports "running" for both a path and a turn, and
    keeps reporting it through a GNSS hold (the run is paused, not over),
    so this one check covers every way navigate drives - job, mission,
    boresight run or its own page."""
    return (navigate_status or {}).get("state") == "running"
