"""Mission sequencing state machine — drives jobs' existing HTTP API
(start/stop/status), never navigate or drive directly. Mirrors
jobs/control.py's JobRunner shape one level up: no networking of its
own (start_job/stop_job/job_status are injected, so this is testable
without a real jobs service running — see test_control.py), driven by
repeated tick() calls from app.py's background loop. See
missions-prd.md's "Mission execution".

One step type so far: `run_job` (runs a saved job to completion,
watching jobs' own status). A `pause` step type could be added later
the same way jobs added timed steps on top of navigate's run_path, but
isn't needed yet - each job can already carry its own trailing pause if
one's wanted between two jobs.

Unlike JobRunner watching navigate (whose status arrives via a
continuously-pushed feed with its own fixed timer - see navigate/
feed.py and jobs/control.py's RUN_PATH_FEED_GRACE_S comment), jobs has
no such push feed: job_status() is a plain synchronous poll of jobs'
own /control/status, which always reflects jobs' true current state at
the moment it's called, not a cached snapshot. So the specific
feed-staleness race JobRunner guards against doesn't apply here.

A different race *does* apply though, for the same reason it always
does when one state machine's tick() thread runs concurrently with
another call still driving that same step forward: go()/
_start_current_step() sets self.state = "running" *before* the
blocking start_job() HTTP call to jobs returns. If the background tick
loop's own thread calls tick() in that window, it's a no-op-looking
poll of *jobs'* current status - which, depending on scheduling, could
still reflect the *previous* job run's terminal state if jobs hasn't
processed the start call yet. Guarded the same way JobRunner guards
its own analogous window: stamp a start time before the blocking call,
and don't trust a "finished" status until either it's actually been
seen "running" at least once, or a short grace period has passed.
"""

import threading
import time

RUN_JOB_STATUS_GRACE_S = 1.0  # see _tick_run_job's comment, and control.py's own module docstring

# job_status() reports {"state": "unreachable"} when the poll itself
# failed (app.py's job_status). That says nothing about the job - jobs
# may well still be driving the robot - so it's not treated as the job
# having ended. It used to come back as "idle", which aborted the whole
# mission on a single late reply ("jobs is unexpectedly 'idle'") while
# the job carried on regardless (found in review 2026-10-01, before the
# first endurance test). Only a sustained loss of jobs ends the mission.
JOBS_UNREACHABLE_ABORT_S = 30.0


class MissionRunner:
    def __init__(self, start_job, stop_job, job_status, now=time.monotonic):
        self.start_job = start_job    # (job_name, job_start_index) -> {"ok": bool, "reason": ...}
        self.stop_job = stop_job      # () -> None
        self.job_status = job_status  # () -> {"state": ..., "abort_reason": ...}
        self.now = now
        self.lock = threading.RLock()
        self._reset()

    def _reset(self):
        self.mission_name = None
        self.steps = []
        self.state = "idle"  # idle | running | stopped_ok | aborted
        self.current_step_index = None
        self.abort_reason = None
        self.step_log = []  # [{"index", "type", "job", "outcome", "reason"}, ...] - this run only
        self._run_job_seen_running = False  # see module docstring
        self._run_job_started_at = None
        self._last_job_status_at = None  # last time job_status() actually answered - see JOBS_UNREACHABLE_ABORT_S
        self._job_step_index = None  # the current job's own step index, as last seen - see resume_point
        # Where a Resume would pick up: {"step_index", "job",
        # "job_step_index"} once a mission ends partway (aborted, or
        # stopped by the operator), else None. The failed/stopped step
        # itself is retried, inside the same job - not that job from
        # its start, which would mean e.g. "leave the water butt" from
        # out in the garden. Found live 2026-11-05: a mission stuck in
        # a rut had no way to carry on short of going via the Jobs tab.
        self.resume_point = None

    def go(self, mission_name: str, steps: list, start_index: int = 0, job_start_index: int = 0):
        """Starts (or resumes, from start_index) a mission. job_start_index
        applies to the first job only: it starts there, at that step of
        its own; every later job runs from its own start as usual."""
        with self.lock:
            self.mission_name = mission_name
            self.steps = steps
            self.current_step_index = start_index
            self.state = "running"
            self.abort_reason = None
            self.step_log = []
            self.resume_point = None
        self._start_current_step(start_index, job_start_index)

    def stop(self):
        """Operator-requested stop — same as JobRunner.stop(): leaves
        state "idle", not "aborted", and always stops jobs regardless
        of what it thinks it's doing. A stop partway through also leaves
        a resume_point, the same as an abort does."""
        with self.lock:
            was_running = self.state == "running"
            step_index = self.current_step_index
            self.state = "idle"
            self.abort_reason = None
        self.stop_job()
        if not was_running or step_index is None:
            return
        # Asked after the stop, not taken from the last tick: jobs keeps
        # its current_step_index through a stop, and the last tick's
        # copy can be a step behind.
        job_step_index = self.job_status().get("current_step_index")
        with self.lock:
            if self.state != "idle":
                return  # a new go() got in first
            if job_step_index is None:
                job_step_index = self._job_step_index
            self._set_resume_point(step_index, job_step_index)

    def _set_resume_point(self, step_index: int, job_step_index):
        """Call while holding self.lock."""
        self.resume_point = {
            "step_index": step_index,
            "job": self.steps[step_index]["job"],
            "job_step_index": job_step_index or 0,
        }

    def _step_summary(self, step_index: int) -> dict:
        step = self.steps[step_index]
        return {"type": "run_job", "job": step["job"]}

    def _start_current_step(self, step_index: int, job_start_index: int = 0):
        step = self.steps[step_index]
        # Stamped up front, before the blocking start_job() call below -
        # not after it returns. See module docstring for why.
        with self.lock:
            self._run_job_seen_running = False
            self._run_job_started_at = self.now()
            self._last_job_status_at = self._run_job_started_at
            self._job_step_index = job_start_index

        result = self.start_job(step["job"], job_start_index)
        if not result.get("ok"):
            self._fail_step(step_index, "failed_to_start", result.get("reason", "couldn't start job"))

    def _fail_step(self, step_index: int, outcome: str, reason: str):
        with self.lock:
            # A concurrent stop() may already have moved the mission on
            # while this step's own start call was in flight - don't
            # clobber that (same reasoning as JobRunner._fail_step).
            if self.state != "running" or self.current_step_index != step_index:
                return
            self.state = "aborted"
            self.abort_reason = reason
            self.step_log.append({"index": step_index, **self._step_summary(step_index), "outcome": outcome, "reason": reason})
            self._set_resume_point(step_index, self._job_step_index)

    def tick(self):
        """Call periodically (see app.py) while a mission might be
        running. No-op if idle/finished."""
        with self.lock:
            if self.state != "running":
                return
            step_index = self.current_step_index
        self._tick_run_job(step_index)

    def _tick_run_job(self, step_index: int):
        status = self.job_status()
        job_state = status.get("state")

        next_step_index = None
        with self.lock:
            if self.state != "running" or self.current_step_index != step_index:
                return  # stop() (or another tick) already handled this

            if job_state == "unreachable":
                silent_s = self.now() - self._last_job_status_at
                if silent_s <= JOBS_UNREACHABLE_ABORT_S:
                    return  # no news - ask again next tick
                reason = f"couldn't reach jobs for {silent_s:.0f}s"
                self.state = "aborted"
                self.abort_reason = reason
                self.step_log.append({"index": step_index, **self._step_summary(step_index), "outcome": "aborted", "reason": reason})
                self._set_resume_point(step_index, self._job_step_index)
                return
            self._last_job_status_at = self.now()

            if job_state == "running":
                self._run_job_seen_running = True
                self._note_job_step_index(status)
                return  # still going - nothing to do yet

            if not self._run_job_seen_running and self.now() - self._run_job_started_at < RUN_JOB_STATUS_GRACE_S:
                return  # too soon to trust this as the current job's own outcome - see module docstring
            self._note_job_step_index(status)

            if job_state == "stopped_ok":
                self.step_log.append({"index": step_index, **self._step_summary(step_index), "outcome": "ok"})
                next_step_index = self._advance(step_index)
            else:  # aborted, or left "idle" unexpectedly (e.g. stopped from elsewhere)
                reason = status.get("abort_reason") or f"jobs is unexpectedly {job_state!r}"
                self.state = "aborted"
                self.abort_reason = reason
                self.step_log.append({"index": step_index, **self._step_summary(step_index), "outcome": "aborted", "reason": reason})
                self._set_resume_point(step_index, self._job_step_index)

        if next_step_index is not None:
            self._start_current_step(next_step_index)

    def _note_job_step_index(self, status: dict):
        """Call while holding self.lock, and only with a status already
        trusted as this job's own (not a previous job's stale one - see
        the module docstring)."""
        if status.get("current_step_index") is not None:
            self._job_step_index = status["current_step_index"]

    def _advance(self, step_index: int):
        """Call while holding self.lock. Moves current_step_index to the
        next step, or marks the mission stopped_ok if that was the last
        one. Returns the new step index to actually start, or None if
        the mission just finished (so the caller knows not to call
        _start_current_step)."""
        if step_index + 1 >= len(self.steps):
            self.state = "stopped_ok"
            self.current_step_index = None
            return None
        self.current_step_index = step_index + 1
        return self.current_step_index

    def status(self) -> dict:
        with self.lock:
            return {
                "mission_name": self.mission_name,
                "state": self.state,
                "current_step_index": self.current_step_index,
                "step_count": len(self.steps),
                "abort_reason": self.abort_reason,
                "step_log": list(self.step_log),
                "resume_point": dict(self.resume_point) if self.resume_point else None,
            }
