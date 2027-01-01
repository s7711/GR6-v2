"""GR6-AI's brain: watches jobs, and when one aborts opens an incident -
a Claude conversation with tools (look, status, turn, drive, back up,
wait, resume the job, finish) that tries to get the job going again or
gives up with a report for Ben.

The instructions are ROBOT.md (+ the site notes in the data folder),
read fresh for every incident. Hard limits live here, not in the
instructions: the boundary (robot_io.Boundary), actions per incident,
incidents per job, daily spend, and a key that's been refused.
"""
import base64
import datetime
import json
import re
import logging
import threading
import time
import traceback
from pathlib import Path

import anthropic

import before_frames
import robot_io

import sys  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from shared.layers import Layer  # noqa: E402 - map layers, see viewer/viewer-prd.md
from shared import events as event_log  # noqa: E402 - the manager's event log, see shared/events.py

POLL_S = 1.0
JOB_WINDOW_S = 7200          # max_incidents_per_job counts incidents within this
MAX_TOKENS = 8000
WAIT_MAX_S = 120
EVENTS_MAX_HOURS = 168       # recent_events looks back at most a week
STEPS_AROUND = 6
PLANNER_JOB_PREFIX = "planner "  # the planner's own jobs: it handles their failures itself (two controllers fight - 2026-12-28)             # job steps shown either side of the failed one


def _tool(name, description, props=None, required=None):
    return {"name": name, "description": description, "strict": True,
            "input_schema": {"type": "object", "properties": props or {}, "required": required or [],
                             "additionalProperties": False}}


TOOLS = {
    "look": _tool("look", "A fresh camera frame (looking straight ahead) and top-down map, and the robot's position."),
    "status": _tool("status", "The job (steps around the failed one, abort reason), position, accuracy, battery, obstacle stop."),
    "turn_to": _tool("turn_to", "Turn on the spot to a heading (degrees true). Refused if the turn would sweep the robot into an obstacle.",
                     {"heading_deg": {"type": "number"}}, ["heading_deg"]),
    "drive_to": _tool("drive_to", "Turn towards a point, then drive straight to it (metres north/east, at most 4 m away). "
                      "Stops short if an obstacle comes within 0.5 m ahead. Refused if it would leave the boundary.",
                      {"north_m": {"type": "number"}, "east_m": {"type": "number"}}, ["north_m", "east_m"]),
    "back_up": _tool("back_up", "Reverse straight back 0.05-0.5 m. The camera can't see behind - only the map shows what's there.",
                     {"distance_m": {"type": "number"}}, ["distance_m"]),
    "wait": _tool("wait", "Wait 5-120 s, e.g. for the position to settle, then report position and job state.",
                  {"seconds": {"type": "number"}}, ["seconds"]),
    "resume_job": _tool("resume_job", "Restart the aborted job from a step (0-based index; usually the turn_to_heading "
                        "just before the failed run_path). Watches it for 20 s and says whether it's still running.",
                        {"start_step": {"type": "integer"}}, ["start_step"]),
    "before_stop": _tool("before_stop", "Up to 3 camera frames from the last ~4 s before the job stopped, oldest "
                         "first: what the robot saw as it approached. Use it when the current view doesn't show "
                         "what stopped it (e.g. the object is now too close or beside the robot)."),
    "recent_events": _tool("recent_events", "The robot's event log (the manager's Events page): jobs, trips and "
                           "incidents with who started them and how they ended, nested, oldest first. Use it to see "
                           "what has already been tried - e.g. how many times this plant or job has failed today. "
                           "hours: how far back (1-168). contains: only entries mentioning this text (a plant or job "
                           "name), with the sections they sit in; empty string for everything.",
                           {"hours": {"type": "number"}, "contains": {"type": "string"}}, ["hours", "contains"]),
    "finish": _tool("finish", "End the incident. outcome: recovered (job running again or finished), gave_up (Ben needs "
                    "to help), nothing_to_do (tests, or nothing was wrong). report: a short note for Ben - what happened, "
                    "what you tried, what you saw, what he should do.",
                    {"outcome": {"type": "string", "enum": ["recovered", "gave_up", "nothing_to_do"]},
                     "report": {"type": "string"}}, ["outcome", "report"]),
}
MOVE_TOOLS = {"turn_to", "drive_to", "back_up", "resume_job"}


def _b64(data):
    return base64.standard_b64encode(data).decode()


class Agent:
    def __init__(self, cfg: dict, robot: robot_io.Robot, ledger, data_dir: Path, robot_md: Path, site_md: Path,
                 recordings_dir=None):
        self.cfg = cfg
        self.recordings_dir = Path(recordings_dir) if recordings_dir else None   # recorder's, for before_frames
        self.robot = robot
        self.ledger = ledger
        self.dir = Path(data_dir) / "incidents"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.state_file = Path(data_dir) / "state.json"
        self.robot_md, self.site_md = Path(robot_md), Path(site_md)
        saved = json.loads(self.state_file.read_text()) if self.state_file.exists() else {}
        self.enabled = bool(saved.get("enabled", cfg.get("enabled", True)))
        self.lock = threading.Lock()
        self.incident = None          # the current incident's dict, while one runs
        self.events = []              # its events
        self.key = {"ok": None, "checked": None, "detail": "not checked yet"}
        self._client = None
        # Map layer: one point per real incident where it started, recovered or not (viewer's Map page)
        self.layer = Layer(data_dir, "incidents", title="GR6-AI incidents", kind="features", color="#dc3545", order=50)
        if not any(self.layer.dir.glob("*.jsonl")):
            self.backfill_layer()
        self._recent = []             # (time, job name) of recent incidents
        self.poll_error = None

    # --- state for the pages ---

    def set_enabled(self, on: bool):
        self.enabled = bool(on)
        self.state_file.write_text(json.dumps({"enabled": self.enabled}))

    def status(self):
        with self.lock:
            inc = dict(self.incident) if self.incident else None
        return {"enabled": self.enabled, "busy": inc is not None, "incident": inc, "model": self.cfg["model"],
                "effort": self.cfg.get("effort", "medium"), "key": self.key, "poll_error": self.poll_error}

    def events_since(self, n: int):
        with self.lock:
            return (self.incident or {}).get("id"), self.events[n:]

    # --- key ---

    def client(self):
        if self._client is None:
            self._client = anthropic.Anthropic()      # ANTHROPIC_API_KEY from /etc/gr6-ai.env (systemd)
        return self._client

    def check_key(self):
        """A free call (the Models API) to see the key works and the model exists."""
        try:
            m = self.client().models.retrieve(self.cfg["model"])
            caps = getattr(m, "capabilities", None)
            vision = None
            if caps is not None:
                d = caps if isinstance(caps, dict) else caps.model_dump() if hasattr(caps, "model_dump") else {}
                vision = (d.get("image_input") or {}).get("supported") if isinstance(d.get("image_input"), dict) else d.get("image_input")
            self.key = {"ok": True, "checked": _now(), "detail": f"{m.display_name} ({m.id})", "vision": vision}
        except anthropic.AuthenticationError as e:
            self.key = {"ok": False, "checked": _now(), "detail": f"key rejected: {e.message}"}
        except anthropic.PermissionDeniedError as e:
            self.key = {"ok": False, "checked": _now(), "detail": f"not allowed: {e.message}"}
        except anthropic.NotFoundError:
            self.key = {"ok": False, "checked": _now(), "detail": f"model {self.cfg['model']} not found"}
        except Exception as e:     # network etc. - not the key's fault
            self.key = {"ok": None, "checked": _now(), "detail": f"couldn't check: {e}"}
        return self.key

    # --- watching ---

    def watch_forever(self):
        prev_job, prev_mission = None, None
        while True:
            time.sleep(POLL_S)
            try:
                st = self.robot.job_status()
                mission = self.robot.mission_status()
                self.poll_error = None
            except Exception as e:
                self.poll_error = str(e)
                continue
            if (prev_job == "running" and st.get("state") == "aborted"
                    and st.get("job_name") != robot_io.MOVE_JOB and self.incident is None
                    and not str(st.get("job_name") or "").startswith(PLANNER_JOB_PREFIX)):
                if prev_mission == "running":
                    logging.warning("[gr6-ai] job aborted inside a mission - not handled yet")
                else:
                    self._maybe_start(st)
            prev_job, prev_mission = st.get("state"), (mission or {}).get("state")

    def _maybe_start(self, st):
        name = st.get("job_name")
        if not self.enabled:
            return
        now = time.time()
        self._recent = [(t, n) for t, n in self._recent if now - t < JOB_WINDOW_S]
        if sum(1 for _, n in self._recent if n == name) >= self.cfg.get("max_incidents_per_job", 3):
            logging.warning("[gr6-ai] %s: incident limit reached - leaving it for Ben", name)
            return
        self._recent.append((now, name))
        self.start_incident(job=st)

    def start_incident(self, job=None, test_note=None):
        if self.incident is not None:
            return False
        iid = datetime.datetime.now().strftime("%y%m%d_%H%M%S")
        with self.lock:
            self.incident = {"id": iid, "started": _now(), "job": (job or {}).get("job_name"),
                             "reason": (job or {}).get("abort_reason") or test_note, "test": test_note is not None,
                             "outcome": None, "usd": 0.0, "actions": 0}
            self.events = []
        t_abort = time.time()
        threading.Thread(target=self._run, args=(iid, job, test_note, t_abort), daemon=True).start()
        return True

    # --- one incident ---

    def _event(self, kind, **kw):
        ev = {"t": _now(), "kind": kind, **kw}
        with self.lock:
            self.events.append(ev)
            iid = self.incident["id"]
        with open(self.dir / iid / "events.jsonl", "a") as f:
            f.write(json.dumps(ev, default=str) + "\n")

    def _save_img(self, data, name):
        iid = self.incident["id"]
        (self.dir / iid / name).write_bytes(data)
        return name

    def _images(self, tag):
        """[content blocks] camera + map, saved for the page."""
        blocks, names = [], []
        jpg = self.robot.camera_jpeg()
        if jpg:
            names.append(self._save_img(jpg, f"{tag}_camera.jpg"))
            blocks.append({"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": _b64(jpg)}})
        png = self.robot.map_png(self._path_ne)
        if png:
            names.append(self._save_img(png, f"{tag}_map.png"))
            blocks.append({"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": _b64(png)}})
        return blocks, names

    def _status_text(self):
        st = self.robot.job_status()
        name = self._job_name or st.get("job_name")
        lines = []
        if name:
            steps = self.robot.job_steps(name)
            failed = self._failed_index
            lines.append(f"Job '{name}' (jobs reports: {st.get('job_name')!r} {st.get('state')}, "
                         f"abort reason: {st.get('abort_reason')}). {len(steps)} steps; failed step: {failed}.")
            lo = 0 if failed is None else max(0, failed - STEPS_AROUND)
            hi = len(steps) if failed is None else min(len(steps), failed + STEPS_AROUND + 1)
            for i in range(lo, min(hi, lo + 2 * STEPS_AROUND + 1)):
                s = steps[i]
                detail = s.get("path") or (f"{s.get('heading_deg')} deg" if "heading_deg" in s else "")
                lines.append(f"  {i}: {s.get('type')} {detail}" + ("   <- failed here" if i == failed else ""))
        pose = self.robot.pose()
        lines.append(f"Robot: {pose['n']:.2f} m N, {pose['e']:.2f} m E, heading {pose['heading_deg']:.0f}, "
                     f"accuracy {pose['accuracy_m']} m" if pose else "Robot: no position from the xNAV.")
        if pose:
            lines.append(f"Boundary: robot centre is {self.robot.boundary.clear_m([pose['n'], pose['e']]):.2f} m inside it.")
        lines.append(f"Battery: {self.robot.battery_v()} V. Obstacle stop: {self.robot.obstacle_stop()}.")
        g = self.robot.grid()
        lines.append(f"Obstacle detector: nearest obstacle straight ahead {g.get('ahead_m')} m; "
                     f"{sum(1 for c in g.get('cells', []) if c[2])} obstacle cells within ~2 m.")
        return "\n".join(lines)

    def _run(self, iid, job, test_note, t_abort=None):
        (self.dir / iid).mkdir(parents=True, exist_ok=True)
        self._before = []
        if test_note is None and t_abort is not None:
            self._before = before_frames.save(self.recordings_dir, t_abort, self.dir / iid)
            with self.lock:
                self.incident["frames_before"] = len(self._before)
        pose = self.robot.pose()
        if pose and pose.get("lat") is not None:
            with self.lock:
                self.incident.update(lat=pose["lat"], lon=pose["lon"])
        self._job_name = (job or {}).get("job_name")
        self._resumed = False
        self._failed_index = ((job or {}).get("resume_point") or {}).get("step_index")
        self._path_ne = None
        what = (f"stepping in: '{self._job_name}' stopped - {(job or {}).get('abort_reason')}" if job
                else f"test: {test_note}")
        section = event_log.begin("gr6-ai", "GR6-AI", what, link="gr6-ai:/pages/live")
        try:
            if self._job_name and self._failed_index is not None:
                steps = self.robot.job_steps(self._job_name)
                nxt = [s for s in steps[self._failed_index:] if s.get("type") == "run_path"][:1]
                if nxt:
                    self._path_ne = self.robot.path_points(nxt[0]["path"])
            self._conversation(job, test_note)
        except Exception as e:
            logging.exception("[gr6-ai] incident %s failed", iid)
            self._event("error", text=f"{type(e).__name__}: {e}", trace=traceback.format_exc()[-2000:])
            self._finish("gave_up", f"GR6-AI itself failed: {type(e).__name__}: {e}")
        finally:
            with self.lock:
                summary = dict(self.incident)
                self.incident = None
            outcome = summary.get("outcome") or "ended"
            event_log.end(section, "gr6-ai", f"{outcome.replace('_', ' ')}: {summary.get('report') or ''}"[:300].rstrip(": "),
                          {"recovered": True, "gave_up": False}.get(outcome))
            (self.dir / iid / "summary.json").write_text(json.dumps(summary, indent=1, default=str))
            feat = _layer_feature(summary)
            if feat:
                self.layer.append(feat)

    def _taken_over(self):
        """The job another controller (the planner, Ben) started since the
        abort, or None. GR6-AI and the planner both acted on one abort on
        2026-12-29: GR6-AI backed up in the middle of the planner's leave and
        then restarted its fill job over it. The robot is GR6-AI's only while
        jobs still shows the aborted job (or GR6-AI's own move job, or the
        job GR6-AI itself resumed)."""
        st = self.robot.job_status()
        name = st.get("job_name")
        if name not in (self._job_name, robot_io.MOVE_JOB):
            return name
        if st.get("state") == "running" and name == self._job_name and not self._resumed:
            return name
        return None

    def _stand_down(self):
        """Finishes the incident if another controller has taken over."""
        name = self._taken_over()
        if name is None:
            return False
        self._finish("nothing_to_do", f"Stood down: '{name}' was started by another controller "
                                      "(the planner or Ben) - the robot isn't mine to move.")
        return True

    def _finish(self, outcome, report):
        with self.lock:
            if self.incident.get("outcome"):
                return
            self.incident["outcome"] = outcome
            self.incident["report"] = report
            self.incident["ended"] = _now()
        self._event("finish", outcome=outcome, report=report)

    def _system(self):
        text = self.robot_md.read_text()
        if self.site_md.exists() and self.site_md.read_text().strip():
            text += "\n\n# Site notes (this garden)\n\n" + self.site_md.read_text()
        return text

    def _conversation(self, job, test_note):
        cfg = self.cfg
        if test_note is not None:
            intro = (f"This is a test from Ben, not a real incident: {test_note}\n"
                     "You can look and check status, but the move tools are switched off for tests.")
            tools = [TOOLS[k] for k in ("look", "status", "wait", "finish")]
        else:
            s = ((job or {}).get("resume_point") or {}).get("step") or {}
            intro = (f"Job '{self._job_name}' aborted at step {self._failed_index} "
                     f"({s.get('type')} {s.get('path') or s.get('heading_deg') or ''}): {job.get('abort_reason')}")
            tools = [t for k, t in TOOLS.items() if k != "before_stop" or self._before]
        status = self._status_text()
        blocks, names = self._images("t00")
        self._event("start", text=intro, status=status, images=names)
        messages = [{"role": "user", "content": [{"type": "text", "text": intro + "\n\n" + status +
                                                  "\n\nAttached: the camera frame, then the top-down map."}] + blocks}]
        max_actions = cfg.get("max_actions_per_incident", 20)
        system = self._system()
        for turn in range(1, max_actions + 6):
            if test_note is None and self._stand_down():
                return
            limit = cfg.get("daily_spend_limit_usd", 1.0)
            if self.ledger.spent_on(datetime.date.today()) >= limit:
                self._finish("gave_up", f"Daily spend limit (${limit:.2f}) reached - stopped before asking Claude again.")
                return
            try:
                resp = self.client().messages.create(
                    model=cfg["model"], max_tokens=MAX_TOKENS, system=system, tools=tools, messages=messages,
                    thinking={"type": "adaptive", "display": "summarized"},
                    output_config={"effort": cfg.get("effort", "medium")},
                    cache_control={"type": "ephemeral"})
            except (anthropic.AuthenticationError, anthropic.PermissionDeniedError) as e:
                self.key = {"ok": False, "checked": _now(), "detail": f"key refused: {e.message}"}
                self._finish("gave_up", f"Anthropic refused the key: {e.message}")
                return
            except anthropic.APIStatusError as e:
                self._finish("gave_up", f"Anthropic API error {e.status_code}: {e.message}")
                return
            except anthropic.APIConnectionError as e:
                self._finish("gave_up", f"Couldn't reach Anthropic: {e}")
                return
            usage = resp.usage.model_dump() if hasattr(resp.usage, "model_dump") else dict(resp.usage)
            cost = self.ledger.record(cfg["model"], usage, self.incident["id"])
            with self.lock:
                self.incident["usd"] = round(self.incident["usd"] + cost, 5)
            self._event("usage", turn=turn, usd=round(cost, 5), input=usage.get("input_tokens"),
                        output=usage.get("output_tokens"), cache_read=usage.get("cache_read_input_tokens"))
            uses = []
            for b in resp.content:
                if b.type == "thinking" and getattr(b, "thinking", ""):
                    self._event("thinking", text=b.thinking)
                elif b.type == "text" and b.text.strip():
                    self._event("text", text=b.text)
                elif b.type == "tool_use":
                    uses.append(b)
            messages.append({"role": "assistant", "content": resp.content})
            if resp.stop_reason == "refusal":
                self._finish("gave_up", "Claude declined to continue (refusal).")
                return
            if not uses:
                job_now = self.robot.job_status()
                text = " ".join(b.text for b in resp.content if b.type == "text") or "(no report)"
                self._finish("recovered" if job_now.get("state") == "running" else "gave_up", text)
                return
            results = []
            for u in uses:
                self._event("tool", name=u.name, input=u.input)
                if u.name == "finish":
                    self._finish(u.input.get("outcome", "gave_up"), u.input.get("report", ""))
                    return
                content, is_error = self._do(u.name, u.input, turn, max_actions)
                if self.incident.get("outcome"):
                    return
                shown = [c.get("text") for c in content if c.get("type") == "text"]
                self._event("result", name=u.name, text="\n".join(shown), error=is_error,
                            images=getattr(self, "_last_images", []))
                results.append({"type": "tool_result", "tool_use_id": u.id, "content": content, "is_error": is_error})
            messages.append({"role": "user", "content": results})
        self._finish("gave_up", f"Ran out of turns ({max_actions + 5}) without finishing.")

    def _recent_events(self, hours, contains=None):
        """The event log for the recent_events tool (robot_io.events_text)."""
        hours = max(1.0, min(EVENTS_MAX_HOURS, float(hours)))
        now = datetime.datetime.now()
        days = sorted({(now - datetime.timedelta(hours=h)).strftime("%y%m%d")
                       for h in range(0, int(hours) + 24, 24)} | {now.strftime("%y%m%d")})
        days = [d for d in days if d >= (now - datetime.timedelta(hours=hours)).strftime("%y%m%d")]
        return robot_io.events_text([(d, self.robot.events(d)) for d in days], hours, (contains or "").strip() or None, now)

    def _do(self, name, args, turn, max_actions):
        self._last_images = []
        if name in MOVE_TOOLS:
            if self._stand_down():
                return [{"type": "text", "text": "Another controller has taken over - stood down."}], True
            with self.lock:
                self.incident["actions"] += 1
                n = self.incident["actions"]
            if n > max_actions:
                return [{"type": "text", "text": f"Action limit ({max_actions}) reached - call finish now."}], True
        try:
            if name == "look":
                blocks, names = self._images(f"t{turn:02d}")
                self._last_images = names
                pose = self.robot.pose()
                return [{"type": "text", "text": f"Robot at {pose}." if pose else "No position."}] + blocks, False
            if name == "before_stop":
                picked = before_frames.pick(self._before)
                if not picked:
                    return [{"type": "text", "text": "No frames from before the stop were recorded."}], True
                blocks = []
                for fr in picked:
                    jpg = (self.dir / self.incident["id"] / "before" / fr["file"]).read_bytes()
                    blocks += [{"type": "text", "text": f"{fr['dt']:.1f} s before the stop was noticed:"},
                               {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": _b64(jpg)}}]
                self._last_images = [f"before/{fr['file']}" for fr in picked]
                return blocks, False
            if name == "recent_events":
                return [{"type": "text", "text": self._recent_events(args["hours"], args.get("contains"))}], False
            if name == "status":
                return [{"type": "text", "text": self._status_text()}], False
            if name == "turn_to":
                return [{"type": "text", "text": self.robot.turn_to(args["heading_deg"])}], False
            if name == "drive_to":
                return [{"type": "text", "text": self.robot.drive_to(args["north_m"], args["east_m"])}], False
            if name == "back_up":
                return [{"type": "text", "text": self.robot.back_up(args["distance_m"])}], False
            if name == "wait":
                s = max(5.0, min(WAIT_MAX_S, float(args["seconds"])))
                time.sleep(s)
                st = self.robot.job_status()
                return [{"type": "text", "text": f"Waited {s:.0f} s. Robot: {self.robot.pose()}. "
                                                 f"Jobs: {st.get('job_name')} {st.get('state')}."}], False
            if name == "resume_job":
                if not self._job_name:
                    return [{"type": "text", "text": "No job to resume."}], True
                ok, text = self.robot.resume_job(self._job_name, args["start_step"])
                self._resumed = self._resumed or ok
                return [{"type": "text", "text": text}], not ok
        except Exception as e:
            return [{"type": "text", "text": f"{name} failed: {type(e).__name__}: {e}"}], True
        return [{"type": "text", "text": f"unknown tool {name}"}], True

    # --- history ---

    def incidents(self, limit=50):
        out = []
        for d in sorted(self.dir.iterdir(), reverse=True)[:limit]:
            f = d / "summary.json"
            if f.exists():
                out.append(json.loads(f.read_text()))
        return out

    def backfill_layer(self):
        """The incidents layer from the saved incidents (once, when the layer
        is new). Incidents from before 2026-12-20 evening have no lat/lon in
        their summary: the first position any tool result gave is used."""
        days = {}
        for d in sorted(self.dir.iterdir()):
            f = d / "summary.json"
            if not f.exists():
                continue
            summary = json.loads(f.read_text())
            if "lat" not in summary:
                for ev in self.incident_events(d.name):
                    m = re.search(r"'lat': ([-0-9.]+), 'lon': ([-0-9.]+)", ev.get("text") or "")
                    if m:
                        summary.update(lat=float(m.group(1)), lon=float(m.group(2)))
                        break
            feat = _layer_feature(summary)
            if feat:
                days.setdefault(time.strftime("%y%m%d", time.localtime(feat["t"])), []).append(feat)
        for day, feats in days.items():
            self.layer.write_day(day, feats)

    def incident_events(self, iid):
        f = self.dir / iid / "events.jsonl"
        return [json.loads(x) for x in f.read_text().splitlines()] if f.exists() else []


def _layer_feature(summary):
    """The incidents layer's point for a finished incident (None for tests,
    or without a position)."""
    if summary.get("test") or summary.get("lat") is None or not summary.get("outcome"):
        return None
    t = datetime.datetime.fromisoformat(summary["started"]).timestamp()
    return {"t": t, "lat": summary["lat"], "lon": summary["lon"], "outcome": summary["outcome"],
            "id": summary["id"], "job": summary.get("job"), "reason": summary.get("reason"),
            "report": (summary.get("report") or "")[:600], "usd": summary.get("usd")}


def _now():
    return datetime.datetime.now().isoformat(timespec="seconds")
