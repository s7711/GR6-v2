# PRD: Job Sequencing Service (jobs)

See `top-prd.md` for where this fits: `drive` → `navigate` → **jobs**
(this document) → `missions` (sequences several jobs — see its own
`missions-prd.md`) → `safety` (obstacle-avoidance, future, blocked on
relocating the ultrasonics). Unlike the earlier services, `jobs` has
no equivalent at all in GR6-v1 — it's the first genuinely new capability
this project has needed, not a port of prior art.

## Problem Statement

`navigate` (done, field-proven) drives one pre-recorded path and stops.
In practice, watering the garden means several paths — one per bed/row
— run one after another, plus (eventually) actions in between. Standing
and watching the robot repeat a single path 10+ times per bed isn't
practical; the first real motivating case is exactly this: water one
line of plants, then the next, then the next, unattended.

Two problems specific to sequencing (not present when running one path
by hand):

1. **Path continuity.** Path B's start needs to be within `navigate`'s
   own entry tolerance (`entry_max_distance_m`/`entry_max_heading_deg`)
   of wherever path A actually left the robot — otherwise `navigate`
   will simply refuse to start B (correctly — see navigate-prd.md's
   "Path entry"). Nothing today checks this across a *sequence* of
   paths ahead of time.
2. **Observability over an unattended run.** A single path run is short
   enough to watch directly; a job (several paths back to back) is
   not. Debugging so far (see navigate-prd.md's "Real bugs found via
   testing") has relied on live telemetry captured while someone was
   watching — that doesn't work once nobody's watching.

## Solution

A new service, `jobs`, following this project's usual shape (Flask
+ shared header/template, `config.yaml`-driven, systemd unit, port
8010). It owns *sequencing and monitoring* only — it has no path-
following logic of its own and never talks to `drive` directly; it
drives `navigate` exactly the way a browser does today
(`/control/load/<name>`, `/control/start`, `/control/stop`,
`/control/entry-check`, `/ws/navigate`), the same "one process per
responsibility" boundary every other service already follows. `drive`
stays the only thing that talks to the motor controller; `navigate`
stays the only thing that owns the control loop.

### Why not a scripting language

Considered and rejected in favour of a small, fixed step vocabulary
interpreted by a plain Python state machine:

- **Arbitrary Python** (load and `exec` a user script): maximum
  flexibility, but no natural way to report "which step are we on" from
  arbitrary imperative code without building a state machine around it
  anyway — so you end up here regardless, with a much harder-to-debug
  and harder-to-visualise path to get there. Not worth it for one
  operator authoring jobs occasionally.
- **A Scratch-style visual language**: real UI effort to build from
  scratch with no existing tool to reuse — not worth it for this
  project's scale.
- **A custom text-based DSL/interpreter**: more expressive than a fixed
  step list, but that expressiveness isn't needed yet, and parsing/
  debugging a bespoke language is its own maintenance burden for no
  current benefit.

A job file is a YAML list of typed step dicts — structurally the
same idea as a path (a YAML list of typed point dicts interpreted by
`PathRunner`), reusing an established pattern rather than inventing a
new one. Adding a new capability later (waiting, pump-only steps,
replanning) means adding a new step *type* to the interpreter — a
deliberate, reviewable Python change — not something an open-ended
script could already attempt unpredictably.

### Job file format

```yaml
name: Front beds
steps:
  - type: run_path
    path: HouseFrontEight
  - type: pause
    duration_s: 30
  - type: water
    duration_s: 60
  - type: fill
    duration_s: 20
  - type: run_path
    path: HouseFrontSquiggle
```

Stored as `jobs/data/<name>.yaml`, same `paths.py`-style storage
(list/load/save/delete, same `_SAFE_NAME` filename validation) — a
`jobs/jobs.py` module mirroring `navigate/paths.py` rather than
a new storage convention.

v1 shipped with exactly one step type (`run_path`), matching the stated
first need ("Run path xxx" twice). Three more were added 2026-08-08 for
single-plant watering (go to a plant, water it stationary, come back for
more) - `pause` (wait, nothing else), `water` (the robot's own pump on
for `duration_s`, stationary - see "Timed steps" below), `fill`
(`waterbutt`'s valve open for `duration_s`). All three are deliberately
just a fixed duration, no conditions - see "Deferred: conditional
steps" below for why that's a bigger step than adding a step type.
Everything else discussed (waiting for a GNSS quality condition,
waiting for an aruco marker to come into view) is still deliberately
not built yet - paths already carry their own per-point pump state for
watering while moving, so only *stationary* watering needed a new step
to get the first watering sequence working.

### Path continuity

Checked two ways, both against `navigate`'s existing
`/control/entry-check` (never reimplemented — that endpoint already
does exactly this check):

- **At save time**: for every `run_path` step, entry-check *would* be
  run against wherever the *nearest preceding* `run_path` step's own
  last point/heading leaves the robot (computed the same way
  `navigate`'s own entry logic does, from the two paths' point data
  alone — no live robot needed) — skipping over any `pause`/`water`
  steps in between, since those don't move the robot, so continuity is
  really between the two nearest `run_path` steps, not literally
  adjacent ones. (Found live 2026-08-10 on "Water kitchen bed": a
  `pause` between two `run_path` steps let a genuine ~4.4m/143deg
  discontinuity through unwarned at save time, only discovered when the
  job aborted mid-run.) A failing pair is flagged to the operator as a
  warning when saving the job (not blocked outright — a route the robot
  doesn't naturally end facing correctly might still be intentionally
  fixed by the operator jogging it between paths, see below).
- **At run time**: `/control/load/<path>` then `/control/start` —
  `start` already runs the real entry-check internally against the
  robot's live position and returns `{"ok": false, "reason": ...}` on
  failure, so there's no need for a separate check-then-start
  round-trip (and no race between the two). A rejected start fails the
  step immediately with that same reason surfaced on the job page
  — **no automatic "bridge" path is generated to cover the gap**.
  That's deliberately left to a future path planner
  (`top-prd.md` item 4), not invented here as a stand-in; for now the
  fix is either editing the paths (the just-built Edit map page) so
  they line up, or the operator jogging the robot into position by hand
  and retrying the step (see "Resume" below) — the jog widget just
  added to `navigate`'s Run/Edit map pages exists for exactly this.

### Job execution (`JobRunner`, mirrors `navigate`'s `PathRunner`)

States: `idle` → `running` → `stopped_ok` (all steps completed) /
`aborted` (a step failed). One `current_step_index`, advanced only on a
step's success — same "forward-only tracking" shape `PathRunner` uses
for its own `tracked_index`.

Per `run_path` step: `/control/load/<path>` → `/control/start` → watch
`navigate`'s own `navigate_feed` Unix socket (a `FeedClient`, same
mechanism `wheelspeed` and `navigate` itself already use to read
`oxts-nav`'s/`drive`'s feeds — not a second outgoing websocket
connection from a Flask backend) until state leaves `running` →
`stopped_ok` advances to the next step, `aborted` stops the job and
records the reason against that step. A rejected load or start (e.g.
`navigate` already running something else — see its own "refuse while
running" guard, added 2026-07-31) fails the step the same way, logged
as `failed_to_load`/`failed_to_start` rather than `aborted`, since
nothing ever actually started running for that step.

**Stop** (operator-requested): calls `/control/stop` immediately and
marks the job `idle`, same distinction `PathRunner.stop()` already
draws between an operator stop and a real abort.

**Resume**: Start can be given a step index to begin from (not just
0) — after fixing whatever caused a step to fail (repositioning the
robot, editing a path), the operator can retry just that step rather
than rerunning the whole job from scratch. No automatic retry
policy in v1 (`on_fail` is effectively always "stop") — the operator
decides what "fixed" means before pressing Start again.

**`GET /control/status`** (added for `missions`, see its own PRD):
plain synchronous `runner.status()`, no push feed involved — `missions`
polls this directly while a `run_job` step is in progress.

**Timed steps** (`pause`/`water`/`fill`, added 2026-08-08): no external
state to poll like `run_path` has, so completion is tracked against an
injected clock (`now`, defaulting to `time.monotonic`, overridable in
tests so they don't sleep in real wall-clock time) instead — `tick()`
just checks whether `duration_s` has elapsed since the step started.
`water` calls navigate's `/pump/manual` (new — direct pump on/off
outside of any path-following, refused if a path is actually running,
since that path's own `step()` is already resending pump commands every
tick) at step start, **resends it on every tick** while waiting (not
just once — `drive`'s firmware watchdog turns the pump off after 2000ms
of silence, the same reason `navigate/control.py`'s own `step()`
resends every tick rather than only on change), then turns it off once
the duration elapses. `fill` calls `waterbutt`'s own `/go` directly (a
peer service, not something owned by another service the way `drive`
is) — its valve controller self-terminates at the same duration on its
own, so no explicit stop call is needed on the success path. An
operator **Stop** mid-`water`/mid-`fill` explicitly turns the pump off
/ calls `waterbutt`'s `/stop` — leaving hardware running unattended on
an operator-requested stop would defeat the whole point of a stop
button. `fill`'s duration options are drawn from `waterbutt`'s own
`DURATIONS_S` allow-list (`[1, 2, 5, 10, 20, 50, 120]`) rather than the
same fixed set offered for `pause`/`water` — a duration `waterbutt`
would just reject isn't offered as a choice in the first place.

**Water priming (added 2026-09-01):** the pump is always emptied
between uses, so it has air in it at the start of every `water` step —
without doing anything about it, where the water actually lands for the
first couple of seconds is close to random. Found live that an on(2s)/
off(2s)/on(2s)/off(2s) cycle reliably clears the air, so every `water`
step now runs that fixed 4-phase sequence (`WATER_PRIME_PHASES` in
`control.py`) before its own `duration_s` of continuous watering
begins — implemented as a single phase list (`(True, 2.0), (False,
2.0), (True, 2.0), (False, 2.0), (True, duration_s)`) that `_tick_timed`
walks through uniformly, rather than treating priming as a special case
bolted onto the existing single-deadline logic. Adds a fixed 8s to every
`water` step's real elapsed time (of which 4s is the pump actually
running) — negligible next to the 50-60s durations actually in use so
far; acknowledged as a real, non-negligible ~4s of extra watering on a
short (e.g. 5s) one, accepted rather than solved (e.g. by shortening the
real duration to compensate) since only the long duration is in use
today. An operator **Stop** mid-priming behaves the same as
mid-real-watering — turns the pump off immediately, regardless of which
phase it was in.

**Water sweep (added 2026-09-13):** a `water` step's own `sweep_deg`
(0/10/20/30, 0 by default — mimics the original stationary behaviour
exactly, so every pre-existing job is unaffected) turns the robot back
and forth through that arc while watering, instead of always hitting
one spot. Deliberately approximate — this is a trial-and-error feature,
not a precise "robot shall do this", and it's built entirely out of
mechanisms that already existed rather than a new control loop:

- The pump starts immediately, same as before (priming included) —
  no waiting for an initial turn to finish first.
- `_start_water_sweep` (`control.py`) captures the robot's heading at
  the moment the step starts (from navigate's own feed — see
  navigate/app.py's `_snapshot`, which now also carries `heading_deg`
  for exactly this) and immediately issues a turn to `-sweep_deg/2`
  relative to it, via the same `start_turn` call a `turn_to_heading`
  step uses.
- While the timed phases (priming, then the real duration) are still
  running, `_maybe_retarget_sweep` nudges that target roughly once a
  second (`SWEEP_RETARGET_PERIOD_S`), linearly, from `-sweep_deg/2` at
  the step's start to `+sweep_deg/2` by the time the whole step (priming
  included) ends. No new "moving target" controller was written for
  this — navigate's existing turn-in-place control (`turn_control.py`)
  already drives continuously toward whatever target it was last given;
  a sweep is just that same endpoint called repeatedly with an
  advancing absolute heading, not a fixed one.
- Navigate's own `/control/turn` refuses a retarget while the previous
  one hasn't reached tolerance yet ("a turn is already running") — this
  is treated as expected, not a failure: the tick is skipped and tried
  again next period with a further-advanced target, so a robot whose
  motors don't respond to small nudges (seen in practice: often not
  much under 5°) just accumulates error against the ramp until it's
  big enough to actually move, then catches up — the same proportional
  controller doing what it already does, no special-casing for "the
  motors are sticky" needed.
- Once the pump turns off, a swept step turns back to the heading it
  started at before finishing (`_start_water_revert`) — paths generally
  expect to start from wherever the previous step left the robot. This
  reuses the exact same navigate-status polling as `run_path`/
  `turn_to_heading` (`_tick_navigate_step`, via the step's own
  `_water_reverting` flag) rather than a fixed wait, so whatever comes
  next genuinely waits for it to finish.
- No heading available at all (e.g. no GNSS fix yet) degrades to the
  original stationary behaviour for that run rather than failing the
  step — watering matters more than sweeping.
- Deliberately **not** monitored for a genuine stall the way
  `turn_to_heading` is — retargeting resets `TurnRunner`'s own stall
  guard every call (by design, so a slow-moving target never falsely
  trips it), which as a side effect means a sweep that's truly stuck
  goes undetected. Accepted for now, same spirit as priming's own
  unmonitored ~4s; can be added back if it turns out to matter.
- The create-job page's dropdown for this sits next to the existing
  duration dropdown on a `water` step's own row (see "Create/Edit job
  page" below) — added specifically so duration/sweep can be retuned
  without deleting and re-adding the step.

**Fill step refusal (added 2026-08-15, generalised 2026-08-18):** if
`waterbutt` itself refuses the fill — its QC check marker isn't
visible, unconfigured, unreachable, or too far from ideal (see
`waterbutt-prd.md`'s "QC gating on fill"), or its tank-level estimate
isn't confident the butt is actually empty (see waterbutt-prd.md's
"Tank level estimate") — the step is **skipped, not failed** — logged
with outcome `"skipped_no_water"` and the refusal reason, then the job
moves on to its next step as if the fill had completed. Originally this
aborted the whole job (and, via `missions`' own abort-propagation, the
entire mission) the same as any other failed step; live use showed that
one obscured marker (or an unconfirmed-empty tank) on one bed shouldn't
cancel an entire watering round when the alternative — one dry bed — is
comfortably the lesser problem. Distinguished from a genuine failure
(bad request, `waterbutt` unreachable entirely) by `waterbutt`'s `/go`
returning `409` specifically for either of its own refusals
(`jobs/app.py`'s `waterbutt_go` sets `refused: True` only for that
status code, regardless of which check inside waterbutt triggered it)
— those other failures still abort the job as before.

**Turn to heading (added 2026-08-18):** a fifth step type, `turn_to_
heading` (`heading_deg`, optional `tolerance_deg`) — some plants are
only reachable by turning on the spot to face a heading no saved path
can reach, which pure-pursuit path-following has no way to do. Polled
exactly like `run_path`: both just ask `navigate` to do something
(`/control/turn` instead of `/control/load`+`/control/start`) and wait
for its status to leave `running` — the shared polling/race-guard
method is `_tick_navigate_step` (renamed from `_tick_run_path`, no
longer path-specific). An operator **Stop** mid-turn needs no extra
step-specific cleanup the way `water`/`fill` do (no pump/valve to
switch off) — `stop_path()` alone covers it, since `navigate`'s own
`/control/stop` already stops whichever of a path-follow or a turn is
actually in progress. See `navigate-prd.md`'s "Turn in place" for why
this isn't a saved path (no real geometry, and paths are already
heading toward needing their own organisation as the count grows) or a
`jobs`-only step with nothing backing it in `navigate` (loses
independent testability).

**Photo (added 2026-12-28):** a sixth step type, `photo` (`label`), for
the planner's after-watering picture (planner/planner-prd.md "How it
runs"). Saves one frame from the camera's MJPEG stream as
`<jobs_dir>/photos/<yymmdd_HHMMSS>_<label>.jpg`, served at
`/photos/<file>`, swept with the logs after `log_retention_days`. It's
instantaneous - start, save, advance - and a frame that can't be had is
logged `skipped_no_photo` rather than failing the job, same reasoning as a
refused fill. Not offered on the create-job page (only the planner makes
these jobs); the pages just label it.

### Deferred: conditional steps

The harder half of "water one plant" is the return trip: get to open
ground, wait for a GNSS quality condition (ideally `gxInteger`, rare
enough that getting it is "game over" — good enough to finish the
approach on GNSS alone), then switch to marker-guided approach for the
final stretch where GNSS is least reliable anyway (multipath near the
waterbutt/marker structure). That's real conditional logic — wait for a
live condition, then behave differently depending on the outcome — which
none of the four step types above have: each just runs and either
succeeds or fails the job, matching "no branching, no `on_fail:
retry`" from this doc's original Out of Scope list. Solving that isn't
"add another step type", it's the first step type whose *outcome*
branches, and deserves its own design pass (a `wait_for_condition` step?
per-step `on_timeout`?) rather than being squeezed in alongside the
three purely time-based ones above. Not built yet.

### Logging

Every job run writes a fresh JSONL log — `jobs/data/logs/
<job_name>_<yymmdd_hhmmss>.jsonl` — one line per step transition
(step index, path name, start/end time, outcome, abort reason if any),
plus periodic position snapshots while a step is running (same shape as
`navigate`'s own per-run debug log under `navigate/data/logs/`, reused
rather than reinvented — that log was itself later changed from a
single overwritten file to one retained file per run, 2026-08-12, same
convention this already used). Retained for a configurable number of days
(`log_retention_days`, default a couple of days per disk space being
cheap), swept on service startup. A log *viewer* page is out of scope
for this first version — raised in planning as a real future need
("develop a viewer for logged files") but not blocking jobs v1;
the raw JSONL is readable as-is in the meantime.

### Job page

One page, same shape as `navigate`'s Run page: a dropdown of saved
jobs, Start (optionally from a chosen step)/Stop, live state +
current step number/name via a websocket (`/ws/jobs`), and the
abort reason if stopped that way. A separate page lists saved jobs
(name, step count) — mirrors `navigate`'s Paths page.

Added 2026-08-09, so lining a job up no longer needs switching to
`navigate`: a jog joystick (identical `shared/web/static/jog.js`
widget as `navigate`'s own Run page), proxied through a new
`POST /jog/manual` here that just forwards to `navigate`'s own
`/jog/manual` rather than talking to `drive` directly (same boundary
as `pump_on()` above) — so `drive`'s control-arbiter manual/auto
lockout is enforced in exactly one place regardless of which page's
joystick sent the command. Disabled (dimmed, `pointer-events: none`)
whenever a step is actually running, same reasoning as `navigate`'s
own page. The preview map also plots a live trail of the robot's
actual driven position (not just the planned step paths) by
connecting the browser directly to `oxts-nav`'s feed
(`oxtsnav_ws_url`, same pattern as `navigate`'s own trail) — no proxy
needed since a WebSocket isn't subject to CORS the way a `fetch()`
is.

### Create/Edit job page

One page for both, not two — unlike `navigate`'s Create Path (live
recording by driving) vs. Edit map (hand-editing an existing file),
composing a new job and editing an existing one are the same
operation (an ordered step list), just starting empty vs. loaded.
Reached either via "Create Job" in the nav dropdown (no `name`
in the URL — empty step list) or via the Jobs page's "Edit"
button (`?name=<job>` — loads that job's steps). The nav
dropdown's own label is necessarily static ("Create Job" — same
as `create-path.html`'s dropdown entry staying "Create Path"
regardless of progress), so the page's own on-page heading is what
actually reflects "New job" vs. "Editing: `<name>`", not the
dropdown text.

Each step is one row: a dropdown of `navigate`'s saved paths (fetched
via a same-origin proxy, `GET /api/navigate-paths` → navigate's own
`/api/paths` — same CORS-avoidance reasoning as `navigate`'s own
`/jog/manual` proxy), up/down to reorder (no drag-and-drop, same
"skip the fancier interaction" call as the path editor's no-click-to-
select-on-map), and Remove. **Add path** appends a new `run_path` step
directly (same one-click append as before, just renamed once a second
kind of step existed to disambiguate from). **Add step** (2026-08-08)
opens a small modal instead — type (Pause/Water/Fill) plus a duration
dropdown scoped to that type (see "Job execution"'s "Timed steps")
— since unlike picking a path from a dropdown, a timed step needs two
choices made before it means anything, so appending one blank and
editing in place (the run_path pattern) wouldn't leave a step in any
sensible default state.

A `pause`/`water` step's own row (2026-09-13) also carries its duration
(and, for `water`, its sweep — see "Water sweep" above) as an inline
dropdown, and a `pause` step's own `aruco_priority` flag (see
`control.py`'s class docstring) as an inline checkbox — editable in
place rather than needing delete-and-re-add for a value tweak, same
reasoning as up/down/Remove already being inline per-row controls.

A step's colour swatch and the preview map below only ever draw
`run_path` steps (a `pause`/`water`/`fill` step has no points to plot) —
the map layer computation already skips any step without a `.path`, so
this fell out for free rather than needing special-casing.

Save uses the same dialog shape as the path editor (filename,
live overwrite detection, Save-and-continue/Save-and-exit) and
surfaces any continuity warnings the save endpoint returns. No undo —
unlike the path editor's N/S/E/W nudges (easy to mis-click, expensive
to redo by eye), a wrong dropdown pick or reorder here is a single
obvious click to fix, so the added complexity wasn't judged worth it
for v1.

### Config additions

```yaml
jobs:
  unit: robot-jobs.service
  host: 0.0.0.0
  port: 8010
  web_ui: true
  jobs_dir: jobs/data
  job_status_hz: 2        # poll rate against navigate's /ws/navigate while a step runs
  log_retention_days: 2
```

### Run page staying in sync with the job actually running (added 2026-08-14)

Same gap `navigate`'s own Run page had, for the same reason: a mission
driving this job's `/control/start` directly loads it without this
page's own dropdown ever being touched, so the dropdown/map preview
could show something stale next to a status table correctly reporting
what's actually running. `JobRunner.status()` already published
`job_name`; the fix is entirely client-side — `run.html`'s
`/ws/jobs` handler now tracks whichever job name it last displayed and,
when the feed reports a different one, updates the dropdown and
re-fetches the step/map preview to match, same pattern as `navigate`'s
own fix (see `navigate-prd.md`'s "Path entry").

## Out of Scope (v1 of this service)

- Any step type beyond `run_path`/`pause`/`water`/`fill` (turn-in-place,
  a `wait_for_condition` step) — see "Deferred: conditional steps" above
  for the marker-approach case that actually needs one.
- Configurable durations for `pause`/`water`/`fill` beyond a fixed
  dropdown of choices — free-text would be easy to add later if the
  fixed set (5/10/20/60s, or `waterbutt`'s own allow-list for `fill`)
  turns out not to be enough.
- Automatic "bridge path" generation to cover a continuity gap — that's
  the future path planner's job (`top-prd.md` item 4), not a stand-in
  built here.
- Retry/replan policy beyond "stop and let the operator decide" — no
  `on_fail: retry`, no conditionals, no branching.
- Reading `safety`'s output to decide whether to stop — `safety`
  doesn't exist yet; `jobs` currently only reacts to `navigate`'s
  own abort reasons (cross-track/heading/accuracy), same as an operator
  watching the Run page would.
- A log viewer page — logs are written in a form a future viewer can
  read, but no viewer is built now.
- Job *authoring* UI (a drag-and-reorder step list, etc.) — v1
  jobs are hand-written YAML, same starting point paths themselves
  had before the Edit map page existed.

## Resume (2026-11-30)

Same as missions' Resume. When a job ends partway - a step aborts, a
step fails to start, or the operator presses Stop - the runner keeps a
`resume_point`: the step's index and a copy of the step itself. The Run
page then shows a **Resume** button ("Resume <job>: step 3 (<path>)"),
and `POST /control/resume` starts the same job again at that step. It
refuses if the saved job no longer has that same step there (edited
since), and says to pick a start step instead. Starting any job clears
the resume point, and a job that finishes leaves none. The "Start from
step" dropdown still works as before for anything else.

## Go to start (2026-12-07)

Ben: lining the robot up by hand at the start of a path, job or mission
was a fiddle, and he wants to watch the route for anything in the way.
A "Go to start" button on the navigate, jobs and missions Run pages
(shared script shared/web/static/go_to_start.js) calls
`POST /control/go-to-start` here - navigate and missions proxy to it.
jobs runs it because jobs is what runs step sequences; it's the same
lead-in boresight builds (turn, straight run_path, turn).

- Body `{"path": name}` or `{"job": name, "start_index": n}` (the first
  run_path from that step on); missions resolve their first (or chosen)
  job first. `"confirmed": true` once the operator has agreed.
- go_to_start.py plans from the xNAV position (the oxts-nav feed, as
  navigate reads it): turn to face the start (short way), drive the
  two-point path "Go to start" at 0.2 m/s, turn onto the path's first
  heading (towards its first point 0.3 m along). Under 0.2 m it only
  turns.
- Up to 1 m (navigate's own entry limit) it just goes; 1-3 m the page
  asks first; over 3 m it's refused, so it can't be sent off from
  indoors by mistake. Also asks first if it would discard a job's
  resume point. Refused while a job or a navigate path is running.
- Saved and run as the job "Go to start" (it shows in the jobs list,
  overwritten each time). Any page's Stop stops it.
