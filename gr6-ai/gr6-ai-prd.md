# PRD: gr6-ai

Status: first version built 2026-12-20. Recovery only; planning later
(hence the name - Ben).

## What it is

Claude, watching the robot's jobs. When a job aborts, GR6-AI opens an
incident: a conversation with Claude (Haiku 5.5 to start - cheap; the
model is a config setting) with the abort reason, the job's steps, the
position, a camera frame and a top-down map, and tools to act. It tries
to get the job going again, or leaves the robot stopped and writes a
report for Ben.

Ben's brief (2026-12-20): "it's a harmless robot ... we could put a hard
boundary (for now) on the pool boundary. Other than that, let it fly."

## How it works

- `agent.py` polls jobs' `/control/status` once a second. A job going
  `running` -> `aborted` starts an incident (not its own `GR6-AI move`
  job, not a job inside a mission - missions aren't handled yet).
- `ROBOT.md` (this folder, public) + `data/site-notes.md` (private) are
  the system prompt, read fresh for every incident.
- Tools: `look`, `status`, `turn_to`, `drive_to` (≤ 4 m), `back_up`
  (≤ 0.5 m), `wait`, `resume_job(start_step)`, `finish(outcome, report)`.
  Tests (the Live page's Ask box) get only look/status/wait/finish.
- Moves go through the other services, never the motors: turns and
  drives run as a two-step job `GR6-AI move` (turn_to_heading, run_path)
  with navigate's obstacle stop switched on for the move and restored
  after; back-ups are navigate jog moves. So navigate's guards (obstacle
  stop, turn check, stall cutoff, lost/GNSS holds) all apply.
- Resuming restarts the job with jobs' `start_index` - GR6-AI's own move
  job replaces jobs' resume point, so it remembers the job and step itself.
- The map picture (`robot_io.map_png`): north up, 6 m across, 1 m grid,
  boundary white (keep-out shaded), obstacle cells red, ground green, the
  failed step's path cyan, the robot's outline yellow.

## Hard limits (code, not instructions)

- Boundary: `data/boundary.json` - `keep_in` polygon and `keep_out`
  polygons (lat/lon, private). Every drive/back-up is checked: the robot
  centre stays 0.30 m inside (the first 0.30 m of a move may be closer, to
  get out of a tight spot). First boundary: the pool area, with the pool
  itself kept out.
- `max_actions_per_incident` (20), `max_incidents_per_job` (3 in 2 h),
  `daily_spend_limit_usd` (1.00) - checked before every call to Claude.
- A key Anthropic refuses stops the incident and shows red.

## Key, spend, credits

- The key: `/etc/gr6-ai.env` (`ANTHROPIC_API_KEY=...`, root, chmod 600),
  loaded by systemd's `EnvironmentFile`. Never in the repo or config.yaml.
- An ordinary key can't read its expiry, the spend or the balance (that
  needs an Admin key, which can manage the account - not on the robot). So:
  - expiry: `key_expires` in config (2027-06-01); amber 30 days before,
    red 7;
  - spend: each reply's token counts x `prices_usd_per_mtok` (cache writes
    1.25x, reads 0.1x), in `data/spend.jsonl`;
  - credits: top-ups typed in on the Account page (`data/credits.json`),
    minus spend since the first. Right only if nothing else uses the
    account.
  - key check: the Models API (free) at start, every 6 h, and on the
    button - also confirms the model takes images.

## Pages

- Live: on/off switch (remembered in `data/state.json`), state, key and
  expiry badges, today's spend; the current incident as it happens
  (reasoning summaries, tool calls, results, pictures, cost per turn);
  past incidents.
- Account: expiry, key check, spend, credits.
- Instructions: ROBOT.md and the site notes, view and edit. Each save
  keeps the previous version in `data/history/`. ROBOT.md edits on
  hassel stay there until committed.

## Data (`gr6-ai/data/`, private)

`incidents/<yymmdd_hhmmss>/` (events.jsonl, summary.json, the pictures
sent), `spend.jsonl`, `credits.json`, `state.json`, `boundary.json`,
`site-notes.md`, `history/`.

**Frames before the stop (2026-12-21, Ben):** when a real incident
starts, the recorder's frames from the last 4 s (5 Hz, about 20) are
copied into the incident's `before/` with `frames.json` (which recording,
the abort time, each frame's seconds-before). They're archived with the
incident for future obstacle-detector work. Claude doesn't get them
unless it asks: the `before_stop` tool returns 3 of them spread over the
window (offered only when frames were found). ROBOT.md now says: if the
camera doesn't show what stopped the robot, back up 0.5 m and look, or
use before_stop, before calling it a false detection (incident 155128
gave up calling a real box a false detection - the box was below the
camera's view at the stop).

The archive copy is allusers `gr6/gr6-ai/` (incidents + history),
updated when recordings are archived.

## First test (2026-12-20 15:10)

Look-only test during the pool sweep: Haiku 5.5 described the camera
frame (gravel, wall, hose reel, pot) and the map (boundary corner 0.7 m
south, robot 0.26 m inside it, obstacle cluster to the south-west)
correctly, called status once and finished. $0.00125.

## Next

- A real abort: drive at an obstacle with the stop on, let it recover.
- Replay saved incidents through Sonnet to compare judgement.
- Missions; planning.

## Find (added 2026-12-28)

`POST /api/find` (multipart: `reference` JPEG, `frame` JPEG or the live
camera, `name`): is the thing in the reference photo in the frame, and
where does it meet the ground? One Claude call, no tools, structured
output; brief `FIND.md`, code `finder.py`, model `find_model` (default
`model`), effort `find_effort` (default `effort`). Same ledger (tagged
"find") and daily limit. Each call is kept in `data/finds/<stamp>/`. Used
by the planner (planner/planner-prd.md "Claude's part").
