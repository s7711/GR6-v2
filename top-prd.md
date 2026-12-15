# Top-Level PRD: GR6-v2 Multi-Program Architecture

The GR6 robot is a two wheeled (plus casters) robot designed for watering
plants. It has a Raspberry Pi 4, an OXTS xNAV650, a pi camera, a
Raspberry Pi Pico (MicroPython, replacing the original Arduino), and
battery. The Pico has a motor controller (TB6612FNG driver), wheel
encoders, water pump, SH-04 ultra sonic sensors. The Raspberry Pi is
running Raspberry Pi OS.

This is the umbrella document for the overall architecture. Individual
services (vision, nav decode, path following, manager, etc.) each get their
own PRD in their own subfolder.

## Repository structure

One repo, one folder tree (monorepo) — not one repo per service. Reasons:
services are tightly coupled (shared IPC protocol, shared config schema,
versions that must move together), so ten repos would mean ten places to
keep the protocol in sync and a real risk of version-mismatch bugs (service
A updated, service B not).

Suggested top-level layout (adjust as needed):

```
gr6-v2/
  top-prd.md          <- this file
  ui-style.md         <- appearance/UI conventions shared by every service's web UI
  shared/             <- shared code: config loader, IPC helpers, seqlock class
                         (also shared/web/ — see ui-style.md)
  camera/
    camera-prd.md
    ...
  aruco/
    aruco-prd.md
    ...
  oxts-nav/
    oxts-nav-prd.md
    ...
  navigate/
    navigate-prd.md
    ...
  manager/
    prd.md
    ...
  config.yaml (or similar)  <- shared runtime config, see below
```

Only split a piece into its own repo if it becomes genuinely independent
(reusable elsewhere, different release cadence, different maintainer) —
nothing currently in scope meets that bar.

## Problem Statement

The robot control software currently runs as a single-threaded Python
program on a Raspberry Pi ("amundsen"), handling camera/ArUco processing,
nav data decoding (OXTS xNAV650), and path following in one process. This
leaves the Pi's other CPU cores unused, couples unrelated tasks together,
and makes debugging harder (a breakpoint anywhere pauses everything).

The plan is to split these responsibilities into independent programs
("services"), each with its own lifecycle, running concurrently on separate
cores, communicating over well-defined, deliberately simple interfaces.

## Solution

Each robot responsibility becomes its own independent Python program
(own PID, not a thread, not a `multiprocessing.Process` child), managed as
a systemd service, communicating over IPC interfaces chosen by data
size/rate. A shared config file is the single source of truth for
cross-service settings. A small custom manager app gives a single place to
see status and control services, without taking on Docker or a
general-purpose sysadmin tool.

## Architectural Decisions (apply to every service)

### Process model
- Each service is a separate OS process, started/stopped/restarted via a
  **systemd unit** (`robot-<service>.service`), not spawned as a child of
  any other program (including the manager — see manager PRD).
- Rejected alternatives: Docker (unneeded isolation/portability overhead for
  one Pi; shared-memory access across containers is awkward), `supervisord`
  (duplicates systemd on a systemd-based OS), `multiprocessing.Process`
  children of one parent (defeats the goal of independent lifecycle/
  debuggability).

### IPC, chosen per data shape
- **Large / high-rate data (camera frames):** `multiprocessing.shared_memory`
  — named POSIX shared segment, attached independently by each process.
  Near-zero-copy. Requires explicit synchronisation (lock or seqlock) since
  `shared_memory` gives no tearing protection itself.
- **High-rate structured data (nav data, ~200 fields, up to 100Hz):**
  pickled dict over a Unix domain socket is sufficient (~50–150µs overhead
  vs a 10ms budget at 100Hz). Optional future refinement: fixed-layout
  struct/msgpack in shared memory with a seqlock, for lower/more
  deterministic latency — not required to hit current targets.
- **Low-rate structured data (Pico telemetry, motor commands, ~10Hz):**
  pickled dict over Unix domain socket — overhead is negligible against a
  100ms budget.
- **Commands / mode changes:** Unix domain socket (ZeroMQ if pub/sub
  semantics become useful later).
- Any shared-memory structure needs synchronisation against torn reads:
  a `Lock`, or a seqlock (writer bumps a sequence counter before/after
  writing; reader retries on odd/changed sequence) for lock-free low-latency
  reads on the control-loop side.

### Shared configuration
- A single config file (format TBD — YAML/`.env`/similar) is the source of
  truth for: xNAV650 IP, each service's host/port (if it has a UI), shared
  memory segment names, socket paths. Every service reads this at startup;
  nothing is hardcoded locally. Schema itself is not fixed by this document —
  left for the implementing service (or the manager) to propose.

### Two machines (2026-12-12)
- **hassel** (Pi 5) joined **amundsen** (Pi 4) on the robot's ethernet
  switch, for the heavy compute: XFeat takes 69 ms a frame on hassel and
  278 ms on amundsen. Both run the same repo; config.yaml's `machines:`
  names them, and a service's `machine:` says where it runs (default the
  first machine). `shared/machines.py` has the rules: peer calls go to
  127.0.0.1 if this machine runs the service, else to the primary's wired
  address; browser links go to the primary.
- **What runs where:** the manager runs on both, each controlling its own
  machine's units and linking to the other's. oxts-nav runs on both: NCOM
  is broadcast, so each copy decodes it, which gives each machine its own
  nav feed and monotonic-to-GPS `timeOffset`. Only amundsen's copy is ever
  asked to command the xNAV (navigate calls its own machine's). vision-maps
  runs on hassel (installed on amundsen too, normally stopped). Everything
  that needs the camera, Pico or USB stays on amundsen.
- **Frames across machines:** shared memory doesn't cross machines, so the
  camera's `/ws/frames` sends JPEG (the recorder's size and quality - what
  the maps are built from) stamped with GPS time; the receiver converts
  back with its own `timeOffset` (`shared/frame_remote.py`). Measured
  frame age on arrival at hassel: 48-64 ms.
- **Power-off** on either manager arms the Pico's cut, asks the other
  machine's manager to shut down (`/shutdown`), then shuts itself down.
- **hassel's install differs:** Raspberry Pi OS Trixie (Python 3.13), so
  numpy 2 (no `numpy<2` pin - that's for picamera2, which hassel doesn't
  have), OpenCV pinned to amundsen's 4.11.0.86, and the OxTS gad-sdk built
  with its pybind11 submodule at v2.13.6. Vision's map origin comes from
  the first recording's frames.jsonl (`common.ned_origin`), so hassel
  needs a copy of that file.

### Debugging
- Any service can be stopped (`systemctl stop robot-<service>`) and run
  directly under the VS Code debugger instead, while the rest keep running
  normally — this is the expected, normal debug workflow, not a workaround.
- Debugging two connected services at once: run two independent debug
  sessions (e.g. via Remote-SSH, two windows or two launch configs into the
  same remote host) rather than needing lock-step cross-process debugging.
- Stale shared-memory segments left behind by a crashed or forcibly-stopped
  debug session should be handled by an unlink-if-stale check at each
  service's startup.

### Version control
- One git repo for the whole tree. `.gitignore` should exclude
  `__pycache__/`, local config containing real IPs/secrets, and logs.

## Suggested migration order

1. Nav decode (xNAV650 data handling) — done (`oxts-nav`).
2. Manager — done (`manager`), giving services status/control visibility
   as they came online.
3. Vision, split into two services: `camera` — done (capture, timing/
   exposure/gain metadata, shared-memory frame publishing, calibration) —
   then `aruco` (marker detection + GAD updates to the xNAV650, consuming
   the camera's frames) — in progress, see `aruco/aruco-prd.md`.
4. Motor control, split into `drive` (low-level: motor velocity, water
   pump, ultrasonics, encoder/PID telemetry, over USB serial to the
   motor-controller microcontroller) — done, see `drive/drive-prd.md`
   (the original Arduino+L298 board was replaced with a Raspberry Pi
   Pico + TB6612FNG driver in 2026-08, see the PRD's "Pico transition"
   section) — then `navigate` (waypoint/path-following) — done,
   **field-proven repeatedly**, including a real autonomous run
   (`Waterstablebed`, 29 points, 30.2m) completed end-to-end with no
   abort, watering a real bed — then `jobs` (sequencing multiple stops +
   pump actions) — **done, see `jobs/jobs-prd.md`**: the first genuinely
   new capability this project has needed (no GR6-v1 equivalent to port
   from), sequencing saved `navigate` paths with a save-time continuity
   check between consecutive paths — then `missions` (sequencing
   multiple `jobs` into a full watering round) — **done, see
   `missions/missions-prd.md`**, field-proven completing a full
   multi-job round end-to-end — then `safety` (obstacle-avoidance
   decisions, once the ultrasonics are trusted) built on top of it. This
   last one is the safety-critical piece — most confidence wanted before
   touching it, hence saved for last, still not started.
5. Network sharing (wifi -> ethernet internet sharing) — **done, see
   `network/network-prd.md`**. Originally identified while testing
   `aruco`/`oxts-nav` together: the xNAV650 sits on `eth0` (already
   given a static IP via NetworkManager) and needs internet access (for
   NTRIP corrections) shared from the Pi's wifi. Superseded the
   originally-planned hand-rolled iptables MASQUERADE+FORWARD script
   with NetworkManager's own `ipv4.method: shared` mechanism instead,
   once wifi improvements (item 7, brought forward to 2026-07-26) made
   building the `network` app itself the natural place to add this too
   — one mechanism for interface config, hotspot, internet sharing, and
   (added later) wifi scanning/signal-strength logging, rather than a
   separate service.
6. Wheelspeed GAD aiding — **done, see `wheelspeed/wheelspeed-prd.md`**,
   identified while surveying ArUco markers with `aruco`: position-only
   GAD from a stationary/known marker doesn't help the INS solution
   *between* good fixes, whereas wheelspeed aiding keeps drift much
   lower while driving through a GNSS-poor patch, making the fix at the
   next marker (or on return to good sky view) far more accurate. Was
   blocked on `drive` (item 4) publishing wheel velocity — unblocked
   once `drive` was done. Ported from GR6-v1's `gad_wheelspeed.py`; both
   `GadSpeed` and `GadVelocity` message types implemented,
   config-selectable, plus a live-togglable on/off switch (defaults off)
   and a log-only scale-factor estimator added later. Field-tested with
   real measured lever arms; currently disabled by default (see
   `wheelspeed-prd.md`) after real-surface testing found the wheel
   odometry carries a large surface-dependent bias, unsuitable for
   direct Kalman aiding without further work.
7. Wifi improvements — **done, see `network/network-prd.md`**, picked
   up 2026-07-26 once the external USB wifi adapter arrived and outdoor
   signal was still marginal ahead of real watering runs. Deliberately
   deferred until then, since `navigate`'s path-following is what
   surfaced real pain from it first (a jog/drive command arriving late
   after a wifi reconnect could make the robot behave unexpectedly for a
   moment — worse under Flask's own request handling than the
   hand-rolled websocket code GR6-v1 used, though every channel is
   affected to some degree). Approach ended up hardware-*and*-network
   (not hardware alone as first planned): the dual-band USB adapter
   handles day-to-day roaming between access points, the onboard wifi
   chip is dedicated to hotspot mode (for a tablet to connect directly
   at short range) *and* doubles as a trusted recovery fallback, and the
   `network` app's per-interface recovery/auto-revert mechanism is the
   software safety net that makes experimenting with any of this
   over-the-network survivable. A software mitigation for stale drive
   commands (timestamp browser-originated commands, reject anything too
   stale) was considered separately and stays parked — revisit only if
   the hardware/hotspot change doesn't fully fix the underlying pain.
8. Waterbutt valve control — **done, see `waterbutt/waterbutt-prd.md`**:
   a standalone service for the water butt's own ESP8266 pinch-valve
   controller (not part of the Pi's architecture, a separate
   microcontroller on the same wifi network), giving an operator a
   duration-based "Go"/"Stop" page, later extended with a GNSS-independent
   QC marker check and a tank-level estimate that gate `jobs`'/`missions`'
   own fill steps. `jobs` calls this service's `/go`/`/stop` rather than
   reimplement the valve timing.
9. `map-manager` — **done, see `map-manager/map-manager-prd.md`**, a
   garden-wide occupancy grid built from the ultrasonic sensors and live
   GNSS/INS pose, prompted by a recurring pain point: no way to plan a
   route back to the water butt other than retracing the outbound path.
   First slice only (the grid itself) — a path planner that actually
   reads it, and a human override-editing UI, are still to come.
10. `viewer` — **done, see `viewer/viewer-prd.md`**, a generic
    cross-app log browser/plotter that auto-discovers any service's
    `data/logs/` folder with no per-app registration, superseding
    `navigate`'s own hardcoded two-source log page.

Still to come: `safety` (item 4, above); camera/ArUco bore-sight
calibration (flagged in `aruco-prd.md` as the likely dominant error
source in marker position accuracy, never actually done); a route
planner built on `map-manager`'s grid.

## Out of Scope (at this level)

- Exact config file schema (per-service or shared) — left to implementation.
- Public/remote exposure of any service UI (assume LAN/Tailscale-only, no
  Cloudflare Tunnel implied).
- Migrating the separate Coolify-hosted apps (photo server, bargain
  scraper, energy dashboard) into this architecture — kept deliberately
  separate; different lifecycle and exposure needs.
- Future idea (not in scope yet): the manager fetching/installing/updating
  service code via git as part of its own duties.
- Future idea (not in scope yet): per-service config validation. The
  manager's config editor only checks that `config.yaml` is syntactically
  valid YAML (see `manager-prd.md`) — it has no idea whether, say, a
  `drive` PID constant or a `camera` frame rate is a *sane* value for
  that service, and centralising that knowledge in the manager feels
  wrong (it would need to know every other service's internals). Raised
  while designing `drive`'s tuning-constants config (see
  `drive/drive-prd.md`). A plausible future shape: each service exposes
  its own config-validation (a callback, or a `--check-config` CLI flag),
  called by whoever cares — the manager before saving, a service at its
  own startup, or a standalone script — rather than one central
  validator trying to know everything. Not needed until a service
  actually has config values worth getting wrong in a way syntax
  checking can't catch.
- Future idea (not in scope yet, not needed for this project, but worth
  trying out): an AI page-configurator — the user describes what they
  want on a page (in a chat-style UI) and an LLM (e.g. via the Claude
  SDK) generates the HTML/CSS/JS for it, saved to disk as a normal
  static page thereafter. Motivation: most vendor visualisation tools
  (OXTS's included) are rigid and rarely show exactly what a user wants;
  a describe-it-and-get-it page builder sidesteps that, and the
  read-only/telemetry-display pages in this project are a low-risk place
  to prove it out. Requires internet access to call the API at
  generation time — not a new constraint in practice, since the robot
  already needs internet for NTRIP corrections, which tolerates flaky
  connections. Applies generically across any service's web UI, not just
  nav/telemetry data — could plausibly grow into a shared library usable
  outside this project too, if it works out. All pages for now are built
  by hand (well: by Claude
  Code, at dev time, following `ui-style.md`), with zero runtime AI
  dependency — this future idea is a separate, later feature, not a
  prerequisite for anything currently planned.

## Further Notes

Existing project context: GR6-v1 robot (Raspberry Pi 4 "amundsen" +
Arduino), Python throughout, OXTS xNAV650 over Ethernet for navigation,
ArUco markers for GNSS-poor areas. Existing repo (pre-restructure):
https://github.com/s7711/GR6-v1
