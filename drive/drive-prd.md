# PRD: Motor / Drive Service (drive)

**Status: draft, for discussion — nothing built yet.**

## Problem Statement

The robot needs a service that talks to the motor-controller microcontroller
(currently an Arduino, moving to a Raspberry Pi Pico once the new PCB is
fitted) over serial: sending motor speed and water-pump commands, and
reading back encoder counts, ultrasonic ranges, and control-loop
diagnostics. Nothing in this repo does that yet — GR6-v1 had this logic
mixed into one process alongside path-following and everything else (see
Prior art). This service is the low-level "make the wheels/pump do what
I say, tell me what the sensors see" layer everything else (future
`navigate`, `jobs`, `safety`, and a future wheelspeed-GAD sender)
will be built on top of.

Explicitly not in scope here: path-following, waypoint navigation,
job scripting, obstacle-avoidance decisions, or sending wheelspeed
GAD updates to the xNAV650. Those are separate, later services that will
*consume* what `drive` publishes — see "Out of Scope" below and the
"Suggested migration order" in `top-prd.md`.

## Prior art (GR6-v1)

`/home/pi/share/python/GR6-v1/motors.py` — a `MotorController` class:
opens the serial port directly (`pyserial`, `/dev/ttyUSB0`, 115200 baud),
runs a background read thread parsing tagged telemetry lines into a
`motor_state` dict, and a `send(lm, rm, w)` method that writes an `SV`
and a `WP` command every call. Also supported raw passthrough of
tuning commands prefixed with `&` from the web UI straight to the
Arduino. Reused: the overall shape (background reader thread, a
`send()` that's called repeatedly rather than a fire-and-forget
command) and the wheel-geometry knowledge (see below). Not reused
as-is: it's tightly coupled into one big process with no clean
consumer interface for other code — this service replaces it with
something other services can actually subscribe to.

`/home/pi/share/python/GR6-v1/gad_wheelspeed.py` — a working prototype
of wheelspeed GAD aiding (per-wheel velocity, `oxts_sdk.GadVelocity`,
lever arm from IMU to each wheel via `HPR_ib`). Confirmed `GadVelocity`
worked; `GadSpeed` reportedly never did. This is valuable prior art for
the wheelspeed-GAD service logged in `top-prd.md`, but it isn't part of
`drive` — it's a future consumer of `drive`'s telemetry, same
relationship `aruco` has to `oxts-nav`'s nav feed.

`/home/pi/share/python/GR6-v1/static/drive.html` — a manual-drive page:
camera feed with a joystick overlay, plus a table of live telemetry.
Good prior art for `drive`'s own live/jog page.

Wheel geometry, from `motors.py`'s own comments (empirical, not
precisely measured): roughly 250 encoder counts/metre, and a commanded
speed of 100 (firmware units) gives roughly 160 counts/s ≈ 0.6 m/s. Both
numbers are "about" — worth re-measuring once the real robot is
running, not trusting blindly.

## Firmware interface (from `drive/firmware/GR6_motor.ino`, v260720#1)

This is the direct contract with the microcontroller — documented here
because everything else in this service is built on top of it, same
way `oxts-nav-prd.md` documents the xNAV650's own command set.

**Commands (Pi → microcontroller), ASCII, newline-terminated, two
space-separated integers unless noted:**

| Command | Meaning |
|---|---|
| `SV <left> <right>` | Target velocity per wheel, encoder counts/s, clamped to ±200 by firmware. `SV 0 0` specifically disables the control loop (coasts to a stop) rather than commanding zero via the PID loop. |
| `WP <0\|1>` | Water pump on/off. |
| `Kp/Ki/Kd/Kf/Ka/Kb/Db/Mi/Mj/Id/Am <left> <right>` | PID/filter tuning constants — see firmware comments for meaning of each. **No validation in firmware** ("No checks! Take good care") — sending garbage here can make the robot lurch. |

**Built-in safety already in the firmware, not something `drive` needs
to (re)implement:** if no `SV` command arrives within 500ms, the
firmware zeroes both target velocities and disables the control loop.
Independently, if no `WP` command arrives within 2000ms, the pump is
turned off. This is the one dead-man's switch in the system — `drive`
forwards commands as they arrive and does **not** add a second timeout
layer of its own (see "Control arbitration" below): if a caller wants a
speed held for longer than 500ms, that caller (not `drive`) is
responsible for re-sending it. `navigate` runs its control loop at
10Hz, so this is a non-issue there; the web jog page handles it
client-side (see below).

**Motor timeout shortened from 2000ms to 500ms (firmware 261129#1,
2026-11-29).** When the USB wifi dongle's driver fails, drive's serial
writes to the Pico stall for about a second (they share the Pi 4's one
USB hub; see oxts-nav/GNSS-EMI-problems.md, "The control-loop stalls,
explained"). With a 2 s timeout the Pico kept running the last command
through the stall, and in a tight turn that overshot the heading enough
to abort the job (4 Nov twice, 29 Nov once). At 500ms the robot stops
instead and carries on when commands resume. The jog pages' repeat went
from 300ms to 150ms to stay well inside it. The pump keeps 2000ms. `drive`
also opens the serial port with a write timeout, so a stalled write
raises instead of hanging the request thread.

Tested so far on the stand only: one 0.1 m/s command and nothing after
it, and the wheels stopped by themselves about 0.6 s later. It hasn't
been through a real USB stall yet. The dongle didn't fail during the
grass loops on the afternoon of 2026-11-29; its only failure that day
after the fix was at 17:52, with the robot indoors and idle. (Commit
33621d2's message reads as if those loops tested it. They didn't.)
To check after the next real stall: navigate should log no "Control
loop stalled", drive should log "Serial write to the Pico stalled",
and the robot should pause instead of overshooting.

**Stall cutoff (Pico firmware 261128+, after the 2026-11-05 driver
burn-out):** if either motor is driven at PWM ≥ 60 (of 255) and its
encoder moves fewer than 2 counts in 1.5 s (500 ms before firmware
261210#1: that tripped on ordinary starts on gravel), the firmware coasts *both*
motors, disables the control loop and latches a fault (`SF` telemetry).
While latched, nonzero `SV` commands are ignored; the next `SV 0 0` (or
the 500 ms command timeout) clears it. Both motors, not just the jammed
one, so the robot doesn't pivot round a stuck wheel. The motor drivers
are now two DRV8871s (hardware current limit ~2 A each) - see
`firmware/pico/main.py`'s `MOTOR_DRIVER`.
navigate watches the `SF` flag in drive's feed and aborts its run straight
away with "stall cutoff: ... jammed" (2026-11-30, see navigate-prd.md).

**Breakaway boost (firmware 261211#2):** with Ki 1.5 a wheel held by a
stone only reached about PWM 120 before the stall cutoff tripped. Now,
if a wheel has a nonzero set speed but has moved fewer than 2 counts for
300 ms, the firmware adds an extra +25 PWM per 100 ms tick (in the
direction of travel) on top of the PID output, up to MotorMax (250):
full power within about 1.3 s of it stopping (sooner, as the PID output
already counts towards it). The boost halves each tick the
wheel moves again, and resets to 0 on any stop, sign change or stall
cutoff. It does not change the cutoff timing (still 1.5 s at PWM ≥ 60),
so a wheel that really is jammed still gets cut. Telemetry `BO <left>
<right>` reports it. Ben's hand test: full PWM from about 0.1 s after
the hold, and noticeably stronger than before, though not strong.

**Telemetry (microcontroller → Pi), one line per update, cycled
round-robin roughly every 10ms:**

| Tag | Meaning |
|---|---|
| `EN <left> <right>` | Raw encoder position (counts), monotonically increasing/decreasing. |
| `SV <left> <right>` | Current (ramped) set velocity, ×100 int-encoded. |
| `FV <left> <right>` | Filtered measured velocity, ×100 int-encoded. Published telemetry also gets an `FV_timestamp` (`time.monotonic()` when this specific line was read, not a firmware field) — added for `wheelspeed`'s GAD timing, see `wheelspeed/wheelspeed-prd.md`'s "Update rate / timing". |
| `ER <left> <right>` | Velocity error (set − filtered). |
| `EI <left> <right>` | PID integral term. |
| `ED <left> <right>` | PID derivative term. |
| `MO <left> <right>` | Raw motor PWM output. |
| `BO <left> <right>` | Breakaway boost currently added to the PWM (firmware 261211#2+), see above. |
| `WP <0\|1>` | Current pump state. |
| `GO <n>` | Control-loop ramp state (0 = disabled). |
| `SF <left> <right>` | Stall cutoff latched (1) per side (Pico firmware 261128+). Sent when it trips, every telemetry cycle while set, and once as `SF 0 0` when a stop clears it. |
| `U0`…`U4 <mm>` | Ultrasonic range per sensor, mm; `-1` means no echo/out of range. |
| `Kp`/`Ki`/.../`Version` | Echo of current tuning constants and firmware version string, for confirming what's actually running. |

Note: GR6-v1's `motors.py` expected a tag `EA` for the filtered
derivative-error term; the current firmware actually sends `ED`. Not
carrying that mismatch forward — just flagging it as a real discrepancy
between the old Python and the firmware version it was apparently
written against.

## Solution: architecture / data flow

- `drive` owns the serial connection to the microcontroller over
  **USB** (`/dev/ttyUSB0` or similar) — one process, one port, same
  pattern as every other service owning its one piece of hardware. Note
  this is USB, not the Pi's own UART header — that header exists but
  isn't used by anything in this project.
- A background thread continuously reads and parses telemetry lines
  into current state (mirrors `oxts-nav`'s `ncomrx_thread` / `aruco`'s
  detection loop shape: a reader thread feeding shared state, a Flask
  app serving it).
- Commands (`SV`/`WP`) are forwarded to the serial link as soon as
  `drive` receives them — no server-side resend/keep-alive thread (see
  "Control arbitration" below for why, and for what happens instead).
- Web UI, four pages: a live/jog page (joystick or arrow buttons, live
  telemetry table — echoing GR6-v1's `drive.html`), a Tuning page for
  the PID constants plus live scrolling graphs of the control loop
  (Set velocity / Filtered velocity / Error / Integrated error /
  Differential error / Motor output, per wheel — reproduces GR6-v1's
  `motors.html` chart, ported to uPlot per `ui-style.md` rather than
  Chart.js), an Ultrasonics page (the robot-outline sensor diagram
  `ui-style.md` already specifies — colour via success/warning/danger
  thresholds, built here first since `drive` is the only current
  consumer; promote to `shared/` if a second service ever needs it,
  same pattern as `ncom-strings.js`), and a read-only Config page
  (mirrors `camera`'s Config page).
- Cross-service consumption: future services (`navigate`, a
  wheelspeed-GAD sender, `safety`) will need this telemetry without
  re-parsing serial themselves — a Unix domain socket feed,
  `drive_feed`, same shape as `oxts-nav`'s `nav_feed.py` (a small
  pub-style socket publishing the current state dict at a fixed rate).
  See "Feed naming" below for why it's one feed, not split by sensor
  vs. actuator.

## Implementation Decisions

### Units: `drive`'s external interface is m/s, not raw encoder counts
Firmware speaks in encoder counts/s (an implementation detail of *this*
motor/encoder pair). Everything above `drive` — the jog UI, and later
`navigate`/wheelspeed-GAD — should think in real-world units (m/s).
Proposed: `drive` holds a `counts_per_metre` config constant (start from
GR6-v1's ~250, re-measure on the real robot) and converts at the
boundary — commands accepted in m/s, telemetry published in m/s (and
metres, for encoder position), raw firmware units are `drive`'s private
concern. This also means the ~250 constant only has to be measured once
and lives in one place, not copy-pasted into every future consumer.
This is most critical for the future wheelspeed-GAD sender — a bad
`counts_per_metre` there produces a confidently-wrong aiding update, so
when that goes wrong, `drive`'s config is exactly where to look first
(see "Config additions" below).

### Control arbitration: last-command-wins, with a human hold timer
No lock that can *block* a human from taking over — the moment someone
needs manual control is often exactly when something (e.g. `navigate`)
is going wrong, so an override that has to wait or be granted is the
wrong shape for what's ultimately a safety mechanism. Instead:
- Two distinct command endpoints/paths — one for manual/human input
  (the jog page), one for automatic callers (`navigate`, `jobs`
  later). `drive` trusts *which endpoint* was called to know the
  source, rather than trusting a caller-supplied "I'm human" claim.
- Any command via the manual endpoint immediately takes control **and
  holds it for a fixed window (proposed 500ms)** — commands arriving
  via the automatic endpoint during that window are rejected/ignored,
  not merely raced against. 500ms is chosen against two known cadences:
  the jog page's own client-side repeat (see below, ~150ms while
  held — comfortably inside one 500ms window even if a single repeat
  is delayed) and `navigate`'s expected 10Hz control loop (~100ms —
  so up to 5 of its attempts get quietly rejected during one human hold,
  which is fine, it just tries again next cycle). Once 500ms passes
  with no further manual command, control reverts to plain
  last-command-wins and whichever caller sends next is obeyed
  immediately — no explicit "release" action needed, releasing the
  joystick is enough.
- `drive` publishes who's currently "in control" (and until when) in
  `drive_feed`, so `navigate`/`jobs` can notice they've been
  overridden and back off gracefully (e.g. pause and show "overridden
  by manual control" in their own UI) rather than silently spamming
  rejected commands — a nice-to-have for those future services, not a
  correctness requirement of `drive` itself.
- The web jog page runs its own client-side repeat timer (~150ms,
  while the mouse/finger is down) sending the current stick position —
  this lives entirely in the page's JS, not in `drive` itself, keeping
  with "callers implement their own keep-alive, `drive` doesn't guess
  at policy for them."

### Feed naming: one `drive_feed`, not split by sensor vs. actuator
Motors, encoders, pump, and ultrasonics are all wired to the same
microcontroller and read over the same serial link — whichever service
owns that port owns all of it, splitting ultrasonics into a separate
process would just mean two processes fighting over one port, or one
relaying to the other for no real gain today. The service stays named
`drive` and the feed is just called `drive_feed`, same as `oxts-nav`'s
feed is called `nav_feed` even though it carries far more than one
narrow "nav" concept — the name identifies *whose* feed it is, not an
exhaustive contents list. Revisit only if a genuinely separate sensor
gets its own dedicated hardware later.

### `drive` does not reimplement velocity control
The firmware already has a tuned PID loop per wheel (see the version
history in the `.ino` file — this has clearly been tuned iteratively).
`drive` forwards target velocities and reads back what actually
happened; it doesn't second-guess or replace that loop. Tuning-constant
changes are exposed (see below) but that's adjusting the existing loop,
not building a new one.

### Tuning constants: config-driven, pushed at `drive`'s own startup
No server-side range validation — neither of us currently knows what a
"sane" bound for e.g. `Kp` actually is, so validation here would be
false confidence, not real safety. Instead: `config.yaml` may optionally
hold the settled-on tuning constants for `drive`; right after `drive`
opens the serial port at its own startup, it pushes any configured
values to the microcontroller. This conveniently covers both restart
cases in one code path — classic Arduino boards reset on serial-port-
open (DTR toggle), so opening the port from a fresh `drive` process
tends to coincide with the microcontroller resetting to its own
hard-coded firmware defaults, which `drive` then immediately overwrites
with the configured values. The first command after the port opens is
sometimes lost (seen twice on 2026-12-11, cause unknown), so for 30 s
after startup drive compares the echoed values with config every 3 s
and sends again any that don't match. The live tuning page (raw passthrough,
same as GR6-v1's `&`-prefixed commands) stays for active tuning work;
the config file is what makes a good set of values durable across
restarts/reflashes rather than lost the moment someone else fiddles
with the live page.

**Measuring a change: `drive/step_test.py`** (2026-12-11). Drives a
fixed pattern of wheel-speed steps (0.1 / 0.2 / 0.1 / 0 m/s forwards,
the same backwards, then a turn in place each way: about 1.2 m of
clear ground), optionally with gains set live (`--set Kf=1.8`), puts
the original gains back afterwards, and reports each step's lag behind
the Am ramp, overshoot and steady-state error from the drive log. It
saves a JSON and a plot in `drive/data/step_tests/`. It drives
open-loop (no path, no steering), so it refuses to start while
navigate, a job or a mission is running. Run it on smooth ground:
gravel scatters wheel speed by about 0.04 m/s.

First use, swept concrete, 2026-12-11: the firmware defaults (Kf 0,
Ki 3, Id 0.97) left the wheels 12 % slow on average (31 % at 0.2 m/s).
The leaky integrator settles where its output balances the error, so
it can't remove a steady error. Kf 2.0 removed the error but gave
about 50 % overshoot when a wheel started from rest. Kf 1.8 with
Ki 1.5 gave about ±5 % with no bias and about 25 % overshoot from rest.
On the "Stables figure8" path the full run went from 35.0 s to 28.7 s
and path rms from 4.8 to 4.2 cm. Those two values are in config.yaml;
Kp, Id, Am and Kb are unchanged. A wheel-speed ripple of about
±0.02 m/s was the same with every set of gains, so it is not the
controller.

### Ultrasonics: telemetry only, not acted on, for now
Per your plan (map first, then assess ultrasonic consistency against
it, then build `safety`), `drive` just publishes the five raw ranges
(and the `-1`/no-echo case as a distinct value, not silently dropped) —
it does not stop or slow the motors based on them. That decision
belongs to the future `safety` service once the sensors are actually
trusted.

### Pump control: simple on/off, exposed alongside drive commands
No timed/volume-based dosing logic here — that's a `jobs`-layer
concern later. `drive` just exposes on/off and reports current state,
same as the firmware does.

### Firmware version check: log + UI banner, no new alerting system
`drive` reads the `Version` telemetry line at startup and compares
against `expected_firmware_version` in config. On mismatch: log a
warning (via normal Python logging, which lands in the systemd journal
— exactly what the manager's Journal viewer, `manager/manual.md`, is
for) and show a small banner on `drive`'s own Home page ("firmware
version mismatch: expected X, got Y"). Does not refuse to start — a
silent mismatch after re-flashing (or once the Pico swap happens) would
be a nasty thing to debug blind, but an unusable service over a version
string mismatch would be worse. No new alerting infrastructure needed;
this reuses what's already there.

### Pico transition
Keep the serial-protocol parsing isolated from the rest of the service
(one module, not spread through `app.py`) so that when the Pico
firmware arrives — with its different feature set (battery voltage,
on/off control) — swapping it in doesn't mean restructuring the whole
service, just extending/replacing the protocol module and adding new
telemetry fields.

## Config additions (shared config file) — proposed, not yet written

```yaml
drive:
  unit: robot-drive.service
  host: 0.0.0.0
  port: 8005
  web_ui: true
  serial_port: /dev/ttyUSB0       # re-check once Pico is fitted — likely /dev/ttyACM0 or similar
  baud: 115200
  counts_per_metre: 250            # from GR6-v1, needs re-measuring on the real robot — the wheelspeed-GAD sender will depend on this being right
  human_control_hold_ms: 500       # how long a manual jog command locks out automatic callers (navigate/jobs)
  expected_firmware_version: "260720#1.GR6"
  tuning:                          # optional — pushed to the microcontroller right after drive opens the serial port
    Kp: [1.0, 1.0]                 # [left, right], matches firmware's per-wheel constants
    Ki: [3.0, 3.0]
    # ... Kd/Kf/Ka/Kb/Db/Mi/Mj/Id/Am as needed — omit any not being overridden from firmware's own defaults
```

## Real bugs found via testing

- **Encoder position wraparound (firmware bug)** — `EN` telemetry went
  through `sendFloat()`, which multiplies by 100 and truncates to a
  16-bit `int` for transjob. Fine for velocities (small values,
  never overflow), but silently wraps encoder position after only ~327
  counts of travel (about 1.3m at ~250 counts/metre) — even though
  firmware's own internal `long LM_position`/`RM_position` never
  wrapped, only the transmitted value did. Found via real hardware
  testing: the robot visibly travelled several metres while the
  reported position told a much smaller/wrapping story. Fixed by adding
  a dedicated `sendLong()` (no scaling, no truncation) for `EN`
  specifically — see the firmware's own version history. Velocity
  (`FV`) was never affected — it's computed firmware-side from the real
  unwrapped position, independently transmitted.
- **Reported speed not matching real-world travel** — a *different*
  issue from the above, still open: `counts_per_metre` (currently
  `250`) is carried over from GR6-v1's own rough, never-precisely-
  measured guess (see Prior art). Once the position-wraparound fix
  above is uploaded, re-measure this properly on the real robot (drive
  a known distance, compare against `LM_position_m`/`RM_position_m`)
  rather than trusting the inherited value.
- **Home page id mismatches** — `home.html` originally referenced the
  firmware's raw wire tags (`GO`, `U0`–`U4`) for element ids, but
  `protocol.py` translates those into friendlier field names
  (`ctrl_enabled`, `ultrasonic_0_mm`, etc.) before the page ever sees
  them, so the lookups silently never matched and those rows stayed
  blank. Fixed by correcting the ids to match the actual published
  field names.
- **Firmware-version banner got stuck** — the original startup check
  waited a fixed 2s for a `Version` telemetry line and froze whatever
  it saw (or didn't) as the permanent answer. But `Version` is only one
  of ~12 tags cycled round-robin, taking ~1.8s to come back round —
  close enough to the 2s window that it sometimes lost the race,
  leaving the Home page banner stuck reporting "no version received"
  forever even after a real version had since arrived. Fixed by
  computing the banner live from current state on every read instead
  (see `app.py`'s `_firmware_status`), with a separate non-blocking
  background log-only check purely for a startup warning.
- **Jog page flooding the systemd journal** — the joystick was POSTing
  a command on every raw `pointermove` event (which can fire dozens of
  times a second while dragging), not just the intended 300ms repeat —
  found when real usage made the journal grow alarmingly fast. Fixed by
  having `pointermove` only update the on-screen thumb (cheap, client-
  only); the 300ms repeat timer is now the sole thing that actually
  sends a command. Also dropped Flask/Werkzeug's per-request access log
  to `WARNING` as a second layer of defence, so routine 200s never hit
  the journal regardless of request rate — our own `logging.warning()`
  calls still come through.

## Testing Decisions

- Protocol parsing (telemetry lines → state dict, state → command
  strings) unit-tested against captured/synthetic serial lines — no
  real hardware needed, same approach as `aruco`'s coordinate-math
  tests.
- Control-arbitration logic (manual hold timer, rejection of automatic
  commands during the hold window, reversion to last-command-wins once
  it lapses) tested against a fake serial object (a `Serial`-shaped
  stub) with a fake clock, rather than real `time.sleep()` — the 500ms
  window shouldn't make the test suite slow.
- Real hardware needed to validate: actual motor response, encoder
  counts-per-metre, ultrasonic sensor behaviour, and the joystick UI
  end-to-end — can't be faked meaningfully.

## Debug logging (added 2026-08-31)

`data/logs/yymmdd_hhmmss.jsonl`, one retained file per burst of motor
activity — same convention as navigate/jobs/missions/waterbutt, and
readable by `viewer` (see viewer-prd.md) without either service knowing
about the other. Self-triggered off drive's own state (`_is_active` in
app.py checks whether any of `LM_setvel_mps`/`RM_setvel_mps`/
`LM_vel_filt_mps`/`RM_vel_filt_mps` exceeds `LOG_ACTIVE_EPS_MPS`), not an
external "start logging" signal from navigate/jobs — deliberately kept
this way rather than build a cross-service coordination mechanism for
what turned out to be a small need (see viewer-prd.md's "Not yet built"
— the "global communication bus" idea is real but bigger than this).
`_log_loop` runs as its own background thread at `LOG_HZ` (10Hz, not
tied to `drive_feed_hz` — that Hz is for other services' live
consumers, this one's for debug resolution), opens a fresh file the
moment the robot goes active, and keeps appending through
`LOG_IDLE_TAIL_S` (3s) of quiet afterwards — long enough to see the
PID's own stop/brake settle — before closing. This means a manual jog
or a `turn` produces its own small file alongside full navigate-run-
triggered ones; distinguishing them is left to `viewer`'s line-count
column rather than trying to suppress "uninteresting" ones here.
`log_retention_days` (config) sweeps old files at startup, same
pattern/value (2) as every other service's own logs.

Prompted directly by the commanded-vs-measured wheel speed gap found
2026-08-30 (see counts_per_metre's own history in config.yaml.example)
— there was no way to see drive's own PID telemetry (`SV`/`FV`/`ER`
etc., already sent by the firmware every cycle) plotted against
navigate's commanded speed without it.

## Battery voltage and power-off (added 2026-09-01)

`gr6_pins.py` already had a battery-voltage ADC divider and a
`read_vbatt()` helper wired up but unused — firmware now reads it and
sends `BV <volts*100>` (single value, not a L/R pair — see
`send_telemetry()`'s `whichControlUpdate == 13` alongside `Version`,
same slow, low-priority cadence). `protocol.py` parses it to
`battery_voltage_v`; `_snapshot()` also passes through
`config.yaml`'s `battery_low_voltage_v` alongside the reading, so the
shared header's battery badge (any service's page, not just drive's
own — see `shared/web/static/sysstatus.js`) can colour itself red/green
without needing its own copy of drive's config. Unfiltered for now —
worth a slow (~60s) filter later if the raw ADC reading turns out
noisy in practice, not done pre-emptively.

`battery_power_off_voltage_v` also exists in config but nothing reads
it yet — a placeholder for a future automatic forced cutoff, not
wired to anything.

Power cutoff itself reuses `PWR_12V_EN` (`gr6_pins.py`) - previously
only ever driven high once at boot to latch the 12V rail on after the
physical wake button is released. A new `P_OFF <seconds>` firmware
command (`drive/protocol.py`'s `encode_power_off`, `drive/app.py`'s
`POST /power-off`) arms a delayed `pwr_en.value(0)`, cutting that same
rail — the same pin doubles as both "keep power on" and "cut power",
just driven the opposite way. No cancel command exists once armed - by
design, the only intended caller (`manager`'s power-off button, see
manager-prd.md) is expected to already be committed to a real Pi
shutdown by the time it sends this, so there's no case yet where
changing its mind matters. The delay exists purely to give the Pi's own
clean OS shutdown a runway before the hard cutoff happens regardless of
whether that shutdown actually finished.

**Power log on the Pico (firmware 261128#2, 2026-11-28).** "Power off
robot" failed to cut power twice on 2026-11-28, and the evidence went
with each reboot: the Pi's journal isn't kept across boots, and the Pico
kept nothing. So `main.py` now appends one line to `powerlog.txt` in the
Pico's own flash for each boot (with `machine.reset_cause()`), each
`P_OFF` armed, the cut firing, and any exception that stops `main()`.
It rotates to `powerlog.txt.old` past 4 kB. Reading it is
`mpremote connect /dev/ttyACM0 resume exec "print(open('powerlog.txt').read())"`
with drive stopped. `resume` skips mpremote's soft reset, which matters
because **any Pico reset briefly drops `PWR_12V_EN` and can cut the
robot's power** (it did on 2026-11-28 while flashing). Even so, the
read interrupts the firmware's main loop, and
`mpremote ... resume exec "main()"` (kill mpremote after a few seconds)
restarts it without a reset.

The log settled it: in both failures the Pico never received `P_OFF`.
The first time drive wasn't running. The second time the manager may
not have been running either, with a leftover browser page posting to
nothing. The firmware, drive and the latch were all fine. The manager
now refuses to shut down if it can't arm the cutoff, and the button
reports that failure (see manager-prd.md), and since 2026-11-28 the
manager starts on boot.

## Out of Scope (v1 of this service)

- Path-following / waypoint navigation — future `navigate` service.
- Job sequencing / scripting — future `jobs` service.
- Obstacle-avoidance decisions from ultrasonic (or any future vision)
  data — future `safety` service; `drive` only publishes raw sensor
  values.
- Sending wheelspeed GAD updates to the xNAV650 — logged as its own
  future item in `top-prd.md`; needs `drive`'s encoder telemetry to
  exist first, but the GAD-sending itself is a separate consumer
  service, not part of `drive`.
- Pico-specific features (battery voltage, on/off control) — added
  once the new PCB is fitted and its firmware exists; today's scope is
  the current Arduino firmware only.
- Any change to the firmware's own PID tuning algorithm.
