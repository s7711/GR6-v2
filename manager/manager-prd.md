# PRD: Manager Service

See `../top-prd.md` for overall architecture decisions (process model, IPC,
shared config, systemd, version control) — this document only covers the
manager app itself and assumes those decisions as given.

## Problem Statement

With each robot responsibility split into an independent systemd-managed
service, the user needs a simple way to see which services are running and
to start/stop/restart them and reach each one's own web UI — without
remembering hostnames/ports/systemctl commands, and without adopting a
general-purpose tool (e.g. Cockpit) that manages everything on the box
rather than just these services.

## Solution

A small Flask web app with two pages:

- **Home page** — an Android-homescreen-style icon grid, one icon-link per
  `robot-*` service that has a web UI, taking the user straight to that
  service's own page. Lightweight status (e.g. a colour/badge on the icon)
  may be layered on, but the primary job of this page is fast navigation,
  not detail.
- **Services page** — a detailed table: one row per `robot-*` service, with
  status (running/stopped/failed), start/stop/restart controls, and
  resource usage (CPU/memory). This is where the operator goes to actually
  manage services, as opposed to just jumping to one.
- **Config page** — a plain text editor for the shared `config.yaml`.
  One file, one source of truth (per `top-prd.md`), so one editor here
  beats every service growing its own config-editing UI.

The manager controls services via `systemctl` only — it never spawns or
owns service processes directly. Runs on a normal high port (not 80); no
requirement to bind a privileged port.

## User Stories

1. As the robot operator, I want a home page of icon-links to each service's web UI, so that I can jump straight to any service without remembering hostnames/ports.
2. As the robot operator, I want a services page listing all robot services with whether each is running, so that I can tell at a glance if something has crashed or hasn't started.
3. As the robot operator, I want to start, stop, and restart any individual service from the services page, so that I don't need to SSH in and remember `systemctl` commands.
4. As the robot operator, I want the manager to keep working even if a service is crashed or misbehaving, so that one broken service doesn't take down my ability to see/control the others.
5. As the robot operator, I want the manager itself to be able to crash, restart, or be redeployed without affecting whether the robot's actual control services are running, so that the manager is never a single point of failure.
6. As a developer, I want status checks to be lightweight and near-real-time (e.g. via websocket push), so that the manager reflects reality within a second or two without hammering `systemctl`.
7. As the robot operator, I want the manager scoped only to robot-related services (`robot-*`), so that it doesn't expose or risk affecting unrelated system services.
8. As a developer, I want the manager to run with minimum privilege (not root, not blanket sudo), so that a bug in the manager can't affect the wider system.

## Implementation Decisions

- **UI model:** two pages, see Solution above — a home icon-grid for
  navigation, and a services table for status/control/detail. Both are
  driven by the same underlying service list; the table additionally needs
  status (running / stopped / failed — systemd already distinguishes
  stopped from failed, worth surfacing that distinction rather than
  collapsing to a boolean) and CPU/memory usage per service.
- **Home page icons:** each service's folder may provide an icon named
  `icon.<ext>` (e.g. `icon.svg` or `icon.png`) at a conventional path
  within its folder. Lookup is format-agnostic — the manager looks for
  any supported extension rather than assuming one, so a hand-coded SVG
  placeholder today can be swapped for a nicer bitmap icon later (e.g.
  AI-generated) just by replacing the file, no code change needed. A
  service without any icon file gets a blank box/circle placeholder rather than
  failing to render — icon presence is expected, not required, to avoid
  the whole home page breaking because one service forgot an icon.
- **Resource usage:** CPU/memory per service for the services-page table —
  source TBD (e.g. `systemctl show <unit> -p CPUUsageNSec,MemoryCurrent`,
  or reading `/proc` for the unit's main PID). Needs a decision on
  polling cost vs freshness, same as status retrieval below.
- **Status retrieval:** `systemctl is-active <unit>` (or `systemctl
  list-units` parsed once for all `robot-*` units), polled server-side and
  pushed to the browser over a websocket for near-live updates — reuses the
  websocket approach already used for robot telemetry.
- **Start/stop/restart:** shells out to `systemctl start/stop/restart
  <unit>`. Must not use `subprocess.Popen` or similar to run services
  directly — see top-prd.md for why (lifecycle coupling, blast radius).
- **Journal viewer:** a per-service page (`/services/<name>/journal`)
  showing the last 200 lines of `journalctl -u <unit> --no-pager`. Not
  managed/cleared from here — `journald`'s own retention/rotation
  (`/etc/systemd/journald.conf`) handles that at the OS level,
  independent of any one unit, so there's deliberately no "clear log"
  button. `pi` can read the journal without `sudo` (member of the `adm`
  group on this Raspberry Pi OS install) — worth re-checking group
  membership on a fresh machine if this ever stops working.
- **Restart policy convention:** the manager's own unit runs
  `Restart=on-failure` (systemd is the manager's supervisor, so it can
  restart itself without needing to manage its own process — see
  top-prd.md's process model). Every other service's unit runs
  `Restart=no` — a crashed service stays visibly stopped/failed in the
  services table until an operator restarts it by hand, rather than
  silently crash-looping. **No unit is `systemctl enable`d** (start-at-
  boot) at this stage of the project — everything is started manually,
  by design, while still under active development; a per-service
  "enabled" toggle calling `enable`/`disable` is a plausible future
  addition once unattended startup is actually wanted (see
  `manager/manual.md` for the current one-time install steps and
  day-to-day startup command).
- **Privilege:** scoped `sudoers` rule permitting the manager's user to run
  `systemctl {start,stop,restart} robot-*` without a password; nothing
  broader. Do not run the Flask app as root. Runs on a normal (non-
  privileged) port — no port-80 requirement, so no need for `setcap`,
  a reverse proxy, or socket activation to get there.
- **Service list & web-UI ports source:** built from the shared config file
  (service name → host/port), not a separately maintained hardcoded list,
  and not passed to child services at process-start time by the manager —
  the manager never starts child processes (systemd does, independently;
  see Process model in top-prd.md), so there is no such hand-off moment.
  Each service reads its own host/port for its web UI from the same shared
  config file at its own startup (per top-prd.md's "Shared configuration"
  decision); the manager reads the same file to know where to link/poll.
  This keeps the mapping in one place instead of two.
- **Config editor:** plain textarea showing the raw `config.yaml`
  contents, a Save button, nothing fancier (no per-field form, no schema
  UI) — this is a first cut, not a config management product.
  - **Validate before writing:** parse the submitted text as YAML before
    saving; reject (with an error shown to the user) rather than writing
    something that breaks every service's config load on next restart.
  - **Back up before overwrite:** copy the existing `config.yaml` to a
    timestamped backup (same pattern as GR6-v1's xNAV config backups)
    before writing the new version, so a bad edit is recoverable.
  - **No live reload:** services read config at startup only (per
    top-prd.md's "Shared configuration" decision) — saving here does not
    affect already-running services. The page should say so explicitly,
    so the operator knows to restart affected services from the
    Services page afterwards.
- Explicitly out of scope for the manager: general system administration
  (networking, users, storage, non-robot services).
- **Shared header status badges** (fulfils `ui-style.md`'s originally-
  specified but previously-unbuilt "header bar shows wifi/battery/
  status at a glance"): `shared/sysstats.py` reads host-level brown-out
  (`vcgencmd get_throttled`, tracked as *age since last event* rather
  than the firmware's own sticky-forever bit — see below), wifi signal
  (`/proc/net/wireless`, bucketed to 1-5 bars, not dBm), and CPU% (a
  `/proc/stat` delta between polls). The manager is the single reader —
  every other service's header watches it cross-port via a `/ws/system`
  websocket and the existing `connectWsUrl` mechanism (the same one
  aruco's Map page already used to read oxts-nav's `/ws/nav` directly),
  deliberately not a `fetch`+CORS mechanism, to avoid adding a second
  cross-port pattern for one feature.
  - **Wifi badge access point ("Wifi(K)")** (added 2026-12-10, to see
    roaming between access points): the first letter of the associated
    AP's name from `config.yaml`'s `network.bssid_names`, "?" if its
    BSSID isn't listed, nothing if not associated; the full name (or raw
    BSSID) in the tooltip. Read by `sysstats.read_wifi_ap` with
    `iw dev <dev> link` on the same interface the signal comes from.
  - **Brown-out badge ("Vs")**: colour-only (red <20s since last event,
    amber <60s, green otherwise), age tracked in `sysstats.py` itself
    since `vcgencmd`'s own "happened since boot" bit is sticky forever
    once set and would otherwise show amber indefinitely after a single
    brief dip.
  - **Temperature badge ("NN°C")**: `vcgencmd measure_temp` for the
    reading, plus `vcgencmd get_throttled`'s bit 2 ("currently
    throttled") for colour — added 2026-07-27 after a cooling-fan fault
    caused repeated service crashes. Red if that bit is set (the SoC is
    actually being slowed down right now) or at/above 80°C (the Pi 4's
    own documented soft-throttle point, so red lines up with where the
    hardware itself would start capping frequency); amber from 70°C as
    an early warning; green below that. Deliberately a separate bit
    from the brown-out badge's (bit 0, under-voltage) — related but not
    the same condition.
  - Per-service CPU/memory (as opposed to this whole-Pi view) is future
    work — see Out of Scope.

## Power off (added 2026-09-01)

A "Power off robot" button on the Services page, separate from the
per-service start/stop/restart controls — confirmed via a plain
`confirm()` dialog before it does anything, given how final it is.
`POST /power-off`: arms drive's pico-side hard cutoff first (`POWER_OFF_DELAY_S`
= 20s — see drive-prd.md's "Battery voltage and power-off"), *then*
runs `sudo shutdown -h now`, in that order deliberately — the pico's
cutoff is the real backstop, so it needs to be armed before the Pi
starts winding itself down, not after. Requires `sudo shutdown`
permitted in sudoers for this user, same as `sudo systemctl` already is
for the existing service controls — not something this app can set up
for itself; the button silently no-ops on the shutdown half until
that's done (drive's cutoff still arms regardless, since that call
happens first and independently).

**Failures are reported, and a failed arm stops the shutdown (changed
2026-11-28).** The button failed twice that day with no sign of it:
once drive wasn't running, so the cutoff never armed and the Pi halted
with the power still on; once the manager itself wasn't running and a
leftover browser page posted to nothing. Now `/power-off` returns
`{"ok", "reason"}`. If drive can't be reached (or refuses) it does
**not** shut down - a halted Pi with power latched on just drains the
battery, out of reach - and says to start drive. If the `shutdown`
command fails it says so (the cutoff is already armed by then). The page
shows the result under the button, including "couldn't reach the
manager" when the fetch itself fails. And since 2026-11-28
`robot-manager` is the one unit enabled at boot.

No "power on" counterpart — once a shutdown is underway there's no way
to send a "cancel"/"power on" command back, so there's nothing
meaningful to build there.

## Events (added 2026-12-29)

One place to see what the robot has been doing, by whom, and how it went - as
a hierarchy rather than a flat list (Ben's design). The manager owns it
because it's the one service that always runs.

- **Sections and notes.** A *section* is something being done ("User started
  job 'Fill with water'", "GR6-AI stepping in: ...", "Claude trip to Pool daisy
  1"): opened, then closed with an outcome and an ok/failed/neutral flag. A
  *note* is a one-off ("wheelspeed GAD off", "fill refused - QC: ...").
- **Nobody assigns levels.** The manager keeps one stack of open sections; a
  new section or note goes inside the innermost one (the robot does one thing at
  a time). Depth comes from nesting; the page lists everything deeper than 5
  flat at level 5.
- **Closing.** Only the service that opened a section can close it. Closing
  also closes anything the *same* service left open inside it ("ended without a
  result"); other services' sections carry on - GR6-AI finishes its incident
  while the job it resumed is still running. A service that restarts closes
  what it left open (shared/events.py `start(source)`).
- **Never slows the robot.** Services send through shared/events.py: one
  background thread, 1 s timeout, dropped if the manager can't be reached.
  Nothing is sent until `start()`, so unit tests never write to the real log.
- **Storage.** `manager/data/events/YYMMDD.jsonl`, one entry per line, written
  through a QueuedWriter; kept indefinitely (tiny). LAN only - never committed.
  The open-section stack is rebuilt from today's file when the manager restarts.
- **API.** `POST /api/events` - one event, `{"kind": begin|end|note, ...}`
  (see shared/events.py). `GET /api/events?day=YYMMDD&after=seq` - entries
  newer than `seq`, plus the open section ids. Links are sent as
  `"service:/path"` and turned into that service's URL here.
- **Page** `/events`: level 1 newest at the top; inside a section, oldest
  first. Running sections open, finished ones closed; polls every 2 s.
- **Who's wired (first set).** jobs (each run, with who asked - a page, the
  planner, GR6-AI; watering; steps that went wrong), navigate (each path run;
  obstacle stops; the lost hold - xNAV accuracy - starting and ending; obstacle
  stop switched), GR6-AI (each incident), the planner command line (trips,
  orbits, docking, each with its parts), waterbutt (fills, QC refusals),
  wheelspeed (GAD switch), vision-maps (live on/off). No separate monitors:
  events come from where each service already notices things. More get added
  as they're wanted.

## Testing Decisions

- Test the Flask routes for start/stop/restart against a couple of
  dummy/test systemd units (not the real robot services), to confirm
  correct `systemctl` invocation and status parsing without needing real
  hardware.
- Prefer testing observable behaviour (does the tile show "running" after
  starting the unit) over internal implementation details. No existing test
  prior art in this codebase yet — this establishes the pattern.

## Out of Scope

- Authentication/authorization on the manager UI (assume trusted LAN,
  single user, for now).
- Fetching/installing/updating service repos via git (future idea, not
  this PRD).
- Public/remote exposure (LAN/Tailscale-only, consistent with other
  self-hosted services; no Cloudflare Tunnel implied here).
- **Per-service CPU/memory usage on the Services page** (future idea,
  not this PRD): the shared header now shows host-wide brown-out/wifi/
  CPU (see `shared/sysstats.py`), but that's whole-Pi, not per-service —
  useful now would be each row on the Services page showing how much
  load *that* service is putting on the system (CPU%, memory), so a
  hungry service (e.g. `aruco`'s marker detection, observed running
  flat-out with no throttle) is easy to spot without needing to know
  its systemd unit name or go to a terminal. Likely `psutil` reading
  each unit's cgroup, or `systemctl status <unit>` output parsing — not
  designed yet.

## Further Notes

During development, individual services will often be stopped via
`systemctl stop robot-<service>` and run directly under the VS Code
debugger instead. The manager's tile for that service is expected to show
"stopped" in this situation — that's normal, not a bug.
