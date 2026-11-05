# GNSS EMI problems — working notes

Status: **local base station live since 2026-11-04** (GnssBase, on the
chimney; see the 2026-11-04 section at the end). The deciding test,
evening loops in the sidereal window that matches the earlier OXTS1
evenings, is **still to do**: paused 2026-11-05 until the robot's motor
driver is replaced (see "Where this stands" at the end). Conclusion before the base (see "Summary, 2026-10-08" near
the end): the 38 km baseline is the main factor, and a poor local GNSS
environment (point 2, evenings) is the trigger. Motors, wifi, the
Navimow radio, direction of travel, u-blox firmware and the ultrasonic
sensors are ruled out. Temporary file:
delete it, or fold the conclusion into `oxts-nav-prd.md`'s "Interference
diagnostics", once the base station has settled it. The sections below
are in date order; the early ones reflect what was believed then.

## The problem

While moving, the u-blox keeps reporting RTK **Integer** (mode 6, all 30–32
satellites) but its position is wrong — most likely an undetected cycle slip
or two. The xNAV sees GNSS disagree with the INS and rejects it, then its
recovery logic follows GNSS and the position steps 0.2–0.5 m, sometimes two
or three times in ~10 s (the u-blox re-fixing). On a path with 0.5 m
clearance that is an abort.

Signature in `oxts-nav/data/logs/*.jsonl` (2 Hz):

- `InnPosXFilt`/`InnPosYFilt` jump from ~0.3 to the 6.4 ceiling;
- `GnssPosReject` climbs to ~20, resets to 0 (the xNAV accepts GNSS — the
  position step), sometimes climbs again;
- `GnssPosMode` stays 6, `GnssDiffAge` stays 0–2 s, satellite count unchanged.

Events need **slow motion** (0.1–0.4 m/s). Never seen with the robot parked.

## Coordinates used below

N/E metres from the end of path "Patio start" (lat 52.23543, lon −1.46056).
"Boresight limits" in that frame: point 0 (+8.3, +8.2), point 1 (+5.7, −3.0),
point 2 (−1.2, −1.3), point 3 (+2.3, +10.2).

The **Segway Navimow GNSS base station** is very near point 1, ~(+5.7, −3.0).
Its radio band is unknown (EU 868 MHz suspected).

## Where events happen

Two clusters, both within ~12 m of the base station:

- **North strip**: (+4..+6, −4..+2), mostly heading west (~245–260°), i.e. the
  leg into point 1. Events 13:12, 13:14, 13:44, 16:43, 18:11.
- **Near point 2 / south-west**: (−3..0, −10..+1). Events 13:10, 14:47,
  14:49, 15:16, 15:19, 18:22, 18:26.

Rate against distance from the base station (2026-10-02, moving with GNSS in
use, excluding the INS-bias period and my own tests):

| Distance | Events | Moving time | Per 10 min |
|---|---|---|---|
| 0–6 m | 14 | 18 min | 7.7 |
| 6–12 m | 22 | 38 min | 5.8 |
| 12–20 m | 8 | 16 min | 4.9 |
| 20–40 m | 2 | 12 min | 1.7 |

Suggestive, not proof: the near and far time come mostly from different
activities (afternoon slow loops near, morning driving far).

## Ruled out (2026-10-02)

| Suspect | Test | Result |
|---|---|---|
| DC motors (needed?) | Robot pulled on cardboard, motors unplugged | Events still happen, so the motors aren't needed for them |
| Motors under load | Driven loops; core noise driving vs parked | Noise unchanged (39.4/43.1 vs 39.2/45.7); events at the same places as pulled |
| Motors free-running | On bricks: left, right, both, 0.2 and 0.35 m/s | No change in noise or innovations |
| Wifi transmission (RF) | Parked, 30 s UDP flood at 10 dBm (17 Mbit/s) and 20 dBm (29–42 Mbit/s) | No effect on innovations, sats, mode or core noise |
| Wifi reconnects | 5 forced reconnects parked, 4 while pulled (`wpa_cli` disconnect, 3 s, reconnect) | No effect |
| Corrections stall / burst | 10 s NTRIP drop at the Pi (iptables), then release | Integer held; a mild innovation bump (3.8, no rejects) while the corrections were ~10 s old; no backlog burst on release |
| Correction gaps before events | All 40 events | No more often than chance (12% vs 16% base rate) |
| Weak wifi | Event at 18:11 with a steady, strong link; clean pulled loops at 17:41 with weak wifi | Coincidental: the problem areas just happen to be weak-wifi areas |
| Antenna cables | Wiggled at the antenna and xNAV ends, parked | Nothing |
| Pump, camera, CPU load, dongle unplugged | Parked, 30–60 s each | No change |
| xNAV switching GNSS source | Mode around every event | 23 of 34 events were Integer throughout (no switch) |
| GNSS "no data" blips | 136 blips vs event times | Not associated |
| RTK engine | u-blox and the xNAV's internal (Gx) engine | Both fail: one receiver's raw data, two RTK algorithms |
| Dongle distance | Moved from ~20 cm to ~40 cm from the antennas | Not enough on its own |

Ultrasonic sensors: ruled out 2026-10-09 (see the end).

## Leading hypothesis (2026-10-02; superseded, see the summary at the end)

The **Navimow base station's radio** (or a spurious emission from it, or an
oscillating active GNSS antenna on it) disturbs the u-blox's tracking near
it, so carrier phase slips while moving slowly. Patchy rather than smooth
with distance, which ground and wall reflections, lobed spurious emissions,
or the robot's own antenna pattern (direction-dependence on the north strip)
could all explain. The Navimow itself is designed around that radio, so it
coping is not evidence against it.

Earlier idea, weakened: satellite geometry or time of day (clean pulled loops
at 17:41, but driven events at the same spot at 18:11).

## Next tests, in order

1. **Base station off/on**, driving "Boresight limits drive loop": a few loops
   with it on (done once: 18:26–18:31, clean; earlier loops 18:09–18:26 had
   events at 18:11, 18:22, 18:26), then a few with it **off** (wait 1–2 min
   after switching), then on again. Compare events near point 1 and point 2.
2. If confirmed, map events as distance and bearing from the base station, and
   find its radio band (FCC/CE ID on the label).
3. Different GNSS antennas (cables and holder made; needs fitting and the xNAV
   antenna position reconfigured). Before fitting them, do a few loops with
   the current antennas at the equivalent time of day, so a time effect
   can't be mistaken for an antenna effect.
4. Per-satellite data: the xNAV's own logging may hold the u-blox raw data
   (per-satellite C/N0, slip flags). That would show the exact satellites and
   moments.
5. Let ordinary missions collect evidence: `navigate/data/gnss_hold_log.jsonl`
   records every event (time, position, what was running).

## Tools and changes made for this (all committed 2026-10-02)

- **navigate GNSS-rejection hold**: `GnssPosReject >= 12` holds a path run
  (stopped, still "running"), and it resumes 30 s after the count returns to
  0. Config `gnss_hold_*`. The Run page shows "GNSS recovery". It catches
  events before the xNAV's first jump.
- **oxts-nav "EMI monitor" page**: speed, mode, filtered innovations, diff
  age, rejects and core noise, live.
- **Core noise logged**: `GpsPrimaryCoreNoise` / `GpsSecondaryCoreNoise` in
  oxts-nav's decoded log. Meaning on the u-blox is undocumented (an OXTS figure
  from the Novatel days). Parked ~36–41 / ~40–50. It drifts down slowly over
  hours, and a person near the robot raises it by 4–5. Nothing tested moved it.
- **Browser video** scaled to 640×480, quality 50 (`stream_width`,
  `stream_jpeg_quality` in the camera config).
- `network/wlan1-txpower.dispatcher.example`: a 10 dBm wifi cap, tried and
  **not installed**.

## Gotchas found along the way

- After restarting **camera**, restart **aruco** too: aruco stays attached to
  the old shared-memory frame buffer and serves frozen frames.
- `iw dev wlan1 disconnect` is silently ignored while wpa_supplicant owns the
  link; use `sudo wpa_cli -i wlan1 disconnect` / `reconnect`.
- `iw dev wlan1 set txpower` is ignored on rt2800usb; `iw phy phy1 set
  txpower fixed <mBm>` works.
- A bad accelerometer bias (AxBias ~0.2 m/s²) after repeated slips made the INS
  run away (17 m/s on a walking robot, 12:40). Reset the INS. The xNAV doesn't
  save biases across power cycles.
- The scanner was off all day because a network test wrote the live
  `scanner.json` (fixed); turned back on at ~15:30.

## 2026-10-05: geomagnetic storm, reset tests

The base station off/on test wasn't possible (the Navimow was mowing, so
its base station stayed on). The day turned into a different problem.

### What happened

- The robot had sat indoors in a window since Saturday. Outside, the INS
  ran away on its first path ("Patio pot 1", 15:28): INS speed up to 5x
  the wheel speed, position swinging ~2.8 m east-west in 12 s, GNSS
  (Integer, 32 sats) rejected. Same signature as Friday's 12:40 bias
  runaway. **After a long spell indoors, reset the xNAV before driving.**
- Before that, at the waterbutt (14:50–15:12), every GNSS re-enable after
  the aruco-priority approach was rejected, then accepted with a
  0.13–0.17 m step, always north-ish. Saturday's identical mission had no
  rejects at all.
- After the reset, the u-blox held an RTK Integer fix that was **1.6 m low
  and ~0.5 m east**: everything looked healthy, paths tracked, but marker
  10 at the waterbutt was out of view and altitude was 1.63 m below
  Saturday's in the same 20 cm cells. A genuinely wrong Integer fix, not
  a reference change.
- Stationary at Patio start (15:22:38), the u-blox's Integer altitude
  stepped −15 cm with no rejection (vertical innovation 4.8).
- Later, with the u-blox in Integer, the xNAV stopped GNSS updates
  altogether for ~10 min (raw position/velocity/heading innovations all
  flagged invalid, accuracy growing, `GnssPosReject` 0). Cause unknown.

### Geomagnetic storm

NOAA planetary Kp (3-hourly max): Mon 28 Sep – Fri 2 Oct 1.3–2.0 (quiet),
Sat 3 Oct 2.7, **Sun 4 Oct 5.7, Mon 5 Oct 5.3** (03:00 UTC), then 2.3–3.3
in the afternoon. Kp 5 = G1 storm. Disturbed ionosphere + the 38 km
baseline to OxTS's base (PolaRx5 near Bicester, mountpoint OXTS1) fits
wrong/wandering fixes better than anything local, and fits "fine on
Saturday, bad on Monday". Friday's EMI events were at Kp ~1, so they're a
separate problem. Kp: `services.swpc.noaa.gov/products/noaa-planetary-k-index.json`.
European TEC / ROTI maps: Royal Observatory of Belgium.

### Reset tests (robot stationary, markers out of view)

Repeated `!reset`, then record a 10 s median position once the xNAV is
settled on the u-blox (source mode 6, no rejects, filtered innovations
< 1.0 for 5 s).

| Run | Site | Integer cycles | Alt SD | Alt range | Outliers > 4 cm | Worst |
|---|---|---|---|---|---|---|
| Dual antenna, xNAV picks its own source | open sky, by marker 10 | 6 of 7 | 6.5 cm | 18 cm | — | — |
| Single antenna, INS initialised from the u-blox | open sky, by marker 10 | 20 of 20 | 2.4 cm | 11 cm | 4 | 7.5 cm up |
| Same | problem site, ~3.5 m from the Navimow base (+5.5, +0.3) | 20 of 20 | 5.7 cm | 26 cm | 6 | **21 cm up** |

- The good fixes are equally good at both sites: ±1–1.5 cm horizontal and
  vertical. Receiver, antenna and corrections work when the ambiguities
  are right.
- Near the Navimow base, fresh fixes are wrong more often and by more
  (two vertical outliers of 11 and 21 cm). Small sample, but the same
  direction as Friday's moving events. Not recorded whether the Navimow
  base was transmitting.
- With dual antenna the xNAV often initialises on its own Gx Float (mode
  23), overtrusts it, then fights the u-blox's Integer for up to ~1.5 min
  (innovations 6.3–6.4). Its recorded altitude then depends on how far
  it has come round: that, not the u-blox, made the first run scatter.
  A float solution absorbs ionospheric error into its ambiguities, so it
  probably suffers most in a storm.
- Single-antenna method: unplug the secondary antenna (no config change),
  wait for the xNAV's chosen source to be u-blox Integer, then send
  `!set init hea <deg>`: the INS starts on the u-blox's position.
- This spot's reference altitude is ~168.84 m (the 168.91 m read from the
  Gx engine with marker 10 in view was off). Marker 10's surveyed alt is
  168.926, but that's the marker centre, not the INS height.

### Things that don't work (yet)

- **UCOM message 33** ("Primary GNSS card measurements",
  `PGCApproxLat/Lon/Alt` = the u-blox antenna's own position) is in the
  stream once enabled in `mobile.dbu` (done: v1, `MessageEnabled: true`;
  original kept in the session scratchpad), but every value is NaN: per the
  UCOM manual that's a feature-code-locked signal. Needs a feature code
  from OxTS. UCOM itself flows on UDP 50487 with the existing
  `-udp5_ucom`.
- NCOM has no raw GNSS position: channels 12/57 are the antenna lever arm
  (GAP), not a measurement.
- The xNAV's `.rd` files on its FTP hold the raw u-blox data (one packet
  type per receiver; primary vs secondary undetermined; RD framing
  undocumented). Possible future reverse engineering.

### Decisions and next steps

- **Ordered:** ArduSimple simpleRTK2B Budget (ZED-F9P) + Budget Survey
  Tripleband antenna + 20 m RG58 SMA extender, for a chimney base station
  (<1 km baseline). Arrives while Ben is away; install after 20 Oct. F9P
  over UM980/X20P because it matches the rover's signals exactly (X20P
  lacks E5b/B2I; UM980 base risks GLONASS float on an F9P rover); the
  tripleband antenna is the future-proof part. Survey the chimney antenna
  against OxTS's corrections (on a quiet-Kp day) so recorded paths stay
  valid. Free interim option: RTK2go **MCHM01** (Rugby, 22 km), but its
  coordinates are owner-entered, so for event counting only.
- Repeat the reset test with a metal ground plane under the (currently
  bodged-on) antennas.
- The base station off/on test (above) is still to do.

## 2026-10-07: antennas and baseline (rain, Kp ~1)

Robot under a waterproof cover; wifi dongle back ~20 cm from the GNSS
antennas. Same single-antenna reset method (10 cycles each).

- **Wifi again, stationary:** 5 × (60 s quiet / 30 s flood at ~40 Mbit/s,
  20 dBm). No rejects, mode changes or satellite loss; core noise
  identical (36.4/41.6 quiet, 36.3/41.9 blasting). Small innovation
  blips (to ~0.4) a little more frequent during floods, but the biggest
  (1.0, 0.6) were in quiet windows and all activity faded over the run.
  Wifi position is not the problem.

| Run (Wed, rain) | Integer | Alt SD | Alt range | N / E SD | > 4 cm off |
|---|---|---|---|---|---|
| G5ANT, problem site, OXTS1 (38 km) | 10/10 | 10.2 cm | 28 cm | 6.5 / 1.3 cm | 8 |
| G5ANT, open sky, OXTS1 | **3/5** | **179 cm** | **3.45 m** | 41 / 106 cm | 2 (−2.5 m, +0.9 m) |
| Helix (primary only), open sky, OXTS1 | 10/10 | 8.5 cm | 31 cm | 6.3 / 4.1 cm | 8 |
| **Helix, open sky, RTK2go MCHM01 (22 km)** | 10/10 | **3.7 cm** | 13 cm | **2.6 / 0.7 cm** | **2** |

(Monday, dry, G5ANT, open sky, OXTS1: 2.4 cm SD, 4/20 > 4 cm.)

- The **AntCom G5ANT-1A198MNS1** (back of robot, fitted with no ground
  plane) failed badly in the rain: metre-level wrong Integer fixes,
  accepted by the xNAV. A patch antenna needs its ground plane.
- The **helix** removed the gross failures, but on OXTS1 was still
  ±8 cm.
- **Halving the baseline** (MCHM01, Rugby, 22 km), same antenna, same
  rain, 25 minutes later: 8 of 10 fixes within 4 cm, SD ~2–4 cm. Points
  at the long baseline as a major factor. Not A-B-A (sequential), so
  some time effect can't be excluded. MCHM01 sits ~20 cm lower than
  OXTS1 in absolute terms (its own coordinates), so not for missions.
- Even on a quiet ionosphere (Kp ~1), OXTS1 gave poor fixes today: the
  storm wasn't the whole story.

Config (2026-10-07): front helix geometry (`-blength0.368_0.02`,
`mobile.gap` 0.186 / 0.170 / −0.026), OXTS1 corrections. G5ANT geometry
for going back: blength 0.196 (commented out in `mobile.cfg`), gap
0.100 / 0.117 / 0.366.

Next: chimney base (<1 km), then compare antennas on a dry day (helix vs
G5ANT with a ground plane), then the Navimow radio test with driving
loops.

### Evening (2026-10-07)

- **RTK2go banned our IP** (13:06 UTC → Thu 8 Oct 13:06 UTC). Their
  report: the xNAV's OxTS NTRIP client makes an anonymous source-table
  request on every connect (22 "Table Only" connections, all counted as
  failed), and after a reset it sent a garbage GGA (2 sats, a position
  ~25 km away). Our part: the OxTS `mobile.cfg` was restored after the
  MCHM01 run without a reset, so the xNAV stayed on MCHM01 and later
  reconnected without a fix. If using RTK2go again: few connections,
  connect only once the xNAV has a fix, never reset indoors while on it,
  and restore + reset + check the mountpoint when done. The
  reset-per-cycle method can't be used with RTK2go.
- **Config changed by Ben (NAVconfig):** `-stat_delay5` / `-stat_speed1`
  commented out (stationary detection below 1 m/s, on a robot that
  drives at 0.1–0.5 m/s; a candidate for "worse while moving slowly");
  no-slip off (`-no_slip-1`, car-speed only); triggers / IO /
  `-top_speed` removed; GNSS time sources added. Kept: `-headlock`
  (useful), `-motion_speed1` (single-antenna initialisation only).
  Second helix fitted at the front: dual antenna, blength 0.368.
- **Stuck filter:** after a reset, u-blox Integer + dual-antenna heading
  fixed, but raw position innovations steady at −4.5 / −1.5 / −0.1 with
  `GnssPosReject` 0 and accuracy steady at ~0.24 m: the xNAV neither
  rejected nor used GNSS (~1.1 m disagreement). Cleared by
  `!disable gnss` then `!enable gnss`. Unexplained; a question for OxTS.

### Navimow radio on/off: not the cause (2026-10-07 evening)

"Boresight limits drive loop", driven repeatedly 18:08–19:50 (dusk into
dark), helix antennas, new config, OXTS1. Every loop `stopped_ok`, XTE
≤ 0.12 m; every event caught by the GNSS hold.

| Navimow base | Time | Loops | Holds | Per loop |
|---|---|---|---|---|
| On | 18:08–18:21 | 4 (1 partial) | 0 | 0 |
| **Off** | 18:21–19:29 | 18 | 12 | 0.67 |
| On | 19:31–19:46 | 4 | 3 | 0.75 |

- Events continue at the same rate with the base station off, including
  one 1.6 m from it (19:15:45, base off). **The radio is ruled out.**
- Events are tied to **place**: of 16 holds, 11 within ~2.6 m of point
  2 (−1.2, −1.3), 4 on the point 2 → point 3 leg around (+0.3, +3.5), 1
  by point 1. Same spots loop after loop.
- Next: what's around point 2 (sky view, walls, fences, metal)? Heading
  at each event; drive the loop in reverse to separate place from
  heading (antenna pattern / robot body).

### Gotchas

- The NCOM "Filt" innovations shown by oxts-nav are its own display
  filter (holds a big value, decays slowly). Check the raw `InnPosX/Y/Z`:
  absent means the xNAV didn't do that update at all. Since 2026-10-08 the
  filtered value is dropped after 2 s with no valid update (before that it
  froze at its last value, e.g. across a reset).
- `!set init hea` (not `ini`).
- The EMI monitor page left open over a weekend grew the browser tab to
  500 MB+ (the page's own data is bounded; ~53 MB fresh). Close it when
  done.

## 2026-10-08: direction vs time of day; summary

Dry, Kp 1.0–1.7. Helix antennas, Ben's new `mobile.cfg`, OXTS1.

- **Stationary relock, dual antenna, ~4.4 m from the Navimow base**
  (normal operation, 7 cycles): 4 of 7 had no u-blox Integer within 60 s
  of initialising; INS initialisation took 80–241 s; cycle 3 fought for
  **228 s** (innovation 6.4); cycle 5 settled "cleanly" on a fix
  **79 cm low**. RD files for OxTS: `261008_080405.rd` (the fight),
  `261008_081121.rd` (the wrong fix).
- **Driving, both directions, morning:**

| Block | Direction | Loops | Holds | Loops with any rejection |
|---|---|---|---|---|
| Wed 18:08–19:50 | anticlockwise | 31 | 16 | 17 |
| Thu 09:32–10:02 | clockwise (new path "Boresight limits drive loop clockwise") | 9 | 0 | 0 |
| Thu 10:08–10:37 | anticlockwise | 9 | 0 | 1 (count 4, no hold) |

  Direction isn't it; the same loop is clean in the morning and bad in
  the evening. Most likely satellite geometry: in the evening, low
  satellites reflect off something near point 2. To confirm: repeat the
  evening loops ~4 min earlier per day (sidereal repeat).

### Summary, 2026-10-08

| Suspect | Verdict |
|---|---|
| Motors / EMI | Not the cause (events pulled with motors unplugged; noise unchanged under load) |
| Wifi (power, position, reconnects) | Not the cause (repeated 2026-10-07 with the dongle 20 cm away) |
| Navimow base radio | Not the cause (same rate on/off; an event 1.6 m from it while off) |
| Direction of travel | Not the cause |
| Ultrasonic sensors | Not the cause (2026-10-09: holds at point 2 with them unplugged) |
| u-blox firmware | Not the cause (HPG 1.13 vs 1.50, below) |
| Ionosphere | Makes it worse (Monday's storm), but problems at Kp 1 too |
| G5ANT without ground plane | Made it much worse in rain; helix fixed that |
| `-stat_speed1` (stationary below 1 m/s) | Probably unhelpful; removed |
| **38 km baseline** | **Main factor**: 22 km cut the scatter ~2/3 |
| **Site + time of day** | **Trigger**: point 2 in the evening |

Waiting for the chimney base (F9P + tripleband, ordered 2026-10-05).
Meanwhile the GNSS hold catches every event (no path aborts this week).
Ben is reporting to OxTS the xNAV holding a constant INS position while
it neither uses nor rejects GNSS (raw innovations steady, e.g. −4.5σ, with
`GnssPosReject` 0; possibly GNSS velocity holding it), with the RD
files. `mobile.cfg` may be put back to a standard version.

**u-blox firmware ruled out (2026-10-08 afternoon).** The 22 July
xNAV update had moved the receivers from HPG 1.13 to HPG 1.50 (OxTS's
setup `.cfg` files for both versions have the same key settings). Flashed
back to HPG 1.13 (confirmed in the RD files) and repeated both tests:

| Test | HPG 1.50 | HPG 1.13 |
|---|---|---|
| Static dual-antenna resets near the Navimow base (settled / no Integer in 60 s / fights) | am: 4 / 3 / 1 of 7 | pm: 4 / 5 / 4 of 10, plus 1 never accepted |
| Boresight loop, holds per loop | Wed eve 0.67; Thu am 0 | Thu pm 0.33 (4 in 12, all on the point 2 → 3 leg, both directions) |

1.13 fixed more slowly (fewer usable signals) and fought more; wrong fixes
on both. Back on HPG 1.50 (flashed 13:53, `261008_125513.rd` confirms).

Tools added 2026-10-08: `oxts-nav/tools/reset_cycle.py` (the reset
test); the oxts-nav **xNAV Logs** page (lists the xNAV's `.rd` files,
newest first, and streams one to the browser).

## 2026-10-09: ultrasonics ruled out

Ultrasonics unplugged once (no A-B-A; the drive feed read −1 on all
five), so each test is judged one way: any RTK failure with them off
clears them. Helix antennas, OXTS1, HPG 1.50.

- **Parked, connected, 16:07–16:22** (after the xNAV settled): Integer
  throughout, 31 satellites, core noise 38 / 37, innovations ~0.2, no
  rejects. The fix wandered smoothly ~12 cm N, 9 cm E, ±11 cm up in
  15 min. Before that, the 16:03 reset initialised on float and then
  sat stuck (innovations 6.3, accuracy growing, no rejects) until
  16:06:49, when the position jumped 0.3 m E and **0.72 m up**
  (`261009_150318.rd`).
- **Dual-antenna resets, connected, 16:54–17:36:** 6 cycles: 2 settled
  (one after a 142 s fight), 2 no Integer in 60 s, 2 Integer never
  accepted in 10 min. Stopped early.
- **Dual-antenna resets, off, 17:39–17:52:** 3 cycles: 1 clean, 1 no
  Integer, 1 settled after a 312 s fight. Stopped: the dual-antenna
  test mostly measures the float solution (the xNAV initialises on
  float, and a stuck cycle can't be scored right or wrong), and it's
  slow.
- **Single-antenna resets, off, 18:01–18:20** (secondary unplugged,
  `!set init hea 344`): 9 of 10 Integer (1 none in 180 s), altitude SD
  **0.9 cm**, range 3.1 cm, no outlier > 4 cm; horizontal mostly ±4 cm,
  worst 8 cm N. The best set yet, but against other days' sets
  (connected) only: suggestive, not proof.
- **Boresight loop anticlockwise x8, off, 18:32–18:54** (both antennas,
  attitude Gx Integer): **3 holds in 8 loops** (peak rejects 16–19), all
  at the usual spot near point 2. Wednesday's matching window had 16 in
  31. Unplugging made no visible difference: **ultrasonics ruled out.**
- **Boresight loop clockwise x8, off, 18:57–19:20:** **4 holds in 8
  loops** (peak rejects 12–19). Three near point 2 as usual; one
  (19:03:56) ~10 m further east, at 52.2354549, −1.4604096. Both
  directions together: 7 holds in 16 loops, every one caught by the
  hold (no aborts).

- **Heading is hit too.** Through the holds the Gx attitude mode stays
  24 (Integer), but the xNAV rejects the GNSS heading alongside the
  position: peak heading rejection count 10, 3 and 23 for the three
  holds (position 18, 19, 16). In the third, the heading rejections lead
  by ~14 s and build while the position innovations fall. The heading
  baseline is the antenna-to-antenna one (no base station), and with
  inertial relock it re-solves almost at once, so a brief disagreement
  is all it shows. Lining up with the position events points to
  something disturbing the receivers' tracking loops at point 2 (slips
  or reflections at the robot), which a nearby base station won't
  remove. A short baseline should still make it re-fix faster and
  catch slips more often, so fewer wrong fixes get through. Not yet
  separated from the other reading (bad positions accepted before
  rejection dragging the INS heading): compare the raw GNSS heading in
  the `.rd` files with the path's direction.

## 2026-10-10: G5ANT on a ground plane (static)

G5ANT taped onto a metal ground plane, in the usual primary position
(within mm); single antenna; `mobile.gap` set to the G5ANT values
(0.100 / 0.117 / 0.366), nothing else changed (helix config saved first
as "261010_0932 helix, before G5ANT ground-plane test"). Usual spot,
09:31–09:58, 10 single-antenna resets, `!set init hea 337`.

- 9 good cycles: altitude SD **6.3 cm**, range 21 cm, median 168.750 m;
  3 more than 4 cm out (−7.6, +11.2, +13.6 cm). The helix on Friday
  evening: 0.9 cm SD, 3 cm range, none. Different time of day, but the
  ground plane didn't bring the G5ANT near the helix.
- Cycle 7 isn't an RTK failure: the INS took its position (nav mode 3)
  2 s after the source went Integer, at 182.5 m (~14 m high, so not an
  RTK fix), and then never accepted the right one (filtered innovations
  frozen). OxTS (email): while stationary the firmware ignores
  positions unless they're close to the INS, because in cities
  stationary GNSS errors aren't white. That's the stuck state; the
  `-stat_*` settings are for heading lock, not this. Static tests
  measure exactly the case OxTS treats specially; driving is what
  matters.
- **Driven after all, 10:13–10:33** (Boresight loop anticlockwise x8,
  single antenna): **0 holds, 0 rejections**, Integer throughout;
  filtered position innovations up to 3.9 (11% of records > 1.0).
  Matches Thursday morning's helix loops at the same sidereal time
  (0 holds in 18): not worse, but mornings are clean anyway.
- Then clockwise x8 (10:36–10:56) and anticlockwise x8 (11:02–11:22):
  again **0 holds, 0 rejections**, Integer throughout, 29–32 satellites,
  filtered innovations up to 2.6. **24 loops, all clean**, over
  10:13–11:22.

**Next: u-blox dynamic model.** OxTS's u-blox setup (`_pri/_sec.cfg`,
same in HPG 1.13 and 1.50) sets `CFG-NAVSPG-DYNMODEL` = 8 (airborne
< 4 g), `INFIL_MINELEV` 10°, `INFIL_MINCNO` 10 dBHz, `DGNSSMODE` 3. Try
11 (robotic lawn mower; check it's in HPG 1.50) and maybe 3
(pedestrian), via a `mobile.cfg` UBX passthrough at start-up:
`-x>gps1: B5 62 06 8A 09 00 00 01 00 00 21 00 11 20 0B F7 54` (VALSET,
RAM, model 11). Risk (Ben, from OxTS): the dynamic model also changes
the receiver's velocity filtering/timing, so velocity innovations may
rise and heading get worse. So: on the dual helix; add `InnVelX/Y/Z`,
`InnHeading`, `InnPitch` to `decoded_log_fields` first; static tests
single-antenna (`reset_cycle.py` rotating the cfg variants), driving
loops alternating models in the evening window. Raising `INFIL_MINCNO`
(to drop weak, often reflected signals) is a second knob.

**Dynamic model, static (2026-10-10, G5ANT on ground plane, single
antenna, 11:59–12:49).** Model 11 (lawn mower) is **rejected** by HPG 1.50
(UBX-ACK-NAK to the VALSET on both receivers; VALGET still reported 8),
found by scanning the `.rd` files for ACK/NAK and the VALGET reply. Then
20 cycles alternating 8 and 3 (pedestrian), each cycle's model confirmed
in its `.rd`:

| Model | Good cycles | Alt SD | Range | Off its neighbours (rms / worst) | Failures |
|---|---|---|---|---|---|
| 8 (airborne < 4 g) | 9 | 10.2 cm | 30 cm | 4.4 / 7.0 cm | 1 (13 m high) |
| 3 (pedestrian) | 8 | 11.5 cm | 34 cm | 5.1 / 11.5 cm | 2 (never accepted) |

A slow drift (~25–30 cm over the run, both models alike) dominates the
plain SD; comparing each cycle with its neighbours (the other model)
removes it. No sign that model 3 is better; not driven. `mobile.cfg`
restored afterwards.

**Evening drive (2026-10-10, G5ANT on ground plane, single antenna,
model 8).** Reset at ~18:20, `!set init hea 345` after 10 s of Integer.
Boresight loop anticlockwise x8 (18:25–18:45): **0 holds**, 1 loop with
rejections (peak 10). Clockwise x8 (18:51–19:12): **1 hold** (19:10:31,
near point 2, last loop, peak 16 rejections). **1 hold in 16 loops**,
against the helix's (dual antenna) 7 in 16 at the matching sidereal
window on Friday (one-sided Fisher p ≈ 0.02). Not yet clean evidence
for the ground plane: a different day's ionosphere, and single against
dual antenna. Next comparison: the helix in single-antenna mode at a
matching evening time.

**Reset-test method: wrong positions straight after Integer
(2026-10-10).** Several single-antenna cycles start ~13–14 m high: this
morning's cycle 7 (182.5 m, never accepted the right fix) and the
model 8/3 run's cycle 7 (181.7 m, *accepted*: innovations ~0.2, AltAcc
2 cm, u-blox Integer, 16 satellites). In both, the INS took the
position (nav mode 3) within ~2 s of the source going Integer, ~10 s
before `reset_cycle.py` sent `!set init hea`. The same ~13 m both times
looks like something systematic in the first seconds after a reset
(e.g. base-station information not yet complete), not an ambiguity
error. Ben's suggestion for the tool: wait ~10 s of steady u-blox
Integer before sending the heading command. Caveat: the INS already
takes position in mode 3 before the heading command, so a wait may not
be enough on its own; check whether it is. What we really want is the
GNSS position on its own, without the INS in the way, and NCOM doesn't
give us that (the `.rd` files do).

Waiting for the chimney base station. Experiments still to do:

- **Wheelspeed aiding**: get it working, so the INS holds position
  better when GNSS goes wrong.
- **G5ANT on a ground plane** (done 2026-10-10, see above; the patch
  antennas are now the fitted pair), single antenna (a ground plane under the
  helixes isn't practical, and they're designed to do without one). A
  ground plane cuts reflections from below, which fits a
  tracking-loop disturbance at point 2. The G5ANT without one was much
  worse in rain. A big metal plate, so the water tank comes off: a
  mechanical rebuild. Measure the antenna position once it's fitted,
  and save the current config first (xNAV Config, "Save this config")
  so the helix setup can be restored. Compare
  against the helix in single-antenna mode too, at a matching
  (sidereal) evening time, so neither the antenna mode nor the sky is
  what changes.

## 2026-11-04: local base station (GnssBase) live

**The base.** GnssBase (separate repo `s7711/GnssBase`): Pi Zero W +
ArduSimple ZED-F9P (HPG 1.51), tripleband antenna on the chimney with
20 m of RG58, serving RTCM 3 (1074/1084/1094/1124 at 1 Hz, 1005 and 1230
every 10 s) from its own NTRIP caster on the home network, mountpoint
`GNSSBASE`. Its position came from **45 h of RTK on OXTS1** (163,402
epochs, all fixed; SD E 1.3 / N 1.9 / U 3.2 cm), so the robot's frame
(maps, markers, paths) stays the one OXTS1 gave.

**xNAV changes** (saved first as "261104_1135 OXTS1, before GnssBase";
upload that to go back to OXTS1):

- `mobile.cfg` NTRIP: caster = GnssBase's IP address (the xNAV
  couldn't resolve `gnssbase.home`, so "unable to resolve IP"; its DNS
  goes through amundsen's shared connection), port 2101, mountpoint
  `GNSSBASE`, user `gr6` (the caster accepts any login). The OxTS
  client asks for the source table, then the stream, as RTK2go said.
  It appears at the caster as amundsen's home-network address (NAT).
  GnssBase's address is DHCP for now; a static address on the Pi
  (outside the BT Hub's DHCP range) is to do.
- `mobile.cfg` baseline: the helix line (`-blength0.368_0.02`) was
  still active from before 2026-10-10, unnoticed while the secondary
  was unplugged for single-antenna tests. Swapped to the patch pair's
  `-blength0.196_0.02`. `mobile.att` still holds the helix pair's
  angles; with 5° in `mobile.ata` the xNAV estimates the patch pair's
  own (save them once settled).
- `comment.txt`: "Helix antennas" corrected to "Patch antennas", plus a
  line for the base change.

Start-up on the local base: RTK Integer and Gx Integer heading within
a couple of minutes, NorthAcc 7 mm, AltAcc 13 mm.

**Marker check** (marker taken out of the map while measuring, so no
GAD from it, then put back; position from the Add Marker "grab"
repeated about once a second):

| Marker | Range | Now minus map N / E / U (cm) |
|---|---|---|
| #10 | close | +0.9 / +3.6 / +0.6 |
| #10 | 2.66 m | +8.6 / +8.0 / +1.6 |
| #12 (water butt) | 0.66 m, Gx Float heading | +5.1 / +5.2 / +2.2 |
| #12 | 1.61 m, better GNSS spot | −7.1 / −3.8 / +2.9 |

The differences change with stop and range, so they're camera and
multipath, not a frame shift (the bore-sight is still uncalibrated;
about 10 cm at 2–3 m is expected). The two #12 stops average about 1 cm
horizontally. Height reads 1–3 cm high every time: a small vertical
offset or a camera tilt bias, not settled. A direct check, if ever
wanted: park at one spot and average the xNAV's position on GNSSBASE,
then on OXTS1. Also found: **#11 was 28 cm south and 14 cm east of #10**,
on the wrong side of the post. It isn't surveyed; it's #10's other face.
Moved to 2 cm north of #10, heading +180°, pitch and roll sign-flipped
(the back of the same plate).

**Midday driving, all on GnssBase:**

| Run | Time | Holds | Rejections | Notes |
|---|---|---|---|---|
| Waterbutt8 | 12:26–12:36 | 0 | 0 | 5 full runs, cross-track RMS 4.4–5.3 cm; 6th aborted (below) |
| Boresight loop clockwise | 12:57–13:15 | 0 | 0 | 7 loops, Integer every record, filtered innovations max 2.3 |
| Boresight loop anticlockwise | 13:20–13:38 | 0 | 0 | 7 loops, Integer every record, filtered innovations max 2.8 |

The same as midday on OXTS1 (10 Oct morning: 24 loops, 0 holds,
filtered innovations up to 2.6–3.9). Midday was always clean, so this
shows the base works and nothing got worse, not that it helps. The
deciding test is the sidereal match of the October evenings: about
15:47–16:34 GMT on 2026-11-04, 4 min earlier per day (see "Evening" below
for how). Cross-track error
is mostly controller tuning on grass, not position (HorizAcc about 1 cm).

**Not GNSS, found on the way:**

- **Waterbutt8 run 6 aborted** (heading error 94.6°): navigate couldn't
  reach drive (localhost HTTP timeouts) at 12:36:46–49, stalling its
  control loop about 1.1 s twice. Drive kept running the last command,
  a tight turn, and overshot by about 95°. The jobs service kept logging
  throughout, so the OS didn't freeze. About 30 s later amundsen's wifi
  dropped for 2 min at the water butt (12:37:41–12:39:31); corrections
  stopped (age to 120 s, out of RTK at 12:38) and the oxts-nav decoded
  log had gaps of up to 22 s. Cause of the drive stall unknown.
  To do: a shorter "no fresh command, stop" timeout in drive. The
  network scanner (Scanner mode on wlan0) was also running non-stop,
  about 23 scans a minute; probably left on from September.
- **Grass**: the first clockwise loop aborted "stuck" a few metres in, at path point 2 (wheels
  turning, INS speed about 1 cm/s). The grass has grown and the robot's
  ground clearance is too small (needs a reprint). Ben flattened the
  bump and it then ran.

**Evening (2026-11-04), about an hour after the sidereal match.** The
first window given was wrong: the October run times are in local time,
so 18:25–19:12 on 10 Oct was **BST**, 17:25–18:12 UTC. Moved 25 days
(about 98 min) earlier, that is about 15:47–16:34 GMT on 4 Nov. Always
convert to UTC before applying the sidereal shift. The loops ran
instead at 17:00–17:50, starting about 30 min after sunset (as the
October runs started at about sunset), so they test the dusk ionosphere
but not the October satellite geometry:

| Run | Time | Loops | Holds | Rejections | Notes |
|---|---|---|---|---|---|
| Boresight anticlockwise | 17:00–17:21 | 8 | 0 | 0 | Integer every record, filtered innovations max 2.9, 29–32 satellites |
| Boresight clockwise | 17:27–17:50 | 8 | 0 | 0 | Integer every record, filtered innovations max 2.4, age ≤ 2 s |

16 loops, no holds, against the October evenings' 7 in 16 (helix) and
1 in 16 (G5ANT). Encouraging, but not the like-for-like comparison.
Two aborts that weren't GNSS: one at 17:00:17 (heading overshoot, the
USB stall below), and one clockwise loop grounded on a rut left by the
cherry picker used to fit the base antenna (south leg, about 1.2 m SSE
of where it should be; roll it, or move the leg NNW, but the other wheel
track is there too).

**The control-loop stalls, explained (2026-11-04 evening).** Two causes:

- **USB.** The Pico (12 Mbit/s) and the RT5370 wifi dongle (wlan1, which
  carries the corrections) share the Pi 4's only USB hub. When the
  dongle's driver fails (`rt2x00queue_flush_queue … failed to flush`,
  then a disconnect), drive's blocking `serial.write()` to the Pico
  stalls, drive stops answering on localhost, and each navigate tick
  waits out two 0.5 s timeouts (velocity and pump), so 1.1 s gaps. The
  Pico carries on with the last command for its 2 s timeout, hence the
  overshoots. Both 4 Nov aborts (12:36 and 17:00) match this. To do: a
  shorter Pico command timeout (`CMD_TIMEOUT_MS`, 2 s now), a serial
  `write_timeout` in drive, and a better wifi link at the boresight area.
- **Memory.** waterbutt had leaked to 4.3 GB and filled swap: removing
  #12 (the QC marker) from the map during the marker check made
  aruco's debug entry lose its `rvec`, waterbutt's QC check raised on
  every message, and its feed loop reconnected every 2 s without closing
  the old connection (130 abandoned connections, each still receiving
  frames). Fixed and tested in commit 2958c04.

## Where this stands (2026-11-05), and what to do next

The robot is out of action until December: its **TB6612FNG motor driver
burnt out** on 2026-11-05 (a stone jammed a wheel, on top of hard
winter-grass driving; one chip drives both motors, so both stopped). The
plan is a new TB6612 board (maybe with a heatsink), plus Pico firmware
protection: a stall cutoff (PWM high and encoder still for about 0.5 s,
cut that channel), and a PWM duty cap from the motors' winding resistance
so a stall stays inside the chip's rating. The board's fuse and tracks
weren't designed for a big driver, so the answer is current limiting, not
a more powerful driver (TB67H420FTG at the next PCB revision, maybe).

amundsen was OS-updated on 2026-11-04 (kernel 6.12.25 → 6.12.109; camera
fine afterwards). No `robot-*` service starts at boot now: start them all
by hand.

Next, in order:

1. **The sidereal evening test** on GnssBase: boresight loops, 8 each
   way, in the window matching the October evenings (from 15:47–16:34 GMT
   on 4 Nov, 4 min earlier per day; about 14:00–14:50 GMT on 1 Dec,
   13:50–14:35 on 4 Dec). Compare with 7 in 16 (helix) and 1 in 16 (G5ANT) on OXTS1. Clear
   or avoid the cherry-picker ruts first.
2. If it's clean, write the conclusion into `oxts-nav-prd.md` and
   delete this file.
3. Smaller: static IP on GnssBase; save the patch pair's learned
   `mobile.att` angles; turn off Scanner mode; the USB-stall fixes
   above; ground clearance reprint.
