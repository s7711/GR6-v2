# Camera bore-sight calibration (`hpr_cb`)

Estimate the camera's mounting rotation relative to the vehicle body —
`services.aruco.camera_extrinsics.hpr_cb` — from marker observations
taken while driving a known area, and report it with an honest
uncertainty.

`hpr_cb` has never been measured. It is `[0, 0, 0]` in the live config,
an assumption, and aruco-prd.md has long flagged it as the likely
dominant error source in every marker measurement and GAD update. It
also gates the visual-mapping work that comes next.

Target accuracy: **0.1 degrees** (Ben, 2026-09-14) — about 5cm of
cross-range error at 3m.

For the maths itself — frames, the forward projection model, the cost
function, the observability arguments, why the INS heading bias is
absorbed rather than measured — see `boresight-maths.md`. This document
is the design log: decisions, dead ends, and what got built.

## Status (2026-09-16)

All built and tested — 154 tests. Forward model (`model.py`), solver
(`solve.py`), simulator (`sim.py`, `layouts.py`, `evaluate.py`),
placement (`placement.py`), capture (`capture.py`), driving (`drive.py`),
service glue (`service.py`) and the page
(`aruco/templates/pages/boresight.html`).

Exercised end to end against the live robot. One real run happened and
was aborted for GNSS interference; see "First real run" below. Not yet
committed to git.

## How it works

A bundle adjustment on **corner reprojection error**. Unknowns are
`hpr_cb` (3) plus a free 6-DOF pose per marker; each vehicle pose comes
from the INS and is treated as the reference.

Two decisions worth stating plainly:

**Pixels, not rvec/tvec.** The bearing to a detected corner is good to
~0.01 deg, whereas a small planar marker's out-of-plane rotation is the
classic ill-conditioned case and can be degrees out. Reprojection error
weights those correctly and automatically; hand-picked residual weights
on rvec/tvec would not.

**Marker poses free, not surveyed.** Ben can only plant a marker
approximately and can't measure inter-marker spacing to better than a
centimetre or two. Estimating the poses costs 6 parameters each and buys
total independence from planting accuracy. The markers get surveyed as a
by-product, far better than by hand — and their solved attitudes are then
an independent cross-check against a spirit-level reading.

## Observability

- **Heading** is exactly degenerate with the markers' own headings if you
  use rotations alone. It is broken by *position* consistency: a camera
  yaw error `psi` puts the estimated marker ~`r.psi` sideways in the body
  frame, pointing a different way in the nav frame for every vehicle
  heading. Azimuth spread per marker is what buys it.
- **Roll** is near-degenerate with a marker's own roll while that marker
  sits at the image centre. Camera roll displaces an image point at
  radius `rho` by `rho.phi`, so it needs observations well off-centre —
  which the path provides by driving *past* a marker, not only at it.
- **Pitch** trades against marker height as `r.pitch`, so range diversity
  separates it.

A constant INS heading bias is ~98.7% absorbed into `hpr_cb` heading
rather than measured. That is the right outcome, not a flaw: aruco's GAD
updates want the camera consistent with the frame the xNAV650 reports,
not with true north. The 1.3% that isn't absorbed comes from the 0.105m
**lever arm** — a heading bias swings the camera *position*, and no
rotation reproduces a translation. Vehicle tilt, the intuitive candidate,
turns out not to matter measurably. All three claims are pinned by tests
in `test_solve.py` rather than asserted here.

## Simulator results (2026-09-14)

Monte Carlo over the recorded "Boresight limits" box, with the INS noise
model calibrated from the 2026-09-14 mission logs (RTK fixed, NorthAcc
median 0.009m, HeadingAcc 0.18 deg moving). Errors are RMS degrees
relative to truth-plus-INS-bias, i.e. the part the setup controls.

**Sampling noise is ~14% at 25 trials — differences smaller than that
are not real.** Two rows below violate quadrature slightly for exactly
this reason; they are noise, not physics.

Where the error comes from (3 staggered markers, fan+past path):

| source | H | P | R |
|---|---|---|---|
| camera corner noise only (0.2px) | 0.000 | 0.001 | 0.001 |
| INS position only (0.01m RTK) | 0.035 | 0.042 | 0.043 |
| INS heading only (0.18 deg, tau=30s) | 0.080 | 0.019 | 0.029 |
| ... the same, were it white | 0.021 | 0.005 | 0.007 |
| INS pitch/roll only (0.04 deg) | 0.015 | 0.024 | 0.033 |
| everything together | 0.075 | 0.056 | 0.065 |

The camera contributes **nothing**. Accuracy is set entirely by the INS,
and specifically by how *correlated* its heading error is — the white-noise
row is 4x better than the correlated one. That makes session length, not
hardware, the lever that matters.

Marker arrangement, path, and session length:

| variation | H | P | R |
|---|---|---|---|
| 1 marker | 0.105 | 0.059 | 0.107 |
| 3 stacked vertically | 0.109 | 0.071 | 0.135 |
| 3 in a horizontal row, one height | 0.092 | 0.058 | 0.054 |
| 3 in a row, staggered heights | 0.075 | 0.056 | 0.065 |
| fan only (drive straight at it) | 0.130 | 0.063 | **0.383** |
| past only (drive past it) | 0.330 | 0.167 | 0.176 |
| fan + past | 0.075 | 0.056 | 0.065 |
| 5 min driving | 0.075 | 0.056 | 0.065 |
| 20 min driving | 0.051 | 0.027 | 0.025 |
| 41 min driving | 0.051 | 0.027 | 0.015 |
| 150mm / 200mm markers | no improvement (within noise) | | |
| 6 markers, two panels back-to-back | no improvement (within noise) | | |

Conclusions: **the path matters more than the markers** (6x on roll);
**97mm markers are fine** and bigger ones buy nothing; **three markers
are enough** and a second panel is wasted; **~20 minutes** of driving is
the sweet spot, with little gained after that.

Note what is NOT a conclusion: the horizontal row beats one marker and
beats a vertical stack (clearly, on roll), but staggered-versus-flat
heights is *inside* the sampling noise. It was briefly written up here as
a win; it isn't one.

### Marker height, with the real camera height (0.133m, CAD)

| heights above ground | obs | range seen | H | P | R |
|---|---|---|---|---|---|
| flat 0.15 (level with camera) | 1211 | 1.0-3.8m | 0.088 | 0.049 | 0.055 |
| flat 0.35 | 1211 | 1.0-3.8m | 0.100 | 0.044 | 0.055 |
| stagger 0.15/0.25/0.35 | 1211 | 1.0-3.8m | 0.137 | 0.036 | 0.046 |
| stagger 0.15/0.35/0.55 | 1203 | 1.0-3.9m | 0.082 | 0.055 | 0.059 |
| stagger 0.21/0.51/0.81 | 1130 | 1.0-3.9m | 0.075 | 0.056 | 0.065 |

**Height does not materially matter** anywhere in 0.15-0.8m: the whole
spread is sampling noise (the 0.137 row is ~2 sigma and has no physical
story — a *tighter* stagger cannot plausibly be worse than flat, which
scores 0.088). Observation counts barely move either, so the vertical-FOV
worry turns out not to bind at these heights.

### Line vs triangle (50 trials, ~10% sampling noise)

Ben's question: a triangle is "more 2D" than a line, so oughtn't it beat
a row?

| layout | obs | H | P | R |
|---|---|---|---|---|
| flat row, all 0.20 | 1201 | 0.094 | 0.057 | 0.049 |
| row, stagger 0.20/0.40/0.60 | 1188 | 0.112 | 0.053 | 0.049 |
| triangle, base 1.0m apex 0.60 | 1202 | 0.109 | 0.061 | 0.045 |
| triangle, base 1.0m apex 0.85 | 1124 | 0.089 | 0.050 | 0.044 |

**No.** The entire spread is inside the sampling noise; roll — what a
triangle would most plausibly help — is 0.044-0.049 across all four, a
10% spread against 10% noise. Ben's own reasoning for why is the right
one: the robot's motion already sweeps the markers across the image in
two dimensions (horizontally while driving past, vertically as elevation
changes with range), so instantaneous 2D spread adds nothing the path has
not already provided. This is the same reason the path is worth 6x on
roll while every marker-geometry variation keeps coming out as noise.

**Build a flat row.** It is much the easiest, and nothing measurable is
given up.

## Recommended physical setup

One panel of **three 97mm markers in a flat horizontal row, all at
0.25m**, at the centre of the box, facing along its long axis.

Local NED metres about the box centroid (52.235464288, -1.460508331):

| id | north | east | height above ground | lat | lon |
|---|---|---|---|---|---|
| 20 | -0.478 | +0.146 | 0.25m | 52.235459991 | -1.460506191 |
| 21 | 0.000 | 0.000 | 0.25m | 52.235464288 | -1.460508331 |
| 22 | +0.478 | -0.146 | 0.25m | 52.235468585 | -1.460510471 |

Heights are to the **marker centre**. Ben's markers carry a 5cm border
all round, so the printed sheet is ~197mm: a centre at 0.25m puts the
black square's bottom edge at 0.20m and the white quiet zone's at 0.15m,
leaving real clearance for grass. (0.20m centres would put the quiet zone
at 0.10m, which is tighter than is comfortable in a lawn.) At 0.5m
spacing the 197mm sheets leave ~300mm gaps, so the row is buildable as
one rail.

**`size` is the black square, not the sheet**: 0.097, not 0.197. That is
what `estimatePoseSingleMarkers`' markerLength means, and it's the number
in marker-map.yaml's `size:` field. Getting it wrong scales every range
and the solve still converges — quietly, onto wrong marker positions and
a biased hpr_cb. The placement UI must say this explicitly. Print
scaling is handled separately, by carrying a global marker-size scale
factor as a free parameter in the solve (one extra unknown, well
observed given RTK-known vehicle positions, and a useful diagnostic in
its own right — a solved scale of 1.03 means the print is 3% large).

The faces look along bearing **253 deg**; the row runs along bearing
163/343 deg, roughly 0.5m between markers. On one pass of the pattern
each marker is seen in ~400 of 1526 frames, over a 1.0-3.9m range spread.

**Heights are above ground, and that distinction has already bitten
once.** This module's local NED has down=0 at the INS reference point's
plane, which is only 0.063m above the ground (0.133m camera, CAD, minus
the 0.07m d_xc_b lever arm). An unused `CAMERA_HEIGHT_M = 0.30` constant
in sim.py — read by nothing, guessed before Ben supplied the CAD figure —
made an earlier version of this table report heights 63mm low. The
conversion now lives in exactly one place (layouts.py's `height_to_down`)
and is pinned by a test that requires a marker level with the camera to
project onto the principal point's row.

Ids 20/21/22 are deliberately clear of the deployed markers
(10/11/12/17/19): a mapped id would make aruco send GAD from it,
steering the nav solution with the very `hpr_cb` being calibrated. The
bore-sight markers must therefore **never** be added to
`aruco/data/marker-map.yaml`. They are temporary and get removed after
the session — worth noting since the waterbutt return path runs through
this box.

The capture pattern is ~26 legs, half driven straight at the panel (the
"fan", for azimuth spread) and half swinging past it (for image-edge
content, and so roll). The past-legs are generated in mirrored pairs on
purpose: distortion-model error at the image edge also looks like roll,
and only cancels if the edge is visited symmetrically.

## Capture: move, but interpolate (decided 2026-09-16)

Capture-timestamp latency — the lag between the shutter opening and the
nav sample paired with the frame — is **systematic**, so it biases
`hpr_cb` rather than averaging out. Measured bias, 40 trials:

| lag | H error | H **bias** |
|---|---|---|
| 0 ms | 0.111 | +0.003 |
| 25 ms | 0.179 | +0.139 |
| 50 ms | 0.306 | +0.278 |
| 100 ms | 0.606 | +0.577 |

Linear at roughly **5.6 deg per second of lag**, and the physics agrees:
0.2 m/s x 50ms = 10mm along-track, over a ~2.5m range, is 0.23 deg.

Two things make this manageable rather than fatal:

- **camera/bg_camera.py already stamps frames with `SensorTimestamp`**
  (CLOCK_MONOTONIC nanoseconds, the sensor's own exposure clock), so the
  frame side carries no pipeline lag at all.
- **The nav payload carries `GpsSeconds`/`GpsTime` per sample** and
  updates every ~52ms, and `connection.timeOffset` +
  `ncomrx.machine_time_to_gps` puts the frame's SensorTimestamp on that
  same GPS timescale.

So the lag is entirely an artefact of pairing a frame with
`nav_client.latest()`, which gives a 0-52ms sawtooth averaging ~25ms —
0.139 deg of bias, over budget on its own. **The capture must buffer nav
samples and interpolate to each frame's own GPS time.** Residual is then
only the exposure-centre convention (a few ms, <0.03 deg), and a free
latency parameter in the solve can absorb even that.

Stationary capture is genuinely unbiased (bias +0.035 deg) but too noisy
alone — 405 observations and much less attitude diversity give H 0.339,
P 0.375. It earns a place as an **anchor**: a handful of deliberate stops
inside a mostly-moving session, to cross-check the moving solution.

### A claim that did not survive testing

`past_legs` generates mirrored pairs, with a comment that image-edge
distortion error "only cancels if the edge is visited symmetrically".
That was written about *distortion*, and was then cited in conversation
as if it also handled latency. It does not: mirroring the fan made the
latency bias worse, not better (-0.170 deg one-directional vs +0.326 deg
mirrored, at 50ms). The distortion claim itself remains **untested** — a
reason to keep the symmetry, not a result to rely on.

## Marker size as a free parameter (2026-09-16)

The solve carries an optional global multiplier on the assumed marker
size (`estimate_size_scale`). Recovery under the full noise model:

| session | solved size | true |
|---|---|---|
| 1 pass (~5 min) | 100.3 +/- 0.2 mm | 100.2 |
| 4 passes (~20 min) | 100.2 +/- 0.1 mm | 100.2 |

`hpr_cb` comes out identical with and without it, so the extra unknown
costs nothing. This agrees with a completely independent single-image
measurement against marker 12 (100.2mm, see below), so two routes concur.

**A wrong marker size does NOT bias this solve** — 3.3% error, held
fixed, moves hpr_cb by 0.0035 deg and the solved marker positions by 0mm.
An earlier version of this document and of solve.py's docstring claimed
the opposite. The reason it doesn't: hpr_cb is fixed by the *bearings* to
the corners while size only affects *range*, and the two are orthogonal;
with many views the bearings pin the positions hard enough that the size
error goes into the residual instead of into any parameter. It shows as
~0.8px of extra residual on clean data, which is invisible against the
~6px an INS-realistic run produces — so elevated residuals are not a
practical detector. Estimating the scale is.

Consequence: the size fix and the bore-sight are **independent**, and can
be done in either order.

### The live GAD path is not immune

aruco's GAD updates use a single-shot `tvec` whose magnitude scales
directly with the assumed size — no multi-view averaging to protect it.
Measured live 2026-09-16 against marker 12, RTK fixed:

    true range (INS + surveyed position):  1.0883 m
    range from ArUco assuming 0.097:       1.0534 m   => 100.2 mm

Camera-to-marker *distance* is independent of hpr_cb (a rotation cannot
change a distance), so this measurement is valid despite the bore-sight
being uncalibrated. config.yaml/marker-map.yaml say 0.097; the markers
are 0.100. Every GAD range is therefore 3.3% short, placing the robot
nearer the marker than it is — which is the "pulls the navigation
towards the marker" behaviour seen at the waterbutt with GNSS removed.

Not yet changed: it shifts every GAD range on a working system, so it is
Ben's call. Markers 10/11/12/17/19 were surveyed under the wrong size and
are themselves ~3% close, so they want re-surveying afterwards.

## Built (2026-09-16)

Page at `/pages/boresight`, three sections; everything behind the routes
is in `service.py`.

1. **Plan** — validates the boundary path is a box (and says WHICH corner
   or side is wrong if not), then shows each marker target with live
   range/bearing from the robot, plus, while a marker is visible, how to
   NUDGE it (`placement.move_guidance`).
2. **Drive & capture** — one button: builds the job, drives it, records.
3. **Solve** — hpr_cb with two uncertainties, implied marker size, and a
   config writer.

### Placement: panel at one end, not the centre

You cannot see a marker from behind it, so a panel at the box centroid
wastes half the area. Backed up to 90% of the way to the rear edge
(Ben, 2026-09-16): 11.15m of usable ground ahead instead of 5.87, 0.59m
wasted behind. The gain isn't range — ArUco's ~4m limit binds long before
the boundary does — it's turning room.

Facing comes from `placement.marker_targets()`, NEVER from layouts.py's
study constant: they pick opposite ends of the same axis on this box.
The two facing directions are also a near-tie (5.87m vs 5.86m clearance),
so the choice is deliberately deterministic — a flip between runs, after
the markers are planted, would send the robot round the wrong end.

### Nudge guidance

"Range and bearing from the robot" finds the spot, but can't be acted on
once a marker exists — you can't park the robot where the marker must go
(Ben). So while a marker is visible, the page also shows the correction
in the ROBOT's frame: towards/away from the robot, to its left/right, and
a rotation. Those two distances are the robot's own forward and right
axes, hence orthogonal, so they can be applied one after the other
without interacting. Poses come from surveying each detection with the
current, uncalibrated hpr_cb — irrelevant at tens-of-centimetres
tolerance, and every marker pose is a free parameter in the solve anyway.

### Driving: a JOB of straight legs and turns on the spot

The pattern is driven as `run_path` / `turn_to_heading` steps, not as one
path. This is the only structure that works, and the failures are worth
recording:

- Alternating far-ring/near-ring waypoints reverses radial direction at
  every vertex, so the turn is ~180 minus the change in bearing. With a
  110-degree sector the best possible is 70 degrees, and a constraint
  search found NO ordering covering all seven bearings under even 110.
- Rounding didn't rescue it: a 0.5m fillet on a 154-degree turn needs
  2.2m of tangent per leg; the legs are shorter, so arcs collapsed and
  ate 45% of every leg (path fell 40m -> 12m).
- A figure-8 is smooth and balanced but scored 12-39 marker observations
  against the weave's 780 — a forward-facing camera on a circle spends
  most of its time looking away from the middle.
- Turning on the spot between straight legs removes the radius
  constraint entirely (Ben, 2026-09-16) and lets the geometry the
  simulator wants be driven as-is.

**Turns must be forced left and right.** The xNAV650 does better when
turns aren't all one way (it's why the warm-up paths are figure-8s), and
`turn_to_heading` is explicitly shortest-way (turn_control.py) — so it
will NOT alternate for you. A turn wanting the long way round is split
into three intermediate headings, each itself shortest-way in the
direction wanted. Current pattern: 13 legs, 40.4m, 3.4 min/pass, turns
forced 6 left / 6 right.

jobs' continuity check warns on all twelve joins, because it skips over
intervening steps when comparing consecutive run_paths — right for
pause/water, wrong for turn_to_heading. Those warnings are filtered; a
genuine positional gap still shows, since a turn fixes heading not
distance.

### Capture: what the live tests found

Three bugs that would only have surfaced after a full session, all found
by a dry run against live data before the markers went in:

1. **`GpsSeconds` is seconds within the current MINUTE** (13.29, not
   311840). Keying the nav buffer on it rejected 100 frames of 100.
   ncomrx defines `timeOffset = GpsSeconds + GpsMinutes*60 - machineTime`
   (ncomrx.py:317), so inverting it gives each sample its machine time —
   the same clock the camera's SensorTimestamp uses. Both sides were
   already on Python's clock; nothing needed re-deriving (Ben).
2. **Quality fields are in `status`, not `nav`.** Reading them from nav
   gave None and the gate rejected all 91 time-matched frames as "not RTK
   fixed (GnssPosMode None)". The decoded LOG flattens nav and status
   together, which is what misleads.
3. **`HorizontalSpeed` doesn't exist in the live feed** — it is derived
   as hypot(Vn, Ve) only when writing the log.

And one throughput fix: nav samples arrive ~0.35s behind real time while
a frame's SensorTimestamp is ~0.05-0.2s old, so fresh frames were NEWER
than any nav sample and couldn't be bracketed — 47 of 113 frames lost.
Detections now wait in a small queue until nav catches up: 99% retention.

Capture is rate-limited to config's `max_detection_hz` (2Hz), the same
cap aruco's own loop uses. Uncapped it ran at the camera's 5Hz alongside
that loop (~7Hz of ArUco detection on a Pi) and bought nothing, since
INS error is correlated over tens of seconds.

### The solve refuses degenerate data

A stationary capture — 318 detections of all three markers, residual
**0.42px**, `success: True` — solved to a marker size of **11.25 metres**
with markers 130m away and hpr_cb at [76, 0.8, 75]. Nothing in the fit
gave it away: from one viewpoint the model trades marker distance against
marker size almost freely, fitting the pixels beautifully while meaning
nothing. `solve.geometry_check()` now refuses unless there is real
viewpoint diversity (1.5m position spread, 25 deg heading spread,
every marker seen). Heading spread is measured circularly — +179 and -179
are 2 degrees apart, not 358.

## First real run (2026-09-16, aborted for interference)

118 observations over 9 minutes, markers still lying at ground level.
Not applied, but informative:

    hpr_cb  [0.84, 1.33, -0.93] deg   split scatter [0.30, 0.016, 0.15]
    rms 17.0 px (expected ~6), max 81 px
    implied marker size 94.1 mm

- Solved marker row spacing came out **0.495m and 0.510m** against the
  0.5m set by hand — nothing told the solve that, so the geometry is
  being recovered correctly.
- Dropping the worst 30% of residuals barely moves it
  ([0.859, 1.235, -0.934]), so it isn't chasing outliers.
- One 60s window has median residual 49px against 5-16px elsewhere — a
  localised nav failure, matching the interference Ben saw.
- **The size scale disagrees with the single-image measurement** (94-95mm
  vs 100.2mm). Which is right is unknown: the single-image figure leans
  on marker 12's surveyed position, itself surveyed with the wrong size
  AND an uncalibrated hpr_cb. The free size parameter is doing exactly
  its job — failing loudly when something systematic is off.

Lesson worth keeping: **reported accuracy stays optimistic during
interference** (every surviving sample claimed 0.16-0.19 deg heading
accuracy and 7-19mm position). The quality gates did not catch the bad
window; the residual did.

## Lead-in to the start (2026-09-16)

The generated chain (build_chain) just starts at leg 0 wherever the fan
happens to put it — nothing about the pattern itself cares where the
robot begins. In practice that meant Ben had to drive the robot to the
start by hand before starting a run.

`build_job` now takes the robot's current lat/lon/heading (read from the
nav feed in `service.build_capture_job`, the same feed the capture loop
already subscribes to) and, when given, prepends a lead-in: turn towards
leg 0's start, `run_path` to it, then turn onto leg 0's own heading
before the first capture leg runs. Below `MIN_APPROACH_LEG_M` (0.3m) the
approach `run_path` step is skipped — a near-zero-length path would fail
navigate's entry check anyway — and only the alignment turn is added.
The approach turns use `want_sign=0` (shortest way): they aren't part of
the fan's own left/right balance requirement, just a one-off drive to
the pattern's actual start.

Omitting the three `robot_*` arguments keeps the old behaviour, which is
what the simulator and most of `test_drive.py` still exercise — the
lead-in only matters once there's a real robot sitting somewhere.

## Fan critique (2026-09-16)

Ben watched the actual driven pattern and raised five points. Checked
each numerically rather than by argument:

1. **Approach from both directions** (back-to-back panel, `both_sides_legs`
   + `row3h_back_to_back`, already in `layouts.py` since the original
   design pass but never adopted). Monte Carlo says this is a real win,
   not a marginal one: H 0.100 -> 0.046 deg, P 0.057 -> 0.031, R 0.051 ->
   0.038, obs 1194 -> 2266 (8 trials, seed 1). Cost: 3 more markers
   (ids 23-25) to print and place on the panel's back face, and the
   panel can no longer sit backed up against one edge for turning room
   (see placement.py's `along_axis_fraction=0.9`) since both sides now
   need approach room. Not yet decided or built — this needs Ben's
   sign-off given the extra printing/placing effort, and the placement
   backing-fraction logic would need revisiting.

2. **Rotate the panel 90 deg onto the box's short edge**, trading depth
   for a much wider sector before clipping (the box's long axis was
   giving depth nobody was using - ArUco's own range limit is 4m, and
   the current fan's R_far=3.5 already sits near the max the SHORT axis
   allows, 3.35m before margin shrink, ~2.9m after it - so the sector
   was never actually depth-limited, it was width-limited). Tested at
   half_width=75/85 deg, r_far=2.85m: NOT a clear win. Observation count
   dropped 39-44% (fewer, shorter legs fit in the 2.9m the short axis
   allows), and accuracy was mixed-to-worse (half_width=85 exceeded the
   0.1 deg target on H; half_width=75 was roughly comparable to the
   current baseline on H but worse on P/R). Only 8 trials each, so take
   the exact numbers as a rough cut, but the observation-count drop is
   geometry, not sampling noise, and it isn't a promising direction.
   Not adopted.

3. **Marker 22 (the outer marker) losing visibility fast on some
   approaches** — checked in sim: on `fan` legs (straight at the panel)
   marker 22 is visible 43% of frames; on `past` legs (which deliberately
   swing the view off to one side so a marker sweeps towards the image
   edge - that's the whole roll signal) it drops to 6%. This is the
   `past` legs working as designed, not a fault to fix by "moving the fan
   centre" - swinging the view means one outer marker goes past the edge
   while the other is what ends up near it, asymmetric by construction.
   Also confirmed: the camera's actual FOV from `shared/camera-cal.yaml`
   is ~57 x 45 deg, not the ~90 deg Ben remembered - narrower than
   assumed makes this effect, and the whole sector/oblique-angle tuning,
   more important than it looked.

4. **Slower approach, faster return** - adopted. `APPROACH_SPEED_MPS =
   0.12`, `RETURN_SPEED_MPS = 0.3` in drive.py, applied per leg by
   comparing start/end radius from the panel (decreasing radius =
   approaching = slow). Not "more data" in general - INS heading error
   is correlated over ~30s, so extra frames of the same geometry are
   close to free lunch already spent - but more of the specific frames
   where a marker is about to leave the frame, which point 3 shows is
   exactly what's scarce. `build_job`'s `info["seconds"]` now sums each
   leg's own length/speed rather than assuming one uniform SPEED_MPS,
   since legs now genuinely run at different speeds.

5. **Facing the sun** - can't be tested in sim, Ben's call on the
   ground. Worth recording: IF the box gets rotated 90 deg (point 2,
   currently not adopted), the two resulting facings are bearing 163 deg
   (camera looks roughly north) or 343 deg (looks roughly south) - 163
   is the one that also solves the sun problem, and is close to what Ben
   called "the north edge". Moot while point 2 isn't adopted; the
   current facing (73/253) is fixed by the box's long axis regardless of
   sun angle.

## Run log (2026-09-23)

For comparing one full test run against the next, ahead of a real run
with the motors now rested. A plain CSV, `data/boresight/runs.csv` —
not a database, since it's a handful of rows a season and CSV opens
everywhere without asking a service. One row per run someone actually
judged worth recording (a "Log this run" button on the solve result,
not automatic on every solve — plenty of solves are exploratory or
aborted, and the log is only useful if every row is comparable to the
others).

Columns: `timestamp` (when it was logged — yymmdd_hhmmss, deliberately
distinct from the session filename, which is when it was captured),
`session`, `n_obs`, `rotations`, `position_spread_m`,
`heading_spread_deg`, `hpr_cb_{h,p,r}`, `sigma_split_{h,p,r}`,
`sigma_formal_{h,p,r}`, `rms_px`, `implied_marker_size_m`, `notes`.

`rotations` is new: `solve.total_rotation_deg()` sums |heading change|
between consecutive time-ordered samples (de-duplicated by timestamp
first, since several markers seen in one frame share a row's worth of
`t`), divided by 360 for a count of equivalent full turns. Not the same
thing as `geometry_check`'s `heading_spread_deg` — that's the net
circular spread and caps out well under 360 regardless of how much
driving happened; this is cumulative, so it actually answers "how much
did the robot spin around today", the number worth tracking now that a
full run means a lot of turn-to-heading manoeuvres on motors that were
resting for a reason.

## Still to do

- **After calibration**: markers 10/11/12/17/19 were surveyed under
  `hpr_cb = [0,0,0]` and become stale. 12 especially — waterbutt's QC
  depends on it.
- **The 0.097 -> 0.100 marker size fix** in marker-map.yaml and
  detection.py — Ben's call, and the two size estimates should agree
  first.

## Out of scope

- Estimating `d_xc_b`. It's CAD-derived and good to ~5mm (Ben). Holding
  it fixed and reporting what a free solve would say is a diagnostic, not
  a correction.
- Estimating the camera intrinsics. That's camera/calibration.py's job
  and a separate, already-solved problem.
- Making the markers plumb or measuring their angles as an *input*. The
  solve beats a 0.5 deg spirit-level reading comfortably; the measurement
  is useful only as an independent check.

## Survey-based placement (2026-09-30 / 2026-10-01)

The page no longer tells Ben where to put the markers. He places the plank
where the light suits, points the stationary robot at it and presses
**Survey markers**: each marker's pose is taken from several sightings
(median, same survey_marker as Add Marker), giving the plank's centre and
facing, saved to `data/boresight/panel.json`. **Plan route** builds the
capture route around that plank as a dry run and checks it fits inside the
boundary; the plan view draws the boundary, the inner limit legs are
clipped to, the pattern as designed and the route as it will be driven.
Run refuses a route that doesn't fit unless "run even if clipped" is
ticked. Step 6 deletes the generated legs/jobs, never Ben's own
"Boresight limits"/"Boresight figure8".

Sessions are never deleted automatically. A trim is a note beside the
session (`<name>.meta.json`), applied by every solve and run-log row; the
recorded data is never edited. Sessions can be deleted by hand from the
Solve card.

Results so far (run log, 2026-10-01): runs agree to ~±0.5 deg within a
day and ~1 deg between days, consistent with a per-power-up INS heading
bias being absorbed into hpr_cb (see boresight-maths.md). Not yet good
enough to write to config; the robot is also due to be rebuilt, which
will change the mount.

## Trimmed fan, any boundary (2026-11-30)

First use in a new area ("Stables"), with the plank by a corner of the
boundary to make the point. Ben's changes, and what came of them:

- **Boundary: any simple polygon.** `placement.boundary_polygon` takes
  3 or more points, joins the last back to the first, drops a last
  point sitting on top of the first (so one path can be both driven and
  planned from), and refuses only a self-crossing or near-zero-area one.
  `check_box` (the old marker-placement guidance) also drops a closing
  point now - the 21 test failures against the recorded 5-point
  "Boresight limits" were exactly that.
- **No inner margin.** The boundary was recorded by driving the robot
  round it, so the robot has already been everywhere up to it.
- **Approach legs are trimmed to where the camera can see a marker**
  (and to the boundary), instead of having their ends pulled in towards
  the plank. Slow driving where nothing can be seen was wasted time.
  The test is the simulator's own visibility gates, with the active
  camera calibration (sim.py's built-in camera matrix is the old,
  July camera's). Ben first proposed stopping at a line square to the
  plank through its end marker; simulating one pass of the fan as
  designed showed the far side of one end line giving the most
  sightings of any part of the route (578, against 374 between the
  lines), while the far side of the other gave none - so a line would
  have thrown away the best approach legs on one side and still driven
  blind on the other. Trimming by visibility does what the line was for.
- **Retreat legs** (camera facing away, so they never see a marker)
  stay as fast straight moves from one approach's end to the next one's
  start. Skipped if shorter than 0.3 m.
- **13 fan directions** (was 7): the original seven plus one between
  each pair.
- **Turns still alternate left/right** (forced via turn_steps), so the
  xNAV's Kalman filter sees both; balanced to within one.
- "Fits" now means: at least one approach direction can see the
  markers, and no retreat leg crosses the boundary (possible in a
  non-convex polygon). Trimmed or dropped approach directions are
  normal and reported as such ("N of 13 approach directions used").

First plan in the Stables area: all 13 approach directions usable, 10
of them trimmed, 25 legs, turns 12 left / 12 right, 45.7 m, about 4.5
minutes per pass. Marker heights aren't surveyed, so the trimming
assumes the plank's standard 0.25 m.

## Resume a run (2026-12-02)

On 2026-12-01 the robot stuck in a drain on pass 4 and the run was over:
the stall blocked the run, the run loop stopped capturing, and jobs' own
Resume would have driven the rest of the pass with nothing recorded.

The page now shows **Resume** (next to Run and Stop) when a run has been
blocked, stopped or errored. Free the robot first (jog pad or by hand),
then press it:

- Capture restarts into the **same session file**, so one run is still
  one solve. A second header is appended; the loader keeps the first, so
  the session still shows when the run started, and the counts carry on.
- jobs resumes the job that stopped (the per-pass job, or the approach)
  from the step it stopped on, via `/control/resume`, then the remaining
  passes run as normal.
- Refused if another job has run in jobs since, or after aruco has been
  restarted (the run's details are only held in memory).

`resume_run()` in service.py, `POST /boresight/run/resume`, `can_resume`
in `/boresight/capture/status`; tested in `RunResumeTestCase`.

## Radial fan, set on the page (2026-12-03)

Watching runs, Ben saw the markers almost always on the right of the
image, with the southern one mostly out of frame. The cause was a
sequencing slip in the old build_chain: every slanted capture leg ran
from the same side of the fan to the other, so all of them slanted the
same way, and the "mirrored" second half was the same seven legs again
in reverse order. 13 designed directions were really 7, all one-handed.

Replaced by Ben's design:

- **Every capture leg drives straight in at the panel**, along one of a
  set of angles from square-on (0 deg), from an outer radius to an inner
  one. The markers stay near the middle of the image, and the outer
  ones spread towards the edges as the robot closes in, which is where
  camera roll shows.
- **Set before planning.** Plan route opens a dialog: start angle, end
  angle, step, inner and outer radius. Defaults -60 to +60 every 10,
  1.2 m to 2.5 m (closer than the old 1.3-3.5 m). The service saves the
  last settings planned with (`data/boresight/fan.json`, not the
  browser), so Build and Run use them whichever device planned; Restore
  defaults refills the dialog.
- **Order:** in on every other angle going across the fan, then in on
  the skipped ones coming back. Each drive back out goes roughly along
  the skipped angle in between. The job is a **closed loop**: a last
  drive back out to the first leg's start and a turn onto its heading,
  so every pass starts exactly where the one before ended.
- **Turns simply alternate right and left** (Ben: keep it simple; high
  turn-rate frames can be dropped afterwards, since each record carries
  Wx/Wy/Wz).
- Trimming is unchanged: each capture leg is cut to the stretch inside
  the boundary where the simulator says a marker can be seen. Its
  MAX_OBLIQUE_DEG (60) drops legs beyond about +/-60 deg, so a 180 deg
  fan currently plans the same legs as a 120 deg one. That gate is a
  guess from 2026-09; the capture sessions could measure where
  detection really fails.

On the Stables boundary with the 2026-12-03 survey the defaults give 13
capture legs (one shortened by the boundary), 26 legs in all, ~35 m and
13 turns each way per pass.

## Result applied (2026-12-04)

Five radial-fan runs (one on 12-03, four on 12-04, all at the stables markers):

| Run | H | P | R | RMS px |
|---|---|---|---|---|
| 12-03 | 1.092 | 3.081 | 0.045 | 15.9 |
| 12-04 #1 | 1.544 | 2.890 | 0.316 | 13.1 |
| 12-04 #2 (trimmed at a GNSS fault) | 0.925 | 2.832 | -0.222 | 13.8 |
| 12-04 #3 | 0.741 | 2.647 | -0.233 | 14.8 |
| 12-04 #4 | 1.298 | 2.881 | 0.280 | 19.4 |
| **Mean +- standard error** | **1.12 +- 0.14** | **2.86 +- 0.07** | **0.04 +- 0.12** | |

`camera_extrinsics.hpr_cb` is set to `[1.12, 2.86, 0.04]` in the robot's
`config.yaml`. Each run's heading scatters by about +-0.3 deg, which is the INS
heading's own wander (its reported accuracy was 0.15-0.2 deg), not the camera.
Averaging more runs gains little: halving the heading's standard error would
take about 20 runs. A run-to-run link with the xNAV's dual-antenna angle (AtH,
now logged with every detection) looked possible after two runs but didn't hold
up over four.

The standard errors cover only the scatter between runs. Anything common to all
five isn't included: the marker layout and survey, `d_xc_b`, the camera
calibration. Excluding the GNSS-hold periods from run 4 changed H by 0.003 deg.

The marker map (markers 10, 11, 12, 17) was surveyed with `hpr_cb` at zero and
has deliberately **not** been re-surveyed (Ben). Marker 12 is the map origin, and
re-surveying it could cause more trouble than it fixes. It is re-surveyed only
if a problem traceable to it shows up.

Redo the bore-sight if the camera or the xNAV is moved.
