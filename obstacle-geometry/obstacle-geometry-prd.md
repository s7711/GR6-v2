# PRD: obstacle-geometry

Status: first version built 2026-12-18, observe only. Not yet run live.

## Why

Obstacle detection lets the robot explore without someone watching
(Ben, 2026-12-18: a higher priority than teach-and-repeat). This app is
the geometric approach: heights above the ground from camera motion,
with no learning. A learned approach, if it comes, is a separate app
(Ben: "keep everything separate").

Out of scope: stones that jam the wheels. The camera can't see them and
they are a robot problem (Ben); recovery (reverse 0.5 m, forward again)
is for a later recovery module, so the grid keeps about a metre behind
the robot.

## How it works

1. **Frame pairs.** Each camera frame (at most every 0.4 s) is paired
   with the newest earlier frame at least 4 cm away and no more than
   1.2 s old. A parked robot makes no pairs.
2. **Flow.** OpenCV DIS dense flow, newer to older and back; samples
   every 8 px of the newer frame, kept if the two directions agree to
   1 px.
3. **Pose refinement.** The INS gives each frame's camera pose, but the
   relative rotation between two frames is off by ~0.2 deg and the
   direction of travel by several degrees on gravel (vibration, rolling
   shutter; it does not follow the yaw rate, so it isn't a plain timing
   offset). A pixel is 0.06 deg. So the newer frame's attitude and the
   direction of travel are refined to fit the flow (Sampson error,
   Huber weights); the INS keeps the older frame's attitude and the
   baseline length (the scale). A pair is refused unless 93% of the
   flow fits within 1 px, the direction moved at most 8 deg and the
   rotation at most 1.5 deg.
4. **3-D points and their uncertainty.** Midpoint of the two rays; the
   sigma comes from turning one ray by 0.7 px in the epipolar plane.
   Points near the direction of travel (straight ahead, far away) get a
   large sigma and don't vote: a single camera moving forward can't
   range them until they are close or the robot turns.
5. **Ground.** Heights are measured in the newer frame's body frame
   from the plane the robot stands on (6.5 cm below the IMU, measured
   from the replays; the camera is ~13.5 cm above the ground), or a
   RANSAC plane fitted to the near points when there are at least 150
   inliers, it tilts less than 8 deg and is within 5 cm of the robot's
   own plane under the robot.
6. **Grid.** 5 cm cells in map north/east around the robot. Each pair
   votes once per cell: obstacle if most of the cell's confident points
   are more than 8 cm above the ground (and 3 sigma), ground if most are
   within 4 cm. Clamped log-odds; two agreeing pairs make an obstacle.
   Cells more than 4 m away or 1.2 m behind are forgotten (Ben:
   remembering or forgetting is fine either way).

## Interface

- Page `/` (Live): the grid around the robot, heading up, and the
  latest pair's frame with its points (green ground, yellow 4-8 cm, red
  higher); Start / Stop / Clear grid; nearest obstacle ahead in a
  0.5 m corridor.
- `GET/POST /api/live` (`{"run": bool, "clear": bool}`),
  `GET /api/live/grid`, `GET /api/live/frame.jpg`, `/ws/live` (status +
  grid at 2 Hz).
- Log: `data/logs/*.jsonl`, one record per pair (fit, refusals, points,
  obstacle cells, nearest ahead, ms). No positions in it.
- Config: `services.obstacle-geometry` (port 8016, `run_at_start`);
  camera mounting from `aruco.camera_extrinsics`; calibration from
  `camera/data/calibration.yaml`.
- `replay.py REC_DIR OUT_DIR` runs the same code over a recording and
  writes frame + grid pictures.

## Results so far (replays of 261218_093915, 2 Hz recording)

- Flat gravel at 1-2 m: within ~1.5-2 cm (median) of the plane once the
  pose is refined; 55% of pairs kept by the gate, about 1 in 10 of
  those still poor - the two-pair rule keeps the grid clean.
- ~0.19 s per pair on a Pi 5 (DIS medium, 640 x 480).
- Recordings are only 2 Hz: ~0.12 m between frames is too far for the
  flow in the bottom third of the image (gravel under 0.8 m moves too
  far and blurs). Live pairs are 0.2-0.4 s apart, so expect better.
- Not yet tested against real obstacles - the grid runs rarely come
  within 3 m of a wall or car while driving straight.

## First live run (hassel, 2026-12-18 afternoon)

- Live on hassel since 2026-12-18: ~0.27 s per pair, ~2.5 pairs/s
  while driving, image fit ~0.99. With vision-maps live also running,
  hassel stayed ~80% idle.
- The first settings marked ~320 obstacle cells, and robot drove
  through them. Scored on recordings by obstacle cells the robot later
  drives over (certainly false):

  | | figure-8, concrete (261218_132333) | gravel (261218_110651) |
  |---|---|---|
  | 0.25-3.5 m, all pairs vote obstacle | 178 | 813 (0.5-3.5 m) |
  | 0.5-2.0 m, no obstacles from robot-plane pairs | 15 | 1 |

  - Beyond ~2 m ground reads high: height p90 2.5 cm at 1.5-2 m,
    9 cm at 2.5-3 m, 15 cm at 3-3.5 m, while sigma_z said ~1.5 cm.
    So obstacle votes stop at 2 m, and start at 0.5 m.
  - Pairs whose plane fit fails (robot-plane fallback, 30-60% of
    pairs) carry most of the remaining errors, so they now vote
    ground only.
  - Tried and rejected: loosening the travel-direction gate (worse at
    every setting: large direction changes really are bad pairs), and
    fitting the plane on sigma_z instead of 3-D sigma (more planes, but
    on gravel 39 false cells instead of 1: the strict fit is a useful
    pair check).

## Multi-frame triangulation (added 2026-12-19)

The labelled test: job "Obstacle approaches pool", 22 straight 2 m
approaches at 15 deg steps to three 20 cm plant pots, stopping 0.6 m
short, five runs on 2026-12-19 (sun). Each recording has the pots'
positions (obstacles.json). Scored by replaying the live pipeline, the
grid cleared at the start of each approach.

- Single pairs put tall points on a pot out behind it: near the
  direction of travel a 0.12 m baseline gives little parallax, so range
  along the ray is poor (the pair's sigma_z gate doesn't see it - the
  error is mostly horizontal). Longer gaps in one flow fail on the near
  pot.
- multiframe.py chains the flow of the last LINKS pairs (each already
  checked forwards-backwards), follows each point back as far as it
  goes, and triangulates it from all its rays with the refined relative
  poses, anchored on the newest frame's INS pose. Per-ray angular noise
  is set so two rays give the pair method's sigma (measured ratio
  0.92-1.04), so grid.py's thresholds are unchanged. ~17 ms per frame on
  a Pi 5 on top of the ~245 ms pair.
- Results, 110 approaches (runs 1-5), live-style 0.4 s steps:

  | links | pot seen | first seen | red at stop | cells behind pot (median) | false cells |
  |---|---|---|---|---|---|
  | 0 (pairs) | 105 | 2.00 m | 98 | 30 | 1237 |
  | 1 | 107 | 1.89 m | 95 | 28 | 856 |
  | 2 | 107 | 1.91 m | 97 | 22 | 634 |
  | 3 | 105 | 1.89 m | 96 | 20 | 549 |
  | 4 | 105 | 1.89 m | 96 | 18 | 527 |

  Live uses 4 (pot points get ~3.5 rays on average). Some of the
  remaining "behind" cells are real: the pool area's wall and edge lie
  just beyond the boundary used for scoring. The pool sweep map (pool2)
  is for scoring against those.

## Tall points outweigh ground (2026-12-20)

Run 6 (same pots, morning, the first with links 4 live) missed two
approaches that pairs saw. The pots' points were there, but each 5 cm
cell takes a per-pair majority of tall against confident ground points,
and multi-frame triangulation makes far more of the points round a
pot's base confident ground, so they outvoted it. grid.py now counts each
tall point OBS_WEIGHT times. 132 approaches (runs 1-6):

| | pot seen | first seen | red at stop | behind | false cells |
|---|---|---|---|---|---|
| pairs | 127 | 2.02 m | 119 | 32 | 1529 |
| links 4, weight 1 | 125 | 1.89 m | 116 | 19 | 667 |
| links 4, weight 2 | 128 | 1.90 m | 123 | 22 | 763 |
| links 4, weight 4 | 129 | 1.91 m | 128 | 24 | 822 |

Weight 4 chosen. The boundary run (below) barely moves with the weight.

## Boundary run (2026-12-20)

Job "Boundary approaches pool": 23 straight 2 m approaches square to the
pool-area boundary and the sundial, stopping 0.45 m inside the drawn
line (skipping the north grass edge and the lobe towards the stables).
Truth is the pool2 vision map: cells with at least two well-placed
landmarks 8 cm - 3 m above the ground under the map's keyframes
(bird's-eye in data/birdseye/). Red cells on ground the robot has driven
over are certainly false. Links 4: structure seen ahead on 22 of 23
approaches, first at a median ~1.8 m; false red cells per approach
median 0-1 (weight 1: 61 in all, weight 4: 86).

## Objects and the height threshold (2026-12-20)

Objects run (261220_123604 + 123816): the pots swapped for a brick lying
flat (6-7 cm, brown spot), a plain cardboard box (9 cm, grey) and a hose
reel on legs (black; stops 0.75 m short). With 4 links the heights are
precise enough that the threshold decides: points on the brick top out
at ~5 cm and on the box at ~7.6 cm (heights read ~1.5 cm low at an
object's top), so at 8 cm the brick was "correctly" ignored.

| threshold | reel | brick | box | false cells, objects / pots 5+6 | boundary, red on driven ground |
|---|---|---|---|---|---|
| 8 cm | 6/6 | 1/10 | 4/7 | 109 / 289 | 86 |
| 6 cm | 6/6 | 2/10 | 7/7 | 172 / 364 | 104 |
| 5 cm | 6/6 | 9/10 | 7/7 | 201 / 403 | 111 |

(approaches where seen.) OBS_H_M is now 5 cm (FREE_H_M 3.5 cm). Ben: the
robot can't climb even ~2 cm, which this method can't separate from
gravel yet.

## Next

- Watch it live during normal runs.
- Different objects (flat-sided, low) at the pot positions, then other
  positions.
- Then: navigate reads "nearest obstacle ahead" (stop and hold), and
  later plans around the grid.
