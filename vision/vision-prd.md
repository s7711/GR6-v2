# vision

Visual navigation beyond aruco markers: build a map of natural landmarks
from recorded drives, then work out the camera's pose from a new image
against that map, and compare it with the INS. Started 2026-12-05.

A library and scripts (map making, run by hand for now), plus a small
web service, `vision` (port 8015, robot-vision.service, 3-D surface icon
in the manager), for viewing maps. The viewer lives here rather than as
an aruco page (Ben, 2026-12-06): aruco is the live pose service, and
loading a map (hundreds of MB, a CPU-heavy first colour pass) mustn't
run inside it. The agreed path (Ben, 2026-12-05):

1. **Recording**: done, the `recorder` service.
2. **Pre-processing**: making maps offline. Later a recorder button,
   so maps are built overnight on the Pi.
3. **Offline replay**: localise recorded frames against a map and
   compare with the INS. That's where this is now.
4. **Real-time pose**: later, inside aruco, renamed "Visual Pose",
   sharing this code. The target is an INS position update (GAD) within
   1 s, so 0.5 s of processing per image. (Ben, 2026-12-07: the 1 s
   also covers getting the frame, moving the data, sending the GAD and
   the xNAV scheduling its Kalman update. The xNAV's update delay could
   be lengthened but he'd rather not: with ~1 cm/s velocity accuracy,
   each second of delay costs about 1 cm.)

Recovery (getting unstuck) and wheel slip are separate work.

## Layout

- `common.py`: camera calibration scaled to the recorder's 640x480
  frames, recorded frames with their INS camera poses (same geometry as
  aruco/coords.py: hpr_cb, d_xc_b), and the INS horizon mask.
- `orb_map/`: the first map-making method (masked ORB). Each future
  method gets its own sibling folder, so they can be compared.
  - `tracks.py`: keyframes, ORB above the horizon, pair matching
    checked against the INS relative pose, union-find into tracks.
  - `triangulate.py`: all tracks at once (numpy), INS poses fixed,
    Gauss-Newton on reprojection error with pixel sigma 1.2^octave,
    outlier rounds, per-landmark covariance.
    `test_triangulate.py` checks it on synthetic data, including that
    the covariance is honest (NEES ~3).
  - `localise.py`: replay frames against a map. PnP RANSAC with no
    prior, so the pose is from vision alone; writes JSON and a plot.
- `capture_grid.py` (+ `test_capture_grid.py`, `templates/pages/capture.html`):
  plans and saves capture-grid jobs - the Capture grid page (see below).
- `app.py` + `templates/pages/map.html`: the vision service's Map page.
  - A three.js 3-D view (three.js vendored under shared/web/static/vendor)
    of a map's landmarks and its keyframe cameras.
  - Colour by image, uncertainty, observation count or height, with an
    uncertainty filter.
  - Click a landmark to see its thumbnails, or a camera or thumbnail to see
    that image with its ORB features, map observations and INS
    projections. In the image, click a green observation to switch to that
    landmark.
- `orb_map/guided.py`: guided matching (search by projection).
  `survival.py` shows which guided matches survive triangulation, by
  Hamming distance. `coverage.py`: how often a map re-finds one spot
  (e.g. the wall light), for comparing tests. `tracks.py --orb-scale`
  shrinks frames before ORB; the scale is stored in the map
  (kf_orb_scale) and used by every later step and the viewer.
- `orb_map/build.sh <data> <detector> [tracks.py options]`: the standard
  sequence of maps (below), logged to `data/logs/<data>_<detector>.log`.
- `colmap/`: COLMAP maps. `build.sh <tracks_map> <data> [sift|xfeat|xfeatN]`:
  `prepare.py` (keyframe images, calibration, INS-chosen pairs) and
  COLMAP's SIFT, or `xfeat_import.py` (XFeat features and mutual-nearest
  matches, top_k N); verification and mapper (the `colmap` command, or
  COLMAP 4 via `c4_build.py` with `MAPPER=colmap4`, optionally with the
  INS positions as priors, `PRIOR_SIGMA`); then `to_map.py` (align to the
  INS, compare, write `<data>_<mapper>-<det>_sfm` with COLMAP's poses,
  INS poses beside them), triangulate.py, and for XFeat
  `xfeat_landmarks.py` (landmark descriptors for localise.py).
  Workspaces in `data/colmap/`. The viewer shows the INS cameras in
  orange, joined to COLMAP's. Maps made before 2026-12-08 on the build
  machine are named `grid1_nilsen-*` (3.10) and `grid1_c4*-*` (4.2).
- `SETUP.md`: setting up the robot and a build machine (`setup.sh`) and
  the pipeline step by step. `remote/`: run builds on the build machine
  from the robot (`push.sh`, `run.sh`, `wait.sh`, `pull.sh`).
- `data/`: git-ignored. Maps hold real garden positions, and the
  viewer caches colours from the pictures.
  - `data/maps/<name>/`: one folder per map: `tracks.npz`, `map.npz`,
    `info.json`, caches (`features.npz`, `colours.npy`) and replays
    (`replay_<data>.json/.png`).
  - `data/logs/`: build logs; `old_scripts/` holds the hand-written run
    scripts used before build.sh.

## Map names and history (agreed with Ben, 2026-12-06)

`<data>_<detector>_<steps>`, e.g. `grid1_orb-f40_tgmgm`:
- **data**: a named data set in `common.DATASETS` (grid1, fig8, ...).
- **detector**: `orb-f20` (ORB, FAST threshold 20, 640x480),
  `orb-f20-320` (frames shrunk to 320x240), later `gftt`, `akaze`,
  `xfeat`...
- **steps**, one letter each in order: `t` tracks + triangulate, `g`
  guided matching (Hamming 80; another limit is named, `g64`), `m`
  merge duplicates. The standard sequence is `t`, `tg`, `tgm`, `tgmg`,
  `tgmgm`; the last is the one to compare.

Every script records its step in the folder's `info.json`: time,
command, settings, inputs and results. A folder derived from another
copies that one's steps first, so each info.json holds the whole
history. info.json also has a free-text comment, and `created`, which
orders the viewer's map list (newest first). The viewer's "..." button
beside the map list shows all of this, and the comment can be edited
there. Maps from before this (2026-12-06, tests 1-8) were moved into
folders, with their results recomputed from the map files.

## Why masked ORB

- **Benchmark (2026-12-05).** ORB, SIFT and XFeat were considered.
  SIFT took 270-370 ms per frame and was no better. SURF is non-free.
  XFeat is untested: loading it through torch.hub needs Ben's say-so.
- **Masking.** The INS attitude gives the horizon, and only features
  above it are used. Gravel and grass are useless for pose; walls,
  roofs, cars and the greenhouse are what stays put.

## What's been learnt

- **Line drives make poor maps.** Driving along a line, the camera
  mostly moves towards what it sees, so there's little parallax. The
  median triangulation angle was about 2 degrees, and landmarks were
  uncertain along the line of sight by about 0.5-0.8 m.
- **Stitching recordings needs the INS to agree with itself.** At 7 m,
  the 2.5-3 px rejection limit is about 3 cm or 0.2 degrees. Ben
  (2026-12-06): on this robot, expect excursions of up to about 1 degree
  of heading and several cm of position. That's because of the 0.4 m
  antenna baseline, heavy multipath and low speed. The errors aren't
  white. So the INS isn't tight truth, and maps should come from one
  continuous drive for now. Later, maps should estimate pose
  corrections rather than reject every disagreeing observation.
- **Feature precision isn't the limit.** Rejection rates were the same
  at every ORB octave.
- **Long chained tracks collect wrong matches.** Union-find refuses
  merges that would put two features of one image in one track. Gating
  new observations against a track's predicted position would be
  better.

## The capture grid

Ben's design (2026-12-06), on "Stables boresight boundary":
- zigzag lines 0.5 m apart, in 4 directions (0, 90 and the two 45s);
- each leg a straight `run_path`;
- turns on the spot between legs, forced alternately left and right
  using boresight's `turn_steps`. The xNAV prefers balanced turns.

A single path can't do this: pure pursuit can't reverse.

Planner (2026-12-07): the vision service's **Capture grid** page
(capture_grid.py). Any **convex** boundary path (Ben: cover bigger or
concave areas with several convex boundaries and merge the maps);
spacing, speed, angle step (30/45/60/90 - it divides 180, since a line
and its reverse are one set) and the edge that sets the first
direction. The closing point and crossing edges are handled by
boresight's boundary_polygon; concave corners are refused by number.
Saves "Vision grid <boundary>" and its legs; won't overwrite a job that
is running or waiting to resume. The 2026-12-06 runs used the old
script's job "Vision grid stables" (same 87 legs as the page plans).

The runs on 2026-12-06:
- **0.3 m/s** commanded (faster on concrete): 31 min.
- **0.15 m/s**: stopped twice and finished with Resume. The stops were
  a "couldn't reach navigate" timeout during a system stall, and a
  stone jam.

## Results so far (2026-12-06)

- **Grid map at 0.3 m/s**: 75,907 landmarks; median triangulation
  angle 7.2 degrees; worst-axis sigma median 0.19 m (p10 3.5 cm).
- **Figure-8 frames against that map**: 100% solved, median horizontal
  error vs INS 8.4 cm, 92% within 25 cm.
- **Slow-grid frames against the first grid map**: 3,856 of 3,860
  solved, median 10.7 cm, p90 41 cm.
  - Holding attitude at the INS's made it worse (26 cm). So the INS
    attitude error, about 3 degrees IQR in heading difference, matters
    at these ranges.
- **Speed**: 0.3-0.4 s per frame using the 24,500 landmarks with sigma
  under 10 cm. With all of them, over 1 s.

## Test log

Every test below uses the first grid run (recording 261206_101653, 921
keyframes). The figure-8 replay is recording 261206_100947, 130 usable
frames. Maps are in data/maps/ under the names given; the viewer lists
them. Landmark numbers belong to one map: the wall light is 4903 in
grid1_orb-f20_tgmgm but 2560 in grid1_orb-f40_tgmgm.

**The yardstick problem.** Replay error is measured against the INS,
which wanders by several cm and up to about 1 degree (Ben). From
grid1g on, map quality improved a lot while the replay stayed at about
8-9 cm. That's probably the INS floor, not vision. A better yardstick
is still to do (see the queue).

| # | Test | Why | Map | Result |
|---|---|---|---|---|
| 1 | Masked ORB, pair matching + union-find | First map | grid1_orb-f20_t | 75,861 landmarks, median 5 obs, sigma median 19 cm. Replay 8.5 cm |
| 2 | ORB octave vs rejection (line-drive data) | Is feature precision the limit? | - | No: about 63% rejected at every octave |
| 3 | Guided matching, Hamming <= 64 | ORB missed most sightings (wall light: 3 of 129 views) | grid1_orb-f20_tg64-v1 | 40,117 landmarks, median 8 obs, sigma 8.4 cm. Replay 8.9 cm. Wall light only 5 views: ORB fails to detect it (28 views) or to recognise it (88 views, >64 bits) |
| 4 | Hamming limit 64 / 80 / 100 | Allow weaker matches inside the window? | grid1_orb-f20_tg64, _tg, _tg100 | Only +10% matches. Survival falls from 72% (0-30 bits) to 25% (91-100). Keep about 64-80. Even 0-30 bit matches lose 28%: INS-pose error in the gate |
| 5 | Merge octave duplicates + multi-scale guided matching | Ben: one corner, many landmarks (ORB detects it at several octaves) | grid1_orb-f20_tgmgm | 23,690 landmarks, median 11 obs, sigma 6.2 cm, tri angle 21 deg. Wall light = landmark 4903, 26 obs. Replay 8.5 cm, 255 ms/frame. About 30k coinciding pairs remain (merge refused: >30 cm apart or contradicted). Wall light (coverage.py, within 15 cm of 4903) matched in 52 of 148 in-view keyframes (35%) |
| 6 | ORB on 320x240 (tracks.py --orb-scale 0.5), same pipeline and pixel gates as 5 | Ben: too many, too fine features | grid1_orb-f20-320_tgmgm | 16,438 landmarks, median 13 obs, sigma 7.6 cm, tri angle 23.5 deg; 14k coinciding pairs left (half of 5). Replay 12.3 cm (worse), 94 ms/frame (2.7x faster). Wall light worse: 24 of 148 (16%). 101 of its 148 views put it within 62 px of the frame edge, which ORB skips at 320x240 (31 px border at its own scale); a feature within 10 px of it in 49 views vs 78 at 640. Ben, in the viewer: same feature, but 5-10 cm of scatter in where it's detected (no sub-pixel positions; residual 3.3 vs 2.4 px). Dropped |
| 7 | FAST threshold 40 (tracks.py --fast-threshold 40) at 640 | Fewer, stronger corners, keeping fine-octave precision. At 20 the 1,500 budget, not the threshold, limits busy images | grid1_orb-f40_tgmgm | 14,116 landmarks, median 11 obs, sigma 5.3 cm, residual 2.1 px, 16.5k coinciding pairs left. Replay 8.3 cm, 148 ms/frame. Wall light is one landmark (2560, 21 obs): 21 of 148 (14%) |
| 8 | FAST threshold 60 | As 7, further | grid1_orb-f60_tgmgm | 6,499 landmarks, sigma 4.9 cm, 6k pairs left. Replay 10.1 cm, 75 ms/frame. Wall light one landmark (6035, 11 cm off, 15 obs): 10% |
| 9 | COLMAP 3.8 own pipeline (colmap/build.sh): SIFT 4,096/image, 16,518 INS-chosen pairs, incremental mapper + BA, calibration fixed | Benchmark map and a yardstick for the INS independent of our code | grid1_colmap-sift_sfm | All 921 keyframes registered in one model (SIFT 23 min, matching 2 h 25 min, mapper 2 h 45 min on 4 threads). 11,056 pairs verified. After a best-fit similarity to the INS (0 outliers): horizontal 5.0 cm median, 9.1 cm p90, 15 cm max; vertical 1.0 cm; heading median 0.06 deg, IQR 1.3 deg, p95 1.6 deg; roll/pitch IQR 0.15 deg. Most of the horizontal difference is a constant 3.9 cm along the camera's forward axis, the same at every speed (so not latency): the INS-to-camera lever arm is probably about 4 cm too far forward. Without it: 3.5 cm median, 6.7 cm p90. Map (triangulate, flat sigma, gate 4, min 3 obs, COLMAP poses): 78,436 landmarks, median 6 obs, reprojection 0.42 px median. Wall light: 53 landmarks within 15 cm, seen in 134 of 148 in-view keyframes (91%, vs 35% best ORB) |
| 10 | COLMAP XFeat builds: 4096 on amundsen (COLMAP 3.8); SIFT 4096, XFeat 2048 and 1024 on nilsen (COLMAP 3.10, 8 threads) | XFeat as the map's detector; fewer features; a faster machine | grid1_colmap-xfeat_sfm, grid1_nilsen-sift_sfm, grid1_nilsen-xfeat2048_sfm, grid1_nilsen-xfeat1024_sfm | All register 921/921. Horizontal vs INS (all frames, not only alignment inliers): XFeat 4096/3.8 median 5.1, mean 5.3, max 13.7 cm; XFeat 2048/3.10 3.3/3.6/15.0 cm; XFeat 1024/3.10 3.4/3.8/14.2 cm; SIFT/3.10 2.6 cm median but 134 frames over 20 cm and 6.2 m max (one north-east stretch underground - Ben in the viewer). **Forward camera-axis offset: -3.7/-3.9 cm with 3.8 (XFeat and SIFT), -0.8 and +0.1 cm with 3.10 (XFeat 2048/1024), in every speed band** - it came from COLMAP 3.8, not the lever arm or lens. XFeat 1024 still has a north error that varies with direction of travel (+3 cm going west, -4 cm going east, east error flat): not body-fixed. Build times: XFeat 4096 on amundsen about 28 h (mapper 25 h); on nilsen SIFT 5.0 h, XFeat 2048 4.3 h, XFeat 1024 1.5 h. nilsen's 3.10 logs hundreds of "CHOLMOD: matrix not positive definite" solver failures (none on 3.8) that slow its mapper. XFeat reprojection 1.3-1.6 px vs SIFT 0.5 px, but tighter landmarks (sigma median 6-7 cm vs 10 cm). Ben: 4096 keeps landmarks on the plain painted stable doors that 1024 loses - per-image top_k spends the budget on texture |
| 11 | Localise grid2 (other drive, same afternoon) against grid1_nilsen-xfeat1024_sfm: XFeat 1024 per frame, mutual-nearest match to landmark descriptors (colmap/xfeat_landmarks.py: mean of the observations' cached XFeat descriptors), PnP RANSAC with no pose prior; all landmarks / sigma < 10 cm / < 5 cm | Ben: does the map position a different drive, and does keeping only well-placed landmarks help? | grid1_nilsen-xfeat1024_sfm | 3,610 frames (turns over 5 deg/s skipped), **all solved**. All 38,696 landmarks: horizontal median 3.9, mean 4.4, rms 5.2, p95 9.1, max 37 cm; 96% within 10 cm; bias N +0.3, E +0.1 cm. Sigma < 10 cm (23,305): 4.0/4.6/5.6/9.9/40 cm. Sigma < 5 cm (14,538): 4.1/4.7/5.8/9.9/69 cm. So dropping uncertain landmarks costs a little accuracy and saves matching time (51 -> 30 -> 20 ms on nilsen). Time per frame on amundsen (61-frame sample, 4 torch threads, nice 19): 1.1 s = XFeat 839 + matching 244 + pose 7 ms; on nilsen 175 ms. Vision heading minus INS: median +0.7 deg, IQR 3.0 deg; holding the attitude at the INS's and solving position only gives 27 cm median - the INS attitude and the map disagree by around a degree or more |

Side findings:
- **No dual-antenna heading on 2026-12-06** (found 2026-12-08). Every
  recording that day - fig8, grid1, grid2 - has GnssAttMode 0 and the
  xNAV's own heading accuracy at 0.7-1.5 deg; every recording on 12-05
  has modes 23/24 and about 0.2 deg. The xNAV config is unchanged since
  the 12-04 snapshot, so it wasn't a setting. Position was RTK fixed
  (mode 6) throughout. Consequences: grid2's vision-minus-INS heading
  (IQR 3 deg) is a slow wander that follows the robot's facing (medians
  from -2.6 to +2.8 deg by 45-deg sector), while vision's own heading
  changes only 0.2 deg frame to frame - the INS heading, not vision, is
  the noisy one. grid1 against its own map shows the same kind of
  pattern, smaller (-0.7 to +1.7 deg). The INS-prior builds use
  positions only, so they aren't affected; heading-based comparisons
  from 12-06 are. Cause to be checked on the robot (Ben).
- **Covariance is optimistic about 3x.** Duplicates of one corner sit
  11-14 cm apart while each claims 1-4 cm, because INS poses are taken
  as exact.
- **Recorder frames were saved with red and blue swapped** until
  2026-12-06. Fixed in recorder/frames.py; old recordings are marked by
  the absence of `rb_swapped` in meta.json.

## Queue (in order, agreed with Ben unless marked)

Ben (2026-12-06): we're tuning to one courtyard on one gloomy day.
Choices should be judged across days and light (map from one day,
frames from another), so more grid runs in other light are needed
before settling on a detector. Prefer settings that adapt per image
over fixed thresholds.

1. **Feature selectivity in ORB**: done as far as it goes (tests 6-8):
   FAST 40 is the best ORB setting; 320x240 dropped (no sub-pixel).
   One-feature-per-spot suppression across octaves was not tried.
2. **COLMAP as the benchmark map builder and yardstick** (Ben,
   2026-12-06): COLMAP 3.8 (Debian package, CPU only), SIFT, our
   calibration fixed. Its camera track is solved from the images alone,
   so after a best-fit similarity to the INS the remaining difference
   measures INS + vision error independently of our code. Then, if it
   works, COLMAP as the map builder with our own features imported
   (keypoints + matches), so the live detector can be fast. (Newer
   COLMAP has ALIKED + LightGlue built in; Debian's 3.8 doesn't.)
3. **XFeat** (Ben's OK to install, 2026-12-06): PyTorch 2.15 CPU in
   ~/venv-torch (kept out of the services' venv), XFeat cloned to
   ~/xfeat (Apache-2.0, weights included). Compare against the history
   in data/maps, and on the 0.5 s budget.
4. **Better yardstick** beyond COLMAP: stationary scatter, aruco markers,
   smoothness along legs.
5. **INS pose error in the map**: bundle adjustment with the INS as a
   prior (COLMAP's result shows how much it matters). Would fix the
   optimistic covariance and the rejected good matches.
   Ben (2026-12-08): also fixes the map's orientation and position
   directly (grid2 against grid1's XFeat map shows a ~1 deg heading
   difference), and lets maps that are only joined through the INS hang
   together - e.g. map indoors and leave by a different door. Newer
   COLMAP releases have position priors in the mapper (check what
   nilsen's 3.10 offers); otherwise our own BA. Weight the INS loosely:
   a map pulled hard onto the INS would feed the INS's own errors back
   to it as vision updates (5b).
5a. **The 4 cm forward offset and lens self-calibration** (to
   investigate, not scheduled; Ben 2026-12-07). **Update 2026-12-08: the
   offset comes from COLMAP 3.8, not the camera** - the same grid1 build
   with COLMAP 3.10 (nilsen) gives forward -0.8 cm (XFeat 2048) and
   +0.1 cm (XFeat 1024) in every speed band, against -3.7/-3.9 cm with
   3.8 for both XFeat and SIFT (test 10). The steps below drop down the
   list; kept for the record. COLMAP's cameras sit a
   constant ~3.9 cm behind the INS camera point along the forward axis,
   at every speed (test 9). The CAD confirms d_xc_b and the antenna
   lever arm, and the xNAV outputs its measurement point, so suspect our
   fixed lens calibration (9 parameters; k3 = -0.29 is large). Try
   `colmap bundle_adjuster` on the SIFT model with the intrinsics freed,
   then compare parameter shifts, reprojection error and the offset;
   check the new calibration on another recording. Matters because a
   consistent vision-vs-RTK offset would be absorbed by the Kalman filter
   as e.g. an accelerometer bias.
   Order agreed with Ben (2026-12-07): (1) self-calibration as above;
   (2) aruco cross-check from the boresight runs (1-3 m range, where a
   focal-length error acts differently); (3) recalibrate the lens with
   the board reaching the corners. Last resort: a rear camera (second Pi
   over ethernet) - an error in camera axes would flip sign between the
   two, one in body axes wouldn't. Ben would fit that rather than turn
   the existing camera (which would mean redoing the boresight).
   (4) Ben (2026-12-07): localise against the COLMAP map using only the
   "expected good" landmarks (sigma under 5-10 cm - plenty of them for a
   fix) and see whether the 3.9 cm changes. If it shrinks, the offset
   comes from poorly placed (distant, narrow-angle) points; if not, from
   the camera or calibration. localise.py already has --max-sigma; it
   would also cut time per frame for the live pose.
   **If the lens calibration changes (shared/camera-cal.yaml), the
   boresight (hpr_cb) must be redone** - it was solved with the old one.
   Either re-solve from the saved boresight sessions
   (aruco/data/boresight/*.jsonl keep each detection's raw marker-corner
   pixels and INS pose; not swept, back to 2026-09) with the new
   calibration, or drive the radial fan again. Ben (2026-12-07): adopting
   COLMAP's self-calibration is an option if it holds on a second
   recording; he may also get a ChArUco board made or borrowed (the
   current 4x6 checkerboard has to be fully in view, so the image
   corners were never covered).
5b. **xNAV with vision updates instead of GNSS** (Ben, 2026-12-07; to add
   once a cross-day map is trusted): GAD position (and heading) from
   visual pose with GNSS off, RTK as the truth.
5c. **Live pose speed** (Ben, 2026-12-08: not yet - accuracy first).
   Baseline: grid2 frames against grid1's XFeat-1024 map take 1.1 s per
   frame on amundsen (XFeat 839 ms, matching 244 ms, pose 7 ms; 4 torch
   threads, nice 19, robot services running) against the 0.5 s target.
   Options, cheapest first:
   - ONNX Runtime in place of PyTorch (XFeat exports to ONNX; on ARM
     often around 2x faster), then 8-bit quantisation;
   - smaller input: XFeat took 304 ms at 480x360 and 169 ms at 320x240
     (PyTorch) - needs a map built at the same size, or a check of how
     well a full-size map matches;
   - XFeat at 512 features per frame (Ben): less matching, fewer
     landmarks; build a 512 map and localise grid2 against it as for
     1024;
   - matching: only landmarks under a sigma limit, and a cheaper
     candidate selection (see 7);
   - hardware last: Pi 5 in the next robot rather than a refit.
6. **Landmark summarisation** (Ben): fewer, reliably re-found landmarks
   with good spread. Needs more runs on different days and in different
   light.
7. Later or optional:
   - other learned features (SuperPoint + LightGlue, ALIKED);
   - warped-patch matching (PTAM-style);
   - lines and regions (MSER; colour, e.g. the green cherry picker);
   - faster candidate selection for localisation;
   - recorder: don't write a frames.jsonl row for a frame the writer
     dropped (seen 11:59:47 on 2026-12-06 during a system stall).
