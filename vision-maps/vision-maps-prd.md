# vision-maps

Visual navigation beyond aruco markers: build a map of natural landmarks
from recorded drives, then work out the camera's pose from a new image
against that map, and compare it with the INS. Started 2026-12-05.

A library and scripts (map making, run by hand for now), plus a small
web service, `vision-maps` (port 8015, called `vision` until 2026-12-15; robot-vision-maps.service, 3-D surface icon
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
    (`replay_<data>.json/.png`). A map whose pictures are not robot
    recordings (the 2026-12-30 phone walk, `pool-phone1`) keeps them in
    its own `frames/` folder, with a lens per keyframe (`kf_K`, `kf_D` in
    map.npz); the Map page then shows them like any other keyframe.
  - `data/logs/`: build logs; `old_scripts/` holds the hand-written run
    scripts used before build.sh.
  - `data/phone-walks/<walk>/`: phone walk videos and photos with a
    `walk.json` (how to anchor it, laser distances); `data/phone/<map>/`:
    their build workspaces.
- `phone/`: phone-walk maps (the 2026-12-30/31 process as one command,
  `phone/build.sh <walk> <map>`; see [phone/README.md](phone/README.md)):
  sharpest frame per 0.5 s, XFeat, GLOMAP twice with the incremental
  mapper as fallback, anchored to a robot map or to GPS photos + laser
  distances, written as a map folder and a viewer layer.

## Map names and history (agreed with Ben, 2026-12-06)

The names in use now (data sets gridN and areaN, COLMAP map tags, replays,
gap scores, machines) are listed in [glossary.md](glossary.md).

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
| 12 | nilsen overnight 12-08: XFeat 512 (COLMAP 3.10); XFeat 1024 with pycolmap 4.2.1's incremental mapper (colmap/c4_build.py), without and with INS camera-position priors (sigma 0.1 m per axis, robust loss); each localises grid2 as test 11 (all landmarks) | Fewer features for speed; does COLMAP 4 avoid 3.10's solver failures and 3.8's forward offset; do INS priors help (Ben: fix the map's orientation, indoor maps leaving by another door) | grid1_nilsen-xfeat512_sfm, grid1_c4-xfeat1024_sfm, grid1_c4p10-xfeat1024_sfm | All register 921/921. Map vs INS horizontal (mean / rms / p95 / max cm), forward camera-axis offset: 3.10 XFeat 1024 (test 10) 3.8/4.4/7.7/14.2, fwd +0.1; 3.10 XFeat 512 median 3.7, p90 7.2, max 30; **4.2 no priors 4.5/5.0/8.1/19.0, fwd -2.7 in every speed band** (the offset is back, as with 3.8, so it depends on the mapper - which one is right is open); 4.2 with priors 5.4/6.1/10.4/17.9, fwd -3.3, 59 frames over 10 cm - **the priors made the fit to the INS worse, not better**, unexplained. grid2 localised (median / mean / rms / p95 / max cm): 1024/3.10 3.9/4.4/5.2/9.1/37; 512/3.10 4.4/4.9/5.8/10.2/44; 1024/4.2 4.5/4.9/5.6/9.5/39; 1024/4.2+priors 5.6/6.0/6.7/10.9/34. All 3,610 frames solved in each. Time per frame on nilsen: 512 167 ms (features 148, matching 16) vs 1024 175 ms - XFeat runs on the whole image whatever top_k, so fewer features saves little. COLMAP 4 builds 33 min (no priors) and 47 min (priors) on nilsen vs 1.5 h for 3.10; no solver-failure flood. Heading: all grid2 runs vision minus INS IQR about 3 deg - the INS's, no dual-antenna heading on 12-06 |
| 13 | Forward offset: re-run final bundle adjustment (pycolmap 4.2) on the 3.10 and 4.2 XFeat-1024 models - lens fixed, all lens terms free, focal only - and reproject each model with OpenCV and our calibration, radial residual by image radius | Ben: is the forward offset the solver (3.10's CHOLMOD failures) or the lens calibration (cardboard board; OXTS found the Pi camera's calibration drifts, e.g. with temperature) - and might 3.10 apply a lens change without saying? | grid1_ba42-, grid1_selfcal-, grid1_c4selfcal-, grid1_focal-, grid1_c4focal-xfeat1024_sfm (test maps, no map.npz) | 3.10 model was fully converged (4.2 re-adjustment: cost 0.86971 -> 0.86967 px, offset still 0). Own OpenCV reprojection of both models with the calibration: radial residual under 0.05 px (0.03% of radius) at every radius - **both use our lens; 3.10 does not change it silently**. Lens free: 4.2 model shrinks image scale 0.4% (fx 631) and its forward offset goes -2.7 -> -0.9 cm (mean vs INS 4.5 -> 3.6 cm); 3.10 model's lens stays within 0.06% of the calibration (the wild k1..k6 values cancel), offset stays 0. Focal only: 4.2 fx 633.0 -> 631.1 (fy unchanged), offset -1.0; 3.10 fx 632.7, fy 637.1 (+0.4%), offset +0.1. **Conclusion: the images fit equally well (0.870 +/- 0.001 px) with focal lengths 0.4% apart and with the cameras 3 cm apart along the line of sight - focal length and forward position are almost interchangeable for this forward-moving camera on a flat grid, so the images pin neither; which solution a mapper reaches depends on its path.** The INS is what tells them apart: an argument for INS priors in the adjustment (5), or drives with more depth and turning, rather than trusting either the checkerboard or self-calibration to 0.3% |
| 14 | nilsen 12-09: pycolmap 4.2 incremental, XFeat 1024 - seeds 1 and 2 without priors; INS position priors at sigma 2 cm, without and with focal length refined (seeds default, 1, 2); global mapper (GLOMAP). Bias = median INS-to-vision camera difference in camera axes, frames over 1 m left out | Ben: is the forward bias repeatable, and do tight INS priors plus a per-map focal length remove it? | grid1_c4s1-, c4s2-, c4p2-, c4p2f-, c4p2fs1-, c4p2fs2-, glomap-xfeat1024_sfm | **No priors, three runs: forward -2.7/-3.5/-2.9, right +1.1/+1.8/+2.6 cm** - a repeatable bias, not noise; mean 4.5-5.3 cm; an occasional single camera misplaced by metres (1 run in 3). Priors 10 cm (test 12) -3.5 fwd, within that spread. Priors 2 cm: fwd -1.5, right +0.8, mean 3.5 cm; grid2 localised median 3.7, rms 4.9 cm (best yet). **Priors 2 cm + focal free: fx 629.1/629.7/630.6 (calibration 633.0, so -0.5%), fy 634.3/635.5/634.4; fwd -0.2/-0.9/-2.1, right 0.0/+1.6/+2.7; mean 3.0/3.3/6.8 cm.** The third run bends in two stretches (keyframes 300-499 and 800-920, 10-14 cm) - likely the robust loss on the priors (loss scale 7.8 = about 5.6 cm at sigma 2 cm) letting go of them where the map wanders: try without it. grid2 against the focal-refined map is not valid yet (4.4 cm): to_map/triangulate/localise use shared/camera-cal.yaml, not the map's lens. GLOMAP: 74 s, but 2 m wrong - straight back-and-forth driving starves its translation averaging; dropped. Also seen in nearly every map: the camera **1-2.6 cm right** of the INS camera point (all lens variants too) - a second bias to explain |
| 15 | nilsen 12-09 evening: the chosen configuration (`MAPPER=colmap4 PRIOR_SIGMA=0.02 REFINE_FOCAL=1`, no robust loss on priors) built three times (seeds default, 1, 2); each map carries its own lens through to_map, triangulate, localise and the viewer | fx 630.0 / 629.4 / 629.0 (calibration 633.04; -0.5 to -0.6 %, spread 0.16 %); fy 632.7 / 634.8 / 633.8 (calibration 634.32). Map vs INS (camera axes, cm): forward -1.0 / -0.5 / +0.1, right +1.5 / +0.9 / +1.2; mean 3.5 / 2.9 / 3.0. grid2 localised against each: forward -1.1 / -0.6 / +0.2, right +1.9 / +1.2 / +1.6; median 3.7 / 3.3 / 3.4, rms 5.0 / 4.5 / 4.7 cm; 100 % solved | The forward bias is now within about 1 cm and of either sign across seeds, against -3 to -4 cm for 3.8 and COLMAP 4 without priors: fixed for this drive. fx agrees to 0.16 % between seeds and is about 0.55 % below the calibration; a global calibration change waits for other drives to agree. The right offset (+1 to +2 cm) remains in every map. Seed 2 (`grid1_c4p2fns2-xfeat1024_sfm`, max map error 13 cm, no frame over 20 cm) is copied to amundsen as the working map. |
| 16 | nilsen 12-10: map from grid3 (the new 72 m2 "Stables large map boundary", 12-10, dual-antenna heading back, sun then dusk) with the test-15 configuration, keyframes now blur-filtered (|w| x exposure x fx <= 2 px: 9244 frames -> 2387 usable -> 1615 keyframes); grid4 (same boundary, later, darker), grid2 and grid1 (12-06) localised against it; grid3 localised against grid1's working map. Bias = median camera-axes difference (vision - INS), frames over 1 m left out | A second drive, a different day and a larger area: does fx agree, does the bias stay fixed, and how do maps from different days serve each other | grid3_colmap4p2f-xfeat1024_sfm | Map: 1615/1615 registered, 68,133 landmarks, vs INS horizontal median 3.5, p90 6.7, max 42 cm; **fx 630.3, fy 635.2 - within 0.2 % of grid1's three maps (629.0-630.0), so two drives now put fx ~0.5 % under the calibration (633.04)**; vision minus INS heading median -2.4 deg, IQR 0.9 (dual antenna working, and on top of the bore-sight hpr_cb H 1.12 deg already applied - unexplained; grid1-on-grid3 localisation heading diff is +0.1 deg, so it may be in how to_map compares, open). Localised (solved; median / mean / rms / p95 cm; fwd / right bias cm; SD bias removed): **grid4 100 %; 4.1 / 4.8 / 5.8 / 10.8; -2.1 / +0.4; 5.3** - fwd bias grows through the drive, -1 cm early to -3.1 cm in the last, darkest recording (1088 frames; exposures to ~30 ms), cause open; grid2 100 %; 5.0 / 6.3 / 8.0 / 15.0; -1.7 / +2.0; 7.2 (vs 3.3-3.7 median, 4.5-5.0 rms against grid1's same-day map; grid2's INS heading had no dual antenna, IQR 2.9 deg); grid1 100 %; 4.8 / 6.2 / 7.8 / 15.5; -1.8 / +1.7; 7.0. grid3 on grid1's map: 93 % solved, median 5.4, rms 13.5 cm - within 0.5 m of a grid1 keyframe 100 % solved, median 4.4 cm; 0.5-1.5 m 96 %, 4.7 cm; beyond 1.5 m 83 %, 8.3 cm. **Cross-day maps work at 5-8 cm rms; same-day, same-light maps at ~5 cm; frames off a map's area degrade but mostly still solve.** |
| 17 | Rolling shutter and timing, measured in the grid3 map (961,613 observations): each reprojection residual regressed on (INS rotational image flow in camera axes) x (row's time from mid-frame) for the readout time; map-minus-INS attitude regressed on INS rate, and position on INS velocity, for a timing offset; grid4 and grid1 localisation error by angular rate, blur estimate and exposure | Ben: correct the rolling shutter (rotation from the INS rate needs no map; translation would need depth) - is there a signal before spending an overnight build on it | grid3_colmap4p2f-xfeat1024_sfm | **No useful rolling-shutter signal.** Fitted readout +1.2 ms (+1.1 to +2.1 per recording, every rate band alike; +5 ms with per-keyframe means removed), explaining 0.02-0.08 % of the residual variance (1.25 px rms). The keyframes are slow: blur filter, |w| rms 7.3 deg/s, so even a 20 ms readout would be ~0.4 px. **Frame timestamps match the INS: attitude timing offset -2 ms.** So the dusk forward bias (test 16) is not a clock offset (-3 cm at 0.2 m/s would need ~150 ms); the position-on-velocity fit (-216 ms) only restates the forward bias, as the robot always drives forwards. Localisation by rate (grid4): median 3.7 cm at 0-3 deg/s rising to 4.3-4.4 cm above 10 deg/s; by blur 3.6 cm (<1 px) to 5.0 cm (>4 px); grid1 alike - a weak dependence, at most ~0.5-1 cm for a correction to win. Decision: no corrected rebuild; blur matters a little more than rolling shutter. A per-row correction is cheap to add later if faster driving or turning keyframes need it (conventions checked: camera rate = R_nC^T C_nb w_b, point flow -w x X) |
| 18 | Speed on the Pi 4 (amundsen, services running), grid2 every 5th frame (723) against grid1_c4p2fns2, ONNX int8 XFeat; then fewer features and a range limit; error shape (autocorrelation of vision minus INS in camera axes, per recording mean removed) | Make localising fast enough to send GAD; Ben: 4.4 vs 3.9 cm is nothing, the *shape* of the error (white vs correlated) and constant offsets matter | grid1_c4p2fns2-xfeat1024_sfm replay_grid2_every5_xfeat_640_int8{,_topk512,_topk768,_range20,_range30}, replay_261206_120314_xfeat_640_int8_topk512 | ms per frame (median): PyTorch 1351; ONNX int8 787 (features 424, matching 348); mutual-nearest check only on the landmarks some feature chose (column argmax over all ~7,500 was strided, ~100 ms; same matches) 545 (matching 200); cone pre-cull before projectPoints 585 (matching 168, features up with background load) - **the lens's distortion polynomial folds back (x/z 1.0 -> u 732): 17% of "visible" landmarks were 45-50 deg off axis**, now culled in localise, the map page, coverage.py and guided.py (common.view_limits/in_view_cone); top_k 512 against the 1024 map 502 (matching 115), same accuracy (median 3.4, rms 5.0 cm, 252 inliers vs 403), but the map's 1,024 stays the default (Ben: 8% faster is not worth 40% fewer inliers; --top-k 512 is there if needed); 768 539; landmarks within 20 m / 30 m save ~3 ms - no use. XFeat post-processing now numpy (same keypoints, descriptors within 1e-6, same speed): no torch needed. The ONNX network, ~330-400 ms, is now ~3/4 of a frame. Error shape, every frame of 261206_120314 (868, ~0.6 s apart, 512 features): forward sd 2.2 cm, no offset, autocorrelation 0.54 at 1 s, 0.26 at 2 s, 0.11 at 5 s, ~0 by 30 s - near white; right sd 3.4 cm, offset +2.0 cm, 0.36 at 1 s then 0.2-0.3 out to 30 s - about a quarter of its variance is slow (part may be the xNAV's: 12-06 had no dual-antenna heading). GAD at ~1 Hz looks right; the slow right part and offset are what a filter would wrongly believe |
| 19 | Vision GAD offline through blended (OXTS post-processing, nilsen): grid6 replayed against grid1_c4p2fns2 at every logged frame incl. turns (--max-wz 1000; ~1.7 Hz - the recorder logged ~0.58 s apart), replay json -> .gad CSV (oxts_sdk GadHandler CSV encoder; position stream 140, WGS84, camera lever arm in the IMU frame via hpr_ib like aruco/gad.py; heading stream 141 = vision vehicle heading, alignment hpr_ib), <base>.gad beside the RD + `-gad_on140`/`-gad_on141` in the cfg; GNSS blanked with `-gps_blank<week s>_<length s>` (Ben; a .blanktimes file and -use_blanking_intervals_from_file did nothing); compared with blended's combined (cmb) solution without blanking | Can vision hold the INS without GNSS? Settings for live GAD | replay_261211_131259_xfeat_640_int8_wz1000, replay_261211_133625_xfeat_640_int8_wz1000; RD 261211_130420 | Live xNAV vs cmb on grid6: >20 cm out 41% of the time (blended's real-time replay of the same RD: 1.9 cm, so the mixed-GNSS overload was real time only); vision vs cmb median 4.1-5.2 cm, p90 14-22 cm. Vision heading vs cmb: median -0.08 deg, IQR 1.6, weakly correlated (0.3 at 1 s, 0.2 at 5 s). 5 min outage, window 1 (good coverage): no vision 17 m at 30 s, 6.9 km at 5 min (wheel-speed TTL is not connected); position GAD every 2nd frame median 15.5 cm, max 7.8 m, heading drifts to 5 deg; every frame + heading GAD 5 deg sd: heading 0.43 deg median (as with GNSS; 1.5 deg sd no better); position sd 5 cm median 6.9 cm but max 4.3 m - blended stops accepting the fixes in a turn and the solution walks off for ~12 s; sd 15 cm median 9.9, p90 27, max 63 cm (20 cm: 11/29/65); dropping low-inlier fixes made it worse. The filtered error (~12 cm sd, no offset) is worse than the raw fixes (median 4.8, p90 15 cm). Window 2: while the robot turns towards directions grid1 hardly covers (landmarks in view 2,800 vs 6,600, inliers 16-30, many frames unsolved, raw error median 43 cm for 80 s) the outage runs away 9-29 m at any sd; inlier-scaled sd (sd x 150/inliers) best (max 9 m) | Vision GAD works offline: start live with position sd ~15 cm scaled up at low inliers, heading 5 deg sd, no roll/pitch, every frame. It only holds where the map covers the view - a map per area/direction (multiple maps, step 5) matters more than tuning |
| 20 | Live vision (live.py, vision service POST /api/live): each new frame located against grid1_c4p2fns2-xfeat1024_sfm on the robot (ONNX XFeat int8, 3 threads, aruco stopped), logged to data/logs/live; GAD sent on streams 140/141 when switched on. 2026-12-12 at the stables: grid6 with sending off; then the xNAV changed to NAVconfig's ublox set (INS position mode 6, the u-blox, instead of 24, gx) with the antenna alignment accuracy (ata) loosened 0.1 -> 5 deg, grid6 again with sending off, then with GAD on | Does live vision keep up and agree with the INS; first live GAD | grid1_c4p2fns2-xfeat1024_sfm | Time per frame median 0.57 s (XFeat 0.35 s), p90 0.73 s; ~1.7 fixes/s. Recorded frames replayed offline match live within 0.1 mm. Horizontal vs INS median 4-6 cm in good light; fewer fixes facing south (map coverage) and as the light faded (none after ~15:45). **Heading:** vision minus INS -2.4 deg all morning (0.3 deg on 12-11, same map, same hpr_cb; offline replays agree, so not the live code); with ata 5 the xNAV's antenna alignment estimate moved -179.75 -> -178.14 and the gap fell to +0.6 deg median (IQR +0.1..+1.0) on moving frames - the dual-antenna alignment, not the camera, had moved (Ben: 0.196 m baseline, multipath, poor ground plane). mobile.att set to -178.14, ata 1. Vision also showed the INS wandering 0.4-2 m while the robot stood still during GNSS disagreements in gx (mode 24) turns. **GAD on:** 1,557 fixes sent; three GNSS disagreements (4.1-4.5 sd, 2 s each) each followed a sent fix 0.6-1.5 m off at 0.15-0.3 m sd (76-207 inliers) that the 2 m gate passed | Live vision works on the Pi at ~1.7 Hz. Heading GAD sd 10 deg; gate on 3 x the fix's own sd (max 2 m) - it would have held back 26 of the 1,557 (1.7%), all the outliers. Next: a GNSS-off run in good light |
| 21 | Gaps, not cm (Ben, 2026-12-13): orb_map/gaps.py scores replays and live logs - usable = ok, >= 30 inliers and (--gate) inside live's gate; time inside gaps > 2 s, gaps > 3/5 s, longest, by heading sector; gaps_compare.py compares maps cell by cell (0.5 m x 8 headings). 12-13 GNSS-only grid (grid7) and the morning runs replayed on hassel (int8, every frame incl. turns) against grid1_c4p2fns2, grid3_colmap4p2f and the grid3 rebuild grid3_c4p2fns2 (working-map recipe); then 12-14 live with grid3_c4p2fns2, GNSS on, vision logging | Live has used grid1 (small area) while driving the large-area grid; are the gaps the place or the map? | grid1_c4p2fns2, grid3_colmap4p2f, grid3_c4p2fns2 | grid7 replay, grid1 vs grid3 (both builds alike): usable 78 vs 97 %, time in gaps > 2 s 24 vs 3 %, gaps > 3 s 43 vs 4-5, longest 33 vs 6-7 s, worst heading 315-360 deg 59 vs 91 %; median 7.7 vs 5.9 cm, rms 48 vs 14 cm. Cells: 28 grid1 holes (212 frames) filled by grid3, only 3 hard for both (19 frames, facing NW at N -5, E -4.5..-7): a stable door ~1.5 m away while turning at leg ends - open in grid3's 12-10 frames, closed on 12-13, and only 7 grid3 keyframes face that way there (grid37 has 33). Pi 4 time per frame grid3 vs grid1 539 vs 586 ms (matching +60 ms). **Live 12-14 with grid3: usable 96 %, time in gaps > 2 s 3 %, gaps > 5 s 1, longest while driving 3.8 s** (grid1 live 12-13: 76 %, 21 %, 29, 21.6 s); horizontal vs INS median 4.9 cm, p90 12 cm; forward sd 5.3 cm near-white, right sd 6.6 cm with a slow tail, offset ~2 cm | Map coverage, not the algorithm or frame rate, made the gaps; use a large-area map live (grid3_c4p2fns2). Map frames now filtered by common.good_frame (INS acc <= 3 cm, GNSS in use, exposure x gain <= 60) and per-recording windows; grid37 = grid3 + grid7 building |
| 22 | Vision GAD with GNSS switched off where vision is good (12-14, grid3_c4p2fns2, sd 15 cm scaled by 150/inliers): a scratch guard turns GNSS off (!disable gnss) after 5 sent fixes with >= 100 inliers and INS acc < 10 cm, back on after 2 s without a sent fix or at INS acc > 30 cm (20 cm flickered) | How long can vision alone hold the xNAV? | grid3_c4p2fns2 | Whole large-area grid (~27 min, two parts - a stone stalled the right wheel at step 127): GNSS off ~85 % of the time, ~44 returns (mostly the 30 cm trip, 12 for 2 s gaps), no cross-track abort. **The xNAV's accuracy settles ~11 cm then climbs to 30 cm in 10-30 s while fixes arrive at ~1.35 Hz**, not tied to turns; vision minus INS grows with it (to 0.2-0.47 m) and snaps back when GNSS returns - the filter really drifts. One 31 s navigate hold: the xNAV rejected the returning GNSS (GnssPosReject 4) after a 0.47 m drift. GADPosStatus flickers; GADRejectedCount/GADLatestStreamID (NCOM channel 95) are the known firmware bug | Vision fixes are under-used by the xNAV. Next: replay through blended to see which fixes it refuses, then a calibrated PnP covariance (Jacobian + map landmark cov, 3 cm floor, full 3x3 in pos_geodetic_var) |
| 23 | grid37 (grid3 + grid7 with good_frame, the working-map recipe, 5,458 keyframes, 194,746 landmarks) replayed on hassel (Pi 5, int8, every frame incl. turns) against the 12-14 runs, which are in no map (59 min, 5,583 frames), beside grid3_c4p2fns2 | Does adding grid7 fill grid3's holes (the 315 deg doorway) on held-out data, and what does 3x the landmarks cost? | grid37_colmap4p2fs2 (renamed area1_colmap4p2fs2), grid3_c4p2fns2 | grid37 vs grid3: usable 99 vs 97 %, time in gaps > 2 s 1 vs 4 %, gaps > 3 s 1 vs 17, > 5 s 1 vs 3, longest 5.1 vs 13.8 s, worst heading 270 deg 96 vs 91 %, 315 deg 100 vs 93 %; median 5.4 vs 6.2 cm, rms 12.7 vs 15.3 cm. Cells: the doorway cells facing 315 deg go 0-17 % -> 100 %; 5 cells (33 frames) hard for both, facing 225-270 deg in one corner. Pi 5 time per frame 289 vs 167 ms (matching 197 vs 73 ms) | Use it live: renamed area1 (first areaN, see glossary.md) and made LIVE_DEFAULT_MAP. Matching cost grows with landmarks in view - the place to speed up if needed |
| 24 | Culling (Ben: don't spend the Pi 5 on matching): area1 replayed on hassel against the held-out runs (now data sets grid8 and grid9), as test 23 with one change each: landmarks with sigma < 10 cm (--max-sigma 0.1), range 20 m (--max-range 20), gated matching (--gate-px 20 --gate-pos 0.3) | area1 compares each frame's 1024 features with a median 28,490 landmarks in view (p90 54,084; grid3 10,278) for 284 inliers; which cut is cheap? | area1_colmap4p2fs2 | sigma < 10 cm: 113,139 of 194,746 landmarks, candidates 15,821 median, matching 145 vs 197 ms, usable 98 vs 98 %, gaps > 3 s 6 vs 4, longest 5.6 vs 6.4 s, rms 12.3 vs 12.7 cm. Range 20 m: candidates 27,835 - almost nothing in the yard is further. Gated with 0.3 m allowance: killed for memory (3.5 GB) - near landmarks make the search radius ~400 px and the ball query uses the largest radius for every feature; 0.1 m would fit but GNSS-off drift reaches 0.3-0.5 m (test 22). hassel has 4 GB and swaps during replays, so times jitter by tens of ms: candidates are the better measure. Pi 5 never above 48.8 C, no throttling, its own fan never started | Live uses sigma < 10 cm (live.MAX_SIGMA_M). Stop optimising here (Ben); covisibility (obs_kf, kf_p_cam already in map.npz) and a landmark reliability score are parked |
| 25 | Pose covariance for vision GAD, replayed through blended (12-15 overnight, nilsen): grid10 and grid8 vision replays with per-frame PnP covariance (localise.pose_covariance, residual-only "pnp" or with the map landmark covariances "lm"), sent as full 3x3 pos_geodetic_var scaled by K^2 plus a floor F^2 per axis (lmK_fF), optionally with heading at K^2 x PnP heading var + H^2 (hH, minus a ~0.6 deg camera heading offset); compared with the live recipe (iso 15 cm x max(1, 150/inliers), heading 10 deg) | Calibrated per-frame covariance instead of one circle (test 22's next step) | replays of grid10, grid8 against area1 | Raw PnP covariance ~10x too small (0.5 cm vs 4-6 cm real: map errors correlated). lm10_f3: grid10 median 4.9 cm, p90 11.8, worst 44 cm (live recipe 6.4 / 14.4 / 148); grid8 median 4.7 (6.8). h0.5 adds heading 0.22/0.60 deg typical/p90 (0.35/0.90) | **Live since 2026-12-18 as lm10_f3, position only** (Ben); heading stays 10 deg until the camera boresight is measured. Gate unchanged (old inlier-scaled sd) |
| 26 | Vision-only run with wheelspeed (12-18, area1, "Vision grid Stables large map boundary", 159 steps): live covariance lm10 then lm20 (from 09:29), wheelspeed GAD on (axle centre, map scale), scratch GNSS guard (gnss_guard6/7/8 on hassel ~/gr6-cov/guard: GNSS off after 5 sent fixes >= 100 inliers and acc < 10 cm; back on at acc > 30 cm then 15 cm, or vision locked out 5 frames then 10 s) | How long can vision + wheels hold the xNAV without GNSS? | recordings 261218_0908-1007, RD 261218_085129 | First attempt (K 10): steps 0-76 in 15 min, GNSS off 81 %, 5 returns all "vision locked out" (vision, not the INS, was wrong: 45-55 cm, 150 inliers, confirmed with GNSS on); aborted at 76 (7 s vision gap, INS coasted to acc 23 cm, returning vision 63 cm away moved it, next leg 0.51 m off its line). K 20 + 15 cm/10 s guard: two aborts in the first minute (the start corner, where the camera sees only the parked car); then steps 8-122 in 23 min with GNSS off 99 %, 1 return, acc never > 13.5 cm; 122-148 3 returns (acc), aborted at 148 with GNSS on: xNAV rejecting the returning GNSS (GnssPosReject 17) after a ~0.7 m drift. Cause: moved vehicles (car, cherry picker) are in the map; where they fill the view (heading west) PnP locks onto them with many inliers and small covariance. Heading east works well. Live sd vs GNSS-on INS (figure8, K 10): along view 5.3 cm rms (sd 7.3), across 11.5 cm (sd 8.4), median error/sd 0.38 - heavy-tailed. | Next (Ben, "on the list"): landmark reliability + map maintenance/rebuilds; let the INS choose between RANSAC hypotheses; post-process the RD with cmb to see who was right at each abort. 2 Hz rate limit deployed (MIN_INTERVAL_S 0.5) - per-frame time depends on view (44k candidates: 500 ms), test on a drive. |
| 27 | Landmark reliability (12-24, Ben): localise.py --log-landmarks on every pool run against pool4 (every 2nd frame); orb_map/reliability.py scores each landmark. Opportunity = good frame (solved, < 0.25 m from INS), within 30 deg of the landmark's mean viewing direction and 1.25x its observed range span, and a detected feature within 2 px + projected sigma (max 5 px) of its projection; hit = pose inlier; visits = 10 s windows. Score = 10th percentile of Beta(a + hits, b + misses), prior fitted to all landmarks (empirical Bayes); also the expected rate (posterior mean). Map recordings and held-out sets are skipped | Prune the map by evidence instead of rules (strays, speed) | pool4_colmap4p2f-xfeat1024_sfm | ~34k landmarks in view per frame vs 1024 XFeat features: the detection budget dominates misses, so opportunities are conditioned on a detected feature (96 % of inliers pass). Typical hit rate 7.5-10 % a visit, heavily skewed. A flat prior made one-visit landmarks outrank proven ones - fixed by the fitted prior. Map page: log-scale reliability colour and slider; Ben: even 0.001 removes most visual clutter. Landmark 229153 (one viewing direction only) scores 0.44, top 2 % | Two tiers (Ben): keep everything in the store; only proven landmarks in the daily map; untested ones need a relaxed-sigma scoring replay to be promoted or retired |
| 28 | Thinning by reliability, split test (12-24/25, nilsen): the 12 non-map pool runs in two halves, score on one half, replay the other with --min-rel 0.003, --min-rel 0.03, --top-n 3000 (per frame, the N most reliable in view), then swap; gaps --gate + errshape against the unfiltered replays | Same accuracy/availability with fewer candidates? | pool4 | usable 96 % -> 93 / 93 / 94 %, gaps > 5 s 4 -> 24 / 27 / 18, longest 12.4 -> 31 / 32 / 22 s; sd per run slightly better, acf 0.2 s ~0.5 -> 0.6. 94 % of the loss in one run, 261220_145908 - the only run reaching the west end (E < -12 m) and north side (N > 6 m): landmarks there untested (37-43 % vs 74 %), a global threshold drops them, frames left with ~900 candidates. Lost frames are near views (median landmark range 3 m vs 6.3 m), not long ones | Never drop a landmark for being untested. 145908 is the pool's held-out run (now data set pooltest; it had been used in scoring - reliability.py now skips held_out sets) |
| 29 | Clean held-out test (12-25): scores from the 11 other runs, 145908 replayed with the three variants; then clean timing (each variant alone, idle nilsen, same 600 frames) | Thinning on a run never used for scoring | pool4 | usable 98 % -> 83 / 81 / 87 %, longest gap 4.6 -> 31 / 31 / 23 s, > 0.5 m fixes 0.10 -> 0.9 / 1.1 / 0.7 %. Timing per frame: unfiltered features 100, matching 237 ms (total 351); >= 0.003 matching 24 (170); >= 0.03 15 (156); top 3000 45 (185, still projects all landmarks). Matching falls faster than the candidate count (1024 x 33k similarity table ~135 MB, out of cache). Earlier quoted timings were mixed up by parallel runs | Matching 5-15x faster, whole frame ~2x (XFeat then dominates). Thinning as tried loses too much on new ground |
| 30 | Ranking for top-n (12-25): --rank mean (expected hit rate, untested at the prior mean) instead of the pessimistic score (untested last); and how well scores from other runs predict hits in 145908's own log | Let untested landmarks compete in new places | pool4 | top 3000 by mean: usable 87 % (unchanged), gaps > 5 s 13 -> 9. Inliers per frame: unfiltered 254 (rest) / 194 (west+north), top 3000 ~150 / ~55 - too few candidates everywhere. Prediction: monotonic but weak - top decile by expected rate hits 36 %, bottom 7 % (predicted 0.4 %); untested 15 % (= average; prior said 7.5 %); top 10 % / 25 % / 50 % of opportunities hold 23 / 44 / 68 % of hits; correlation 0.22. Low scores are not proof of a bad landmark | Ordering matters less than N: XFeat's hits are spread thinly (Ben: XFeat is "random"). Next: top-n 8000 / 15000 by mean (running); map-guided detection as the alternative |
| 31 | Bigger budget (12-25): --top-n 8000 and 15000 --rank mean on held-out 145908, scores from the other 11 runs; clean timing on idle nilsen (600 frames each, alone) | How much of the top-3000 loss a bigger n recovers, and what it costs | pool4 | Usable / gaps > 5 s / longest / fixes > 0.5 m: unfiltered 98 % / - / 4.6 s / 0.10 %; top 3000 87 % / 9 / 23 s / ~0.7 %; top 8000 92 % / 5 / 18.4 s / 0.45 %; top 15000 94 % / 3 / 18.2 s / 0.23 %. Error shape same throughout (sd ~5 cm, acf 1 s ~0.45). Weakest heading 315 deg (86 / 88 %). Matching ms: unfiltered 262, 3000 47, 8000 62, 15000 167 (cache cliff between 8000 and 15000); total per frame 380 / 190 / 200 / 299. Conclusion: no n gives unfiltered reliability at a big saving; ranking can't pick the right landmarks in an unseen area. Next: map-guided matching (descriptor map sampled at INS-predicted landmark positions) |
| 32 | Guided matching (12-25/26): localise.match_gated rewritten (cell-tiled, threshold-first; same matches as full matching with full-image windows; --gate-max cap 100 px), on held-out 145908 against pool4, no reliability scores: A 4096 kp gate 20 px + 0.1 m, B 4096 gate 40 + 0.3 m, C 1024 gate 20 + 0.1, D 4096 ungated | Fix the detection lottery (more keypoints) and make matching cheap (search by projection) | pool4 | Usable / longest gap / > 0.5 m / > 5 sigma / acf 1 s, 5 s / clean matching ms: unfiltered 1024 98 % / 4.6 s / 0.10 % / 0.15 % / 0.59, 0.23 / 262; A 99 % / 4.0 / 0.01 / 0.00 / 0.68, 0.36 / 149; B 99 % / 2.8 / 0.00 / 0.00 / 0.62, 0.25 / 280; C 98 % / 6.2 / 0.00 / 0.00 / 0.66, 0.35 / 97; D 99 % / 4.0 / 0.12 / 0.21 / 0.50, 0.21 / ~1000. West/north 97-100 % at every heading. sd ~4-5 cm throughout. 8-frame bench said 84 ms for A; 600-frame clean run 149. | 4096 keypoints fix the lottery; the window removes wrong fixes; tight window raises error correlation (likely pulls matches to the INS prediction) - B's wider window doesn't. Next: prior-offset test (does a fix follow a wrong prior?), then speed for B |
| 33 | Guided matching with a wrong prior (12-26, ~/obs/pool4_guided_offset.sh, pool4_wrongprior.sh, wrongprior.py): (a) A, B, C with --prior-offset 0.2 0 1 (0.2 m N, 1 deg); (b) C with 1 m/5 deg, 2 m/10 deg, 5 m N 5 m W/30 deg; sent = ok and >= 30 inliers, sorted near truth (< 0.5 m) / near the wrong prior / elsewhere | Does the window make vision follow the INS (Ben: also definitely-wrong priors and false positives) | pool4, held-out 145908 | (a) usable / longest gap / N pull: A 99 -> 96 % / 7.2 s / 3.8 cm (19 % of the offset); B 99 -> 99 % / 4.0 s / 0.6 cm (3 %); C 98 -> 90 % / 12.2 s / 3.3 cm. (b) C: 1 m/5 deg sent 35 % of frames, of which 31 % true, 3.3 % at the wrong prior, 0.9 % elsewhere (12 % of sent fixes wrong; wrong ones median 44 inliers, max 176); 2 m/10 deg sent 19 %: 17.7 % true, 0.3 % prior, 1.0 % elsewhere (7 % wrong); 5 m/30 deg sent 0.7 %, 7 wrong. True fixes found despite the bad prior carry little pull (4-6 %) | B's window passes a 0.2 m / 1 deg drift; tight windows fail. A badly wrong prior gives a few percent of confident wrong fixes near it, not separable by inlier count: the window must follow the INS's own uncertainty (and a wrong-but-confident INS needs an ungated check). Next: speed for B; window from INS accuracy |
| 34 | Guided matching speed (12-26), 12 dumped B frames (4096 kp, 16k-120k landmarks in view, B radii median ~70 px), nilsen, matcher alone (projection adds ~34 ms): landmark-cell tiling (descriptors gathered once) + exact row-max skip; PCA upper bound (k dims + residual norm, Cauchy-Schwarz) tried; near-duplicate count | Ben: make the wide window fast (60 ms on nilsen; hassel slower) | pool4, held-out 145908 | All variants give identical matches. Median / p90 ms, old -> new: B 168/372 -> 92/164; A 65/159 -> 50/77; 10 px + 0.05 m 43/102 -> 35/55. PCA bound exact but slower (k=16 313 ms, k=32 99): the dense per-box table is written whatever its width - cost is pairs, not flops. Near-duplicates (< 2 px, cos > 0.9): one per cluster keeps 80-83 % of landmarks | localise.match_gated now the tiled version (live: still unused). Cost goes with window area x landmarks in view; B in numpy can't reach 60 ms. Options: compiled kernel over exact windows (numba not installed), or windows from the INS's reported accuracy |
| 35 | Compiled guided matcher (numba 0.68, 12-26), same 12 B + 8 A frames, nilsen (Ryzen 5 3500U, 4 cores / 8 threads, 2.1 GHz), matcher alone: descriptors rotated onto the map's PCA axes (exact), per-pair early exit by Cauchy-Schwarz bound after 8/16/32 dims, keypoint grid, parallel over landmarks with the mutual check after; then a branch-free 16-dim pass per cell row; then numpy-style cell tiles with a 16-dim BLAS product and a fused compiled filter | Ben: vision-only is the real goal (no RTK: 3 m GNSS, under trees, indoors), local accuracy only; numba approved | pool4, held-out 145908 dumps | Identical matches to test 34 in every exact variant. The bound works (B: 0.3-0.6 % of in-circle pairs need all 64 dims, average ~13; first 8/16/32 PCA dims hold 70/84/97 % of the variance) but each pair still costs ~8 ns: an 8-dim dot behind the circle test costs 6.6 ns/pair whatever the layout (fastmath, packed rows, branch-free compaction all no better). Median ms, B / A: numpy (test 34, 2 BLAS threads) 92 / 50; numba serial 160 / ~45; numba parallel 4 threads 86 / 35, 8 threads 75 / 39; branch-free 16-dim 110 / 47 (4 threads); BLAS tiles + fused filter ~105 / 80, no thread scaling. **Not adopted: no gain on the wide window worth a new dependency.** Cost follows in-circle pairs (B: 9-20 M per frame); the levers left are fewer pairs (window from the INS's reported accuracy, fewer landmarks), not faster pairs. Code kept on nilsen ~/obs/gdump/gated_nb_v3.py. Our orb_map/coverage.py shadows the `coverage` package numba probes for - rename it if numba comes back |
| 36 | Guided matching on hassel (Pi 5, 12-26): held-out 145908, every 15th frame, 600 frames, each alone, ONNX int8 XFeat (as live.py), --threads 4, test-34 numpy matcher; code from a scratch copy (~/scratch-guided), pool4 map.npz + info.json copied to hassel; only robot-manager running, 24-36 C, never throttled | Ben: see how fast B runs on the robot | pool4, held-out 145908 | Median ms per frame (features / matching incl. ~1/5 projection / pose): **B 320 (121 / 182 / 13)**, 100% solved, median 4.2 cm; A 239 (117 / 110 / 10); C (1024 kp) 180 (83 / 90 / 6), 597/600. hassel's matcher is about 1.5x nilsen's (B ~126 ms there incl. projection), not the several times feared. B gives ~3 fixes/s, against live area1's ~220 ms/frame (12-15) and GAD at ~1 Hz |
| 37 | pool4 rebuilt at 320x240 (keyframes and camera scaled by 0.5, 12-26, nilsen): same recipe as pool4 (COLMAP 4.2.1, XFeat 1024, pose priors 0.02 m, focal refined), then the held-out run against it | Ben: how much worse is localisation at 320x240, before adding a camera? | pool4 keyframes (8676), held-out 145908 | **No result: COLMAP's mapper segfaulted** (null pointer in a worker thread) after ~22 h of mapping (pool4's mapper took 31 h); no map written. Not out of memory (no OOM kill), though the process was at 5.2 GB on nilsen's 5.8 GB. Not 4x faster because the problem size is unchanged (same images, 1024 keypoints each, 215,728 pairs); verification took 2113 s vs 1212 s. Workspaces deleted 12-27, logs kept. | Parked (Ben, 12-27: mapping is done enough; next is the planner service). If revisited: re-describe pool4's landmarks from 320 keyframes (hours, no mapper), and keep COLMAP's own log on any rebuild. |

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
   investigate, not scheduled; Ben 2026-12-07). **Update 2026-12-09
   (tests 13, 14): not COLMAP 3.8 after all.** Focal length and forward
   camera position are almost interchangeable for this forward-moving
   camera on the flat grid; each mapper settles at its own point (COLMAP
   4: -3 cm every run, 3.10: 0). INS position priors at 2 cm with the
   focal length refined remove most of it (fx about 0.5% shorter than
   the board calibration, which Ben does not trust to 0.3%; OXTS also
   saw the Pi camera's calibration drift, e.g. with temperature). Ben
   (2026-12-09): **fixing the consistent bias matters more than the
   accuracy figure.** Next, on the list, not started: (i) **a map
   carries its own lens** - to_map saves COLMAP's camera, and
   triangulate/localise use it when present (until then grid2 against a
   focal-refined map is not a valid test); (ii) priors without the
   robust loss, to stop the occasional bent map; (iii) report bias in
   camera axes in localise.py as well; (iv) explain the 1-2.6 cm
   rightward offset; (v) show it is fixed or managed on more drives -
   tests to agree with Ben. **Update 2026-12-08: the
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
   - **(2026-12-11, started) gate matches with the INS prior**: compare
     each feature only with the landmarks the INS pose projects near it
     (radius = attitude allowance in px + fx x position sigma / depth),
     instead of all ~7,500 in view. Ben: the gate is easy to control -
     narrow while the xNAV is accurate, wider when it isn't; if it is
     still too slow, pre-computed sparser maps (nearby landmarks thinned
     at random). The pose is still from vision alone; only the
     candidates come from the prior. First try slower and worse (a
     feature competing with only a few nearby landmarks lets more wrong
     matches through, and at 1,024 features the gates cover most of the
     image anyway); the full match was made faster instead (test 18);
   - later, if the gate isn't enough (Ben 2026-12-11): **keep only the
     landmarks that are seen or used most often** (e.g. 7,500 in view
     down to ~750), from replay inlier counts across drives - overlaps
     with landmark summarisation (6);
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
