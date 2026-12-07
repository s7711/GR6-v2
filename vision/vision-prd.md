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
- `colmap/`: COLMAP as a benchmark. `build.sh <tracks_map> <data>`:
  `prepare.py` (keyframe images, calibration, INS-chosen pairs), COLMAP's
  SIFT, matching and mapper, then `to_map.py` (align to the INS, compare,
  write `<data>_colmap-sift_sfm` with COLMAP's poses, INS poses beside
  them; triangulate.py makes the map). Workspace in `data/colmap/<data>/`.
  The viewer shows the INS cameras in orange, joined to COLMAP's.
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

Side findings:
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
5a. **The 4 cm forward offset and lens self-calibration** (to
   investigate, not scheduled; Ben 2026-12-07). COLMAP's cameras sit a
   constant ~3.9 cm behind the INS camera point along the forward axis,
   at every speed (test 9). The CAD confirms d_xc_b and the antenna
   lever arm, and the xNAV outputs its measurement point, so suspect our
   fixed lens calibration (9 parameters; k3 = -0.29 is large). Try
   `colmap bundle_adjuster` on the SIFT model with the intrinsics freed,
   then compare parameter shifts, reprojection error and the offset;
   check the new calibration on another recording. Matters because a
   consistent vision-vs-RTK offset would be absorbed by the Kalman filter
   as e.g. an accelerometer bias.
5b. **xNAV with vision updates instead of GNSS** (Ben, 2026-12-07; to add
   once a cross-day map is trusted): GAD position (and heading) from
   visual pose with GNSS off, RTK as the truth.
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
