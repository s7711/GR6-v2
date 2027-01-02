# Phone-walk maps

A map of a new place from a walk with a phone (video, plus optional
photos), put in the same frame as the robot's maps and shown in the viewer
as a layer. Made 2026-12-30/31 by hand for the pool and the front of the
house; this folder is that process as one command (2027-01-01).

Phone maps are for seeing an area and planning in it (drive polygons,
plant positions). They are **not** used for live localisation: the phone's
lens and position are not the robot's, and there is no INS.

## Running it

On the build machine (x86-64; pycolmap 4 has no ARM wheels, so not on the
robot):

    vision-maps/phone/build.sh <walk> <map_name>

`<walk>` is a folder in `vision-maps/data/phone-walks/` (private, not in
git; the files page's Upload button puts phone videos there):

    <walk>/
      *.mp4          the walk video(s)
      stills/        optional photos to place in the map too
      gps-stills/    optional GPS-tagged photos, for the "gps" anchor
      walk.json      how to anchor it (below)

Output: the workspace `data/phone/<map_name>/` (pictures, features,
models, `build.log`, `frames.json`, `sfm.json`, `anchor.json`), the map
`data/maps/<map_name>/` and the layer `data/layers/map-<map_name>/`.
A re-run resumes at the first stage whose output is missing; give a stage
(`frames`, `features`, `sfm`, `anchor`, `map`) as a third argument to
start there. Copy the map and layer folders to the robot to see them (the
vision-maps page lists maps in `data/maps`, the viewer's Map page shows
`data/layers`).

### walk.json

Everything about the place stays here (private), never in code.

    {"anchor": "robot", "robot_map": "<a robot map with XFeat landmarks>",
     "comment": "what the walk was"}

    {"anchor": "gps",
     "laser": [{"a": {"image": "v25405/25405_0410.jpg", "px": [612, 380]},
                "b": {"image": "v25405/25405_0410.jpg", "px": [1105, 372]},
                "m": 8.0}],
     "ground_alt_m": 100.0,
     "cam_height_m": 1.25,
     "lens": {"v25405": [1167.1, 640, 360, 0.039]},
     "comment": "..."}

- `anchor: robot`: video frames are located in the robot map and a
  similarity fitted to them (best where the walk overlaps a robot map).
- `anchor: gps`: up from the walk's plane, heading and position from the
  GPS photos, scale from `laser` distances if given (endpoints are a
  picture of this walk's workspace and a pixel in it; look them up in
  `data/phone/<map>/images/` after the frames stage), else from the GPS
  with a warning - the phone GPS made the front walk 12 % small.
  `ground_alt_m`: the ground's altitude in the robot's frame (down =
  -altitude); without it the photos' GPS altitude is used (rough).
  `cam_height_m`: the phone's height above the ground; without it, the
  peak of landmark depths below the cameras.
- `lens`: optional SIMPLE_RADIAL f, cx, cy, k per video folder (from an
  earlier model of the same phone) - GLOMAP wants a focal to start from.

## What it does

| stage | script | python | what |
|---|---|---|---|
| frames | frames.py | venv-torch | decode every frame; keep the sharpest per 0.5 s (`phonelib.sharpness`, catches sideways smear when turning); stills shrunk to 1280 |
| features | features.py | venv-torch | pairs (8 neighbours, coarse all-vs-all every 3rd frame, stills with everything), XFeat features and mutual-nearest matches |
| sfm | sfm.py | venv-colmap4 | COLMAP 4 database, verification; GLOMAP twice, else the incremental mapper on trimmed pairs |
| anchor | anchor.py | venv-torch | into the map frame (`common.ned_origin()`), robot map or GPS + laser |
| map | to_map.py | venv-torch | map folder, pictures 640 wide, viewer layer (`map_layer.render`) |

### GLOMAP first, COLMAP if needed (agreed 2027-01-01)

GLOMAP takes minutes, the incremental mapper hours (the front walk: 4 h
56 min with all pairs, 2 h 41 min with the trimmed pairs). So:

- **A**: GLOMAP on all verified pairs with `min_num_matches` 50. On the
  pool walk this matched the 4-hour map (12 cm median) in 5 minutes.
- **B**: GLOMAP on the trimmed pairs (same-video neighbours within 8
  frames, long-range pairs with >= 250 inliers, still pairs >= 50).
- A is used if it places >= 95 % of the images, its step lengths along
  each video stay even (a stretch collapsed onto a line shows as tiny
  steps: the front walk's failure), and A and B agree (median camera
  difference < 1 % of the walk's size, 90 % within 3 %). Good pairs of
  runs agreed to ~0.25 %, failed ones by 4-25 %.
- Otherwise **C**: the incremental mapper on the trimmed pairs.

GLOMAP fails when the walk is long straight lines (each picture's
direction to the next is all it first uses, so distances along a line are
free). Walking the loop twice at different heights (as at the pool) or
2-3 m apart, or a gentle zigzag, should give it the triangles it needs;
a GNSS velocity log (FUTURE item 23) would pin the step lengths.

## Tests

    cd vision-maps/phone && python3 -m unittest test_phonelib

`phonelib.py` holds the maths every stage uses (blur measure, frame
picking, pairs, fits, checks) and needs only numpy and OpenCV.
