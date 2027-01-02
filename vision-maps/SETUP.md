# Vision: setting up and running the pipeline

How to get from recordings to a landmark map and a vision pose, on the
robot alone or with a faster build machine doing the heavy work. What
the methods are and what has been learnt is in
[vision-maps-prd.md](vision-maps-prd.md); this file is the how-to.

## Machines

| Role | What runs there | Notes |
|---|---|---|
| Robot (the Pi) | Recording, the vision service (Map page), localising, small map steps | Can build maps too, but slowly: a COLMAP XFeat 4096 build took about 28 hours on the Pi 4 |
| Build machine | COLMAP builds, XFeat on whole data sets, long replays | Any x86-64 Linux box. In use: an old laptop with Debian 13, a Ryzen 5 3500U and no NVIDIA GPU (COLMAP's GPU code needs NVIDIA), about 6x the Pi for XFeat and 2-7x for COLMAP's stages |

COLMAP itself never has to run on the robot: localising needs only
XFeat, OpenCV, numpy and the map file. Debian 12 (the Pi's OS) packages
COLMAP 3.8, Debian 13 packages 3.10, and pycolmap 4.x has no Linux ARM
wheels - so map building is done on x86-64 unless the robot moves to
Debian 13.

**Data stays on the local network.** Recordings and maps are pictures
of the house and garden with real positions. They are git-ignored
(`recorder/data/`, `vision-maps/data/`) and are copied only between the robot
and the build machine, never to the internet.

## Setting up

On either machine, from a clone of the repo:

```
vision-maps/setup.sh robot      # on the Pi
vision-maps/setup.sh build      # on a build machine (needs sudo once, for apt and sleep settings)
```

It's safe to re-run. It installs into the home folder:

- `~/venv-torch`: PyTorch (CPU) with numpy, OpenCV, matplotlib, tqdm,
  scipy. Kept apart from the services' venv (`venv/` in the repo).
- `~/xfeat`: [XFeat](https://github.com/verlab/accelerated_features)
  (Apache-2.0, weights included) at the commit the maps were built with.
- Build machine only: COLMAP from apt, `~/venv-colmap4` with pycolmap
  (COLMAP 4, for the INS-prior mapper), and sleep disabled so overnight
  builds survive a closed laptop lid.

Then let the robot log in to the build machine without a password, once,
from the robot:

```
ssh-copy-id <user>@<build machine>
```

The remote scripts use `BUILD_HOST` (default `nilsen@nilsen`, the
laptop in use) and `BUILD_DIR` (default `GR6-v2`, under the build
machine's home), set in the environment or in `vision-maps/remote/host.sh`.

A Wi-Fi link is the slow part of using a build machine (about 360 KB/s
was seen from the robot): a data set's frames are a few hundred MB.
Put the build machine on a cable or near the router if possible.

## The pipeline

All commands are from `vision-maps/` unless shown otherwise. Map folders are
`vision-maps/data/maps/<name>/` and every step adds itself to the folder's
`info.json`, so a map records how it was made. Naming: see vision-maps-prd.md.

1. **Record.** Drive a capture grid (Capture grid page in the vision
   app) with the recorder on. Add the recordings as a named data set in
   `common.py` (`DATASETS`).

2. **Keyframes and INS-chosen pairs** (the ORB tracks map supplies both):
   `orb_map/build.sh <data> <detector>` makes `<data>_orb-...` maps; the
   tracks map (e.g. `grid1_orb-f40_t`) is the input to COLMAP.

3. **COLMAP SIFT** (also makes the workspace every XFeat build reuses):
   ```
   THREADS=8 colmap/build.sh grid1_orb-f40_t grid1 sift
   ```

4. **COLMAP with XFeat** at a chosen number of features per frame:
   ```
   THREADS=8 colmap/build.sh grid1_orb-f40_t grid1 xfeat1024
   # COLMAP 4, optionally with the INS camera positions as priors (x86-64 only):
   MAPPER=colmap4 PRIOR_SIGMA=0.1 THREADS=8 colmap/build.sh grid1_orb-f40_t grid1 xfeat1024
   ```
   Each build ends with the map aligned to the INS and compared with it
   (`to_map.py`, numbers in the log and `info.json`), triangulated
   (`triangulate.py`) and, for XFeat, given landmark descriptors
   (`xfeat_landmarks.py`). Log: `data/logs/<map>.log`.

5. **Localise** another drive against a map (vision only, compared with
   the INS):
   ```
   ~/venv-torch/bin/python orb_map/localise.py grid1_colmap-xfeat1024_sfm --data grid2 --threads 8
   # options: --max-sigma 0.1 (only well-placed landmarks), --every N, --limit N
   ```
   On the robot this also gives the real time per frame, split into
   features, matching and pose.

6. **Look at it**: the Map page of the vision service lists every map
   in `data/maps/`.

## Running on the build machine

From the robot, in `vision-maps/remote/`:

```
./push.sh --data grid1 --data grid2 --map grid1_orb-f40_t     # code, calibration, frames, workspaces, maps
./run.sh grid1-xfeat512 'THREADS=8 colmap/build.sh grid1_orb-f40_t grid1 xfeat512'
./wait.sh grid1-xfeat512                                       # polls until it ends, shows the log's tail
./pull.sh grid1_colmap-xfeat512_sfm                            # the map and the logs back to the robot
```

- `push.sh` always sends the code (and the git-ignored lens calibration
  and every recording's frame list - the map origin is the first frame
  of all recordings); `--data` adds a data set's frames and its COLMAP
  workspace, `--map` a map folder. `DRY_RUN=1` lists what it would send.
  Don't push code while a build is running there: scripts are read as
  they run.
- `run.sh` starts the command detached in `~/GR6-v2/vision` on the build
  machine, so it carries on if the robot disconnects; its log is
  `data/logs/remote_<name>.log` there, ending `END exit <status>`.
- The build machine needs `python` paths that differ from the robot's:
  `build.sh` falls back to `~/venv-torch` when the repo venv isn't there.

## Phone-walk maps

`phone/build.sh <walk> <map>` on the build machine (needs `~/venv-colmap4`,
so not the robot): see [phone/README.md](phone/README.md). Put the walk in
`data/phone-walks/<walk>/` there (videos, `stills/`, `gps-stills/`,
`walk.json`), and copy `data/maps/<map>` and `data/layers/map-<map>` to the
robot afterwards. On nilsen (8 cores) the pool walk (2 videos, 1128
pictures) took 2 h 40 min with GLOMAP trusted: frames 5 min, XFeat 41,
verification 54, GLOMAP twice 12, robot anchor 50 (every 4th frame located
in the robot map). The front walk (1261 pictures) failed the GLOMAP
checks and took 5 h with the incremental fallback (2 h 42 min of it).

## Rough timings (grid1: 921 keyframes, 16,518 pairs)

| Step | Robot (Pi 4) | Build machine (Ryzen 5 3500U) |
|---|---|---|
| SIFT features | 23 min | 3 min |
| SIFT matching | 2 h 25 min | 57 min |
| SIFT mapper (COLMAP 3.8 / 3.10) | 2 h 45 min | 4 h (3.10's solver warnings slow it) |
| XFeat 1024 features + matching | - | 8 min |
| XFeat 1024 mapper (3.10) | - | 1 h 24 min |
| XFeat 4096 mapper (3.8) | 25 h | - |
| Localise one frame, XFeat 1024 | 1.1 s | 0.17 s |
