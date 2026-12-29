# Vision glossary

The names used for vision data, maps and machines. Data sets are defined in
`common.py` (`DATASETS`); maps live in `data/maps/<map name>/` (git-ignored),
each with an `info.json` holding its full processing history.

## Data sets

A data set is a list of recordings (`recorder/data/recordings/<yymmdd_hhmmss>`),
sometimes trimmed to time windows, that a map is built from or frames are
replayed from.

| Name | What | Date |
|---|---|---|
| `fig8` | Figure-8s before grid1 | 2026-12-06 |
| `grid1` | Vision grid, stables, 0.3 m/s, small area | 2026-12-06 |
| `grid2` | grid1's plan again, slower | 2026-12-06 |
| `grid3` | Large-area grid (stables boundary), 45 deg, 0.75 m, 0.2 m/s | 2026-12-10 |
| `grid4` | grid3's plan with 20 deg turns, getting dark | 2026-12-10 |
| `grid5` | Large area re-planned: 60 deg, 1 m, 0.3 m/s | 2026-12-11 |
| `grid6` | grid5's plan with the new camera settings (gain fixed at 4) | 2026-12-11 |
| `grid7` | grid5/6's plan, GNSS only (no vision GAD), overcast | 2026-12-13 |
| `grid8` | Large-area grid, live vision (grid3 map), GNSS on - **held out** (in no map; tests area1) | 2026-12-14 |
| `grid9` | Large-area grid, vision GAD with GNSS mostly off - **held out** | 2026-12-14 |
| `grid10` | Large-area grid, first drive with hassel, GNSS on - **held out** | 2026-12-15 |
| `grid11` | Large-area grid, part (steps 0-48), after the antenna reset - **held out** | 2026-12-15 |
| `pool1` | Pool area obstacle approaches (three plant pots), runs 1 and 2 | 2026-12-19 |
| `pool2` | Pool sweep, four passes, low sun | 2026-12-19 |
| `pool3` | Both pool sweeps (pool2 + 12-20 morning) | 2026-12-19/20 |
| `pool4` | pool3 + the 12-20 boundary approaches | 2026-12-19/20 |
| `pooltest` | Third pool sweep, objects removed - **held out** (in no map, no reliability scoring) | 2026-12-20 |
| `area1` | **grid3 + grid7**; frames filtered by `good_frame` (was called `grid37`) | built 2026-12-14 |

- **gridN**: one drive session's recordings - one grid job, possibly split
  into several recordings by stops and resumes. Numbered in the order driven.
- **areaN**: a combined data set for a map of a whole area, built from several
  grids. Only used with frame quality filtering (`tracks.py --quality`): INS
  accuracy <= 3 cm, GNSS in use, exposure x gain <= 60. Numbered in the order
  made; a later areaN may cover the same ground with more grids.

## Map names

`<data set>_<method>-<features>_<stage>`, e.g. `area1_colmap4p2fs2-xfeat1024_sfm`:

| Part | Meaning |
|---|---|
| `<data set>` | the data set above |
| `orb-f40_t` | an INS **tracks** folder (`tracks.npz`): the keyframes chosen from the data set and their INS poses - the input to a COLMAP build, not a map you localise against |
| `colmap` | COLMAP 3.x command-line mapper (old) |
| `colmap4` / `c4` | COLMAP 4 (pycolmap, `colmap/c4_build.py`) |
| `p<cm>` | INS camera positions used as priors, sd in cm (`p2` = 2 cm) |
| `f` | bundle adjustment refined the focal length; the map carries its own lens |
| `n` | no robust loss on the priors (hand-named maps only; it is the default, so `build.sh` leaves it out) |
| `s<N>` | mapper random seed N |
| `xfeat1024` | XFeat features, top 1024 per image (`xfeat` = 4096) |
| `sfm` | structure-from-motion map: `map.npz` landmarks with XFeat descriptors, ready for `localise.py` and live |

So `grid3_c4p2fns2-xfeat1024_sfm` and `area1_colmap4p2fs2-xfeat1024_sfm` are
built the same way (the working-map recipe: COLMAP 4, 2 cm priors, focal
refined, no robust loss, seed 2); only the naming style differs.

**Live default map** (`LIVE_DEFAULT_MAP` in `app.py`): `area1_colmap4p2fs2-xfeat1024_sfm`
since 2026-12-14. Before that `grid1_c4p2fns2-xfeat1024_sfm`.

## Replays

`replay_<label>.json/.png` in a map folder: `orb_map/localise.py` run against
that map. Label = the data set or `all` (with `--after/--before`), the
features (`xfeat_640_int8` = the ONNX int8 model at 640 px), and `wz1000`
when turning frames were kept (`--max-wz 1000`). Each run's summary is also
in the map's `info.json`, so it survives a later replay with the same label.

## Gap scores (orb_map/gaps.py)

- **usable fix**: solved, >= 30 inliers, and (with `--gate`) inside live's gate.
- **gap**: time between usable fixes; reported as the share of time inside
  gaps > 2 s, the count of gaps > 3 s and > 5 s, and the longest.
- **cell**: 0.5 m square x 45 deg heading sector (`gaps_compare.py`); a
  **hole** is poor for one map but filled by another, **hard** is poor for all.

## Machines

| Name | What |
|---|---|
| hassel | Raspberry Pi 5, the robot's computer since 2026-12-14 |
| amundsen | Raspberry Pi 4, the robot's computer until 2026-12-14 |
| nilsen | x86-64 laptop for heavy builds (COLMAP 4, torch) |
