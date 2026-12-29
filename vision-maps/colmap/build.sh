#!/bin/bash
# COLMAP map from one data set's keyframes, our camera calibration held
# fixed, then to_map.py aligns its cameras to the INS, reports how far
# apart they are, and writes a map folder the viewer can show.
# Runs on the robot or a build machine (see vision-maps/SETUP.md).
#
# Usage: build.sh <tracks_map> <data> [prep|sift|xfeat|xfeatN]
#   prep      prepare.py and COLMAP's feature extractor only: keyframe images,
#             pairs and the database's image numbering in data/colmap/<data>,
#             which every xfeat build needs first. No matching, no map. The
#             usual first step since 2026-12-10 (Ben: XFeat from now on, not SIFT).
#   sift      the same, then SIFT matching, mapper and map - the SIFT map itself.
#   xfeat     XFeat features and matches (xfeat_import.py), top_k 4096.
#   xfeatN    the same with top_k N, e.g. xfeat1024. Workspace data/colmap/<data>_<det>.
# Environment:
#   MAPPER=colmap4   map with COLMAP 4 (pycolmap, c4_build.py; x86-64 only)
#                    instead of the colmap command; xfeat only.
#   PRIOR_SIGMA=S    with colmap4: INS camera positions as priors, S m per axis.
#   REFINE_FOCAL=1   with colmap4: bundle adjustment refines the focal length;
#                    the map keeps its lens. Recommended (tests 13/14):
#                    MAPPER=colmap4 PRIOR_SIGMA=0.02 REFINE_FOCAL=1.
#   SEED=N           with colmap4: the mapper's random seed.
#   SCALE=S          prep/sift: keyframes shrunk by S (0.5: 320x240) and the
#                    camera scaled to match; give the data a new name, e.g. pool4-320.
#   THREADS (3), MAX_FEATURES (SIFT, 4096)
#   VISION_PY  python with numpy/cv2/matplotlib (default: the repo venv, else ~/venv-torch)
#   TORCH_PY   python with torch, for XFeat (default ~/venv-torch)
#   C4_PY      python with pycolmap 4 (default ~/venv-colmap4)
# Map: data/maps/<data>_<mapper>-<det>_sfm, mapper = colmap, colmap4 or
#   colmap4p<cm> (with priors), then f (focal refined) and s<N> (seed) -
#   e.g. grid1_colmap4p2f-xfeat1024_sfm.
# Log: data/logs/<map>.log, ending "=== ... DONE exit <status>".
set -o pipefail
SRC=$1; DATA=$2; DET=${3:-sift}
[ -z "$SRC" ] || [ -z "$DATA" ] && { sed -n 2,30p "$0"; exit 2; }
cd "$(dirname "$0")"
TH=${THREADS:-3}
MAPPER=${MAPPER:-colmap}
REPO_PY=../../venv/bin/python
VISION_PY=${VISION_PY:-$([ -x $REPO_PY ] && echo $REPO_PY || echo ~/venv-torch/bin/python)}
TORCH_PY=${TORCH_PY:-~/venv-torch/bin/python}
C4_PY=${C4_PY:-~/venv-colmap4/bin/python}
P="nice -n 19 $VISION_PY"
C="nice -n 19 colmap"
export QT_QPA_PLATFORM=offscreen

case "$DET" in
  sift) KIND=sift ;;
  prep) KIND=prep ;;
  xfeat) KIND=xfeat; TOPK=4096 ;;
  xfeat[0-9]*) KIND=xfeat; TOPK=${DET#xfeat} ;;
  *) echo "unknown detector $DET"; exit 2 ;;
esac
SIFT_WS=../data/colmap/$DATA
WS=$SIFT_WS
[ $KIND = xfeat ] && WS=../data/colmap/${DATA}_$DET
MTAG=colmap
if [ "$MAPPER" = colmap4 ]; then
  [ $KIND = xfeat ] || { echo "MAPPER=colmap4 is for xfeat builds"; exit 2; }
  MTAG=colmap4; [ -n "$PRIOR_SIGMA" ] && MTAG=colmap4p$(awk "BEGIN{print int($PRIOR_SIGMA*100+0.5)}")
  [ "$REFINE_FOCAL" = 1 ] && MTAG=${MTAG}f
  [ -n "$SEED" ] && MTAG=${MTAG}s$SEED
  MWS=${WS}_$MTAG                      # its own workspace; features and matches reused from $WS
  VER=$($C4_PY -c "import pycolmap; print(pycolmap.__version__)" 2>/dev/null) ||
    { echo "no pycolmap at $C4_PY: COLMAP 4 runs on an x86-64 build machine (vision-maps/SETUP.md)"; exit 2; }
else
  MWS=$WS
  VER=$(colmap -h 2>&1 | awk '/^COLMAP/{print $2; exit}')
fi
MAP=${DATA}_$MTAG-${DET}_sfm
LOG=../data/logs/$MAP.log
mkdir -p ../data/logs
{
echo "=== $(date -Is) $MAP on $(hostname): COLMAP $VER, $TH threads"
if [ $KIND = sift ] || [ $KIND = prep ]; then
  echo "=== $(date -Is) prepare" &&
  $P prepare.py "$SRC" "$WS" ${SCALE:+--scale $SCALE} &&
  echo "=== $(date -Is) SIFT features" &&
  rm -f "$WS/database.db" &&
  $C feature_extractor --database_path "$WS/database.db" --image_path "$WS/images" \
     --ImageReader.camera_model FULL_OPENCV --ImageReader.single_camera 1 \
     --ImageReader.camera_params "$(cat "$WS/camera.txt")" \
     --SiftExtraction.use_gpu 0 --SiftExtraction.num_threads $TH --SiftExtraction.max_num_features ${MAX_FEATURES:-4096} &&
  if [ $KIND = prep ]; then echo "=== $(date -Is) DONE exit 0 (prep: workspace ready for xfeat builds)"; exit 0; fi &&
  echo "=== $(date -Is) matching the listed pairs" &&
  $C matches_importer --database_path "$WS/database.db" --match_list_path "$WS/pairs.txt" --match_type pairs \
     --SiftMatching.use_gpu 0 --SiftMatching.num_threads $TH
else
  [ -f "$SIFT_WS/database.db" ] || { echo "no $SIFT_WS/database.db: run the sift build first"; false; } &&
  echo "=== $(date -Is) XFeat top_k $TOPK features and matches" &&
  nice -n 19 $TORCH_PY -I xfeat_import.py "$SIFT_WS" "$WS" --top-k $TOPK --threads $TH &&
  if [ "$MAPPER" = colmap ]; then
    echo "=== $(date -Is) verifying the matches" &&
    $C matches_importer --database_path "$WS/database.db" --match_list_path "$WS/pairs.txt" --match_type pairs \
       --SiftMatching.use_gpu 0 --SiftMatching.num_threads $TH
  fi
fi &&
if [ "$MAPPER" = colmap4 ]; then
  echo "=== $(date -Is) COLMAP 4 database, verification and mapper" &&
  nice -n 19 $C4_PY c4_build.py "$WS" "$MWS" --threads $TH \
     ${PRIOR_SIGMA:+--prior-sigma $PRIOR_SIGMA --ins-tracks ../data/maps/$SRC/tracks.npz} \
     $([ "$REFINE_FOCAL" = 1 ] && echo --refine-focal) ${SEED:+--seed $SEED} 2>&1 | grep --line-buffered -vE "^[IW][0-9]{8} "
else
  echo "=== $(date -Is) mapper" &&
  rm -rf "$WS/sparse" && mkdir -p "$WS/sparse" &&
  $C mapper --database_path "$WS/database.db" --image_path "$WS/images" --output_path "$WS/sparse" \
     --Mapper.ba_refine_focal_length 0 --Mapper.ba_refine_principal_point 0 --Mapper.ba_refine_extra_params 0 \
     --Mapper.num_threads $TH &&
  echo "=== $(date -Is) models" && ls "$WS/sparse" &&
  for m in "$WS"/sparse/*/; do
    $C model_converter --input_path "$m" --output_path "$m" --output_type TXT
  done
fi &&
echo "=== $(date -Is) to our map format" &&
$P to_map.py "$SRC" "$MWS" "$MAP" --detector $KIND --colmap "$VER" &&
$P ../orb_map/triangulate.py "$MAP" --sigma flat --gate 4 --min-obs 3 &&
if [ $KIND = xfeat ]; then
  echo "=== $(date -Is) landmark descriptors" &&
  $P xfeat_landmarks.py "$MAP" "$WS/xfeat" --top-k $TOPK
fi
st=$?                                  # before any $(...), which would reset it
echo "=== $(date -Is) DONE exit $st"
} 2>&1 | grep --line-buffered -vE "^\s*$" > "$LOG"
