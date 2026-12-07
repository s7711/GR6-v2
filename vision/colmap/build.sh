#!/bin/bash
# COLMAP's own pipeline (SIFT, matching, incremental mapper with bundle
# adjustment) on one data set's keyframes, with our camera calibration
# held fixed. Then to_map.py aligns its cameras to the INS, reports how
# far apart they are, and writes a map folder the viewer can show.
#
# Usage: build.sh <tracks_map> <data> [sift|xfeat]
#   e.g. build.sh grid1_orb-f40_t grid1   -> workspace data/colmap/grid1,
#        map folder data/maps/grid1_colmap-sift_sfm
#   xfeat: XFeat features and matches (xfeat_import.py) in place of SIFT,
#        workspace data/colmap/grid1_xfeat; needs the sift workspace first.
# Log: vision/data/logs/<data>_colmap-<detector>.log
set -o pipefail
SRC=$1; DATA=$2; DET=${3:-sift}
[ -z "$SRC" ] || [ -z "$DATA" ] && { sed -n 2,13p "$0"; exit 2; }
cd "$(dirname "$0")"
WS=../data/colmap/$DATA
[ "$DET" = xfeat ] && WS=../data/colmap/${DATA}_xfeat
LOG=../data/logs/${DATA}_colmap-$DET.log
P="nice -n 19 ../../venv/bin/python"
C="nice -n 19 colmap"
TH=${THREADS:-3}
export QT_QPA_PLATFORM=offscreen
mkdir -p ../data/logs
{
if [ "$DET" = xfeat ]; then
echo "=== $(date -Is) XFeat features and matches" &&
nice -n 19 ~/venv-torch/bin/python -I xfeat_import.py ../data/colmap/$DATA "$WS" &&
echo "=== $(date -Is) verifying the matches" &&
$C matches_importer --database_path "$WS/database.db" --match_list_path "$WS/pairs.txt" --match_type pairs \
   --SiftMatching.use_gpu 0 --SiftMatching.num_threads $TH
else
echo "=== $(date -Is) prepare"
$P prepare.py "$SRC" "$WS" &&
echo "=== $(date -Is) SIFT features" &&
rm -f "$WS/database.db" &&
$C feature_extractor --database_path "$WS/database.db" --image_path "$WS/images" \
   --ImageReader.camera_model FULL_OPENCV --ImageReader.single_camera 1 \
   --ImageReader.camera_params "$(cat "$WS/camera.txt")" \
   --SiftExtraction.use_gpu 0 --SiftExtraction.num_threads $TH --SiftExtraction.max_num_features ${MAX_FEATURES:-4096} &&
echo "=== $(date -Is) matching the listed pairs" &&
$C matches_importer --database_path "$WS/database.db" --match_list_path "$WS/pairs.txt" --match_type pairs \
   --SiftMatching.use_gpu 0 --SiftMatching.num_threads $TH
fi &&
echo "=== $(date -Is) mapper" &&
rm -rf "$WS/sparse" && mkdir -p "$WS/sparse" &&
$C mapper --database_path "$WS/database.db" --image_path "$WS/images" --output_path "$WS/sparse" \
   --Mapper.ba_refine_focal_length 0 --Mapper.ba_refine_principal_point 0 --Mapper.ba_refine_extra_params 0 \
   --Mapper.num_threads $TH &&
echo "=== $(date -Is) models" && ls "$WS/sparse" &&
for m in "$WS"/sparse/*/; do
  $C model_converter --input_path "$m" --output_path "$m" --output_type TXT
done &&
echo "=== $(date -Is) to our map format" &&
$P to_map.py "$SRC" "$WS" "${DATA}_colmap-${DET}_sfm" --detector $DET &&
$P ../orb_map/triangulate.py "${DATA}_colmap-${DET}_sfm" --sigma flat --gate 4 --min-obs 3
echo "=== $(date -Is) DONE exit $?"
} 2>&1 | grep --line-buffered -vE "^\s*$" > "$LOG"
