#!/bin/bash
# Phone walk -> vision map + viewer layer, in one go (see phone/README.md).
#
# Usage: build.sh <walk> <map_name> [stage]
#   <walk>   folder under $WALKS (default vision-maps/data/phone-walks/):
#            videos *.mp4, optional stills/ (put in the map), gps-stills/
#            (GPS-tagged photos for the "gps" anchor) and walk.json.
#   stage    start from: frames | features | sfm | anchor | map (default:
#            the first whose output is missing - so a re-run resumes).
# Environment:
#   WALKS     walk folders (default ../data/phone-walks)
#   WORK      workspaces, one per map (default ../data/phone)
#   MAPS      map folders (default ../data/maps)
#   LAYERS    layers root: the layer goes to $LAYERS/data/layers (default ..)
#   CREATED   info.json "created" (the vision-maps page's default map is the newest)
#   TORCH_PY (~/venv-torch), C4_PY (~/venv-colmap4), THREADS (7)
# Log: $WORK/<map_name>/build.log, ending "=== ... DONE exit <status>".
set -o pipefail
WALK=$1; NAME=$2; FROM=$3
[ -z "$WALK" ] || [ -z "$NAME" ] && { sed -n 2,20p "$0"; exit 2; }
cd "$(dirname "$0")"
WALKS=${WALKS:-../data/phone-walks}; WORK=${WORK:-../data/phone}; MAPS=${MAPS:-../data/maps}; LAYERS=${LAYERS:-..}
TORCH_PY=${TORCH_PY:-~/venv-torch/bin/python}; C4_PY=${C4_PY:-~/venv-colmap4/bin/python}; TH=${THREADS:-7}
W=$WALKS/$WALK; WS=$WORK/$NAME
[ -f "$W/walk.json" ] || { echo "no $W/walk.json"; exit 2; }
mkdir -p "$WS"
export QT_QPA_PLATFORM=offscreen
stages="frames features sfm anchor map"
if [ -z "$FROM" ]; then
  FROM=map
  [ -f "$WS/anchor.json" ] || FROM=anchor
  [ -f "$WS/model.npz" ] || FROM=sfm
  [ -f "$WS/matches_raw.txt" ] || FROM=features
  [ -f "$WS/frames.json" ] || FROM=frames
fi
run=0
{
echo "=== $(date -Is) build $WALK -> $NAME from $FROM"
for s in $stages; do
  [ $s = "$FROM" ] && run=1
  [ $run = 1 ] || continue
  echo "=== $(date -Is) $s"
  case $s in
    frames)   nice $TORCH_PY -I frames.py "$W" "$WS" ;;
    features) nice $TORCH_PY -I features.py "$WS" --threads $((TH - 1)) ;;
    sfm)      nice $C4_PY -I sfm.py "$WS" --walk-json "$W/walk.json" --threads $TH 2>&1 | grep -vE "^[IW]20[0-9]{6} " ;;
    anchor)   nice $TORCH_PY -I anchor.py "$WS" "$W" ;;
    map)      nice $TORCH_PY -I to_map.py "$WS" "$W" "$NAME" --maps "$MAPS" --layers-root "$LAYERS" ${CREATED:+--created $CREATED} ;;
  esac || { echo "=== $(date -Is) DONE exit 1 ($s failed)"; exit 1; }
done
echo "=== $(date -Is) DONE exit 0"
} 2>&1 | tee -a "$WS/build.log"
