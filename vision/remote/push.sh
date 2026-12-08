#!/bin/bash
# Copy what a build machine needs to make maps and replay frames: the
# vision code, the camera calibration, every recording's frame list (the
# map origin is the first frame of ALL recordings), the frames of the
# named data sets, their COLMAP workspaces and the named maps. Into
# ~/GR6-v2 on the build machine, same layout as here. Local network only:
# recordings and maps are pictures of the house and garden and real
# positions - never to the internet (vision/SETUP.md).
#
# Usage: push.sh [--data NAME]... [--map NAME]...
#   e.g. push.sh --data grid1 --data grid2 --map grid1_orb-f40_t
# Code is always pushed. BUILD_HOST (default nilsen@nilsen) picks the machine;
# DRY_RUN=1 lists what would be copied without copying.
# Careful while a build runs there: it reads the code as it goes.
set -e
. "$(dirname "$0")/host.sh"
cd "$REPO"
DATAS=(); MAPS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --data) DATAS+=("$2"); shift 2 ;;
    --map) MAPS+=("$2"); shift 2 ;;
    *) sed -n 2,13p "$0"; exit 2 ;;
  esac
done
RS="rsync -a --timeout=60 ${DRY_RUN:+-n -i}"   # DRY_RUN=1: list what would be sent
ssh $BUILD_HOST "mkdir -p $BUILD_DIR/vision/data/maps $BUILD_DIR/vision/data/colmap $BUILD_DIR/vision/data/logs $BUILD_DIR/aruco $BUILD_DIR/shared $BUILD_DIR/recorder/data/recordings"
echo "code"
$RS --exclude='/data/' --exclude='__pycache__/' --include='*/' --include='*.py' --include='*.sh' --exclude='*' \
    vision/ $BUILD_HOST:$BUILD_DIR/vision/
$RS aruco/coords.py $BUILD_HOST:$BUILD_DIR/aruco/
$RS shared/camera-cal.yaml $BUILD_HOST:$BUILD_DIR/shared/        # git-ignored, this robot's lens
echo "frame lists of every recording"
$RS --include='*/' --include='frames.jsonl' --include='meta.json' --exclude='*' \
    recorder/data/recordings/ $BUILD_HOST:$BUILD_DIR/recorder/data/recordings/
for d in "${DATAS[@]}"; do
  for r in $(venv/bin/python -c "import sys; sys.path.insert(0, 'vision'); import common; print(*common.DATASETS['$d']['recordings'])"); do
    echo "frames of $r ($d)"
    $RS recorder/data/recordings/$r/frames $BUILD_HOST:$BUILD_DIR/recorder/data/recordings/$r/
  done
  if [ -d vision/data/colmap/$d ]; then
    echo "COLMAP workspace $d"
    $RS --copy-links vision/data/colmap/$d $BUILD_HOST:$BUILD_DIR/vision/data/colmap/
  fi
done
for m in "${MAPS[@]}"; do
  echo "map $m"
  $RS vision/data/maps/$m $BUILD_HOST:$BUILD_DIR/vision/data/maps/
done
echo "pushed to $BUILD_HOST:$BUILD_DIR"
