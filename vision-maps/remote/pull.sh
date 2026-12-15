#!/bin/bash
# Fetch maps (and the build logs) made on the build machine. Maps are
# copied whole, replacing any of the same name here; the build
# workspaces (data/colmap) stay there unless --workspace is given.
#
# Usage: pull.sh <map>... [--workspace NAME]...
#   e.g. pull.sh grid1_colmap-xfeat512_sfm
set -e
. "$(dirname "$0")/host.sh"
cd "$REPO/vision"
MAPS=(); WSS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --workspace) WSS+=("$2"); shift 2 ;;
    -*) sed -n 2,8p "$0"; exit 2 ;;
    *) MAPS+=("$1"); shift ;;
  esac
done
[ ${#MAPS[@]} -gt 0 ] || [ ${#WSS[@]} -gt 0 ] || { sed -n 2,8p "$0"; exit 2; }
RS="rsync -a --timeout=60"
for m in "${MAPS[@]}"; do echo "map $m"; $RS $BUILD_HOST:$BUILD_DIR/vision-maps/data/maps/$m data/maps/; done
for w in "${WSS[@]}"; do echo "workspace $w"; $RS $BUILD_HOST:$BUILD_DIR/vision-maps/data/colmap/$w data/colmap/; done
$RS $BUILD_HOST:$BUILD_DIR/vision-maps/data/logs/ data/logs/
echo "pulled from $BUILD_HOST"
