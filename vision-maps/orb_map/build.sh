#!/bin/bash
# Build the standard sequence of orb_map maps for one data set and detector setting:
#   <data>_<detector>_t      tracks.py + triangulate
#   ..._tg                   guided matching (Hamming 80)
#   ..._tgm                  merge duplicates
#   ..._tgmg                 guided again, from the merged map
#   ..._tgmgm                merge again - the final map, replayed against REPLAY
# Every step writes its settings and results to the folder's info.json.
#
# Usage: build.sh <data> <detector> [tracks.py options...]
#   e.g. build.sh grid1 orb-f40 --fast-threshold 40
# Log: vision-maps/data/logs/<data>_<detector>.log. Runs niced and single-threaded,
# so it can run while the robot drives.
set -o pipefail
DATA=$1; DET=$2; shift 2
[ -z "$DATA" ] || [ -z "$DET" ] && { sed -n 2,13p "$0"; exit 2; }
REPLAY=${REPLAY:-fig8}
N=${DATA}_${DET}
cd "$(dirname "$0")"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
P="nice -n 19 ../../venv/bin/python"
TRI="--sigma octave --gate 3 --min-obs 5"
LOG=../data/logs/$N.log
mkdir -p ../data/logs
{
echo "=== $(date -Is) build $N: tracks.py $*"
$P tracks.py ${N}_t --data "$DATA" "$@" &&
$P triangulate.py ${N}_t $TRI &&
echo "=== guided" && $P guided.py ${N}_t ${N}_t ${N}_tg | grep -v "^  kf [0-9]*/" &&
$P triangulate.py ${N}_tg $TRI &&
echo "=== merge" && $P merge.py ${N}_tg ${N}_tgm &&
$P triangulate.py ${N}_tgm $TRI &&
echo "=== guided from the merged map" && $P guided.py ${N}_tgm ${N}_t ${N}_tgmg | grep -v "^  kf [0-9]*/" &&
$P triangulate.py ${N}_tgmg $TRI &&
echo "=== merge again" && $P merge.py ${N}_tgmg ${N}_tgmgm &&
$P triangulate.py ${N}_tgmgm $TRI &&
echo "=== replay $REPLAY" && $P localise.py ${N}_tgmgm --data "$REPLAY" --max-sigma 0.1
echo "=== $(date -Is) DONE exit $?"
} 2>&1 | grep --line-buffered -v WARN > "$LOG"
