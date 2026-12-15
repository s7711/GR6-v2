#!/bin/bash
# Wait for a run.sh command on the build machine to end, then show its
# log's last lines. Polls every minute; survives the build machine
# dropping off the network for a while.
#
# Usage: wait.sh <name> [lines]
. "$(dirname "$0")/host.sh"
[ -n "$1" ] || { sed -n 2,6p "$0"; exit 2; }
LOG=$BUILD_DIR/vision-maps/data/logs/remote_$1.log
until ssh -o ConnectTimeout=10 $BUILD_HOST "grep -qE '^=== [0-9T:+-]+ END exit [0-9]+$' $LOG" 2>/dev/null; do sleep 60; done
ssh $BUILD_HOST "tail -${2:-25} $LOG"
