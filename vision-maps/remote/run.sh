#!/bin/bash
# Start a shell command on the build machine in ~/GR6-v2/vision, detached,
# so it carries on if this end disconnects. The command is one string,
# run there as written (quote it as you would at a prompt). Saved as
# data/logs/remote_<name>.sh there; output to data/logs/remote_<name>.log,
# ending "=== ... END exit N".
#
# Usage: run.sh <name> '<command>'
#   e.g. run.sh grid1-xfeat512 'THREADS=8 colmap/build.sh grid1_orb-f40_t grid1 xfeat512'
#        run.sh grid2-on-512 '~/venv-torch/bin/python orb_map/localise.py grid1_colmap-xfeat512_sfm --data grid2 --threads 8'
# Watch: wait.sh <name>; fetch results: pull.sh.
set -e
. "$(dirname "$0")/host.sh"
[ $# -eq 2 ] || { sed -n 2,12p "$0"; exit 2; }
NAME=$1
D=$BUILD_DIR/vision-maps/data/logs
printf '%s\n' "cd ~/$BUILD_DIR/vision" \
  "echo \"=== \$(date -Is) start on \$(hostname): \$(sed -n 3p \"\$0\")\"" \
  "{ $2 ; }; st=\$?" \
  "echo \"=== \$(date -Is) END exit \$st\"" |
  ssh $BUILD_HOST "mkdir -p $D && cat > $D/remote_$NAME.sh && \
    { nohup bash \$HOME/$D/remote_$NAME.sh > $D/remote_$NAME.log 2>&1 < /dev/null & }"
echo "started on $BUILD_HOST: $NAME (log ~/$D/remote_$NAME.log)"
