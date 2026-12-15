#!/bin/bash
# Set up a machine for vision work (see vision-maps/SETUP.md). Safe to re-run:
# each step is skipped if it's already done.
#
# Usage: vision-maps/setup.sh robot   the robot's Pi: XFeat for localising and the
#                                map tools (COLMAP from apt is optional there)
#        vision-maps/setup.sh build   a build machine (x86-64 Debian 13 or similar):
#                                COLMAP, XFeat, COLMAP 4 (pycolmap), no sleep
# Installs into the user's home: ~/venv-torch (PyTorch CPU + XFeat's needs),
# ~/xfeat (XFeat at a fixed commit), and on a build machine ~/venv-colmap4.
# The robot's services keep their own venv (repo venv/); torch stays out of it.
set -e
ROLE=$1
[ "$ROLE" = robot ] || [ "$ROLE" = build ] || { sed -n 2,12p "$0"; exit 2; }

# Versions in use when this was written (2026-12-08); change deliberately.
TORCH=2.15.0
XFEAT_REPO=https://github.com/verlab/accelerated_features.git
XFEAT_COMMIT=e92685f
PYCOLMAP=4.2.1

step() { echo; echo "=== $*"; }

step "system packages"
PKGS="git rsync python3-venv"
[ "$ROLE" = build ] && PKGS="$PKGS colmap"
MISSING=$(for p in $PKGS; do dpkg -s $p >/dev/null 2>&1 || echo $p; done)
if [ -n "$MISSING" ]; then sudo apt-get install -y $MISSING; else echo "already installed: $PKGS"; fi
command -v colmap >/dev/null && colmap -h 2>&1 | awk '/^COLMAP/{print "colmap:", $2; exit}' || echo "colmap: not installed (optional on the robot)"

step "~/venv-torch: PyTorch $TORCH (CPU), numpy, OpenCV, matplotlib, tqdm"
[ -x ~/venv-torch/bin/python ] || python3 -m venv ~/venv-torch
~/venv-torch/bin/pip install -q --upgrade pip
~/venv-torch/bin/python -c "import torch" 2>/dev/null ||
  ~/venv-torch/bin/pip install -q "torch==$TORCH" --index-url https://download.pytorch.org/whl/cpu
~/venv-torch/bin/pip install -q numpy opencv-python-headless matplotlib tqdm scipy

step "~/xfeat at $XFEAT_COMMIT"
[ -d ~/xfeat/.git ] || git clone -q $XFEAT_REPO ~/xfeat
git -C ~/xfeat fetch -q origin 2>/dev/null || true
git -C ~/xfeat -c advice.detachedHead=false checkout -q $XFEAT_COMMIT
(cd ~ && ~/venv-torch/bin/python -c "
import sys; sys.path.insert(0, '$HOME/xfeat')
from modules.xfeat import XFeat; XFeat(top_k=512); print('XFeat loads')" 2>&1 | grep -v '^loading weights')

if [ "$ROLE" = build ]; then
  step "~/venv-colmap4: pycolmap $PYCOLMAP (wheels for x86-64 Linux only)"
  [ -x ~/venv-colmap4/bin/python ] || python3 -m venv ~/venv-colmap4
  ~/venv-colmap4/bin/pip install -q "pycolmap==$PYCOLMAP" numpy
  ~/venv-colmap4/bin/python -c "import pycolmap; print('pycolmap', pycolmap.__version__)"

  step "never sleep (overnight builds; laptop lid may be closed)"
  sudo systemctl mask -q sleep.target suspend.target hibernate.target hybrid-sleep.target
  sudo mkdir -p /etc/systemd/logind.conf.d
  printf '[Login]\nHandleLidSwitch=ignore\nHandleLidSwitchExternalPower=ignore\n' |
    sudo tee /etc/systemd/logind.conf.d/lid.conf >/dev/null
  echo "sleep masked; lid switch ignored after the next reboot"
  mkdir -p ~/GR6-v2
fi

step "done ($ROLE)"
[ "$ROLE" = build ] && echo "Next, on the robot: ssh-copy-id $(whoami)@$(hostname), then vision-maps/remote/push.sh (vision-maps/SETUP.md)."
true
