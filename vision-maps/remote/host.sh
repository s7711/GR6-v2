# Sourced by the remote scripts: which build machine, and where.
# BUILD_HOST: user@host reached by key from the robot (vision-maps/SETUP.md).
BUILD_HOST=${BUILD_HOST:-nilsen@nilsen}
BUILD_DIR=${BUILD_DIR:-GR6-v2}                      # under the build machine's home
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
