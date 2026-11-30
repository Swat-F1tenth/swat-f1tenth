#!/usr/bin/env bash
# Run the car with your own config, leaving the shared setup on the car untouched.
#
#   ./scripts/car_profile.sh push          copy your profile to the car (does not run anything)
#   ./scripts/car_profile.sh bringup       start the car stack using YOUR config
#   ./scripts/car_profile.sh check         show that the shared config is unmodified
#   ./scripts/car_profile.sh diff          show what your profile changes
#
# bringup_launch.py already declares vesc_config as a launch argument, so this overrides it at
# launch time. Nothing on the car is edited, so Sean gets his own setup back simply by launching
# the normal way. The profile lives under ~/profiles/<name> on the car, in your home directory,
# not in the shared workspace.
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
[ -f "$HERE/car.env" ] && . "$HERE/car.env"
: "${CAR_USER:?set CAR_USER in car.env}"
: "${CAR_HOST:?set CAR_HOST in car.env}"
NAME="${PROFILE_NAME:-ben}"
LOCAL="$HERE/profiles/$NAME"
REMOTE="profiles/$NAME"
SHARED='$(ros2 pkg prefix f1tenth_stack)/share/f1tenth_stack/config/vesc.yaml'

car() { ssh "$CAR_USER@$CAR_HOST" "$@"; }

case "${1:-}" in
push)
  [ -d "$LOCAL" ] || { echo "no profile at $LOCAL"; exit 1; }
  car "mkdir -p $REMOTE"
  scp -q "$LOCAL"/*.yaml "$CAR_USER@$CAR_HOST:$REMOTE/"
  echo "pushed $NAME -> $CAR_HOST:$REMOTE"
  ;;
bringup)
  echo "launching with YOUR vesc config; the shared file is not touched"
  car "bash -lc 'source /opt/ros/foxy/setup.bash && source ~/f1tenth_ws/install/setup.bash && \
       ros2 launch f1tenth_stack bringup_launch.py vesc_config:=\$HOME/$REMOTE/vesc.yaml'"
  ;;
check)
  # Reports whether the SHARED config differs from git, so you can prove you changed nothing.
  car "bash -lc 'cd ~/f1tenth_ws/src/f1tenth_system 2>/dev/null && git status --porcelain && \
       echo \"(no output above = shared config unmodified)\"'"
  ;;
diff)
  car "bash -lc 'cat $SHARED'" > /tmp/shared_vesc.yaml 2>/dev/null || {
    echo "could not read the shared config off the car"; exit 1; }
  diff -u /tmp/shared_vesc.yaml "$LOCAL/vesc.yaml" || true
  ;;
*)
  sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'
  ;;
esac
