#!/usr/bin/env bash
# Run the car with your own config, leaving the shared setup on the car untouched.
#
#   ./scripts/car_profile.sh push       copy your profile to the car (runs nothing)
#   ./scripts/car_profile.sh diff       show what your profile changes vs the team config
#   ./scripts/car_profile.sh bringup    start the car drivers with YOUR config (background)
#   ./scripts/car_profile.sh stop       stop those drivers
#   ./scripts/car_profile.sh check      prove the shared config files are unmodified
#
# bringup_launch.py takes vesc_config as a launch argument, so this overrides it at launch time.
# Nothing in the team workspace is edited: launch the normal way and you get the team setup.
# The team workspace is ~/swat_ws (what .bashrc sources, branch swat-foxy). ~/f1tenth_ws is an
# older copy; don't use it.
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
[ -f "$HERE/car.env" ] && . "$HERE/car.env"
: "${CAR_USER:?set CAR_USER in car.env}"
: "${CAR_HOST:?set CAR_HOST in car.env}"
NAME="${PROFILE_NAME:-ben}"
LOCAL="$HERE/profiles/$NAME"
REMOTE="profiles/$NAME"
SESSION="prof_$NAME"
ENV='export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; source /opt/ros/foxy/setup.bash; source ~/swat_ws/install/setup.bash'
SHARED='$(ros2 pkg prefix f1tenth_stack)/share/f1tenth_stack/config/vesc.yaml'

car() { ssh -o BatchMode=yes -o ConnectTimeout=8 "$CAR_USER@$CAR_HOST" "$@"; }
# key: value pairs with comments and blank lines stripped, so diff shows real changes only
settings() { sed -e 's/#.*//' -e 's/[[:space:]]*$//' -e '/^[[:space:]]*$/d'; }

case "${1:-}" in
push)
  [ -d "$LOCAL" ] || { echo "no profile at $LOCAL"; exit 1; }
  car "mkdir -p $REMOTE"
  scp -q "$LOCAL"/*.yaml "$CAR_USER@$CAR_HOST:$REMOTE/"
  echo "pushed $NAME -> $CAR_HOST:~/$REMOTE"
  ;;
diff)
  car "bash -c '$ENV; cat $SHARED'" | settings > /tmp/team_vesc.yaml
  settings < "$LOCAL/vesc.yaml" > /tmp/my_vesc.yaml
  diff /tmp/team_vesc.yaml /tmp/my_vesc.yaml && echo "(no differences)" || true
  ;;
bringup)
  car "tmux has-session -t $SESSION 2>/dev/null && { echo 'already running'; exit 0; }; \
       tmux new-session -d -s $SESSION \"bash -c '$ENV; ros2 launch f1tenth_stack bringup_launch.py \
       vesc_config:=\$HOME/$REMOTE/vesc.yaml 2>&1 | tee /tmp/$SESSION.log'\"; \
       echo 'drivers starting with YOUR config (tmux session $SESSION); shared files untouched'"
  ;;
stop)
  car "tmux kill-session -t $SESSION 2>/dev/null && echo stopped || echo 'not running'"
  ;;
check)
  car "cd ~/swat_ws/src/f1tenth_system && git status --porcelain -- f1tenth_stack/config && \
       echo '(no output above = shared config unmodified)'"
  ;;
*)
  sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'
  ;;
esac
