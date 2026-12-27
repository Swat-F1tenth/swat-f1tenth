#!/usr/bin/env bash
# Set the car's steering servo to a raw position, for calibration. Wheels OFF THE GROUND.
#   ./scripts/servo.sh 0.57
# Only touches the servo: the motor gets no command, so the car cannot drive off. The driver
# clamps to servo_min/servo_max (0.25..0.99), so values outside that just stop at the limit.
set -euo pipefail
cd "$(dirname "$0")/.."; . ./car.env
v="${1:?usage: servo.sh <position 0..1>}"
ssh -o BatchMode=yes -o ConnectTimeout=6 "$CAR_USER@$CAR_HOST" \
  "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; source /opt/ros/foxy/setup.bash; \
   ros2 topic pub --once /commands/servo/position std_msgs/msg/Float64 '{data: $v}' >/dev/null 2>&1" \
  && echo "servo -> $v"
