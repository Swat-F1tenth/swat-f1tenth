#!/bin/bash
# Offline slam_toolbox on a car bag, inside the roboracer VM.
#   orb -m roboracer bash scripts/slam/run_slam.sh <bagdir> <MapName> [rate]
set -e
BAG=$(realpath "$1"); NAME=$2; RATE=${3:-0.5}
HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(dirname "$(dirname "$HERE")")
OUT=$ROOT/tracks/$NAME; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77                     # keep away from anything else on the network
LOG=/tmp/slam_$NAME; mkdir -p $LOG
python3 "$HERE/imu_odom_tf.py" --ros-args -p use_sim_time:=true > $LOG/odom.log 2>&1 &
P1=$!
ros2 run slam_toolbox sync_slam_toolbox_node --ros-args --params-file "${PARAMS:-$HERE/slam_params.yaml}" > $LOG/slam.log 2>&1 &
P2=$!
sleep 3
DUR=$(python3 -c "import yaml;print(yaml.safe_load(open('$BAG/metadata.yaml'))['rosbag2_bagfile_information']['duration']['nanoseconds']/1e9)")
echo "playing $(basename $BAG) (${DUR%.*} s) at ${RATE}x ..."
ros2 bag play "$BAG" --clock 100 -r $RATE --topics /scan /odom /sensors/imu/raw > $LOG/play.log 2>&1
sleep 5
ros2 run nav2_map_server map_saver_cli -f "$OUT/$NAME" --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0 > $LOG/save.log 2>&1 || tail -5 $LOG/save.log
kill $P1 $P2 2>/dev/null || true
ls -la "$OUT"
grep -ciE "error|fail" $LOG/slam.log || true
