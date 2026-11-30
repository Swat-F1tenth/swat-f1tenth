# How to map a track

Result: a clean occupancy-grid map (`.pgm` + `.yaml`) for the sim, the raceline optimiser and
localisation. Takes ~10 min in the lab and ~10 min on the Mac.

## Why this way
- **slam_toolbox, offline.** Recording on the car and mapping later on a laptop keeps the car's CPU
  free and lets you re-run with different settings. Our own `bag_to_map.py` failed on the lab track.
- **IMU for heading, not the car's odometry.** `vesc_to_odom` computes heading from the steering
  command with a 0.25 m wheelbase on a 0.324 m car, so it over-rotates ~30%. `imu_odom_tf.py`
  rebuilds odometry from wheel speed + the IMU's yaw rate (the IMU reports **deg/s**).
- **Slow and both directions.** At <= 1 m/s every scan is sharp; two directions give loop closures.

## 1. In the lab: record
1. Start the drivers: `./scripts/car_profile.sh bringup`, then centre the steering once with
   `./scripts/servo.sh 0.57` (odometry does not publish until the car has had a steering command).
2. Leave the car **parked for 3 s** at the start (the IMU bias is estimated from that).
3. On the car, start recording:
   ```bash
   ros2 bag record -o map_lap /scan /odom /tf /tf_static /sensors/imu/raw /sensors/core /drive /teleop
   ```
4. Drive by hand (`python3 scripts/drive.py`, hold W/A/D, cruise key `2` = 0.5 m/s):
   one full lap one way, stop, turn round, one full lap the other way. Keep to the middle.
   Or run `gap_v3`/`gap_v4` capped at `v_max:=1.0`: smoother than hand driving.
5. Ctrl-C the recording, copy the bag folder to the Mac.

Check it covered whole laps: `python3 scripts/run_summary.py <bag>` prints the heading change
(one lap = 360 deg; a long track with S-bends can cancel out, so also eyeball the distance).

## 2. On the Mac: build the map
Needs a ROS 2 Humble machine or VM with slam_toolbox:
```bash
sudo apt install ros-humble-slam-toolbox ros-humble-nav2-map-server
```
Then, from `ben/`:
```bash
bash scripts/slam/run_slam.sh <path/to/bag> <MapName> 0.5
```
- The last number is the playback rate. 0.5 is safe; at 1.0 slam_toolbox can drop scans.
- Output: `tracks/<MapName>/<MapName>.pgm` and `.yaml`. Logs in `/tmp/slam_<MapName>/`.
- TF warnings at the start of `slam.log` are normal (the IMU bias is being estimated).

## 3. Check it
- Walls are single thin lines, not doubled or rotated copies (doubled = drift, loop not closed).
- Map a second bag and compare: same shape means the map is trustworthy.
- Make a viewable preview: `sips -s format png <MapName>.pgm --out preview.png` (Mac).

## 4. Clean it before using it in the sim
White rays sticking out of the track are lidar beams through doorways/glass. Paint those gaps
black in any image editor (keep the `.pgm` format and size), or the sim car can drive out.

## Settings (`scripts/slam/slam_params.yaml`)
| Setting | Value | Why |
|---|---|---|
| `resolution` | 0.05 | what nav2 and f1tenth_gym expect |
| `max_laser_range` | 10.0 | Hokuyo usable range indoors |
| `minimum_travel_distance` / `heading` | 0.15 / 0.15 | add a scan every 15 cm or ~9 deg |
| `do_loop_closing` | true | closes the lap so both directions agree |
| `use_sim_time` | true | required for bag playback |
