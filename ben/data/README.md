# Recorded runs

Zipped ros2 bags (sqlite3 `.db3` + `metadata.yaml`), small enough for git. Unzip anywhere and use
them like any bag: `ros2 bag play <folder>`, or the Mac tools in `../scripts/` (no ROS needed).

Topics in every bag: `/scan` (Hokuyo, 40 Hz), `/odom` (VESC wheel speed), `/sensors/imu/raw`
(VESC IMU, gyro in **deg/s**), `/sensors/core`, `/drive` (algorithm commands), `/teleop`, `/tf`, `/tf_static`.

## 2026-12-03 (lab layout with a pole at one end and an island hairpin at the other)
| File | What | Use it for |
|---|---|---|
| `map_lap_155926.zip` | gap_v5 at 1.0 m/s, one lap each direction, 198 s | **Building your own map** (`../scripts/slam/run_slam.sh`) |
| `v5_155026.zip` | gap_v5, v_max 5.5, 177 s, 5 clean laps (best 18.4 s) | Replaying / comparing algorithms |
| `v4_gap_155635.zip` | gap_v4, v_max 3.0, 198 s, 28 reverses | The "before" for gap_v5 |
| `*_state.csv` | **position, heading, velocity and acceleration at every scan (~40 Hz)**, columns below | Plotting, speed maps, comparing runs, sim validation |

## State CSV columns
One row per lidar scan (~40 Hz). Made with `../scripts/export_state.py <bag> <out.csv>` after `lap_times.py` has localised the bag.

| Column | Unit | Meaning |
|---|---|---|
| `t_s` | s | time since the first row |
| `x_m`, `y_m` | m | position on the map (`tracks/Lab1203` frame) |
| `heading_deg` | deg | direction the car points on the map; 0 = map +x, counter-clockwise positive, -180..180 |
| `speed_mps` | m/s | forward velocity from the wheels; negative = reversing |
| `accel_mps2` | m/s^2 | forward acceleration (braking is negative), smoothed over 0.2 s |
| `yaw_rate_dps` | deg/s | turning rate from the IMU gyro, + = left |
| `lat_accel_mps2` | m/s^2 | sideways (cornering) acceleration = speed x yaw rate |
| `cmd_speed_mps` | m/s | speed the algorithm asked for |
| `cmd_steer_deg` | deg | steering angle the algorithm asked for, + = left |
| `fit_err_m` | m | scan-to-map match error; under ~0.03 m means the position is trustworthy |

| Run | Top speed | Forward accel range | Max cornering accel |
|---|---|---|---|
| gap_v5 (`v5_155026`) | 4.00 m/s | -2.2 .. +3.4 m/s^2 | 3.8 m/s^2 |
| gap_v4 (`gap_155635`) | 3.04 m/s | -3.4 .. +4.4 m/s^2 (bumps and reversing) | 5.4 m/s^2 (same) |
| mapping (`map_lap_155926`) | 1.07 m/s | -1.5 .. +1.9 m/s^2 | 1.3 m/s^2 |

![gap_v5 speed, acceleration and heading over one lap](../assets/v5_lap_state_2026-12-03.png)

The finished maps are already in `../tracks/Lab1203` (raw slam_toolbox) and `../tracks/Lab1203_track`
(cleaned for the simulator). Every run's paths, one panel each:

![Every run on the map](../assets/localised_paths_2026-12-03.png)

## Map it yourself
```bash
unzip map_lap_155926.zip
PARAMS=$PWD/../scripts/slam/slam_params_odom.yaml \
  bash ../scripts/slam/run_slam.sh map_lap_155926 MyLab1203 0.5     # in a ROS 2 Humble VM with slam_toolbox
python3 ../scripts/lap_times.py <MyLab1203.yaml> map_lap_155926         # localise the run on your map
python3 ../scripts/clean_track.py <MyLab1203.yaml> MyLab1203_track map_lap_155926   # sim-ready copy
```
`slam_params_odom.yaml` trusts the wheel odometry more than the default. Without it the long, featureless
straight stretches during mapping and the far end appears twice.
See [`../guides/mapping.md`](../guides/mapping.md).
