# Recorded runs

Zipped ros2 bags (sqlite3 `.db3` + `metadata.yaml`), small enough for git. Unzip anywhere and use
them like any bag: `ros2 bag play <folder>`, or the Mac tools in `../scripts/` (no ROS needed).

Topics in every bag: `/scan` (Hokuyo, 40 Hz), `/odom` (VESC wheel speed), `/sensors/imu/raw`
(VESC IMU, gyro in **deg/s**), `/sensors/core`, `/drive` (algorithm commands), `/teleop`, `/tf`, `/tf_static`.

## 2026-12-03 (lab layout with a pole at one end and an island hairpin at the other)
| File | What | Use it for |
|---|---|---|
| `map_lap_155926.zip` | gap_v5 at 1.0 m/s, one lap each direction, 198 s | **Building your own map** (`../scripts/slam/run_slam.sh`) |
| `v5_155026.zip` | gap_v5, v_max 5.5, 156 s, 5 clean laps (best 18.5 s) | Replaying / comparing algorithms |
| `v4_gap_155635.zip` | gap_v4, v_max 3.0, 198 s, 28 reverses | The "before" for gap_v5 |
| `*_localised_path.csv` | where the car was on `tracks/Lab1203` at every scan: `t,x,y,yaw,fit_err_m` (t in Unix seconds, x/y in map metres, yaw in rad) | Plotting lines, speed maps, lap timing |

The finished maps are already in `../tracks/Lab1203` (raw slam_toolbox) and `../tracks/Lab1203_track`
(cleaned for the simulator).

## Map it yourself
```bash
unzip map_lap_155926.zip
bash ../scripts/slam/run_slam.sh map_lap_155926 MyLab1203 0.5      # in a ROS 2 Humble VM with slam_toolbox
```
See [`../guides/mapping.md`](../guides/mapping.md).
