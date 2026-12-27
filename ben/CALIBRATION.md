# Car calibration (Ben)

Measured on the car, not taken from config.

| What | Value | How |
|---|---|---|
| Wheelbase | 0.32 m | tape, axle centre to axle centre (Traxxas spec 0.324) |
| Width | 0.28 m | tape (Traxxas spec 0.281) |
| Steering straight | servo 0.57 | wheels off the ground, sighted along the car |
| Left limit | 0.25 is a software clamp | wheels still turned freely at 0.25, 0.20, 0.15 |
| Right limit | 0.99 is a software clamp | wheels still turned freely at 0.80, 0.90, 0.99 |
| Full-lock clearance | no rub at 0.15 or 0.99 | on the floor, front pushed down hard |
| IMU | present, `/sensors/imu/raw`, ~28 Hz | built into the VESC; raw accel is in g |

## What changes in `profiles/ben/vesc.yaml`

- `wheelbase` 0.25 to 0.324. Odometry computes yaw rate from the servo command with this
  number, so 0.25 made every reported turn about 30% too sharp.
- `servo_min` 0.25 to 0.15. Steering becomes symmetric, about +/-0.442 rad, instead of
  +0.337 left and -0.442 right. Gives roughly 6 degrees more left steering.

Servo humming at full lock with the car on the floor is normal: it hums at the old 0.25 limit
too, and stops when the car is lifted. It is the servo holding a stationary tyre against floor
friction, not a stop. Don't hold full lock while parked for long.

The team workspace on the car is `~/swat_ws` (what `.bashrc` sources, branch `swat-foxy`).
`~/f1tenth_ws` is an older copy.

The team config is never edited. `scripts/car_profile.sh bringup` passes this file in with
`vesc_config:=`, so launching the normal way still gives the shared setup.

## IMU (checked 2026-11-30)

`/sensors/imu/raw`, about 28 Hz, from the VESC's built-in IMU.

- Gyro is in **degrees per second**, not rad/s. A 90 degree hand turn to the left integrated
  to +89.6 on z. Multiply by pi/180 before using it anywhere that expects ROS units
  (slam_toolbox, robot_localization, sysid fits).
- Sign follows ROS: z positive = turning left (counter-clockwise from above).
- Accel is in g, z up: about +1.03 at rest, so the board is mounted flat.
- Gyro bias at rest is about 0.25 deg/s; subtract the first few seconds' mean.

## Wi-Fi

Power saving was turned off on 2026-11-30 (`wifi.powersave = 2`). The car answers over Wi-Fi
straight away now, even after sitting idle. USB fallback: `ssh` to `192.168.55.1`.

## Steering gain (measured 2026-11-30)

Steady circles at 1 m/s, steering command 0.30 rad, true steering angle from the IMU yaw rate
(delta = atan(L * yaw_rate / v), L = 0.324):

| Direction | Commanded | Actual | Gain |
|---|---|---|---|
| Left | +0.30 | +0.281 | 0.94 |
| Right | -0.30 | -0.274 / -0.275 | 0.91 / 0.92 |

Use **0.925**: the car steers about 7% less than commanded, almost symmetric. `gap_v4` divides
its steering command by this.

## Speed loop (measured 2026-11-30, `sysid_drive.py` segments 1-5)

- Braking to a stop: **1.8-2.6 m/s^2**, harder from higher speed (-2.65 from 2.45 m/s).
- Accelerating: **~3 m/s^2**.
- Use 2.2 m/s^2 for braking in planners; it is what `gap_v4` assumes.

## Speed calibration

`speed_to_erpm_gain` 4210 is unchanged. A hand-push 5 m tape test gave 5.05 / 4.77 / 5.23 m: the
VESC cannot measure speed reliably with the motor unpowered at walking pace, so the spread is
bigger than any correction it suggests. Next: drive at a steady speed toward a wall and compare
the lidar range change with odometry.

## Still to measure

- `speed_to_erpm_gain` via the lidar method above.
- Lateral grip limit (`gap_v4` uses a_lat = 4.0 m/s^2 without sliding so far).
