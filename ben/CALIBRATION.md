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

## Still to measure

- `speed_to_erpm_gain` (4210): 5 m tape test, compare odom distance.
- Steering gain (-0.95 servo per rad): the IMU gives true yaw rate, so the sysid run measures it.
- IMU gyro units and sign: turn the car 90 degrees by hand while recording.
- Car Wi-Fi power saving is on (`wifi.powersave = 3`), which makes the car unreachable over
  Wi-Fi until it sends traffic. Fix needs sudo, see the notes.
