# System identification

Measures what the sim and the planners need: acceleration, braking, steering gain.

## Speed steps (needs a 15 m straight or a long hallway, >= 1.5 m wide)
1. Drivers up (`./scripts/car_profile.sh bringup`), steering centred (`./scripts/servo.sh 0.57`).
2. Copy `scripts/sysid_drive.py` to the car. Record:
   ```bash
   ros2 bag record -o sysid /drive /odom /scan /sensors/core /sensors/imu/raw
   ```
3. One segment at a time, lifting the car back to the start between them:
   ```bash
   python3 sysid_drive.py --confirm --seg 1    # then 2, 3, 4, 5
   ```
   | Seg | Does | Distance |
   |---|---|---|
   | 1 | 0 -> 1.0 m/s -> stop | ~4 m |
   | 2 | 0 -> 2.0 -> stop | ~7 m |
   | 3 | 0 -> 2.5 -> stop | ~8 m |
   | 4 | 1.0 <-> 1.5 small steps | ~9 m |
   | 5 | 1.5 <-> 2.0 small steps | ~9 m |
   Safety: stops if anything enters a 0.6 m wide corridor ahead within braking distance, or a
   wall comes within 0.22 m of the side, or the lidar goes silent.

## Circles (steering gain; ~4 x 4 m open floor)
`--seg 6` circles left, `--seg 7` circles right, at 1 m/s with steering 0.30 then 0.20. Put the
car 0.5 m from the edge on the side it will NOT turn toward. In a smaller room the 0.30 circle
alone is enough. Steering gain = atan(0.324 * IMU yaw rate / speed) / commanded.

## IMU check (2 min, by hand)
Record `/sensors/imu/raw`, keep still 3 s, turn the car 90 deg left by hand. Integrated z should be
+90 (it reads deg/s). Done 2026-11-30: +89.6.

Results are in `../CALIBRATION.md`.
