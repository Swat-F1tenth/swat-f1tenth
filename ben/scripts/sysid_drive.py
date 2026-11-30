#!/usr/bin/env python3
"""Runs ON THE CAR: short scripted drives so the car's physics can be fitted from the recording.

THIS MOVES THE CAR. Each segment is one straight run of at most ~11 m on a 15 m straight, ending
at a wall or a big box straight ahead. Lift the car back to the start between segments.

Safety: the lidar watches a corridor 0.6 m wide straight ahead. If anything in it is closer than the
braking distance at the current speed plus a margin, or a side wall comes within
0.22 m of the car, it stops and exits. If the lidar goes
silent for 0.5 s it stops. Ctrl-C stops. `rr car-stop` still works from the Mac.

    # terminal 1, on the car (record everything the fit needs)
    ros2 bag record -o sysid /drive /odom /scan /sensors/core /sensors/imu/raw
    # terminal 2, on the car, one segment at a time
    python3 sysid_drive.py --confirm --seg 1

Segments 1-3 are big speed steps (they saturate the loop: real accel and braking limits).
Segments 4-5 are small steps (the loop gain near the setpoint, which matters for corner entry).
Every segment drives straight at the end wall, so the lidar range to that wall is a true distance
to check speed_to_erpm_gain against. Segments 6 (left) and 7 (right) are steady circles, ~3.5 m across at most.
"""
import argparse
import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan

STEER_LIMIT = 0.40          # rad, inside Ben's calibrated +/-0.442
BRAKE_DECEL = 2.0           # m/s^2, deliberately pessimistic
MARGIN = 0.8                # m kept clear of the wall on top of braking distance
HALF_CORRIDOR = 0.30        # m: car half-width 0.14 + 0.16 clearance each side
CIRCLE_MIN = 0.6            # m: while circling, stop if anything is this close in front
SIDE_MIN = 0.22             # m: stop if a side wall is this close beside the car

# (speed m/s, steer rad, seconds, label)
SEGMENTS = {
    1: [(1.0, 0.0, 3.0, 'step to 1.0'), (0.0, 0.0, 2.5, 'step to 0')],
    2: [(2.0, 0.0, 2.5, 'step to 2.0'), (0.0, 0.0, 2.5, 'step to 0')],
    3: [(2.5, 0.0, 2.0, 'step to 2.5'), (0.0, 0.0, 2.5, 'step to 0')],
    4: [(1.0, 0.0, 2.0, 'hold 1.0'), (1.5, 0.0, 1.5, 'small step to 1.5'),
        (1.0, 0.0, 1.5, 'small step to 1.0'), (1.5, 0.0, 1.5, 'small step to 1.5'),
        (0.0, 0.0, 2.5, 'stop')],
    5: [(1.5, 0.0, 1.5, 'hold 1.5'), (2.0, 0.0, 1.5, 'small step to 2.0'),
        (1.5, 0.0, 1.5, 'small step to 1.5'), (0.0, 0.0, 2.5, 'stop')],
    6: [(1.0, 0.30, 6.0, 'circle left 0.30'), (1.0, 0.20, 6.0, 'circle left 0.20'),
        (0.0, 0.0, 2.5, 'stop')],
    7: [(1.0, -0.30, 6.0, 'circle right 0.30'), (1.0, -0.20, 6.0, 'circle right 0.20'),
        (0.0, 0.0, 2.5, 'stop')],
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--confirm', action='store_true', help='required: this moves the car')
    ap.add_argument('--seg', type=int, required=True, choices=sorted(SEGMENTS))
    ap.add_argument('--topic', default='/drive')
    a = ap.parse_args()
    if not a.confirm:
        raise SystemExit('refusing to move the car without --confirm')

    rclpy.init()
    node = rclpy.create_node('sysid_drive')
    pub = node.create_publisher(AckermannDriveStamped, a.topic, 10)
    st = {'front': None, 'side': float('inf'), 't': 0.0}

    def on_scan(m):
        # Nearest point inside the car's own path ahead (|y| < HALF_CORRIDOR), and nearest side wall.
        ahead, side = float('inf'), float('inf')
        for i, r in enumerate(m.ranges):
            if not (m.range_min < r < m.range_max):
                continue
            ang = m.angle_min + i * m.angle_increment
            x, y = r * math.cos(ang), r * math.sin(ang)
            if x > 0 and abs(y) < HALF_CORRIDOR:
                ahead = min(ahead, x)
            if -0.3 < x < 1.0:
                side = min(side, abs(y))
        st['front'], st['side'], st['t'] = ahead, side, time.time()

    node.create_subscription(LaserScan, '/scan', on_scan, 10)

    def send(speed, steer):
        m = AckermannDriveStamped()
        m.header.stamp = node.get_clock().now().to_msg()
        m.drive.speed = float(speed)
        m.drive.steering_angle = float(max(-STEER_LIMIT, min(STEER_LIMIT, steer)))
        pub.publish(m)

    log = node.get_logger().info
    t0 = time.time()
    while st['front'] is None and time.time() - t0 < 3:
        rclpy.spin_once(node, timeout_sec=0.05)
    if st['front'] is None:
        raise SystemExit('no /scan: start the drivers first')
    log(f'segment {a.seg}: clear path ahead {st["front"]:.2f} m, side clearance {st["side"]:.2f} m')
    if a.seg < 6 and st['front'] < 9.0:
        log('WARNING: less than 9 m clear ahead; the lidar stop may end this early')

    reason = 'done'
    try:
        send(0.0, 0.0)
        for _ in range(40):
            rclpy.spin_once(node, timeout_sec=0.05)
        for speed, steer, secs, label in SEGMENTS[a.seg]:
            log(f'{label}: speed {speed:.1f} steer {steer:+.2f} for {secs:.1f}s')
            end = time.time() + secs
            while time.time() < end and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.02)
                if time.time() - st['t'] > 0.5:
                    reason = 'lidar went silent'
                    raise KeyboardInterrupt
                need = speed * speed / (2 * BRAKE_DECEL) + MARGIN
                if speed > 0 and steer == 0.0 and st['front'] < need:
                    reason = f'obstacle in path {st["front"]:.2f} m ahead (need {need:.2f})'
                    raise KeyboardInterrupt
                if speed > 0 and steer != 0.0 and st['front'] < CIRCLE_MIN:
                    reason = f'obstacle {st["front"]:.2f} m ahead while circling'
                    raise KeyboardInterrupt
                if speed > 0 and st['side'] < SIDE_MIN:
                    reason = f'side wall only {st["side"]:.2f} m away'
                    raise KeyboardInterrupt
                send(speed, steer)
    except KeyboardInterrupt:
        if reason == 'done':
            reason = 'Ctrl-C'
    finally:
        for _ in range(20):                       # make sure the last thing it hears is "stop"
            send(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.05)
        log(f'stopped: {reason}; path ahead now {st["front"]:.2f} m, side clearance {st["side"]:.2f} m')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
