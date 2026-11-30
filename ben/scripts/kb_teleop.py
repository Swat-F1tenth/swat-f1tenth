#!/usr/bin/env python3
"""Runs ON THE CAR over `ssh -t`: drive with the keyboard.

    W / S   speed up / slow down (steps of 0.25 m/s; S below 0 reverses slowly)
    A / D   steer left / right (steps of 0.08 rad)
    C       centre the steering
    SPACE   stop (speed 0, wheels straight)
    Q       quit (stops the car)

Speed and steering stay where you set them; a terminal can't see keys being released.
Publishes on /teleop, which the drive mux ranks above /drive, so it overrides any algorithm.
Safety: if the lidar sees something within 0.45 m straight ahead while going forward, it stops.
If the ssh connection drops, the script dies and its last message was always sent recently,
so the mux times out after 0.2 s and the car stops.
"""
import argparse, math, select, sys, termios, time, tty
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan

ap = argparse.ArgumentParser()
ap.add_argument('--vmax', type=float, default=1.0)
a = ap.parse_args()
STEER_MAX, STEP_V, STEP_S = 0.40, 0.25, 0.08

rclpy.init()
node = rclpy.create_node('kb_teleop')
pub = node.create_publisher(AckermannDriveStamped, '/teleop', 10)
st = {'ahead': float('inf')}

def on_scan(m):
    best = float('inf')
    for i, r in enumerate(m.ranges):
        if m.range_min < r < m.range_max:
            ang = m.angle_min + i * m.angle_increment
            x, y = r * math.cos(ang), r * math.sin(ang)
            if x > 0 and abs(y) < 0.22:
                best = min(best, x)
    st['ahead'] = best
node.create_subscription(LaserScan, '/scan', on_scan, 10)

def send(v, s):
    m = AckermannDriveStamped()
    m.header.stamp = node.get_clock().now().to_msg()
    m.drive.speed, m.drive.steering_angle = float(v), float(s)
    pub.publish(m)

fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
v = s = 0.0; last = ''
try:
    tty.setcbreak(fd)
    print(__doc__.split('\n\n')[1]); print()
    while rclpy.ok():
        if select.select([sys.stdin], [], [], 0.04)[0]:
            k = sys.stdin.read(1).lower()
            if k == 'w': v = min(a.vmax, v + STEP_V)
            elif k == 's': v = max(-0.5, v - STEP_V)
            elif k == 'a': s = min(STEER_MAX, s + STEP_S)
            elif k == 'd': s = max(-STEER_MAX, s - STEP_S)
            elif k == 'c': s = 0.0
            elif k == ' ': v, s = 0.0, 0.0
            elif k == 'q': break
        rclpy.spin_once(node, timeout_sec=0.0)
        if v > 0 and st['ahead'] < 0.45:
            v = 0.0
            print('\r\n!! lidar stop: something 0.45 m ahead', flush=True)
        send(v, s)
        line = f'\rspeed {v:+.2f} m/s   steer {s:+.2f} rad ({"left" if s > 0 else "right" if s < 0 else "straight"})   ahead {st["ahead"]:.2f} m   '
        if line != last:
            sys.stdout.write(line); sys.stdout.flush(); last = line
finally:
    for _ in range(10):
        send(0.0, 0.0); time.sleep(0.02)
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    print('\r\nstopped')
    node.destroy_node(); rclpy.shutdown()
