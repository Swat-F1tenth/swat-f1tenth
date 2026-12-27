#!/usr/bin/env python3
"""Runs ON THE CAR, fed by scripts/drive_page/server.py over ssh stdin.

Reads lines "speed steer" and publishes them on /teleop (the mux ranks it above /drive).
Deadman: if no line arrives for 0.25 s, or stdin closes (ssh dropped), it sends zero.
Lidar stop: going forward with something within 0.45 m in the car's path -> speed 0.
Prints "ahead <m>" lines back so the page can show it.
"""
import math, os, select, sys, time
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node('teleop_rx')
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

v = s = 0.0; last_rx = 0.0; last_tx = 0.0; buf = b''
fd = sys.stdin.fileno()
try:
    while rclpy.ok():
        if select.select([fd], [], [], 0.02)[0]:
            chunk = os.read(fd, 4096)
            if not chunk:
                break                      # ssh closed
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                try:
                    v, s = (float(x) for x in line.split())
                    v = max(-0.6, min(2.0, v)); s = max(-0.40, min(0.40, s))
                    last_rx = time.time()
                except ValueError:
                    pass
        rclpy.spin_once(node, timeout_sec=0.0)
        if time.time() - last_rx > 0.25:
            v, s = 0.0, 0.0
        if v > 0 and st['ahead'] < 0.45:
            v = 0.0
        send(v, s)
        if time.time() - last_tx > 0.2:
            print(f'ahead {st["ahead"]:.2f}', flush=True); last_tx = time.time()
finally:
    for _ in range(10):
        send(0.0, 0.0); time.sleep(0.02)
    node.destroy_node(); rclpy.shutdown()
