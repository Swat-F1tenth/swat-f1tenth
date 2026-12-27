#!/usr/bin/env python3
"""Turn a ros2 bag into the CSV fit_physics.py wants, with no ROS installed.

    python3 scripts/bag_to_csv_mac.py <bagdir-or-db3> run.csv [--drive /drive] [--odom /odom]

bag_to_csv.py needs rclpy and rosbag2_py, so it only runs inside the VM. A ros2 bag is just a
SQLite file holding CDR-serialised blobs, and the two messages we need have a fixed layout, so
we can read them straight off the Mac. Same output columns, same zero-order hold on the command.
"""
import argparse
import csv
import glob
import os
import struct
import sys
import sqlite3


class Cdr:
    """Minimal CDR reader. Primitives are aligned to their own size, measured from the start of
    the body, i.e. after the 4-byte encapsulation header."""

    def __init__(self, buf):
        self.b = buf
        self.p = 4                      # skip encapsulation header
        self.e = '<' if buf[1] & 1 else '>'

    def _align(self, n):
        pad = (self.p - 4) % n
        if pad:
            self.p += n - pad

    def _get(self, fmt, n):
        self._align(n)
        v = struct.unpack_from(self.e + fmt, self.b, self.p)[0]
        self.p += n
        return v

    def i32(self):
        return self._get('i', 4)

    def u32(self):
        return self._get('I', 4)

    def f32(self):
        return self._get('f', 4)

    def f64(self):
        return self._get('d', 8)

    def string(self):
        n = self.u32()
        s = self.b[self.p:self.p + n - 1].decode('utf-8', 'replace') if n else ''
        self.p += n
        return s

    def skip_f64(self, count):
        self._align(8)
        self.p += 8 * count

    def header(self):
        self.i32()                      # stamp.sec
        self.u32()                      # stamp.nanosec
        self.string()                   # frame_id


def drive_msg(buf):
    """-> (speed, steering_angle)"""
    c = Cdr(buf)
    c.header()
    steer = c.f32()
    c.f32()                             # steering_angle_velocity
    speed = c.f32()
    return speed, steer


def odom_msg(buf):
    """-> (linear.x, angular.z)"""
    c = Cdr(buf)
    c.header()
    c.string()                          # child_frame_id
    c.skip_f64(3 + 4 + 36)              # position, orientation, pose covariance
    vx = c.f64()
    c.skip_f64(2)                       # linear y, z
    c.f64(); c.f64()                    # angular x, y
    wz = c.f64()
    return vx, wz


def find_db3(path):
    if os.path.isfile(path):
        return path
    hits = sorted(glob.glob(os.path.join(path, '*.db3')))
    if not hits:
        sys.exit(f'no .db3 under {path}')
    return hits[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag'); ap.add_argument('out')
    ap.add_argument('--drive', default='/drive'); ap.add_argument('--odom', default='/odom')
    a = ap.parse_args()

    db = find_db3(a.bag)
    # A bag killed without a clean close leaves its tail in the -wal file; opening read-write lets
    # SQLite replay it, so we do not silently drop the end of the run.
    con = sqlite3.connect(db)
    topics = {name: tid for tid, name in con.execute('SELECT id, name FROM topics')}
    for t in (a.drive, a.odom):
        if t not in topics:
            sys.exit(f'{t} not in bag. present: {", ".join(sorted(topics))}')

    rows, cmd_v, cmd_d, t0 = [], 0.0, 0.0, None
    q = ('SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN (?,?) ORDER BY timestamp')
    for tid, stamp, data in con.execute(q, (topics[a.drive], topics[a.odom])):
        t = stamp * 1e-9
        if t0 is None:
            t0 = t
        if tid == topics[a.drive]:
            cmd_v, cmd_d = drive_msg(data)
        else:
            vx, wz = odom_msg(data)
            rows.append([t - t0, cmd_v, cmd_d, vx, wz])
    con.close()

    with open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'cmd_speed', 'cmd_steer', 'speed', 'yaw_rate'])
        w.writerows(rows)
    print(f'{len(rows)} samples -> {a.out}')
    if rows:
        print(f'{rows[-1][0]:.1f} s of data')


if __name__ == '__main__':
    main()
