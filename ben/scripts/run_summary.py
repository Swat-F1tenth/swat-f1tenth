#!/usr/bin/env python3
"""Summarise an algorithm run from a ros2 bag, no ROS needed.   python3 scripts/run_summary.py <bagdir>"""
import sys, os, glob, sqlite3, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_to_csv_mac import Cdr, odom_msg, drive_msg
from bag_to_map import scan_msg

bag = sys.argv[1]
con = sqlite3.connect(glob.glob(bag + '/*.db3')[0])
tid = {n: i for i, n in con.execute('select id,name from topics')}
q = lambda t: con.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid[t],)).fetchall()
def imu_z(b):
    c = Cdr(b); c.header(); c.skip_f64(4); c.skip_f64(9); c.f64(); c.f64(); return c.f64()
dr = [(t/1e9, *drive_msg(d)) for t, d in q('/drive')]
od = [(t/1e9, *odom_msg(d)) for t, d in q('/odom')]
im = [(t/1e9, imu_z(d)) for t, d in q('/sensors/imu/raw')]
print(f'bag {os.path.basename(bag)}: {od[-1][0]-od[0][0]:.0f} s, drive msgs {len(dr)}')
if not dr: sys.exit('no algorithm commands in this bag')
t0, t1 = dr[0][0], dr[-1][0]
o = [x for x in od if t0 <= x[0] <= t1]
dist = sum(abs(a[1]) * (b[0]-a[0]) for a, b in zip(o, o[1:]))
sp = np.array([x[1] for x in o])
pre = [z for t, z in im if t < t0]
bias = np.median(pre[:200]) if pre else 0.0
yaw = 0.0; head = []
for (a, za), (b, _) in zip(im, im[1:]):
    if t0 <= a <= t1:
        yaw += math.radians(za - bias) * (b - a); head.append((a - t0, math.degrees(yaw)))
print(f'algorithm drove {t1-t0:.0f} s, {dist:.1f} m, mean moving speed {sp[sp>0.2].mean():.2f}, max {sp.max():.2f} m/s, '
      f'heading change {math.degrees(yaw):+.0f} deg (~{abs(math.degrees(yaw))/360:.1f} laps)')
cmd = np.array([x[1] for x in dr]); st = np.array([x[2] for x in dr])
print(f'commanded speed median {np.median(cmd):.2f}, max {cmd.max():.2f}; steering at limit {np.mean(np.abs(st)>0.43)*100:.0f}% of the time')
mins = []
for t, d in q('/scan'):
    if t0 <= t/1e9 <= t1:
        a, r = scan_msg(d); ok = (r > 0.05) & (r < 30) & (np.abs(a) < math.radians(100))
        if ok.any(): mins.append((t/1e9 - t0, r[ok].min()))
m = np.array(mins)
print(f'closest wall {m[:,1].min():.2f} m at t={m[m[:,1].argmin(),0]:.0f} s; under 0.20 m for {np.mean(m[:,1]<0.2)*100:.1f}% of scans')
# stalls: stretches where the car was commanded to move but sat still
slow = [(x[0]-t0) for x in o if abs(x[1]) < 0.1]
print(f'stopped {np.mean(np.abs(sp)<0.1)*100:.0f}% of the run' + (f', first stop at t={slow[0]:.0f} s, last at t={slow[-1]:.0f} s' if slow else ''))
# lap times from heading: each full 360 deg of turning
laps, base = [], 0.0
for t, h in head:
    if abs(h - base) >= 360:
        laps.append(t); base += 360 * np.sign(h - base)
if laps:
    print('lap times (s):', ' '.join(f'{b-a:.1f}' for a, b in zip([0] + laps, laps)))
