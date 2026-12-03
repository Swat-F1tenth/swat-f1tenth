#!/usr/bin/env python3
"""Find where an algorithm run got stuck or zig-zagged, from a ros2 bag. No ROS needed.

    python3 scripts/stuck_report.py <bagdir>

Prints every reversing (recovery) episode and every stall (commanded to move, not moving) with
what the lidar saw at that moment, plus a steering-oscillation score for the straights.
"""
import sys, os, glob, sqlite3, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_to_csv_mac import odom_msg, drive_msg
from bag_to_map import Cdr


def scan_full(buf):
    c = Cdr(buf); c.header()
    a_min = c.f32(); c.f32(); a_inc = c.f32(); c.f32(); c.f32()
    r_min = c.f32(); r_max = c.f32()
    r = np.array(c.f32_array(), dtype=float)
    a = a_min + a_inc * np.arange(len(r))
    bad = ~np.isfinite(r) | (r < r_min) | (r > r_max * 0.99)
    r[bad] = np.nan
    return a, r


def sector(a, r, lo, hi):
    m = (a >= math.radians(lo)) & (a <= math.radians(hi)) & np.isfinite(r)
    return float(np.nanmin(r[m])) if m.any() else float('nan')


bag = sys.argv[1]
con = sqlite3.connect(glob.glob(bag + '/*.db3')[0])
tid = {n: i for i, n in con.execute('select id,name from topics')}
q = lambda t: con.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid[t],)).fetchall()
dr = np.array([(t / 1e9, *drive_msg(d)) for t, d in q('/drive')])
od = np.array([(t / 1e9, *odom_msg(d)) for t, d in q('/odom')])
sc = [(t / 1e9, d) for t, d in q('/scan')]
t0 = dr[0, 0]
st = np.array([s[0] for s in sc])


def odom_v(t):
    return float(np.interp(t, od[:, 0], od[:, 1]))


def scan_at(t):
    return scan_full(sc[int(np.clip(np.searchsorted(st, t), 0, len(sc) - 1))][1])


def describe(t):
    a, r = scan_at(t)
    return (f'front(+-10) {sector(a, r, -10, 10):.2f}  front-L(10..45) {sector(a, r, 10, 45):.2f}  '
            f'front-R(-45..-10) {sector(a, r, -45, -10):.2f}  L(45..100) {sector(a, r, 45, 100):.2f}  '
            f'R(-100..-45) {sector(a, r, -100, -45):.2f}')


print(f'== {os.path.basename(bag.rstrip("/"))}: {dr[-1,0]-t0:.0f} s of commands')

# 1. recoveries: negative speed commands, grouped
rev = dr[dr[:, 1] < -0.05]
eps = []
for row in rev:
    if eps and row[0] - eps[-1][1] < 0.5:
        eps[-1][1] = row[0]
    else:
        eps.append([row[0], row[0]])
print(f'\nrecoveries (reversing): {len(eps)}')
for s, e in eps:
    before = dr[(dr[:, 0] > s - 2.0) & (dr[:, 0] < s)]
    print(f'  t={s-t0:6.1f}s  reversed {e-s:.1f}s | 2 s before: cmd speed {before[:,1].mean():.2f}, '
          f'steer mean {before[:,2].mean():+.2f} (|max| {np.abs(before[:,2]).max():.2f}), odom v at start {odom_v(s-0.8):.2f}')
    print(f'           lidar 0.8 s before: {describe(s - 0.8)}')

# 2. stalls: commanded forward > 0.3 but odom < 0.08 for > 0.5 s (excluding launch)
stall, cur = [], None
for t, v, s in dr:
    bad = v > 0.3 and abs(odom_v(t)) < 0.08 and t - t0 > 2.0
    if bad and cur is None: cur = [t, t]
    elif bad: cur[1] = t
    elif cur is not None:
        if cur[1] - cur[0] > 0.5: stall.append(cur)
        cur = None
print(f'\nstalls (told to move, not moving > 0.5 s): {len(stall)}')
for s, e in stall:
    print(f'  t={s-t0:6.1f}s for {e-s:.1f}s | {describe(s + 0.2)}')

# 2b. zero-speed holds (algorithm chose speed 0 while not reversing)
zero, cur = [], None
for t, v, s in dr:
    z = abs(v) < 0.01 and t - t0 > 2.0
    if z and cur is None: cur = [t, t]
    elif z: cur[1] = t
    elif cur is not None:
        if cur[1] - cur[0] > 0.3: zero.append(cur)
        cur = None
print(f'\nzero-speed holds > 0.3 s: {len(zero)}')
for s, e in zero[:15]:
    print(f'  t={s-t0:6.1f}s for {e-s:.1f}s | {describe(s + 0.1)}')

# 3. zig-zag: steering sign flips per second while fast
fl, secs, amp = 0, 0.0, []
for i in range(1, len(dr)):
    t, v, s = dr[i]
    if v > 1.2:
        secs += dr[i, 0] - dr[i - 1, 0]
        if np.sign(s) != np.sign(dr[i - 1, 2]) and abs(s - dr[i - 1, 2]) > 0.02:
            fl += 1
        amp.append(abs(s))
fast = dr[dr[:, 1] > 1.2]
print(f'\nzig-zag while > 1.2 m/s: {fl/secs if secs else 0:.2f} steering sign flips per s over {secs:.0f} s; '
      f'median |steer| {np.median(amp) if amp else 0:.2f} rad; at full lock {np.mean(np.abs(fast[:,2])>0.43)*100:.0f}%')
dst = np.abs(np.diff(dr[:, 2])) / np.maximum(np.diff(dr[:, 0]), 1e-3)
print(f'steering rate: median {np.median(dst):.2f} rad/s, 90th pct {np.percentile(dst, 90):.2f} rad/s')
