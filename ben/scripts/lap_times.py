#!/usr/bin/env python3
"""Lap times from a bag, by locating the car on a known map. No ROS needed.

    python3 scripts/lap_times.py <map.yaml> <bagdir> [<bagdir> ...] [--plot out.png]

Why: counting 360 degrees of heading does not time laps on a track with S-bends, and the
odometry's heading is wrong anyway (0.25 m wheelbase on a 0.324 m car). Localising against
the slam_toolbox map gives the real path.

How:
  1. Load the map, make a distance field (metres to the nearest wall) from its occupied cells.
  2. Global start: try every free spot (0.25 m grid) x 72 headings with the first scan, keep the
     pose whose scan points land closest to walls, refine with Gauss-Newton.
  3. Track: wheel speed + IMU yaw rate predict each step, scan matching corrects it. A match that
     disagrees with the prediction by more than the gate is rejected (keeps the prediction).
     If the fit stays bad, re-run the global search.
  4. Laps: the track's long axis comes from the path itself (PCA). A lap is the time between two
     crossings of its midline in the same direction. That works for any loop where the car goes
     out along the long axis and comes back.
Writes <bag>/localised_path.csv with columns t,x,y,yaw,fit_err_m.
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_to_map import (chamfer, sample, match, to_points, read_scans, read_odom,   # noqa: E402
                        read_imu_yaw, imu_into_odom, odom_delta)

GATE_XY, GATE_TH = 0.3, math.radians(10)   # per scan (20 Hz); tighter rejected real corrections at the pillar


def load_map(path):
    meta = {}
    for line in open(path):                           # map yaml is flat key: value lines
        if ':' in line:
            k, v = line.split(':', 1); meta[k.strip()] = v.strip()
    meta['origin'] = [float(x) for x in meta['origin'].strip('[]').split(',')]
    pgm = os.path.join(os.path.dirname(path), meta['image'])
    raw = open(pgm, 'rb').read()
    tokens, i = [], 0
    while len(tokens) < 4:                          # P5 header, comments allowed
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while raw[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        tokens.append(raw[i:j]); i = j
    w, h = int(tokens[1]), int(tokens[2])
    img = np.frombuffer(raw[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)[::-1]
    res = float(meta['resolution'])
    origin = np.array(meta['origin'][:2], dtype=float)
    return img < 50, img > 250, res, origin


def global_init(field, free, res, origin, pts):
    sub = pts[np.linspace(0, len(pts) - 1, min(120, len(pts))).astype(int)]
    fy, fx = np.nonzero(free[::5, ::5])
    cand = origin + (np.stack([fx, fy], 1) * 5 + 0.5) * res
    best = (1e9, None)
    for th in np.radians(np.arange(0, 360, 5)):
        c, s = math.cos(th), math.sin(th)
        rx = c * sub[:, 0] - s * sub[:, 1]
        ry = s * sub[:, 0] + c * sub[:, 1]
        gx = (cand[:, 0:1] + rx[None] - origin[0]) / res
        gy = (cand[:, 1:2] + ry[None] - origin[1]) / res
        score = np.minimum(sample(field, gx.ravel(), gy.ravel()).reshape(gx.shape), 0.5).mean(1)
        k = int(np.argmin(score))
        if score[k] < best[0]:
            best = (score[k], np.array([cand[k, 0], cand[k, 1], th]))
    return match(field, origin, res, pts, best[1], iters=40)


def fit_error(field, origin, res, pts, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    gx = (c * pts[:, 0] - s * pts[:, 1] + pose[0] - origin[0]) / res
    gy = (s * pts[:, 0] + c * pts[:, 1] + pose[1] - origin[1]) / res
    return float(np.median(sample(field, gx, gy)))


def localise(bag, field, free, res, origin, stride=2):
    scans = read_scans(bag, stride=stride)
    od = imu_into_odom(read_odom(bag), read_imu_yaw(bag))
    out, pose, bad, reinits, rejected = [], None, 0, 0, 0
    for i, (t, ang, r) in enumerate(scans):
        pts = to_points(ang, r)
        if len(pts) < 50:
            continue
        if pose is None:
            pose = global_init(field, free, res, origin, pts)
        else:
            d = odom_delta(od, scans[i - 1][0], t)
            c0, s0 = math.cos(pose[2]), math.sin(pose[2])
            guess = pose + np.array([c0 * d[0] - s0 * d[1], s0 * d[0] + c0 * d[1], d[2]])
            new = match(field, origin, res, pts, guess)
            dth = (new[2] - guess[2] + math.pi) % (2 * math.pi) - math.pi
            if np.hypot(*(new[:2] - guess[:2])) > GATE_XY or abs(dth) > GATE_TH:
                new = guess; rejected += 1
            pose = new
        err = fit_error(field, origin, res, pts, pose)
        bad = bad + 1 if err > 0.12 else 0
        if bad > 40:                                  # ~2 s of poor fit: lost
            pose = global_init(field, free, res, origin, pts); bad = 0; reinits += 1
        out.append((t, pose[0], pose[1], pose[2], err))
    return np.array(out), reinits, rejected


def laps(path, lap_len=None):
    """Clean lap times from midline crossings of the path's long axis, same direction only.

    A lap counts only if, between its two crossings, the car never stopped for over 1 s, the
    localiser never jumped (a re-init), and the path length is within 20% of lap_len (or of the
    median lap length if lap_len is None). Returns [(time, length)]."""
    xy = path[:, 1:3]
    t = path[:, 0]
    mu = xy.mean(0)
    u = np.linalg.svd(xy - mu, full_matrices=False)[2][0]
    p = (xy - mu) @ u
    step = np.r_[0.0, np.hypot(*np.diff(xy, axis=0).T)]
    dt = np.r_[1e-3, np.diff(t)]
    speed = step / np.maximum(dt, 1e-3)
    best = []
    for sgn in (+1, -1):
        idx = [k for k in range(1, len(p)) if (p[k - 1] < 0 <= p[k]) if sgn > 0] if sgn > 0 else \
              [k for k in range(1, len(p)) if p[k - 1] >= 0 > p[k]]
        out = []
        for a, b in zip(idx, idx[1:]):
            seg_t, seg_v, seg_step = t[a:b], speed[a:b], step[a:b]
            if seg_step.max() > 0.5:
                continue                                    # localiser jumped
            slow = seg_v < 0.15
            run, longest = 0.0, 0.0
            for k in range(1, len(seg_t)):
                run = run + (seg_t[k] - seg_t[k - 1]) if slow[k] else 0.0
                longest = max(longest, run)
            if longest > 1.0:
                continue                                    # stopped mid-lap
            out.append((t[b] - t[a], float(seg_step.sum())))
        if len(out) > len(best):
            best = out
    if not best:
        return []
    ref = lap_len or float(np.median([L for _, L in best]))
    return [(T, L) for T, L in best if abs(L - ref) < 0.2 * ref]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map'); ap.add_argument('bags', nargs='+')
    ap.add_argument('--lap-len', type=float, help='expected lap length in m (default: median of the laps found)')
    ap.add_argument('--plot', help='save the localised paths over the map to this png')
    a = ap.parse_args()
    occ, free, res, origin = load_map(a.map)
    field = chamfer(occ, res)
    results = []
    for bag in a.bags:
        path, reinits, rejected = localise(bag, field, free, res, origin)
        clean = laps(path, a.lap_len)
        lt = [T for T, _ in clean]
        name = os.path.basename(bag.rstrip('/'))
        s = (f'{name}: fit {np.median(path[:, 4])*100:.1f} cm median, re-inits {reinits}, '
             f'rejected {rejected}/{len(path)}; {len(lt)} clean laps')
        if lt:
            s += (': ' + ' '.join(f'{x:.1f}' for x in lt) + f'  (median {np.median(lt):.1f} s, best {min(lt):.1f} s,'
                  f' lap length {np.median([L for _, L in clean]):.1f} m)')
        print(s, flush=True)
        np.savetxt(os.path.join(bag, 'localised_path.csv'), path, delimiter=',',
                   header='t,x,y,yaw,fit_err_m', comments='')
        results.append((name, path))
    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 8), dpi=150)
        h, w = occ.shape
        ext = [origin[0], origin[0] + w * res, origin[1], origin[1] + h * res]
        ax.imshow(np.where(occ, 0.1, np.where(free, 1.0, 0.8)), origin='lower', extent=ext,
                  cmap='gray', vmin=0, vmax=1)
        for name, path in results:
            ax.plot(path[:, 1], path[:, 2], lw=0.8, label=name)
        ax.legend(fontsize=6, loc='best'); ax.set_aspect('equal')
        plt.tight_layout(); plt.savefig(a.plot)
        print('plot:', a.plot)


if __name__ == '__main__':
    main()
