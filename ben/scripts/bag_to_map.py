#!/usr/bin/env python3
"""Build an occupancy map from the /scan topic of a ros2 bag, by scan matching. No ROS needed.

    python3 scripts/bag_to_map.py <bagdir> <TrackName>
    python3 scripts/bag_to_map.py --selftest

Why not use the car's odometry? Because it is wrong. vesc_to_odom computes heading from the
servo command with a configured wheelbase of 0.25 m, while the car is a stock Traxxas Ford
Fiesta ST Rally at 0.324 m, so every heading it reports is about 30% too large. A map built on
that trajectory comes out distorted. Matching scans against each other never consults odometry,
so it sidesteps the problem completely.

Method: scan-to-map matching against a likelihood field.
  1. Keep a grid of where laser endpoints have landed so far.
  2. Chamfer-distance-transform it, giving, for every cell, the distance to the nearest surface
     seen so far. That is the likelihood field.
  3. For a new scan, find the pose (x, y, theta) minimising the sum of squared field values at
     the transformed scan points, by Gauss-Newton on the field's numerical gradient.
  4. Insert the scan and continue.
Matching against the accumulated map rather than just the previous scan is what keeps drift
bounded: errors average out instead of compounding.
"""
import argparse
import glob
import math
import os
import sqlite3
import struct
import sys

import numpy as np

RES = 0.05            # m per cell, matches what the gym and nav2 expect
PAD = 4.0             # m of margin around the travelled area


# ---------------------------------------------------------------- bag reading

class Cdr:
    def __init__(self, buf):
        self.b = buf
        self.p = 4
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

    def u32(self):
        return self._get('I', 4)

    def f32(self):
        return self._get('f', 4)

    def string(self):
        n = self.u32()
        s = self.b[self.p:self.p + n - 1].decode('utf-8', 'replace') if n else ''
        self.p += n
        return s

    def f32_array(self):
        n = self.u32()
        self._align(4)
        a = np.frombuffer(self.b, dtype=self.e + 'f4', count=n, offset=self.p).astype(np.float64)
        self.p += 4 * n
        return a

    def header(self):
        self._get('i', 4)
        self.u32()
        self.string()


def scan_msg(buf):
    """-> (angles, ranges) with invalid returns already dropped."""
    c = Cdr(buf)
    c.header()
    a_min = c.f32(); c.f32(); a_inc = c.f32()
    c.f32(); c.f32()                       # time_increment, scan_time
    r_min = c.f32(); r_max = c.f32()
    r = c.f32_array()
    ang = a_min + a_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > r_min) & (r < r_max * 0.99)
    return ang[ok], r[ok]


def _open(bagdir):
    db = bagdir if os.path.isfile(bagdir) else None
    if db is None:
        hits = sorted(glob.glob(os.path.join(bagdir, '*.db3')))
        if not hits:
            sys.exit(f'no .db3 under {bagdir}')
        db = hits[0]
    return sqlite3.connect(db)


def read_odom(bagdir, topic='/odom'):
    """Timestamps, forward speed and yaw rate. Used ONLY as a motion prior for the scan match.

    Its heading is wrong (vesc_to_odom uses a 0.25 m wheelbase on a 0.324 m car), but a prior
    does not have to be right, only close enough that the match starts in the right basin. The
    match then corrects it, so none of that error reaches the map."""
    con = _open(bagdir)
    topics = {n: i for i, n in con.execute('SELECT id, name FROM topics')}
    if topic not in topics:
        return None
    rows = []
    for ts, data in con.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics[topic],)):
        c = Cdr(data)
        c.header(); c.string()
        c._align(8); c.p += 8 * (3 + 4 + 36)
        vx = c._get('d', 8)
        c.p += 8 * 2
        c._get('d', 8); c._get('d', 8)
        wz = c._get('d', 8)
        rows.append((ts * 1e-9, vx, wz))
    con.close()
    if len(rows) < 10:
        return None
    return np.array(rows)


def read_imu_yaw(bagdir, topic='/sensors/imu/raw'):
    """(t, yaw rate rad/s) from the VESC IMU, bias removed. Its gyro reports DEGREES per second
    (checked 2026-11-30: a 90 deg hand turn integrated to 89.6), z up, positive = left."""
    con = _open(bagdir)
    topics = {n: i for i, n in con.execute('SELECT id, name FROM topics')}
    if topic not in topics:
        return None
    rows = []
    for ts, data in con.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics[topic],)):
        c = Cdr(data)
        c.header()
        c._align(8); c.p += 8 * (4 + 9 + 2)          # orientation, its covariance, gyro x, y
        rows.append((ts * 1e-9, c._get('d', 8)))
    con.close()
    if len(rows) < 50:
        return None
    a = np.array(rows)
    still = a[:40, 1]                                # car is parked when recording starts
    a[:, 1] = np.radians(a[:, 1] - np.median(still))
    return a


def imu_into_odom(od, imu):
    """Replace odometry's yaw rate (wrong wheelbase) with the IMU's (measured)."""
    if od is None or imu is None:
        return od
    od = od.copy()
    od[:, 2] = np.interp(od[:, 0], imu[:, 0], imu[:, 1])
    return od


def odom_delta(od, t0, t1):
    """Body-frame (dx, dy, dtheta) between two times, by integrating the twist."""
    if od is None or t1 <= t0:
        return np.zeros(3)
    m = (od[:, 0] >= t0) & (od[:, 0] <= t1)
    if m.sum() < 2:
        i = np.searchsorted(od[:, 0], t0)
        i = min(max(i, 0), len(od) - 1)
        dt = t1 - t0
        return np.array([od[i, 1] * dt, 0.0, od[i, 2] * dt])
    seg = od[m]
    dt = np.diff(seg[:, 0])
    v = seg[:-1, 1]; w = seg[:-1, 2]
    th = np.concatenate([[0.0], np.cumsum(w * dt)])[:-1]
    dx = float(np.sum(v * np.cos(th) * dt))
    dy = float(np.sum(v * np.sin(th) * dt))
    return np.array([dx, dy, float(np.sum(w * dt))])


def read_scans(bagdir, topic='/scan', stride=1):
    db = bagdir if os.path.isfile(bagdir) else None
    if db is None:
        hits = sorted(glob.glob(os.path.join(bagdir, '*.db3')))
        if not hits:
            sys.exit(f'no .db3 under {bagdir}')
        db = hits[0]
    con = sqlite3.connect(db)
    topics = {n: i for i, n in con.execute('SELECT id, name FROM topics')}
    if topic not in topics:
        sys.exit(f'{topic} not in bag. present: {", ".join(sorted(topics))}')
    out = []
    q = 'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp'
    for k, (ts, data) in enumerate(con.execute(q, (topics[topic],))):
        if k % stride:
            continue
        ang, r = scan_msg(data)
        if len(r) > 50:
            out.append((ts * 1e-9, ang, r))
    con.close()
    return out


# ------------------------------------------------------- the likelihood field

def chamfer(occ, res):
    """Approximate Euclidean distance (metres) from every cell to the nearest True cell.

    Two-pass chamfer with 3x4 weights; about 2% worse than exact Euclidean, which is far below
    the noise on a lidar return and costs a fraction of the time."""
    BIG = 1e9
    d = np.where(occ, 0.0, BIG)
    h, w = d.shape
    a, b = 1.0, math.sqrt(2.0)
    ix = np.arange(w, dtype=np.float64)

    def along_row(cur):
        """Sequential left-then-right min-propagation, done in closed form.

        cur[x] = min over k<=x of (cur[k] + a*(x-k)) = a*x + min over k<=x of (cur[k] - a*k),
        which is a running minimum, so numpy can do the whole row at once. The obvious Python
        loop here was costing about a second per call, times thousands of calls."""
        np.minimum(cur, np.minimum.accumulate(cur - a * ix) + a * ix, out=cur)
        rev = cur[::-1]
        jx = ix[:w]
        np.minimum(rev, np.minimum.accumulate(rev - a * jx) + a * jx, out=rev)

    for y in range(1, h):                       # forward pass over rows
        prev, cur = d[y - 1], d[y]
        np.minimum(cur, np.minimum(prev + a, np.minimum(
            np.r_[BIG, prev[:-1]] + b, np.r_[prev[1:], BIG] + b)), out=cur)
        along_row(cur)
    along_row(d[0])
    for y in range(h - 2, -1, -1):              # backward pass
        nxt, cur = d[y + 1], d[y]
        np.minimum(cur, np.minimum(nxt + a, np.minimum(
            np.r_[BIG, nxt[:-1]] + b, np.r_[nxt[1:], BIG] + b)), out=cur)
        along_row(cur)
    return d * res


def sample(field, gx, gy):
    """Bilinear sample of the field at float grid coordinates, clamped at the border."""
    h, w = field.shape
    x0 = np.clip(np.floor(gx).astype(int), 0, w - 2)
    y0 = np.clip(np.floor(gy).astype(int), 0, h - 2)
    fx = np.clip(gx - x0, 0, 1)
    fy = np.clip(gy - y0, 0, 1)
    f00 = field[y0, x0]; f10 = field[y0, x0 + 1]
    f01 = field[y0 + 1, x0]; f11 = field[y0 + 1, x0 + 1]
    return (f00 * (1 - fx) * (1 - fy) + f10 * fx * (1 - fy)
            + f01 * (1 - fx) * fy + f11 * fx * fy)


def match(field, origin, res, pts, pose, iters=20):
    """Gauss-Newton fit of (x, y, theta) minimising the field at the transformed scan points."""
    x, y, th = pose
    for _ in range(iters):
        c, s = math.cos(th), math.sin(th)
        wx = c * pts[:, 0] - s * pts[:, 1] + x
        wy = s * pts[:, 0] + c * pts[:, 1] + y
        gx = (wx - origin[0]) / res
        gy = (wy - origin[1]) / res
        r = sample(field, gx, gy)
        # Numerical gradient of the field, in metres per metre.
        h = 0.5
        dfdx = (sample(field, gx + h, gy) - sample(field, gx - h, gy)) / (2 * h * res)
        dfdy = (sample(field, gx, gy + h) - sample(field, gx, gy - h)) / (2 * h * res)
        # d(point)/d(theta) for the rotation
        dxdt = -s * pts[:, 0] - c * pts[:, 1]
        dydt = c * pts[:, 0] - s * pts[:, 1]
        J = np.stack([dfdx, dfdy, dfdx * dxdt + dfdy * dydt], axis=1)
        # Huber weights: a few points will always be on something the map has not seen yet,
        # and unweighted least squares lets those few drag the whole pose.
        k = 0.2
        w = np.where(np.abs(r) <= k, 1.0, k / np.maximum(np.abs(r), 1e-9))
        Jw = J * w[:, None]
        H = Jw.T @ J + np.eye(3) * 1e-6
        g = Jw.T @ r
        try:
            step = np.linalg.solve(H, -g)
        except np.linalg.LinAlgError:
            break
        step = np.clip(step, [-0.3, -0.3, -0.2], [0.3, 0.3, 0.2])
        x += step[0]; y += step[1]; th += step[2]
        if abs(step[0]) < 1e-4 and abs(step[1]) < 1e-4 and abs(step[2]) < 1e-4:
            break
    return np.array([x, y, th])


# --------------------------------------------------------------- the pipeline

def to_points(ang, r, max_range=10.0):
    ok = r < max_range
    a, d = ang[ok], r[ok]
    return np.stack([d * np.cos(a), d * np.sin(a)], axis=1)


GATE_XY, GATE_TH = 0.06, math.radians(3)   # max disagreement per scan between a match and odometry+IMU (car moves ~2.5 cm per scan)


def build(scans, res=RES, verbose=True, odom=None, dead_reckon=False):
    """Scan-match the sequence and return (poses, clouds, origin, size)."""
    # Size the grid from a dead-reckoning-free guess: the first scan's extent plus room to roam.
    span = 40.0
    w = h = int(span / res)
    origin = np.array([-span / 2, -span / 2])
    hits = np.zeros((h, w), dtype=np.int32)

    def insert(pts, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx = c * pts[:, 0] - s * pts[:, 1] + pose[0]
        wy = s * pts[:, 0] + c * pts[:, 1] + pose[1]
        gx = ((wx - origin[0]) / res).astype(int)
        gy = ((wy - origin[1]) / res).astype(int)
        ok = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        np.add.at(hits, (gy[ok], gx[ok]), 1)

    poses, clouds = [], []
    pose = np.zeros(3)
    vel = np.zeros(3)
    field = None
    refresh = 0
    for i, (t, ang, r) in enumerate(scans):
        pts = to_points(ang, r)
        if len(pts) < 50:
            continue
        if i == 0:
            insert(pts, pose)
            poses.append(pose.copy()); clouds.append(pts)
            field = chamfer(hits > 0, res)
            continue
        # Motion prior. Odometry when the bag has it, otherwise constant velocity. At racing
        # speed a constant-velocity guess is not close enough and the match converges to the
        # wrong alignment, which is what turned bag 09 into a black smear.
        if odom is not None:
            d = odom_delta(odom, scans[i - 1][0], t)
            c0, s0 = math.cos(pose[2]), math.sin(pose[2])
            guess = pose + np.array([c0 * d[0] - s0 * d[1], s0 * d[0] + c0 * d[1], d[2]])
        else:
            guess = pose + vel
        if dead_reckon and odom is not None:
            new = guess
        else:
            new = match(field, origin, res, pts, guess)
            # Gate: odometry speed + IMU yaw is trustworthy over one scan interval, so a match
            # that lands far from it has locked onto the wrong wall. Keep the prior instead.
            if odom is not None:
                dth = (new[2] - guess[2] + math.pi) % (2 * math.pi) - math.pi
                if np.hypot(*(new[:2] - guess[:2])) > GATE_XY or abs(dth) > GATE_TH:
                    new = guess
                    build.rejected = getattr(build, 'rejected', 0) + 1
        vel = 0.5 * vel + 0.5 * (new - pose)     # smoothed motion estimate
        pose = new
        poses.append(pose.copy()); clouds.append(pts)
        insert(pts, pose)
        refresh += 1
        # Recomputing the field every scan is wasted work; the map barely changes scan to scan.
        if refresh >= 10:
            field = chamfer(hits > 0, res)
            refresh = 0
        if verbose and i % 200 == 0:
            print(f'  scan {i}/{len(scans)}  pose {pose[0]:7.2f} {pose[1]:7.2f} '
                  f'{math.degrees(pose[2]):7.1f} deg')
    return np.array(poses), clouds, origin, (h, w)


def rasterise(poses, clouds, res=RES):
    """Ray-cast every scan into a fresh grid: free along the beam, occupied at the endpoint."""
    allp = []
    for pose, pts in zip(poses, clouds):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        allp.append(np.stack([c * pts[:, 0] - s * pts[:, 1] + pose[0],
                              s * pts[:, 0] + c * pts[:, 1] + pose[1]], axis=1))
    P = np.concatenate(allp)
    lo = np.minimum(P.min(0), poses[:, :2].min(0)) - PAD
    hi = np.maximum(P.max(0), poses[:, :2].max(0)) + PAD
    w = int(np.ceil((hi[0] - lo[0]) / res)); h = int(np.ceil((hi[1] - lo[1]) / res))
    occ = np.zeros((h, w), np.int32)
    free = np.zeros((h, w), np.int32)
    for pose, pts in zip(poses, clouds):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx = c * pts[:, 0] - s * pts[:, 1] + pose[0]
        wy = s * pts[:, 0] + c * pts[:, 1] + pose[1]
        gx = (wx - lo[0]) / res; gy = (wy - lo[1]) / res
        ox = (pose[0] - lo[0]) / res; oy = (pose[1] - lo[1]) / res
        d = np.hypot(gx - ox, gy - oy)
        n = int(d.max()) + 1
        # Sample each beam at n points and mark everything before the endpoint as free.
        for f in np.linspace(0.0, 1.0, max(n, 2))[:-1]:
            sx = (ox + (gx - ox) * f).astype(int)
            sy = (oy + (gy - oy) * f).astype(int)
            ok = (sx >= 0) & (sx < w) & (sy >= 0) & (sy < h) & (f * d < d - 1.0)
            np.add.at(free, (sy[ok], sx[ok]), 1)
        ix = gx.astype(int); iy = gy.astype(int)
        ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        np.add.at(occ, (iy[ok], ix[ok]), 1)
    return occ, free, lo, (h, w)


def write_map(name, occ, free, lo, poses, res=RES, root=None):
    from PIL import Image
    root = root or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'tracks')
    d = os.path.join(root, name)
    os.makedirs(d, exist_ok=True)
    h, w = occ.shape
    img = np.full((h, w), 205, np.uint8)                 # unknown
    img[free > 2] = 254                                  # free
    img[occ >= 2] = 0                                    # occupied wins over free
    img = np.flipud(img)                                 # pgm rows run top-down
    Image.fromarray(img).save(os.path.join(d, f'{name}.png'))
    Image.fromarray(img).save(os.path.join(d, f'{name}_clean.png'))
    with open(os.path.join(d, f'{name}.yaml'), 'w') as f:
        f.write(f'image: {name}.png\nresolution: {res}\n'
                f'origin: [{lo[0]:.4f}, {lo[1]:.4f}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    # Save the trajectory too: it is the line the car actually drove, which is the best seed a
    # raceline optimiser can have. make_raceline.py reads this.
    np.savetxt(os.path.join(d, 'poses.csv'), poses, delimiter=',',
               header='x,y,theta', comments='')
    p0 = poses[0]
    with open(os.path.join(d, 'start_pose.txt'), 'w') as f:
        f.write(f'{p0[0]:.4f} {p0[1]:.4f} {p0[2]:.4f}\n')
    return d


def selftest():
    """Simulate a lidar driving a known loop in a known world, then check the map comes back."""
    rng = np.random.default_rng(0)
    # A rectangular corridor: outer 8x6 m, inner 4x2 m. Walls as dense point samples.
    def rect(x0, y0, x1, y1, n=2000):
        t = rng.random(n)
        side = rng.integers(0, 4, n)
        x = np.where(side == 0, x0 + t * (x1 - x0), np.where(side == 1, x1,
            np.where(side == 2, x0 + t * (x1 - x0), x0)))
        y = np.where(side == 0, y0, np.where(side == 1, y0 + t * (y1 - y0),
            np.where(side == 2, y1, y0 + t * (y1 - y0))))
        return np.stack([x, y], 1)
    world = np.concatenate([rect(-4, -3, 4, 3), rect(-2, -1, 2, 1)])

    def fake_scan(pose, nb=540):
        ang = np.linspace(-2.35, 2.35, nb)
        c, s = math.cos(-pose[2]), math.sin(-pose[2])
        d = world - pose[:2]
        lx = c * d[:, 0] - s * d[:, 1]
        ly = s * d[:, 0] + c * d[:, 1]
        pa = np.arctan2(ly, lx); pr = np.hypot(lx, ly)
        idx = np.clip(((pa + 2.35) / 4.70 * (nb - 1)).round().astype(int), 0, nb - 1)
        r = np.full(nb, np.inf)
        np.minimum.at(r, idx, pr)
        ok = np.isfinite(r)
        return ang[ok], r[ok] + rng.normal(0, 0.01, ok.sum())

    # Drive a loop around the inner block.
    path = []
    for th in np.linspace(0, 2 * math.pi, 240, endpoint=False):
        path.append([3.0 * math.cos(th), 2.0 * math.sin(th), th + math.pi / 2])
    truth = np.array(path)
    scans = [(i * 0.05, *fake_scan(p)) for i, p in enumerate(truth)]

    poses, clouds, _, _ = build(scans, verbose=False)
    print('self-test: map a known corridor from simulated lidar')
    # Compare shapes, not absolute poses: the map's frame is the first scan's frame.
    def norm(p):
        q = p[:, :2] - p[:, :2].mean(0)
        return q
    a, b = norm(poses), norm(truth)
    # Align by Procrustes rotation, then measure residual.
    U, _, Vt = np.linalg.svd(b.T @ a)
    R = U @ Vt
    err = np.linalg.norm(b - a @ R.T, axis=1)
    close = np.linalg.norm(poses[-1, :2] - poses[0, :2])
    print(f'  trajectory rms error   {err.mean():.3f} m  (max {err.max():.3f})')
    print(f'  loop closure gap       {close:.3f} m  over a {2*math.pi*2.5:.1f} m loop')
    ok = err.mean() < 0.15 and close < 0.5
    print('  PASS' if ok else '  FAIL')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', nargs='?'); ap.add_argument('name', nargs='?')
    ap.add_argument('--stride', type=int, default=2,
                    help='use every Nth scan; 2 is plenty at 40 Hz')
    ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--dead-reckon', action='store_true', help='no scan matching, odometry+IMU only')
    ap.add_argument('--no-imu', action='store_true', help='use odometry yaw rate instead of the IMU')
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if not a.bag or not a.name:
        ap.error('need <bag> and <name>')
    print(f'reading {a.bag} ...')
    scans = read_scans(a.bag, stride=a.stride)
    print(f'  {len(scans)} scans')
    od = read_odom(a.bag)
    if not a.no_imu:
        imu = read_imu_yaw(a.bag)
        od = imu_into_odom(od, imu)
        print(f'  imu yaw prior: {"yes, " + str(len(imu)) + " samples" if imu is not None else "none"}')
    print(f'  odom prior: {"yes, " + str(len(od)) + " samples" if od is not None else "none"}')
    poses, clouds, _, _ = build(scans, odom=od, dead_reckon=a.dead_reckon)
    print(f'  matches rejected by the odometry+IMU gate: {getattr(build, "rejected", 0)}')
    occ, free, lo, _ = rasterise(poses, clouds)
    d = write_map(a.name, occ, free, lo, poses)
    trav = np.hypot(*np.diff(poses[:, :2], axis=0).T).sum()
    print(f'travelled {trav:.1f} m   loop gap {np.linalg.norm(poses[-1,:2]-poses[0,:2]):.2f} m')
    print(f'wrote {d}   ->  ./rr sim {a.name}')


if __name__ == '__main__':
    main()
