#!/usr/bin/env python3
"""Turn a SLAM map into a clean, closed, sim-ready track. No ROS needed.

    python3 scripts/clean_track.py <map.yaml> <OutName> <bag> [<bag> ...] [--reach 1.6]

Each bag must already have localised_path.csv on this map (scripts/lap_times.py writes it).
Steps:
  1. Driveable = free cells within --reach metres of where the car actually drove
     (cuts off the lidar starbursts through doorways and under tables).
  2. Wall blobs smaller than --speck cells inside the track are sensor noise (feet, cables)
     and are removed; real obstacles like the pole are kept.
  3. Flood-fill from the driven path with walls thickened by --seal cells, so the fill cannot
     leak between the doubled lines of a smeared wall, then grow back to the wall edge.
  4. Smooth the edges (open then close), keep the single connected region the car drove in.
  5. Everything else becomes wall, so the sim gets a closed track with no unknown cells.
Writes tracks/<OutName>/<OutName>.pgm/.yaml and preview.png.
"""
import argparse, os
import numpy as np
from collections import deque


# ---- small numpy-only morphology (no scipy on the Mac)
def shift_or(m, offsets):
    H, W = m.shape; out = np.zeros_like(m)
    for dy, dx in offsets:
        out[max(dy, 0):H + min(dy, 0), max(dx, 0):W + min(dx, 0)] |= m[max(-dy, 0):H + min(-dy, 0), max(-dx, 0):W + min(-dx, 0)]
    return out


SQ = [(dy, dx) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]
dilate = lambda m: shift_or(m, SQ)
erode = lambda m: ~shift_or(~m, SQ)


def disk_dilate(m, r):
    offs = [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dy * dy + dx * dx <= r * r]
    return shift_or(m, offs)


def components(m):
    """8-connected labels of a boolean grid: (labels, sizes) with sizes[0] = 0."""
    lab = np.zeros(m.shape, np.int32); sizes = [0]; H, W = m.shape
    for r0, c0 in zip(*np.nonzero(m)):
        if lab[r0, c0]: continue
        k = len(sizes); lab[r0, c0] = k; q = deque([(r0, c0)]); n = 0
        while q:
            r, c = q.popleft(); n += 1
            for dr, dc in SQ:
                rr, cc = r + dr, c + dc
                if 0 <= rr < H and 0 <= cc < W and m[rr, cc] and not lab[rr, cc]:
                    lab[rr, cc] = k; q.append((rr, cc))
        sizes.append(n)
    return lab, np.array(sizes)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read_pgm(p):
    d = open(p, 'rb').read(); parts = d.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(parts[4][-w * h:], np.uint8).reshape(h, w).copy()


def write_pgm(p, img):
    with open(p, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0])); f.write(img.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map'); ap.add_argument('name'); ap.add_argument('bags', nargs='+')
    ap.add_argument('--reach', type=float, default=1.6, help='m from the driven paths kept as track')
    ap.add_argument('--speck', type=int, default=6, help='wall blobs up to this many cells are removed')
    ap.add_argument('--seal', type=int, default=3, help='cells walls are thickened by while flood-filling')
    ap.add_argument('--max-fit', type=float, default=0.06, help='ignore poses localised worse than this (m)')
    a = ap.parse_args()
    meta = {}
    for line in open(a.map):                            # map yaml is flat key: value lines
        if ':' in line:
            k, v = line.split(':', 1); meta[k.strip()] = v.strip()
    meta['resolution'] = float(meta['resolution'])
    meta['origin'] = [float(x) for x in meta['origin'].strip('[]').split(',')]
    img = read_pgm(os.path.join(os.path.dirname(a.map), meta['image']))
    res = meta['resolution']; ox, oy = meta['origin'][:2]
    H, W = img.shape
    free, wall = img > 250, img < 50

    drove = np.zeros_like(free)
    for b in a.bags:
        P = np.loadtxt(os.path.join(b, 'localised_path.csv'), delimiter=',', skiprows=1)
        P = P[P[:, 4] < a.max_fit]
        c = ((P[:, 1] - ox) / res).astype(int); r = (H - 1 - (P[:, 2] - oy) / res).astype(int)
        k = (c >= 0) & (c < W) & (r >= 0) & (r < H)
        drove[r[k], c[k]] = True
    near = disk_dilate(drove, int(round(a.reach / res)))

    lab, sizes = components(wall)
    speck = (sizes[lab] <= a.speck) & wall & near
    solid = wall & ~speck
    # flood from where the car drove, with walls thickened so it cannot leak through the gaps
    # in smeared (doubled) walls; then grow back out to the real wall edge
    thick = solid
    for _ in range(a.seal):
        thick = dilate(thick)
    open_ = (free | speck) & near & ~thick
    lab, sizes = components(open_)
    hit = np.bincount(lab[drove & open_], minlength=len(sizes)); hit[0] = 0
    track = lab == hit.argmax()
    for _ in range(a.seal):
        track = dilate(track) & (free | speck) & ~solid
    track = dilate(erode(track))                         # open: drop 1-cell slivers
    track = erode(dilate(track)) & ~solid                # close: fill 1-cell nicks
    lab, sizes = components(track)
    hit = np.bincount(lab[drove & track], minlength=len(sizes)); hit[0] = 0
    track = lab == hit.argmax()
    out = np.where(track, 254, 0).astype(np.uint8)

    d = os.path.join(ROOT, 'tracks', a.name); os.makedirs(d, exist_ok=True)
    write_pgm(os.path.join(d, a.name + '.pgm'), out)
    with open(os.path.join(d, a.name + '.yaml'), 'w') as f:
        f.write(f'image: {a.name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{ox}, {oy}, 0]\n'
                f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    rows, cols = np.where(track)
    from PIL import Image
    Image.fromarray(out[max(rows.min() - 20, 0):rows.max() + 20, max(cols.min() - 20, 0):cols.max() + 20]
                    ).save(os.path.join(d, 'preview.png'))
    print(f'{a.name}: {track.sum() * res * res:.1f} m^2 of track, {int(speck.sum())} speck cells removed -> {d}')


if __name__ == '__main__':
    main()
