"""Faithful port of the team's follow_the_gap_v2.py (Swat-F1tenth, branch follow-the-gap-pure-pursuit).

Same algorithm, wrapped in RacerNode so it runs in our sim and every constant is a live ROS param.
Run:  rr run gap_v2
"""
import numpy as np

from racer_algos._base import RacerNode, spin, deg


class GapV2(RacerNode):
    def __init__(self):
        super().__init__('gap_v2',
                         car_width=0.33,
                         safety_margin=0.45,
                         disparity_threshold=0.35,
                         max_lidar_dist=4.0,
                         fov_deg=70.0,
                         smoothing_alpha=0.60,
                         deadband_deg=2.0,
                         sticky_deg=20.0,
                         sticky_release=1.0,
                         speed_straight=1.5,
                         speed_corner=1.0,
                         straight_deg=10.0,
                         max_speed=2.0)
        self.prev_steering = 0.0
        self.prev_target = None

    def on_scan(self, ranges, angles, scan):
        fov = deg(self.p('fov_deg'))
        sel = np.abs(angles) <= fov
        if not sel.any():
            return None
        r = np.clip(np.nan_to_num(ranges[sel], nan=0.0, posinf=self.p('max_lidar_dist'), neginf=0.0),
                    0.0, self.p('max_lidar_dist'))
        a = angles[sel]
        inc = float(scan.angle_increment)

        # Disparity extension: grow the nearer side of every range jump by half a car width
        # plus margin. Edges are read from an untouched copy, which is the cascade fix.
        r_safe = self.p('car_width') / 2.0 + self.p('safety_margin')
        raw = r.copy()
        n = len(r)
        for i in range(n - 1):
            d1, d2 = raw[i], raw[i + 1]
            if abs(d1 - d2) <= self.p('disparity_threshold'):
                continue
            r_close = min(d1, d2)
            if r_close <= 0.1:
                continue
            cover = int(np.ceil(np.arctan2(r_safe, r_close) / inc))
            if d1 < d2:
                e = min(n, i + 1 + cover)
                r[i + 1:e] = np.minimum(r[i + 1:e], r_close)
            else:
                s = max(0, (i + 1) - cover)
                r[s:i + 1] = np.minimum(r[s:i + 1], r_close)

        # Target = middle of the deepest region, with a sticky hold at forks.
        max_val = float(r.max())
        if max_val <= 0.1:
            return None
        search = r
        if self.prev_target is not None:
            near = np.abs(a - self.prev_target) < deg(self.p('sticky_deg'))
            if near.any() and max_val - r[near].max() < self.p('sticky_release'):
                search = np.where(near, r, -1.0)
                max_val = float(search.max())
        idx = np.where(search >= max_val - 0.15)[0]
        groups = np.split(idx, np.where(np.diff(idx) != 1)[0] + 1)
        best = max(groups, key=len)
        target = float(a[best[len(best) // 2]])
        self.prev_target = target

        if abs(target) < deg(self.p('deadband_deg')):
            target = 0.0
        alpha = self.p('smoothing_alpha')
        steer = alpha * target + (1.0 - alpha) * self.prev_steering
        self.prev_steering = steer

        speed = self.p('speed_straight') if abs(target) < deg(self.p('straight_deg')) else self.p('speed_corner')
        return speed, steer


def main():
    spin(GapV2)


if __name__ == '__main__':
    main()
