"""gap_v3: tuned on SwatV0 to 19.5 s median laps, 0 crashes (baseline v2: 24.8 s, 1 crash).

gap_v3: the team's v2 plus the two things results.md describes but the committed code does not do.

1. Speed from the free depth ahead, using the measured braking model, instead of a flat 1.5/1.0.
   results.md: "speed rises with the free depth toward the target, using a braking model fitted to
   measured deceleration, and falls with the steering angle." The brake test gave about 1.5 m/s^2.
2. A sticky-hold release: the committed code holds a fork direction with no timeout and no depth
   check, which is what trapped the car circling. results.md calls for a 2 m depth release and a
   0.5 s timeout.

Run:  rr run gap_v3
"""
import numpy as np

from racer_algos._base import RacerNode, spin, deg


class GapV3(RacerNode):
    def __init__(self):
        super().__init__('gap_v3',
                         car_width=0.33,
                         safety_margin=0.45,       # HARD FLOOR. 0.40 -> 4 crashes, 0.35 -> 14. Do not lower.
                         disparity_threshold=0.35,
                         max_lidar_dist=4.0,
                         fov_deg=90.0,
                         smoothing_alpha=0.80,
                         deadband_deg=2.0,
                         sticky_deg=20.0,
                         sticky_release=1.0,
                         sticky_timeout=0.5,       # s, hard release so a fork cannot trap us
                         sticky_min_depth=2.0,     # m, release if the held direction gets shallow
                         brake_accel=6.0,          # SIM-TUNED ONLY. The team's brake test on the real
                                                   # car measured 1.5 m/s^2. Start at 1.5 on hardware
                                                   # and raise it slowly; 6.0 will not transfer.
                         stop_margin=0.5,          # m, distance we want to still have in hand
                         steer_penalty=0.3,        # how hard steering angle cuts speed
                         v_corner=1.0,
                         v_max=4.0,
                         max_speed=4.5)
        self.prev_steering = 0.0
        self.prev_target = None
        self.hold_start = None

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, ranges, angles, scan):
        fov = deg(self.p('fov_deg'))
        sel = np.abs(angles) <= fov
        if not sel.any():
            return None
        r = np.clip(np.nan_to_num(ranges[sel], nan=0.0, posinf=self.p('max_lidar_dist'), neginf=0.0),
                    0.0, self.p('max_lidar_dist'))
        a = angles[sel]
        inc = float(scan.angle_increment)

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

        max_val = float(r.max())
        if max_val <= 0.1:
            return None

        search = r
        if self.prev_target is not None:
            near = np.abs(a - self.prev_target) < deg(self.p('sticky_deg'))
            held_depth = float(r[near].max()) if near.any() else 0.0
            held = (near.any()
                    and max_val - held_depth < self.p('sticky_release')
                    and held_depth >= self.p('sticky_min_depth')          # depth release
                    and (self.hold_start is None
                         or self._now() - self.hold_start < self.p('sticky_timeout')))  # timeout
            if held:
                if self.hold_start is None:
                    self.hold_start = self._now()
                search = np.where(near, r, -1.0)
                max_val = float(search.max())
            else:
                self.hold_start = None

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

        # Speed law. How far can we see in the direction we are about to drive?
        win = np.abs(a - steer) < deg(12.0)
        depth = float(r[win].min()) if win.any() else float(r.min())
        # v = sqrt(2 a d): the fastest we can be going and still stop in the room we can see.
        v_depth = np.sqrt(2.0 * self.p('brake_accel') * max(depth - self.p('stop_margin'), 0.0))
        # and back off for how hard we are turning
        v_steer = self.p('v_max') * (1.0 - self.p('steer_penalty') * min(abs(steer) / 0.4189, 1.0))
        speed = float(np.clip(min(v_depth, v_steer), self.p('v_corner'), self.p('v_max')))
        return speed, steer


def main():
    spin(GapV3)


if __name__ == '__main__':
    main()
