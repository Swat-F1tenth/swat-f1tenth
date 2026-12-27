"""gap_v4: gap_v3's steering, with a speed law built from the car's MEASURED numbers and a way out
when it gets pinned.

What went wrong with v3 on the real lab track (fast_laps_154354, 2026-11-30): three times at the
pillar hairpin the car sat at full lock, commanding 1.1 m/s, not moving. Two causes:
  1. v3 clips speed to at least v_corner, so with a wall right in front it still pushes 1.1 m/s.
  2. Nothing backs it out once it is touching.

v4 changes:
  - Speed = min(v_max, braking limit, grip limit). No floor that can push into a wall.
      braking:  v = sqrt(2 * brake_accel * (free depth ahead - stop_margin)); brake_accel measured
                1.8-2.6 m/s^2 on the car (sysid 2026-11-30), so 2.2.
      grip:     v = sqrt(a_lat * R), R = wheelbase / tan(steer). Physics instead of a flat penalty,
                so it stays fast through gentle bends and slows properly for the hairpin.
  - Turn anticipation (added after it hit the pillar at 2.8 m/s): speed is also capped by the arc
    needed to reach the chosen gap, and braking allows for 0.3 s of reaction lag.
  - Clearance is measured along the ARC the car will drive (car-width lane), not a straight ray,
    so it does not brake mid-corner for an inside wall that is not on its path.
  - Looks 6 m ahead instead of 4, so the braking limit lets it run faster on straights.
  - Steering gain: the car turns 0.925x what it is told (IMU circles), so commands are scaled up.
  - Direction memory: for prefer_time after a recovery, only gaps on the side it was turning
    toward count, so it carries on round the corner instead of driving back the way it came.
  - Recovery: commanded to move but odometry says stopped for stuck_time -> reverse with the
    wheels turned the other way for recover_time, then carry on.

Run on the car:  rr car-run gap_v4          (defaults are the first-test values below)
"""
import math

import numpy as np

from racer_algos._base import RacerNode, spin, deg, STEER_MAX

WHEELBASE = 0.324
BODY_FRONT, BODY_REAR, BODY_HALF_W = 0.05, -0.40, 0.15   # car outline in the lidar frame (m)
LIDAR_X = 0.27         # lidar ahead of base_link (car's bringup static transform)


class GapV4(RacerNode):
    def __init__(self):
        super().__init__('gap_v4',
                         car_width=0.33,
                         safety_margin=0.25,       # was 0.45 from the (unreliable) sim; closed real gaps under ~1.2 m
                         disparity_threshold=0.35,
                         max_lidar_dist=6.0,
                         fov_deg=90.0,
                         smoothing_alpha=0.80,
                         deadband_deg=2.0,
                         sticky_deg=20.0,
                         sticky_release=1.0,
                         sticky_timeout=0.5,
                         sticky_min_depth=2.0,
                         brake_accel=2.2,          # measured on the car
                         stop_margin=0.5,
                         path_margin=0.08,         # m each side of the car for the path check
                         accel_up=3.0,             # m/s^2 measured; caps how fast the speed command may rise
                         max_steer_step=0.05,      # rad per scan (40 Hz): full lock to full lock takes ~0.45 s
                         side_clear=0.30,          # m from the car outline: start slowing
                         side_speed=1.5,           # m/s allowed at side_clear, falling to 0.3 at 4 cm
                         turn_margin=1.2,          # m before a wall by which we must be at corner speed
                         react_time=0.3,           # s: wheels + speed loop lag, so brake earlier
                         a_lat=4.0,                # lateral grip, m/s^2. Raise slowly if corners are clean.
                         steer_gain=0.925,         # measured: actual / commanded
                         min_speed=0.5,            # crawl speed while there is room ahead
                         v_max=4.5,
                         max_speed=5.0,
                         start_grace=2.0,          # s after launch with no stuck detection
                         stuck_time=0.7,           # s commanded but not moving -> stuck
                         recover_time=0.9,         # s of reversing
                         recover_speed=0.7,
                         prefer_time=2.0)          # s after a recovery that only gaps on the turning side count
        self.prev_steering = 0.0
        self.prev_target = None
        self.hold_start = None
        self.stuck_since = None
        self.recover_until = 0.0
        self.cooldown_until = 0.0
        self.recover_steer = 0.0
        self._t_start = None
        self.prefer_side = 0.0
        self.prefer_until = 0.0

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _gap_steer(self, ranges, angles, scan):
        """v3's disparity-extender gap choice. Returns (intended steer, cleaned ranges, angles)."""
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
        # Direction memory: right after backing out of a corner, only consider gaps on the side we
        # were turning toward (plus a little either side of straight). Without this, the car backed
        # off the pillar, saw the open straight behind it, and drove back the way it came.
        if self._now() < self.prefer_until:
            allowed = a * self.prefer_side >= -deg(15.0)
            if (r[allowed] > 0.1).any():
                search = np.where(allowed, r, -1.0)
                max_val = float(search.max())
        if self.prev_target is not None:
            near = np.abs(a - self.prev_target) < deg(self.p('sticky_deg'))
            held_depth = float(r[near].max()) if near.any() else 0.0
            held = (near.any()
                    and max_val - held_depth < self.p('sticky_release')
                    and held_depth >= self.p('sticky_min_depth')
                    and (self.hold_start is None
                         or self._now() - self.hold_start < self.p('sticky_timeout')))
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

        raw_target = target
        if abs(target) < deg(self.p('deadband_deg')):
            target = 0.0
        alpha = self.p('smoothing_alpha')
        steer = alpha * target + (1.0 - alpha) * self.prev_steering
        # Rate limit: in the foam-block section the chosen gap hopped side to side every scan and
        # the steering went full left / full right, swinging the car's corners into the blocks.
        step = self.p('max_steer_step')
        steer = self.prev_steering + float(np.clip(steer - self.prev_steering, -step, step))
        self.prev_steering = steer
        return steer, r, a, raw_target, raw

    def _path_free(self, steer, raw, a):
        """Free distance along the arc the car will drive at this steering angle, through a lane
        as wide as the car plus path_margin each side. A straight ray in the steering direction
        clips the inside wall of a hairpin even when the arc is clear; this does not."""
        ok = raw > 0.05
        x = raw[ok] * np.cos(a[ok]) + LIDAR_X           # base_link frame (rear axle origin)
        y = raw[ok] * np.sin(a[ok])
        w = self.p('car_width') / 2.0 + self.p('path_margin')
        k = math.tan(min(abs(steer), STEER_MAX)) / WHEELBASE
        if k < 0.05:                                    # effectively straight
            hit = (np.abs(y) < w) & (x > LIDAR_X - 0.05)
            return float(x[hit].min() - LIDAR_X) if hit.any() else self.p('max_lidar_dist')
        R = 1.0 / k
        ym = y if steer > 0 else -y                     # mirror so the turn is always to the left
        d = np.hypot(x, ym - R)
        phi = np.mod(np.arctan2(x, R - ym), 2 * math.pi)   # angle swept round the turn centre
        hit = (np.abs(d - R) < w) & (phi > 0.02) & (phi < 0.9 * math.pi)
        if not hit.any():
            return self.p('max_lidar_dist')
        return float((R * phi[hit]).min() - (LIDAR_X if steer == 0 else 0.0))

    def _speed(self, steer, r, a, target, raw):
        v_now = self._moving() or 0.0
        depth = self._path_free(steer, raw, a)
        if abs(steer) < 0.15:
            # Roughly straight: the car keeps going straight for the reaction time, so also
            # respect what is dead ahead.
            depth = min(depth, self._path_free(0.0, raw, a))
        depth_eff = depth - v_now * self.p('react_time')
        # Guard: until the wheels and speed respond, the car still goes straight. Anything in the
        # straight lane within that reach (plus a margin) must be stoppable for, whatever the arc says.
        straight = self._path_free(0.0, raw, a)
        reach = v_now * self.p('react_time') + self.p('stop_margin') + 0.5
        v_guard = 1e9
        if straight < reach:
            v_guard = math.sqrt(2.0 * self.p('brake_accel') * max(straight - self.p('stop_margin'), 0.0))
        # Corner speed: the fastest the car can go round at full lock without sliding.
        v_c = math.sqrt(self.p('a_lat') * WHEELBASE / math.tan(STEER_MAX))
        margin = self.p('turn_margin') if abs(steer) < 0.15 else self.p('stop_margin')
        room = depth_eff - margin
        if room > 0:
            # Brake to corner speed by the time we are turn_margin from the wall: enough room to
            # swing round it (the pillar hairpin), not just to stop in front of it.
            v_brake = math.sqrt(v_c * v_c + 2.0 * self.p('brake_accel') * room)
        else:
            # Closer than that: plain stopping distance, so it never pushes into a wall.
            v_brake = min(v_c, math.sqrt(2.0 * self.p('brake_accel') * max(depth - self.p('stop_margin'), 0.0)))
        # Grip, for the turn we are in now.
        eff = min(abs(steer), STEER_MAX)
        v_grip = math.sqrt(self.p('a_lat') * WHEELBASE / math.tan(eff)) if eff > 1e-3 else 1e9
        # Grip, for the turn we are ABOUT to make: the arc that reaches the chosen gap.
        k = int(np.argmin(np.abs(a - target)))
        d_t = float(np.clip(r[k], 1.0, 3.0))
        kappa = 2.0 * math.sin(min(abs(target), deg(60.0))) / d_t
        v_turn = math.sqrt(self.p('a_lat') / kappa) if kappa > 1e-3 else 1e9
        # Body clearance: distance from any lidar point to the car's outline (sides and corners
        # included). The forward path check never looked sideways; the blocks were hit side-on.
        ok = raw > 0.02
        x = raw[ok] * np.cos(a[ok]); y = raw[ok] * np.sin(a[ok])          # lidar frame
        dx = np.maximum(np.maximum(BODY_REAR - x, x - BODY_FRONT), 0.0)
        dy = np.maximum(np.abs(y) - BODY_HALF_W, 0.0)
        body = float(np.hypot(dx, dy).min()) if ok.any() else 9.0
        sc = self.p('side_clear')
        v_side = 1e9 if body >= sc else self.p('side_speed') * max(body - 0.04, 0.0) / (sc - 0.04) + 0.3
        v = min(self.p('v_max'), v_brake, v_grip, v_turn, v_guard, v_side)
        self.last_limits = (v_brake, v_grip, v_turn, depth)      # for offline analysis
        if v < self.p('min_speed'):
            # Crawl only while there is genuinely room ahead; otherwise stop and let recovery act.
            v = self.p('min_speed') if depth > self.p('stop_margin') else 0.0
        return v

    def _moving(self):
        if self.odom is None:
            return None
        return abs(self.odom.twist.twist.linear.x)

    def on_scan(self, ranges, angles, scan):
        now = self._now()
        if now < self.recover_until:
            return -self.p('recover_speed'), self.recover_steer

        out = self._gap_steer(ranges, angles, scan)
        if out is None:
            return None
        steer, r, a, target, raw = out
        speed = self._speed(steer, r, a, target, raw)

        # Stuck detection: told to move (or boxed in at speed 0), and not moving.
        moving = self._moving()
        if self._t_start is None:
            self._t_start = now
        # No stuck detection for start_grace after launch: the car can take over a second to
        # start rolling, and reversing then would back it into whoever just put it down.
        if now > self.cooldown_until and now - self._t_start > self.p('start_grace'):
            # Pinned: odometry says stopped, or we have had no room to move (speed 0) - the
            # second also catches wheels spinning against a wall, where odometry still reads motion.
            if speed == 0.0 or (moving is not None and moving < 0.08):
                if self.stuck_since is None:
                    self.stuck_since = now
                elif now - self.stuck_since > self.p('stuck_time'):
                    # Back out with the wheels the other way, so the nose swings off the wall.
                    side = 1.0 if self.prev_steering >= 0 else -1.0
                    self.prefer_side = side
                    self.prefer_until = now + self.p('recover_time') + self.p('prefer_time')
                    self.recover_steer = -side * STEER_MAX
                    self.recover_until = now + self.p('recover_time')
                    self.cooldown_until = self.recover_until + 1.5
                    self.stuck_since = None
                    self.prev_target = None
                    self.get_logger().warn('stuck: reversing out')
                    return -self.p('recover_speed'), self.recover_steer
            else:
                self.stuck_since = None

        # Speed may only rise as fast as the car can accelerate (it can always drop at once), so a
        # gap that flickers open for one scan does not make the car surge toward it.
        t_prev = getattr(self, '_t_prev', None)
        dt = 0.025 if t_prev is None else min(max(now - t_prev, 0.0), 0.1)
        self._t_prev = now
        prev = getattr(self, '_v_prev', 0.0)
        speed = min(speed, max(prev, (self._moving() or 0.0)) + self.p('accel_up') * dt)
        self._v_prev = speed
        return speed, steer / self.p('steer_gain')


def main():
    spin(GapV4)


if __name__ == '__main__':
    main()
