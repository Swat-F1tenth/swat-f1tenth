"""gap_v5: gap_v4 with the three problems from the 2026-12-03 track fixed. Built from replaying
gap_v4 on the bags gap_155306 / gap_155635 (scripts/stuck_report.py finds the events).

What went wrong with v4 on that track:
  1. Zig-zag on straights (~2 steering sign flips per second above 1.2 m/s). v4 steers AT the
     target angle, so a 6 deg wobble in the deepest point became a 6 deg steering swing at 3 m/s.
  2. Pole hairpin, once a lap: the opening appeared at +86 deg only when the car was beside the
     pole at 1.8 m/s. The steering rate limit (2 rad/s at every speed) took ~0.4 s to reach full
     lock, the car rolled ~0.6 m straight meanwhile, stopped nose-in, reversed, carried on.
  3. A right-hander it entered at 1.6 m/s too wide: arc ran out, speed 0, reversed a FIXED 0.9 s,
     drove the same line again. Six times in a row (~20 s lost).

v5 changes:
  - Pure-pursuit steering toward the gap: aim at a point lookahead metres away in the gap's
    direction and steer the arc that reaches it. Lookahead grows with speed, so small target
    wobbles at speed give small steering; a tight gap close by still gives full lock.
  - Steering rate limit depends on speed: slow at speed (no snapping), fast when slow (so it can
    reach full lock in a hairpin). The servo itself is the real limit at low speed.
  - Corner entry speed is a parameter (corner_speed), not just the grip number: approaching a
    wall the car must be down to corner_speed turn_margin before it, which gives the steering
    time to get round the pole.
  - Before giving up (speed 0 -> stuck -> reverse), try other steering angles: if some arc is
    free, steer to the one nearest the target and crawl. The servo turns while stopped.
  - Recovery reverses until there is room, not for a fixed time: at least recover_min, at most
    recover_max, and stops early once an arc toward the preferred side is clear for recover_clear,
    or if something comes close behind the rear corners.

Run on the car:  ros2 run racer_algos gap_v5 --ros-args -p odom_topic:=/odom
"""
import math

import numpy as np

from racer_algos._base import RacerNode, spin, deg, STEER_MAX
from racer_algos.gap_v4 import GapV4, WHEELBASE, LIDAR_X, BODY_REAR, BODY_HALF_W

V5_DEFAULTS = dict(
    car_width=0.33,
    safety_margin=0.25,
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
    path_margin=0.08,
    accel_up=3.0,             # measured
    side_clear=0.30,
    side_speed=1.5,
    turn_margin=1.4,          # v4 1.2: be at corner_speed this far before a wall
    react_time=0.3,
    a_lat=4.0,
    steer_gain=0.925,         # measured
    min_speed=0.5,
    v_max=4.0,
    max_speed=5.0,
    start_grace=2.0,
    stuck_time=0.7,
    recover_speed=0.7,
    prefer_time=2.0,
    # new in v5
    lookahead_min=0.7,        # m, pure-pursuit aim distance when slow
    lookahead_gain=0.45,      # s: lookahead grows by this x speed
    lookahead_max=2.4,        # m
    steer_rate_fast=2.0,      # rad/s allowed at >= 2.5 m/s (v4's 0.05/scan everywhere)
    steer_rate_slow=7.0,      # rad/s allowed at <= 1.0 m/s
    corner_speed=1.1,         # m/s to be at turn_margin before a wall (v4: grip limit, 1.66)
    recover_min=0.5,          # s reversing at least
    recover_max=1.8,          # s reversing at most
    recover_clear=1.0,        # m of free arc toward the preferred side ends the reverse early
    rear_stop=0.12,           # m: stop reversing if a lidar point is this close to a rear corner
)


class GapV5(GapV4):
    def __init__(self):
        RacerNode.__init__(self, 'gap_v5', **V5_DEFAULTS)
        self.prev_steering = 0.0
        self.prev_target = None
        self.hold_start = None
        self.stuck_since = None
        self.recover_until = 0.0
        self.recover_start = 0.0
        self.cooldown_until = 0.0
        self.recover_steer = 0.0
        self._t_start = None
        self.prefer_side = 0.0
        self.prefer_until = 0.0
        self._t_steer = None
        self.last_info = None

    # ---- steering -------------------------------------------------------------------------
    def _pick_target(self, ranges, angles, scan):
        """v4's disparity extender + gap choice, unchanged. -> (target angle, r, a, raw)."""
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
        jumps = np.where(np.abs(np.diff(raw)) > self.p('disparity_threshold'))[0]
        for i in jumps:
            d1, d2 = raw[i], raw[i + 1]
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
        return target, r, a, raw

    def _pursuit_steer(self, target, r, a, v):
        """Steering angle of the arc from the rear axle through the aim point."""
        if abs(target) < deg(self.p('deadband_deg')):
            target = 0.0
        ld = float(np.clip(self.p('lookahead_min') + self.p('lookahead_gain') * v,
                           self.p('lookahead_min'), self.p('lookahead_max')))
        k = int(np.argmin(np.abs(a - target)))
        ld = min(ld, max(float(r[k]), 0.4))            # never aim past the gap's depth
        x = ld * math.cos(target) + LIDAR_X             # aim point in base_link (rear axle)
        y = ld * math.sin(target)
        alpha = math.atan2(y, x)
        return math.atan(2.0 * WHEELBASE * math.sin(alpha) / math.hypot(x, y))

    def _rate_limit(self, steer, v):
        now = self._now()
        dt = 0.025 if self._t_steer is None else min(max(now - self._t_steer, 0.005), 0.1)
        self._t_steer = now
        f = float(np.clip((v - 1.0) / 1.5, 0.0, 1.0))  # 0 at <=1 m/s, 1 at >=2.5 m/s
        rate = self.p('steer_rate_slow') + f * (self.p('steer_rate_fast') - self.p('steer_rate_slow'))
        step = rate * dt
        return self.prev_steering + float(np.clip(steer - self.prev_steering, -step, step))

    # ---- speed ----------------------------------------------------------------------------
    def _speed(self, steer, r, a, target, raw):
        # v4's speed law, with the corner-entry speed capped at corner_speed.
        v_now = self._moving() or 0.0
        depth = self._path_free(steer, raw, a)
        if abs(steer) < 0.15:
            depth = min(depth, self._path_free(0.0, raw, a))
        depth_eff = depth - v_now * self.p('react_time')
        straight = self._path_free(0.0, raw, a)
        reach = v_now * self.p('react_time') + self.p('stop_margin') + 0.5
        v_guard = 1e9
        if straight < reach:
            v_guard = math.sqrt(2.0 * self.p('brake_accel') * max(straight - self.p('stop_margin'), 0.0))
        v_c = min(self.p('corner_speed'), math.sqrt(self.p('a_lat') * WHEELBASE / math.tan(STEER_MAX)))
        margin = self.p('turn_margin') if abs(steer) < 0.15 else self.p('stop_margin')
        room = depth_eff - margin
        if room > 0:
            v_brake = math.sqrt(v_c * v_c + 2.0 * self.p('brake_accel') * room)
        else:
            v_brake = min(v_c, math.sqrt(2.0 * self.p('brake_accel') * max(depth - self.p('stop_margin'), 0.0)))
        eff = min(abs(steer), STEER_MAX)
        v_grip = math.sqrt(self.p('a_lat') * WHEELBASE / math.tan(eff)) if eff > 1e-3 else 1e9
        k = int(np.argmin(np.abs(a - target)))
        d_t = float(np.clip(r[k], 1.0, 3.0))
        kappa = 2.0 * math.sin(min(abs(target), deg(60.0))) / d_t
        v_turn = math.sqrt(self.p('a_lat') / kappa) if kappa > 1e-3 else 1e9
        body = self._body_clear(raw, a)
        sc = self.p('side_clear')
        v_side = 1e9 if body >= sc else self.p('side_speed') * max(body - 0.04, 0.0) / (sc - 0.04) + 0.3
        v = min(self.p('v_max'), v_brake, v_grip, v_turn, v_guard, v_side)
        self.last_limits = (v_brake, v_grip, v_turn, depth)
        if v < self.p('min_speed'):
            v = self.p('min_speed') if depth > self.p('stop_margin') else 0.0
        return v

    def _body_clear(self, raw, a):
        ok = raw > 0.02
        x = raw[ok] * np.cos(a[ok]); y = raw[ok] * np.sin(a[ok])
        dx = np.maximum(np.maximum(BODY_REAR - x, x - 0.05), 0.0)
        dy = np.maximum(np.abs(y) - BODY_HALF_W, 0.0)
        return float(np.hypot(dx, dy).min()) if ok.any() else 9.0

    def _free_steer(self, want, raw, a):
        """Steering angle nearest `want` whose arc is free for stop_margin + 0.3 m, or None."""
        need = self.p('stop_margin') + 0.3
        cands = np.linspace(-STEER_MAX, STEER_MAX, 17)
        ok = [s for s in cands if self._path_free(float(s), raw, a) > need]
        if not ok:
            return None
        return float(min(ok, key=lambda s: abs(s - want)))

    def _rear_close(self, ranges, angles):
        """Anything within rear_stop of the rear corners (the lidar sees to +-135 deg)."""
        r = np.nan_to_num(ranges, nan=0.0, posinf=0.0)
        ok = (r > 0.02) & (np.abs(angles) > deg(90))
        if not ok.any():
            return False
        x = r[ok] * np.cos(angles[ok]); y = r[ok] * np.sin(angles[ok])
        near_rear = x < BODY_REAR + 0.15
        d = np.hypot(np.maximum(BODY_REAR - x, 0.0), np.maximum(np.abs(y) - BODY_HALF_W, 0.0))
        return bool((near_rear & (d < self.p('rear_stop'))).any())

    # ---- main loop ------------------------------------------------------------------------
    def on_scan(self, ranges, angles, scan):
        now = self._now()
        picked = self._pick_target(ranges, angles, scan)
        if picked is None:
            return None
        target, r, a, raw = picked

        if now < self.recover_until:
            elapsed = now - self.recover_start
            if elapsed >= self.p('recover_min'):
                lock = self.prefer_side * STEER_MAX
                clear = self._path_free(lock, raw, a) >= self.p('recover_clear')
                if clear or self._rear_close(ranges, angles):
                    self.recover_until = now               # enough room: drive on
                    self.cooldown_until = now + 1.5
                    self.prev_steering = lock * 0.5
                else:
                    return -self.p('recover_speed'), self.recover_steer
            else:
                return -self.p('recover_speed'), self.recover_steer

        v_now = self._moving() or 0.0
        want = self._pursuit_steer(target, r, a, v_now)
        alpha = self.p('smoothing_alpha')
        steer = alpha * want + (1.0 - alpha) * self.prev_steering
        steer = self._rate_limit(steer, v_now)
        steer = float(np.clip(steer, -STEER_MAX, STEER_MAX))
        speed = self._speed(steer, r, a, target, raw)

        if speed == 0.0:
            # No room on this arc. Before calling it stuck, look for any arc that is free.
            alt = self._free_steer(want, raw, a)
            if alt is not None:
                steer, speed = alt, self.p('min_speed')
        self.prev_steering = steer
        self.last_info = (target, want, steer)

        moving = self._moving()
        if self._t_start is None:
            self._t_start = now
        if now > self.cooldown_until and now - self._t_start > self.p('start_grace'):
            if speed == 0.0 or (moving is not None and moving < 0.08):
                if self.stuck_since is None:
                    self.stuck_since = now
                elif now - self.stuck_since > self.p('stuck_time'):
                    side = 1.0 if (want if abs(want) > 0.05 else self.prev_steering) >= 0 else -1.0
                    self.prefer_side = side
                    self.recover_steer = -side * STEER_MAX
                    self.recover_start = now
                    self.recover_until = now + self.p('recover_max')
                    self.prefer_until = self.recover_until + self.p('prefer_time')
                    self.cooldown_until = self.recover_until + 1.5
                    self.stuck_since = None
                    self.prev_target = None
                    self.get_logger().warn('stuck: reversing out')
                    return -self.p('recover_speed'), self.recover_steer
            else:
                self.stuck_since = None

        t_prev = getattr(self, '_t_prev', None)
        dt = 0.025 if t_prev is None else min(max(now - t_prev, 0.0), 0.1)
        self._t_prev = now
        prev = getattr(self, '_v_prev', 0.0)
        speed = min(speed, max(prev, v_now) + self.p('accel_up') * dt)
        self._v_prev = speed
        return speed, steer / self.p('steer_gain')


def main():
    spin(GapV5)


if __name__ == '__main__':
    main()
