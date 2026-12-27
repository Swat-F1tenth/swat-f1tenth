"""Pure pursuit on a precomputed raceline.

Unlike follow-the-gap, this one knows what is coming: it reads a speed from the raceline, so it
can brake for a corner before the corner is in view. That is the whole reason it is faster.

    ./rr run pursuit -p track:=Swat_v09
    ./rr param pursuit lookahead_k 0.45

Needs tracks/<track>/waypoints.csv from make_raceline.py, and a pose, so it only works where
localisation works: in the sim always, on the car only with a working map and localiser.
"""
import math
import os

import numpy as np
import rclpy

from ._base import RacerNode

# Measured, not assumed: Traxxas publishes 324 mm, and a tape on the actual car gave 32 cm
# (2026-11-29). The
# chassis is stock. The car's own vesc.yaml says 0.25, which is wrong, and the team's
# pure_pursuit_node.py says 0.33, which is close enough. Pure pursuit is directly sensitive to
# this: too small a value oversteers every corner and the car weaves.
WHEELBASE = 0.324
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Pursuit(RacerNode):
    def __init__(self):
        super().__init__('pursuit',
                         track='Swat_v09',
                         lookahead_k=0.45,     # s; lookahead = k * speed, plus the floor below
                         lookahead_min=0.5,    # m
                         lookahead_max=2.0,    # m
                         speed_scale=1.0,      # trim the whole profile without regenerating it
                         max_speed=4.0)
        self.wp = None
        self.warned = False
        self._load()

    def _load(self):
        for base in (os.path.join(ROOT, 'tracks'), os.path.join(os.getcwd(), 'tracks')):
            f = os.path.join(base, self.p('track'), 'waypoints.csv')
            if os.path.exists(f):
                d = np.loadtxt(f, delimiter=',', skiprows=1)
                self.wp = d
                self.get_logger().info(
                    f'{len(d)} waypoints from {f}, speeds {d[:,2].min():.2f}-{d[:,2].max():.2f}')
                return
        self.get_logger().error(
            f'no waypoints for track {self.p("track")}; run scripts/make_raceline.py first')

    def on_scan(self, ranges, angles, scan):
        # Pure pursuit is driven by pose, not by the laser; on_scan is just the tick.
        if self.wp is None or self.odom is None:
            if not self.warned:
                self.get_logger().warn('waiting for waypoints and odometry')
                self.warned = True
            return None
        pos = self.odom.pose.pose.position
        th = _yaw(self.odom.pose.pose.orientation)
        px, py = pos.x, pos.y

        d = np.hypot(self.wp[:, 0] - px, self.wp[:, 1] - py)
        near = int(np.argmin(d))
        speed_ref = float(self.wp[near, 2]) * float(self.p('speed_scale'))

        # Look ahead by a distance that grows with speed: a fixed lookahead either cuts corners
        # when slow or oscillates when fast.
        ld = float(np.clip(self.p('lookahead_k') * max(speed_ref, 0.1),
                           self.p('lookahead_min'), self.p('lookahead_max')))
        n = len(self.wp)
        # Walk forward from the nearest point until far enough away. Searching the whole array
        # for "closest to ld" can latch onto a point behind us on a tight loop.
        i = near
        for _ in range(n):
            j = (i + 1) % n
            if np.hypot(self.wp[j, 0] - px, self.wp[j, 1] - py) >= ld:
                i = j
                break
            i = j
        tx, ty = self.wp[i, 0], self.wp[i, 1]

        # Target in the car's frame.
        c, s = math.cos(-th), math.sin(-th)
        dx, dy = tx - px, ty - py
        lx = c * dx - s * dy
        ly = s * dx + c * dy
        if lx <= 0.01:                       # target behind us: turn hard toward it
            return max(speed_ref * 0.5, 0.8), math.copysign(0.4, ly)
        l2 = lx * lx + ly * ly
        steer = math.atan2(2.0 * WHEELBASE * ly, l2)
        return speed_ref, steer


def main(args=None):
    rclpy.init(args=args)
    node = Pursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.drive(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
