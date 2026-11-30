#!/usr/bin/env python3
"""Publish odom->base_link from wheel speed (/odom twist) + IMU yaw rate, for offline SLAM.

The car's own odom->base_link gets heading from the servo command and a 0.25 m wheelbase on a
0.324 m car, so it over-rotates ~30%. The VESC IMU measures yaw rate directly, in DEG/s.
Also publishes the static base_link->laser (0.27, 0, 0.11) from the car's bringup launch.
"""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


class ImuOdom(Node):
    def __init__(self):
        super().__init__('imu_odom_tf')
        self.br = TransformBroadcaster(self)
        self.sbr = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.frame_id, st.child_frame_id = 'base_link', 'laser'
        st.transform.translation.x, st.transform.translation.z = 0.27, 0.11
        st.transform.rotation.w = 1.0
        self.sbr.sendTransform(st)
        self.v = 0.0; self.x = self.y = self.th = 0.0; self.t = None
        self.bias = None; self.cal = []
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'v', m.twist.twist.linear.x), 50)
        self.create_subscription(Imu, '/sensors/imu/raw', self.on_imu, 100)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        wz_deg = m.angular_velocity.z
        if self.bias is None:                      # car is parked at the start of the bag
            self.cal.append(wz_deg)
            if len(self.cal) >= 40:
                self.cal.sort(); self.bias = self.cal[len(self.cal) // 2]
            self.t = t
            return
        dt = t - self.t if self.t is not None else 0.0
        self.t = t
        if 0 < dt < 0.2:
            w = math.radians(wz_deg - self.bias)
            self.th += w * dt
            self.x += self.v * math.cos(self.th) * dt
            self.y += self.v * math.sin(self.th) * dt
        tf = TransformStamped()
        tf.header.stamp = m.header.stamp
        tf.header.frame_id, tf.child_frame_id = 'odom', 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(self.th / 2), math.cos(self.th / 2)
        self.br.sendTransform(tf)


def main():
    rclpy.init(); n = ImuOdom()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
