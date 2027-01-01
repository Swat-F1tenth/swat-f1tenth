import numpy as np
import math
import csv
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped

class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')
        self.L = 0.85
        self.points = np.loadtxt('waypoint_record.csv', delimiter=',', skiprows=1, dtype=np.float64)
        self.theta = 0.0

        self.odom_sum = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10) # change to particle filter
        self.move = self.create_publisher(AckermannDriveStamped, '/drive', 10)

        self.get_logger().info('Pure pursuit node initialized. This is the version Jeffrey wrote')

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        dx = self.points[:, 0] - x
        dy = self.points[:, 1] - y
        dists = np.hypot(dx, dy)
        less_than_indices = np.where(dists <= self.L)[0]
        greater_than_indices = np.where(dists > self.L)[0]
        best_less_than_idx = less_than_indices[np.argmax(dists[less_than_indices])]
        best_greater_than_idx = greater_than_indices[np.argmin(dists[greater_than_indices])]
        if dists[best_less_than_idx] == self.L:
            self.theta = math.atan2(0.58, (2 * abs(self.points[best_less_than_idx, 1])) / (self.L * self.L))
        else:
            x1, y1 = self.points[best_less_than_idx, 0], self.points[best_less_than_idx, 1]
            x2, y2 = self.points[best_greater_than_idx, 0], self.points[best_greater_than_idx, 1]

            # distance from point 1 to point 2: [x2 - x1, y2 - y1]
            # distance from current position to point 1: [x1 - x, y1 - y]
            a = (math.hypot(x2 - x1, y2 - y1)) ** 2
            b = 2 * ((x1 - x) * (x2 - x1) + (y1 - y) * (y2 - y1))
            c = (math.hypot(x1 - x, y1 - y)) ** 2 - self.L * self.L

            t1, t2 = (-b + math.sqrt(b ** 2 - 4 * a * c)) / (2 * a), (-b - math.sqrt(b ** 2 - 4 * a * c)) / (2 * a)
            t = 0
            if 0 < t1 < 1:
                t = t1
            elif 0 < t2 < 1:
                if t == t1:
                    if abs(y1 + t1 * (y2 - y1) - y2) > abs(y2 + t1 * (y2 - y1) - y2):
                        t = t1
                else:
                    t = t2
            else:
                self.theta = 0.0

            y_L = y1 + t * (y2 - y1)
            self.theta = math.atan2(0.58, (2 * abs(y_L)) / (self.L * self.L))

        move_msg = AckermannDriveStamped()
        move_msg.drive.steering_angle = self.theta
        move_msg.drive.speed = 0.8 + 2.2 * math.exp(-2 * abs(self.theta))
        self.move.publish(move_msg)

def main():
    rclpy.init()
    pure_pursuit_node = PurePursuit()
    rclpy.spin(pure_pursuit_node)
    pure_pursuit_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()