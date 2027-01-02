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
        self.points = np.loadtxt('src/swat-f1tenth/auto/auto/waypoint_record.csv', delimiter=',', skiprows=1, dtype=np.float64)
        self.theta = 0.0
        self.search_start = 0
        self.off_path = False
        self.stop_msg_published = False

        self.odom_sum = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10) # change to particle filter
        self.move = self.create_publisher(AckermannDriveStamped, '/drive', 10)

        self.get_logger().info('Pure pursuit node initialized. This is the version Jeffrey wrote')

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        dx = self.points[self.search_start:self.search_start + 5000, 0] - x
        dy = self.points[self.search_start:self.search_start + 5000, 1] - y
        dists = np.hypot(dx, dy)
        less_than_indices = np.where(dists <= self.L)[0]
        greater_than_indices = np.where(dists > self.L)[0]
        if greater_than_indices.size == 0:
            if not self.stop_msg_published:
                self.get_logger().info('No waypoint detected ahead, stopping')
                self.stop_msg_published = True
            stop_msg = AckermannDriveStamped()
            stop_msg.drive.speed = 0.0
            stop_msg.drive.steering_angle = 0.0
            self.move.publish(stop_msg)
            return
        if less_than_indices.size == 0:
            best_less_than_idx = greater_than_indices[np.argmin(dists[greater_than_indices])]
            self.off_path = True
        else:
            best_less_than_idx = less_than_indices[np.argmax(dists[less_than_indices])]
            best_greater_than_idx = greater_than_indices[np.argmin(dists[greater_than_indices])]
        if math.isclose(dists[best_less_than_idx], self.L, abs_tol=1e-6) or self.off_path:
            y_L_no_transform = self.points[best_less_than_idx + self.search_start, 1]
            x_L_no_transform = self.points[best_less_than_idx + self.search_start, 0]
            shift_x = x_L_no_transform - x
            shift_y = y_L_no_transform - y
            y_L = -math.sin(yaw) * shift_x + math.cos(yaw) * shift_y
            used_L = self.L if not self.off_path else dists[best_less_than_idx]
            self.theta = math.atan(0.33 * (2 * y_L) / (used_L * used_L))
            self.search_start += best_less_than_idx
            self.off_path = False
        else:
            x1, y1 = self.points[best_less_than_idx + self.search_start, 0], self.points[best_less_than_idx + self.search_start, 1]
            x2, y2 = self.points[best_greater_than_idx + self.search_start, 0], self.points[best_greater_than_idx + self.search_start, 1]

            # distance from point 1 to point 2: [x2 - x1, y2 - y1]
            # distance from current position to point 1: [x1 - x, y1 - y]
            a = (math.hypot(x2 - x1, y2 - y1)) ** 2
            b = 2 * ((x1 - x) * (x2 - x1) + (y1 - y) * (y2 - y1))
            c = (math.hypot(x1 - x, y1 - y)) ** 2 - self.L * self.L
            t = (-b + math.sqrt(b ** 2 - 4 * a * c)) / (2 * a)

            y_L_no_transform = y1 + t * (y2 - y1)
            x_L_no_transform = x1 + t * (x2 - x1)
            shift_x = x_L_no_transform - x
            shift_y = y_L_no_transform - y
            y_L = -math.sin(yaw) * shift_x + math.cos(yaw) * shift_y
            self.theta = math.atan(0.33 * (2 * y_L) / (self.L * self.L))
            self.search_start += best_less_than_idx

        move_msg = AckermannDriveStamped()
        move_msg.drive.steering_angle = self.theta
        move_msg.drive.speed = 0.8 + 2.2 * math.exp(-2 * abs(self.theta))
        self.move.publish(move_msg)

    def destroy_node(self):
        stop_msg = AckermannDriveStamped()
        stop_msg.drive.speed = 0.0
        stop_msg.drive.steering_angle = 0.0
        self.move.publish(stop_msg)
        super().destroy_node()

def main():
    rclpy.init()
    pure_pursuit_node = PurePursuit()
    try:
        rclpy.spin(pure_pursuit_node)
    except KeyboardInterrupt:
        pure_pursuit_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()