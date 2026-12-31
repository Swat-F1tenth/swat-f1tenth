import rclpy
from rclpy.node import Node

import math
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

class FollowTheGapNode(Node):
    def __init__(self):
        super().__init__('follow_the_gap_node')
        self.theta = 0.0
        self.laser_sub = self.create_subscription(LaserScan, '/scan', self.laser_callback, 10)
        self.move = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.get_logger().info('Follow the gap node initialized')

    def laser_callback(self, msg: LaserScan):
        ranges = list(msg.ranges)
        ranges.reverse()
        for i in range(len(ranges)):
            if not math.isfinite(ranges[i]):
                ranges[i] = msg.range_max
            if i < 180 or i > 900:
                ranges[i] = 0
        gaps = []
        blocked = True
        for index, dist in enumerate(ranges):
            if dist <= 0.36:
                blocked = True
                continue
            if blocked:
                end_index = index
                gaps.append([index, end_index])
            gaps[-1][1] += 1
            blocked = False
        if len(gaps) == 0:
            stop_msg = AckermannDriveStamped()
            stop_msg.drive.speed = 0.0
            stop_msg.drive.steering_angle = 0.0
            self.move.publish(stop_msg)
        widest_gap_length = gaps[0][1] - gaps[0][0]
        widest_index_start = gaps[0][0]
        widest_index_end = gaps[0][1]
        for gap in gaps:
            a = gap[0]
            b = gap[1]
            if b - a > widest_gap_length:
                widest_gap_length = b - a
                widest_index_start = a
                widest_index_end = b
        # print(f'best gap is [{widest_index_start}, {widest_index_end}]')
        best = (widest_index_start + widest_index_end) // 2
        self.theta = -(best * msg.angle_increment + msg.angle_min)
        move_msg = AckermannDriveStamped()
        move_msg.drive.speed = 0.8 + 2.2 * math.exp(-2 * abs(self.theta))
        move_msg.drive.steering_angle = self.theta
        self.move.publish(move_msg)

    def stop(self):
        stop_msg = AckermannDriveStamped()
        stop_msg.drive.speed = 0.0
        stop_msg.drive.steering_angle = 0.0
        self.move.publish(stop_msg)

def main(args=None):
    rclpy.init(args=args)
    ftg_node = FollowTheGapNode()
    try:
        rclpy.spin(ftg_node)
    except KeyboardInterrupt:
        ftg_node.stop()
    finally:
        ftg_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()