import os
import csv
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry

class WaypointRecorder(Node):
    def __init__(self):
        super().__init__('waypoint_recorder_node')
        self.file_path = 'waypoint_record.csv'
        self.file = open(self.file_path, mode='a', newline='')
        self.writer = csv.writer(self.file)
        if os.path.getsize(self.file_path) == 0:
            self.writer.writerow(['x', 'y'])
            self.file.flush()

        self.pose_sub = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.get_logger().info('Waypoint recorder node initialized')
    
    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        self.writer.writerow([x, y])
        self.file.flush()

    def destroy_node(self):
        if hasattr(self, 'file') and not self.file.closed:
            self.file.close()
        super().destroy_node

def main():
    rclpy.init()
    wr_node = WaypointRecorder()
    try:
        rclpy.spin(wr_node)
    except KeyboardInterrupt:
        wr_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()