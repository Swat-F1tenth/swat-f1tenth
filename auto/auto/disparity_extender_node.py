import rclpy
from rclpy.node import Node
import math

from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

def double_list_dump(var_name, array):
    print_str = var_name + f' is: ['
    for i in range(len(array)):
        print_str += f'['
        for j in range(len(array[i])):
            print_str += f'{array[i][j]}'
            if not j == len(array[i]) - 1:
                print_str += f', '
        print_str += f']'
        if not i == len(array) - 1:
            print_str += f', '
    print_str += f']'
    print(print_str)

def single_list_dump(var_name, array):
    print_str = var_name + f' is: ['
    for i in range(len(array)):
        print_str += f'{array[i]}'
        if not i == len(array) - 1:
            print_str += f', '
    print_str += f']'
    print(print_str)

class DisparityExtender(Node):
    def __init__(self):
        super().__init__('disparity_extender_node')

        self.theta = 0.0

        self.laser_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.laser_callback,
            10
        )
        self.move = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.get_logger().info('Disparity extender node initialized')

    def laser_callback(self, msg: LaserScan):
        raw_ranges = list(msg.ranges)
        raw_ranges.reverse()
        for i in range(len(raw_ranges)):
            if not math.isfinite(raw_ranges[i]):
                raw_ranges[i] = msg.range_max
            if i < 180 or i > 900:
                raw_ranges[i] = 0
        # formatted = ", ".join(f"{num:.2f}" for num in ranges)
        # print('processed ranges:')
        # print(f"[{formatted}]")
        ranges = raw_ranges.copy()
        for i in range(182,901):
            if abs(raw_ranges[i] - raw_ranges[i - 1]) <= 0.2:
                continue
            disparity = min(raw_ranges[i - 1], raw_ranges[i])
            num_rays = math.ceil(math.atan2(0.155 + 0.185, disparity) / msg.angle_increment)
            # print(f'num_rays is {num_rays} and the disparity that caused this was {disparity}')
            if disparity == raw_ranges[i - 1]:
                for j in range(i, min(i + num_rays, len(raw_ranges))):
                    ranges[j] = min(ranges[j], disparity)
            else:
                for j in range(i - 1, max(0, i - num_rays - 1), -1):
                    ranges[j] = min(ranges[j], disparity)
        # formatted = ", ".join(f"{num:.2f}" for num in ranges)
        # print('disparity-extended ranges:')
        # print(f"[{formatted}]")
        # gaps = []
        # blocked = True
        # for index, dist in enumerate(ranges):
        #     if dist == 0:
        #         blocked = True
        #         continue
        #     if blocked:
        #         end_index = index
        #         gaps.append([index, end_index])
        #     gaps[-1][1] += 1
        #     blocked = False
        # if len(gaps) == 0:
        #     stop_msg = AckermannDriveStamped()
        #     stop_msg.drive.speed = 0.0
        #     stop_msg.drive.steering_angle = 0.0
        #     self.move.publish(stop_msg)
        # # double_list_dump("gaps", gaps)
        # widest_gap_length = gaps[0][1] - gaps[0][0]
        # widest_index_start = gaps[0][0]
        # widest_index_end = gaps[0][1]
        # for gap in gaps:
        #     a = gap[0]
        #     b = gap[1]
        #     if b - a > widest_gap_length:
        #         widest_gap_length = b - a
        #         widest_index_start = a
        #         widest_index_end = b
        # print(f'best gap is [{widest_index_start}, {widest_index_end}]')
        # best = max([x + widest_index_start for x in range(widest_gap_length)], key=ranges.__getitem__)
        # best = widest_index_start + (widest_gap_length // 2)
        best = max(range(len(ranges)), key=ranges.__getitem__)
        self.theta = -(best * msg.angle_increment + msg.angle_min)
        if self.theta > 0:
            for j in range(840,1080):
                if msg.ranges[j] <= 0.3:
                    # print('turn overriden by side check')
                    self.theta = 0.0
        else:
            for j in range(240):
                if msg.ranges[j] <= 0.3:
                    # print('turn overriden by side check')
                    self.theta = 0.0
        move_msg = AckermannDriveStamped()
        # move_msg.drive.speed = 0.8 + 2.2 * math.exp(-2 * abs(self.theta))
        move_msg.drive.speed = 1.0
        move_msg.drive.steering_angle = self.theta
        # print(f'Steering angle is {math.degrees(abs(float(move_msg.drive.steering_angle))):.2f} degrees {"left" if move_msg.drive.steering_angle > 0 else "right"}')
        self.move.publish(move_msg)

    def stop(self):
        stop_msg = AckermannDriveStamped()
        stop_msg.drive.speed = 0.0
        stop_msg.drive.steering_angle = 0.0
        self.move.publish(stop_msg)

def main(args=None):
    rclpy.init(args=args)
    de_node = DisparityExtender()
    try:
        rclpy.spin(de_node)
    except KeyboardInterrupt:
        de_node.stop()
    finally:
        de_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()