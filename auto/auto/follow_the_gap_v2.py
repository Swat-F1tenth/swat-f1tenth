import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry

class DisparityFollowGap(Node):
    def __init__(self):
        super().__init__('disparity_follow_gap_node')

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        # Set drive_topic to the AEB gate's input (e.g. /nav_drive) so AEB can stop the car.
        self.declare_parameter('drive_topic', '/drive')
        drive_topic = self.get_parameter('drive_topic').get_parameter_value().string_value
        self.drive_pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)

        # Measured speed, used by the brake boost in step 5
        self.declare_parameter('odom_topic', '/odom')
        odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.v_meas = 0.0
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)

        # Speed parameters (override at launch, e.g. v_max:=3.5, without rebuilding)
        # Previous fixed values: V_CORNER, V_MAX, A_BRAKE = 1.9, 2.5, 1.5 ; MAX_LIDAR_DIST = 4.0
        # Hardware limit is ~5.5 m/s (VESC speed_max 23250 ERPM), but in simulation every
        # run above ~4 m/s crashed, so the default is 3.0.
        self.declare_parameter('v_corner', 1.9)        # was 1.9
        self.declare_parameter('v_max', 3.0)           # was 2.5   (hardware max ~5.5)
        self.declare_parameter('a_brake', 1.0)         # was 1.5   (real braking at small speed steps is ~0.85-1.1 m/s^2)
        self.declare_parameter('brake_boost', True)    # was off   (command a lower speed to brake harder)
        self.V_CORNER = self.get_parameter('v_corner').get_parameter_value().double_value
        self.V_MAX = self.get_parameter('v_max').get_parameter_value().double_value
        self.A_BRAKE = self.get_parameter('a_brake').get_parameter_value().double_value
        self.BRAKE_BOOST = self.get_parameter('brake_boost').get_parameter_value().bool_value

        # Vehicle & Algorithmic Parameters
        self.CAR_WIDTH = 0.33             # Total vehicle width (meters)
        self.SAFETY_MARGIN = 0.45         # Clearance buffer from wall apex (meters)
        self.DISPARITY_THRESHOLD = 0.35   # Step change (meters) to trigger disparity
        # self.MAX_LIDAR_DIST = 4.0       # old value
        self.MAX_LIDAR_DIST = 6.0         # Max range cap (meters); must see far enough to brake from v_max
        self.FOV_DEG = 70.0               # Forward FOV (+/- 70 degrees)

        # Steering Smoothing
        self.prev_steering = 0.0
        self.SMOOTHING_ALPHA = 0.60       # Low-pass filter (0.1 = smooth, 1.0 = raw)

    def odom_callback(self, msg):
        self.v_meas = msg.twist.twist.linear.x

    def scan_callback(self, scan_msg):
        ranges = np.array(scan_msg.ranges)
        angle_min = scan_msg.angle_min
        angle_inc = scan_msg.angle_increment

        # 1. Clean Slicing: Slice FOV directly by indices (avoids zero-mask boundary artifacts)
        fov_rad = np.radians(self.FOV_DEG)
        start_idx = max(0, int((-fov_rad - angle_min) / angle_inc))
        end_idx = min(len(ranges) - 1, int((fov_rad - angle_min) / angle_inc))

        proc_ranges = ranges[start_idx:end_idx + 1]
        proc_angles = np.linspace(-fov_rad, fov_rad, len(proc_ranges))

        # Replace inf/nan and cap at maximum range
        proc_ranges = np.nan_to_num(proc_ranges, nan=0.0, posinf=self.MAX_LIDAR_DIST, neginf=0.0)
        proc_ranges = np.clip(proc_ranges, 0.0, self.MAX_LIDAR_DIST)

        # 2. Apply Disparity Extension
        num_beams = len(proc_ranges)
        r_safe = (self.CAR_WIDTH / 2.0) + self.SAFETY_MARGIN
        raw = proc_ranges.copy()
        for i in range(num_beams - 1):
            d1 = raw[i]
            d2 = raw[i + 1]

            if abs(d1 - d2) > self.DISPARITY_THRESHOLD:
                r_close = min(d1, d2)
                if r_close <= 0.1:
                    continue

                # Calculate cover beams: theta = arctan2(r_safe, r_close)
                angle_cover = np.arctan2(r_safe, r_close)
                beams_to_cover = int(np.ceil(angle_cover / angle_inc))

                if d1 < d2:
                    # Obstacle on right side; project shadow to the left (higher indices)
                    overwrite_end = min(num_beams, i + 1 + beams_to_cover)
                    proc_ranges[i + 1:overwrite_end] = np.minimum(proc_ranges[i + 1:overwrite_end], r_close)
                else:
                    # Obstacle on left side; project shadow to the right (lower indices)
                    overwrite_start = max(0, (i + 1) - beams_to_cover)
                    proc_ranges[overwrite_start:i + 1] = np.minimum(proc_ranges[overwrite_start:i + 1], r_close)

        # 3. Target Selection: Find MIDPOINT of the maximum distance region
        max_val = np.max(proc_ranges)
        if max_val <= 0.1:
            return

        # Sticky rule: stay within +/-20 deg of the previous target unless another
        # direction is at least 1 m deeper; let go when that direction is < 2 m deep,
        # and never hold for more than 0.5 s (stops circling at the fork)
        prev = getattr(self, 'prev_target', None)
        now = self.get_clock().now().nanoseconds * 1e-9
        search = proc_ranges
        if prev is not None:
            near = np.abs(proc_angles - prev) < np.radians(20)
            if near.any():
                near_max = proc_ranges[near].max()
                if max_val - near_max < 1.0 and near_max >= 2.0:
                    if getattr(self, 'hold_start', None) is None:
                        self.hold_start = now
                    if now - self.hold_start < 0.5:
                        search = np.where(near, proc_ranges, -1.0)
                        max_val = search.max()
                else:
                    self.hold_start = None

        # Get all beam indices within 15cm of the maximum distance
        max_indices = np.where(search >= (max_val - 0.15))[0]
        gaps = np.split(max_indices, np.where(np.diff(max_indices) != 1)[0] + 1)
        largest_gap = max(gaps, key=len)
        target_idx = largest_gap[len(largest_gap) // 2]
        target_angle = proc_angles[target_idx]
        self.prev_target = target_angle
        #self.get_logger().info(f'gaps={len(gaps)} target={np.degrees(target_angle):.0f} deg max={max_val:.2f}')
        
        # 4. Steering Deadband & Low-Pass Filter
        if abs(target_angle) < np.radians(2.0):
            target_angle = 0.0

        smoothed_steering = (self.SMOOTHING_ALPHA * target_angle) + ((1.0 - self.SMOOTHING_ALPHA) * self.prev_steering)
        self.prev_steering = smoothed_steering

        # 5. Speed: faster when the chosen direction is deep and straight
        # V_CORNER, V_MAX, A_BRAKE = 1.9, 2.5, 1.5   # old fixed values (now ROS parameters, see __init__)
        V_CORNER, V_MAX, A_BRAKE = self.V_CORNER, self.V_MAX, self.A_BRAKE
        depth = proc_ranges[target_idx]   # free space toward the target
        v_depth = np.sqrt(V_CORNER**2 + 2 * A_BRAKE * max(depth - 0.8, 0.0))
        v_angle = V_MAX - (V_MAX - V_CORNER) * min(abs(target_angle) / np.radians(40), 1.0)
        speed = float(np.clip(min(v_depth, v_angle), V_CORNER, V_MAX))
        #speed = 1.5 if abs(target_angle) < np.radians(10) else 1.0

        # Brake boost: the VESC speed loop brakes in proportion to the speed error
        # (~0.85-1.1 m/s^2 for small steps, ~1.5 m/s^2 when asked for 0), so when we
        # must slow down by more than 0.3 m/s, ask for a lower speed until we get there.
        if self.BRAKE_BOOST and self.v_meas - speed > 0.3:
            speed = max(0.0, speed - 2.0 * (self.v_meas - speed))

        # Publish
        drive_msg = AckermannDriveStamped()
        drive_msg.drive.steering_angle = float(smoothed_steering)
        drive_msg.drive.speed = float(speed)
        self.drive_pub.publish(drive_msg)

    def stop_car(self):
        stop_msg = AckermannDriveStamped()
        self.drive_pub.publish(stop_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DisparityFollowGap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_car()
        node.destroy_node()
        rclpy.shutdown()
