#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

from controllers.reactive_utils import (
    preprocess_scan,
    extend_disparities,
    apply_forward_bubble,
    find_candidate_gaps,
    choose_overtaking_target,
    side_clearance_guard,
)


class OpponentPaceController(Node):
    """Parameterized reactive LiDAR pace-car controller for multi-car overtaking."""

    def __init__(self):
        super().__init__('opp_pace_node')

        self.declare_parameter('scan_topic', '/opp_scan')
        self.declare_parameter('drive_topic', '/opp_drive')
        self.declare_parameter('frame_id', 'opp_racecar/base_link')
        self.declare_parameter('max_speed', 2.2)
        self.declare_parameter('mid_speed', 1.9)
        self.declare_parameter('turn_speed', 1.6)
        self.declare_parameter('sharp_turn_speed', 1.2)
        self.declare_parameter('lane_bias', -0.06)
        self.declare_parameter('steer_gain', 0.85)
        self.declare_parameter('steer_alpha', 0.40)
        self.declare_parameter('hysteresis_weight', 0.45)

        scan_topic = self.get_parameter('scan_topic').value
        drive_topic = self.get_parameter('drive_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        self.max_speed = float(self.get_parameter('max_speed').value)
        self.mid_speed = float(self.get_parameter('mid_speed').value)
        self.turn_speed = float(self.get_parameter('turn_speed').value)
        self.sharp_turn_speed = float(self.get_parameter('sharp_turn_speed').value)
        self.base_lane_bias = float(self.get_parameter('lane_bias').value)
        self.steer_gain = float(self.get_parameter('steer_gain').value)
        self.steer_alpha = float(self.get_parameter('steer_alpha').value)
        self.hysteresis_weight = float(self.get_parameter('hysteresis_weight').value)

        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.lidar_callback, 10
        )
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, drive_topic, 10
        )

        self.max_range = 12.0
        self.fov_half_angle = float(np.deg2rad(85.0))
        self.disparity_threshold = 0.35
        self.car_half_width = 0.27
        self.bubble_radius_m = 0.30
        self.min_gap_dist = 1.22
        self.min_gap_bins = 26
        self.max_steering = 0.4189

        self.prev_steer = 0.0
        self.get_logger().info(
            f'Pace Controller started ({scan_topic} -> {drive_topic}, max_speed={self.max_speed:.2f}).'
        )

    def lidar_callback(self, msg: LaserScan):
        ranges, angles, angle_inc = preprocess_scan(msg, self.fov_half_angle, self.max_range)
        if len(ranges) < 10:
            return

        front_mask = np.abs(angles) <= np.deg2rad(14.0)
        front_dist = float(np.min(ranges[front_mask])) if np.any(front_mask) else float(np.min(ranges))
        fwd_cone = np.abs(angles) <= np.deg2rad(32.0)
        fwd_min_dist = float(np.min(ranges[fwd_cone])) if np.any(fwd_cone) else front_dist

        left_mask = (angles >= np.deg2rad(50.0)) & (angles <= np.deg2rad(90.0))
        right_mask = (angles <= -np.deg2rad(50.0)) & (angles >= -np.deg2rad(90.0))
        left_clear = float(np.min(ranges[left_mask])) if np.any(left_mask) else 1.0
        right_clear = float(np.min(ranges[right_mask])) if np.any(right_mask) else 1.0
        lane_bias = (
            self.base_lane_bias
            if (front_dist > 3.2 and left_clear > 0.65 and right_clear > 0.65)
            else 0.0
        )

        extended = extend_disparities(
            ranges, angle_inc, self.disparity_threshold, self.car_half_width
        )
        bubbled = apply_forward_bubble(
            extended, angles, angle_inc, self.bubble_radius_m
        )

        gaps = find_candidate_gaps(bubbled, self.min_gap_dist, self.min_gap_bins)
        target_idx = choose_overtaking_target(
            bubbled,
            angles,
            gaps,
            self.prev_steer,
            lane_bias=lane_bias,
            hysteresis_weight=self.hysteresis_weight,
        )

        target_angle = float(angles[target_idx])
        raw_steer = float(np.clip(target_angle * self.steer_gain, -self.max_steering, self.max_steering))
        raw_steer = side_clearance_guard(
            ranges, angles, raw_steer, min_side_dist=0.36, gain=0.85, max_steer=self.max_steering
        )

        steer = (1.0 - self.steer_alpha) * self.prev_steer + self.steer_alpha * raw_steer
        self.prev_steer = steer

        abs_steer = abs(steer)
        if abs_steer > 0.28 or front_dist < 1.5:
            speed = self.sharp_turn_speed
        elif abs_steer > 0.16 or front_dist < 2.8:
            speed = self.turn_speed
        elif abs_steer > 0.08 or front_dist < 4.6:
            speed = self.mid_speed
        else:
            speed = self.max_speed

        if fwd_min_dist < 0.90:
            speed = min(speed, 1.1)
        if fwd_min_dist < 0.42:
            speed = min(speed, 1.0)

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = self.frame_id
        drive_msg.drive.steering_angle = float(steer)
        drive_msg.drive.speed = float(speed)
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OpponentPaceController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive_pub.publish(AckermannDriveStamped())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
