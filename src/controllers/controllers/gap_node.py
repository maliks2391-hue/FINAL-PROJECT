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


class ReactiveFollowGap(Node):
    """Disparity Extender + Follow-the-Gap reactive overtaking controller for F1Tenth."""

    def __init__(self):
        super().__init__('reactive_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')
        scan_topic = self.get_parameter('scan_topic').value
        drive_topic = self.get_parameter('drive_topic').value

        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.lidar_callback, 10
        )
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, drive_topic, 10
        )

        # Tuned for Zandvoort (2.2m width, 6 static obstacles, 4-car overtaking)
        self.max_range = 12.0
        self.fov_half_angle = float(np.deg2rad(85.0))
        self.disparity_threshold = 0.35
        self.car_half_width = 0.27
        self.bubble_radius_m = 0.30
        self.min_gap_dist = 1.22
        self.min_gap_bins = 26
        self.max_steering = 0.4189

        self.max_speed = 6.2
        self.mid_speed = 4.4
        self.turn_speed = 2.9
        self.sharp_turn_speed = 2.1

        self.prev_steer = 0.0
        self.get_logger().info(
            f'Zandvoort Multi-Car Overtaking controller started ({scan_topic} -> {drive_topic}).'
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

        extended = extend_disparities(
            ranges, angle_inc, self.disparity_threshold, self.car_half_width
        )
        bubbled = apply_forward_bubble(
            extended, angles, angle_inc, self.bubble_radius_m
        )

        gaps = find_candidate_gaps(bubbled, self.min_gap_dist, self.min_gap_bins)
        target_idx = choose_overtaking_target(
            bubbled, angles, gaps, self.prev_steer, lane_bias=0.0, hysteresis_weight=0.55
        )

        target_angle = float(angles[target_idx])
        raw_steer = float(np.clip(target_angle * 0.90, -self.max_steering, self.max_steering))
        raw_steer = side_clearance_guard(
            ranges, angles, raw_steer, min_side_dist=0.36, gain=0.85, max_steer=self.max_steering
        )

        steer = 0.55 * self.prev_steer + 0.45 * raw_steer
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

        # Yield briefly when pinched side-by-side approaching an obstacle
        if front_dist < 2.2 and min(left_clear, right_clear) < 0.50:
            speed = min(speed, 1.3)
        if front_dist < 1.4:
            speed = min(speed, 1.2)
        if fwd_min_dist < 0.42:
            speed = min(speed, 1.0)

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = 'ego_racecar/base_link'
        drive_msg.drive.steering_angle = float(steer)
        drive_msg.drive.speed = float(speed)
        self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveFollowGap()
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
