#!/usr/bin/env python3
import math
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool


class SafeGap(Node):
    def __init__(self):
        super().__init__('safe_gap_controller')

        self.pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )

        self.sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        self.collision_sub = self.create_subscription(
            Bool, '/ego_collision', self.collision_callback, 10
        )

        self.collision = False
        self.prev_steer = 0.0
        self.last_scan_time = self.get_clock().now()

        self.timer = self.create_timer(0.1, self.watchdog)

        self.get_logger().info(
            'Safe obstacle-aware Follow-the-Gap controller started'
        )

    def publish_drive(self, speed, steering):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)
        msg.drive.acceleration = 1.0
        self.pub.publish(msg)

    def collision_callback(self, msg):
        self.collision = msg.data
        if self.collision:
            self.publish_drive(0.0, 0.0)
            self.get_logger().error('COLLISION DETECTED - STOPPING')

    def watchdog(self):
        age = (self.get_clock().now() - self.last_scan_time).nanoseconds / 1e9
        if age > 0.5:
            self.publish_drive(0.0, 0.0)

    def scan_callback(self, msg):
        self.last_scan_time = self.get_clock().now()

        if self.collision:
            self.publish_drive(0.0, 0.0)
            return

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if len(ranges) < 100:
            self.publish_drive(0.0, 0.0)
            return

        # Treat invalid readings as maximum range, not zero.
        max_range = min(float(msg.range_max), 12.0)
        valid = np.isfinite(ranges) & (ranges > 0.05)
        ranges = np.where(valid, ranges, max_range)
        ranges = np.clip(ranges, 0.05, max_range)

        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        # Use the forward field of view only.
        mask = np.abs(angles) <= 1.75
        indices = np.where(mask)[0]

        if len(indices) < 50:
            self.publish_drive(0.0, 0.0)
            return

        r = ranges[indices].copy()
        a = angles[indices]

        # Smooth isolated noisy readings.
        padded = np.pad(r, (2, 2), mode='edge')
        r = np.array([
            np.median(padded[i:i+5])
            for i in range(len(r))
        ])

        # Inflate every nearby obstacle by the vehicle safety radius.
        original_ranges = r.copy()
        blocked = np.zeros(len(r), dtype=bool)

        for obstacle_index in np.where(original_ranges < 3.0)[0]:
            obstacle_distance = max(
                float(original_ranges[obstacle_index]), 0.15
            )

            bubble_angle = math.atan2(0.45, obstacle_distance)
            bubble_width = max(
                3,
                int(math.ceil(
                    bubble_angle / abs(msg.angle_increment)
                ))
            )

            left = max(0, obstacle_index - bubble_width)
            right = min(len(r), obstacle_index + bubble_width + 1)
            blocked[left:right] = True

        r[blocked] = 0.0

        # Only sufficiently clear, obstacle-inflated regions are eligible.
        free = (r >= 3.0) & (~blocked)

        best_start = -1
        best_end = -1
        best_score = -1.0

        start = None
        for i, is_free in enumerate(free):
            if is_free and start is None:
                start = i
            elif not is_free and start is not None:
                length = i - start
                if length >= 70:
                    center = (start + i - 1) // 2
                    score = length + 2.0 * math.exp(-abs(a[center]) * 1.5)
                    if score > best_score:
                        best_score = score
                        best_start, best_end = start, i - 1
                start = None

        if start is not None:
            length = len(r) - start
            if length >= 70:
                center = (start + len(r) - 1) // 2
                score = length + 2.0 * math.exp(-abs(a[center]) * 1.5)
                if score > best_score:
                    best_start, best_end = start, len(r) - 1

        if best_start < 0:
            self.publish_drive(0.0, 0.0)
            return

        # Choose a point inside the selected gap, balancing clearance
        # and keeping the target near the forward direction.
        candidates = np.arange(best_start, best_end + 1)
        scores = r[candidates] - 1.0 * np.abs(a[candidates])
        target_index = candidates[int(np.argmax(scores))]

        target_angle = float(a[target_index])
        steering = float(np.clip(0.75 * target_angle, -0.38, 0.38))

        # Smooth steering without allowing excessive delay.
        steering = 0.65 * self.prev_steer + 0.35 * steering
        self.prev_steer = steering

        # Use original LiDAR distances for speed control.
        # Keep inflated ranges exclusively for obstacle and gap selection.
        front = original_ranges[np.abs(a) < 0.26]
        front_min = float(np.min(front)) if len(front) else 0.0

        # Conservative initial speed for obstacle testing.
        if front_min < 0.65:
            speed = 0.0
        elif front_min < 1.2:
            speed = 0.5
        elif front_min < 1.8:
            speed = 0.8
        elif abs(steering) > 0.30:
            speed = 0.8
        elif abs(steering) > 0.20:
            speed = 1.0
        elif abs(steering) > 0.10:
            speed = 1.3
        else:
            speed = 1.6

        self.get_logger().info(
            f'Front={front_min:.2f}m Steering={steering:.3f} '
            f'Speed={speed:.1f}m/s'
        )

        self.publish_drive(speed, steering)


def main():
    rclpy.init()
    node = SafeGap()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_drive(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
