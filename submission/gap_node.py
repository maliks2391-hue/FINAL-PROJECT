#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped

class SafeGap(Node):
    def __init__(self):
        super().__init__('safe_gap_controller')
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan, 10)
        self.prev_steer = 0.0
        self.get_logger().info('Stable Follow Gap started')

    def scan(self, msg):
        r = np.array(msg.ranges, dtype=np.float32)
        if len(r) < 10:
            return

        r = np.nan_to_num(r, nan=0.0, posinf=8.0)
        r = np.clip(r, 0.05, 8.0)

        # Ignore extreme scan edges
        mid = len(r)//2
        r[:80] = 0.0
        r[-80:] = 0.0

        # Safety bubble around nearest obstacle
        safe_r = np.maximum(r, 0.05)
        closest = int(np.argmin(safe_r))
        bubble = max(5, min(30, int(0.4/(max(r[closest],0.2)*abs(msg.angle_increment)))))
        r[max(0,closest-bubble):min(len(r),closest+bubble+1)] = 0.0

        free = r > 1.5
        best_start = best_end = -1
        best_len = 0
        start = None
        for i, v in enumerate(free):
            if v and start is None:
                start = i
            elif not v and start is not None:
                if i-start > best_len:
                    best_start, best_end, best_len = start, i-1, i-start
                start = None
        if start is not None and len(r)-start > best_len:
            best_start, best_end, best_len = start, len(r)-1, len(r)-start

        if best_len < 10:
            target = mid
        else:
            gap = r[best_start:best_end+1]
            target = best_start + int(np.argmax(gap))

        angle = msg.angle_min + target*msg.angle_increment
        steer = float(np.clip(angle*0.6, -0.35, 0.35))
        steer = 0.8*self.prev_steer + 0.2*steer
        self.prev_steer = steer

        speed = 2.0 if abs(steer) > 0.22 else 3.0 if abs(steer) > 0.12 else 4.0

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.drive.steering_angle = steer
        out.drive.speed = speed
        out.drive.acceleration = 1.0
        self.pub.publish(out)

def main():
    rclpy.init()
    node = SafeGap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = AckermannDriveStamped()
        node.pub.publish(stop)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
