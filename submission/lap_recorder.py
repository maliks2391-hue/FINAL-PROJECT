import os
import csv
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool


class LapRecorder(Node):
    def __init__(self):
        super().__init__('lap_recorder')

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )
        self.stop_pub = self.create_publisher(
            Bool, '/lap_run_stop', 10
        )

        self.odom_sub = self.create_subscription(
            Odometry, '/ego_racecar/odom', self.odom_callback, 10
        )
        self.drive_sub = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_callback, 10
        )
        self.collision_sub = self.create_subscription(
            Bool, '/ego_collision', self.collision_callback, 10
        )

        self.target_laps = 10
        self.time_limit = 300.0
        self.min_lap_distance = 300.0
        self.max_start_lateral = 1.3
        self.arm_longitudinal = 5.0
        self.min_heading_cos = 0.5
        self.lap_count = 0
        self.initialized = False
        self.armed = False
        self.finished = False
        self.stop_repeats = 0
        self.start_time = None
        self.last_lap_time = None
        self.previous_x = None
        self.previous_y = None
        self.previous_s = None
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.lap_distance = 0.0
        self.total_distance = 0.0
        self.max_speed = 0.0
        self.max_commanded_speed = 0.0
        self.records = []
        self.result = 'RUNNING'
        self.collision_seen = False

        out = os.path.expanduser('~/F1Tenth-Repository/assignment_results')
        os.makedirs(out, exist_ok=True)
        self.csv_path = os.path.join(out, 'lap_times.csv')
        self.report_path = os.path.join(out, 'final_report.txt')

        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow([
            'lap', 'lap_time_seconds', 'cumulative_time_seconds',
            'lap_distance_m', 'average_speed_mps',
            'maximum_speed_mps', 'maximum_commanded_speed_mps'
        ])
        self.csv_file.flush()

        self.timer = self.create_timer(0.1, self.check_time_limit)
        self.get_logger().info(
            'Lap recorder ready. Waiting for car movement; car is not commanded to move.'
        )

    def publish_zero(self):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.speed = 0.0
        msg.drive.steering_angle = 0.0
        self.drive_pub.publish(msg)

    def drive_callback(self, msg):
        self.max_commanded_speed = max(
            self.max_commanded_speed, abs(float(msg.drive.speed))
        )

    def collision_callback(self, msg):
        if msg.data and not self.finished:
            self.collision_seen = True
            self.finish('COLLISION')

    def check_time_limit(self):
        if self.finished:
            if self.stop_repeats < 10 and rclpy.ok():
                stop_msg = Bool()
                stop_msg.data = True
                self.stop_pub.publish(stop_msg)
                self.publish_zero()
                self.stop_repeats += 1
            return
        if self.start_time is not None:
            elapsed = time.monotonic() - self.start_time
            if elapsed >= self.time_limit:
                self.finish('TIME LIMIT REACHED')

    def finish(self, reason):
        if self.finished:
            return
        self.finished = True
        self.result = reason

        # Tell the controller to stop permanently.
        stop_msg = Bool()
        stop_msg.data = True
        for _ in range(5):
            self.stop_pub.publish(stop_msg)
            self.publish_zero()

        self.csv_file.flush()
        self.write_report()
        log_fn = (
            self.get_logger().info
            if reason == '10 LAPS COMPLETED'
            else self.get_logger().error
        )
        log_fn(
            f'RUN STOPPED: {reason}. Laps recorded: {self.lap_count}'
        )

    def odom_callback(self, msg):
        if self.finished:
            return

        p = msg.pose.pose.position
        x, y = float(p.x), float(p.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        speed = abs(float(msg.twist.twist.linear.x))
        self.max_speed = max(self.max_speed, speed)

        if not self.initialized:
            self.start_yaw = yaw
            self.start_x, self.start_y = x, y
            self.previous_x, self.previous_y = x, y
            self.previous_s = 0.0
            self.initialized = True
            self.get_logger().info(
                f'Start reference recorded: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}'
            )
            return

        step = math.hypot(x - self.previous_x, y - self.previous_y)
        if step > 3.0:
            self.get_logger().warn(
                f'Ignoring sudden odometry jump of {step:.2f} m (pose reset).'
            )
            self.previous_x, self.previous_y = x, y
            return

        self.total_distance += step
        self.lap_distance += step

        dx = x - self.start_x
        dy = y - self.start_y
        longitudinal = (
            dx * math.cos(self.start_yaw) +
            dy * math.sin(self.start_yaw)
        )
        lateral = (
            -dx * math.sin(self.start_yaw) +
            dy * math.cos(self.start_yaw)
        )
        heading_alignment = math.cos(yaw - self.start_yaw)

        # Start the clock only after actual movement begins.
        if self.start_time is None and (
            math.hypot(dx, dy) > 0.25 or speed > 0.10
        ):
            self.start_time = time.monotonic()
            self.last_lap_time = self.start_time
            self.get_logger().info('Run timer started: car movement detected.')

        if (
            self.start_time is not None
            and longitudinal > self.arm_longitudinal
            and self.lap_distance > self.arm_longitudinal
        ):
            self.armed = True

        # Count a lap only after completing a full-track distance and crossing
        # inside the start-straight corridor in the forward race direction.
        crossed = (
            self.armed
            and self.previous_s is not None
            and self.previous_s > 0.0
            and longitudinal <= 0.0
            and abs(lateral) < self.max_start_lateral
            and heading_alignment > self.min_heading_cos
            and self.lap_distance > self.min_lap_distance
        )

        if crossed and self.start_time is not None:
            now = time.monotonic()
            lap_time = now - self.last_lap_time
            cumulative = now - self.start_time
            distance = self.lap_distance

            if lap_time > 0:
                average_speed = distance / lap_time
            else:
                average_speed = 0.0

            self.lap_count += 1
            row = [
                self.lap_count, round(lap_time, 3),
                round(cumulative, 3), round(distance, 3),
                round(average_speed, 3), round(self.max_speed, 3),
                round(self.max_commanded_speed, 3)
            ]
            self.writer.writerow(row)
            self.csv_file.flush()
            self.records.append(row)

            self.get_logger().info(
                f'LAP {self.lap_count}/{self.target_laps}: '
                f'{lap_time:.2f}s | total {cumulative:.2f}s'
            )

            self.last_lap_time = now
            self.lap_distance = 0.0
            self.max_speed = speed
            self.max_commanded_speed = 0.0
            self.armed = False

            if self.lap_count >= self.target_laps:
                self.finish('10 LAPS COMPLETED')

        self.previous_x, self.previous_y = x, y
        self.previous_s = longitudinal

    def write_report(self):
        elapsed = (
            time.monotonic() - self.start_time
            if self.start_time is not None else 0.0
        )
        fastest = min(
            (r[1] for r in self.records), default=None
        )

        with open(self.report_path, 'w') as f:
            f.write('F1TENTH ZANDVOORT LAP REPORT\n')
            f.write('============================\n')
            f.write(f'Result: {self.result}\n')
            f.write(f'Laps recorded: {self.lap_count}/{self.target_laps}\n')
            f.write(f'Elapsed time: {elapsed:.3f} seconds\n')
            f.write(f'Time limit: {self.time_limit:.1f} seconds\n')
            f.write(f'Collision detected: {self.collision_seen}\n')
            f.write(f'Total odometry distance: {self.total_distance:.3f} m\n')
            f.write(
                f'Fastest lap: {fastest:.3f} seconds\n'
                if fastest is not None else 'Fastest lap: Not recorded\n'
            )
            f.write('\nLap times:\n')
            for r in self.records:
                f.write(f'Lap {r[0]}: {r[1]:.3f} seconds\n')
            f.write(
                '\nNote: Collision-free completion is valid only if '
                'the simulator collision monitor remained operational '
                'throughout the run.\n'
            )

    def destroy_node(self):
        try:
            self.csv_file.flush()
            self.csv_file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LapRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
