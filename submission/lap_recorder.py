#!/usr/bin/env python3
import csv
import math
import os
import time
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class CenterlineTracker:
    """Tracks unwrapped arc-length progress s along a closed circuit centerline."""

    def __init__(self, csv_path: str):
        pts = np.loadtxt(csv_path, delimiter=',', comments='#')[:, :2]
        self.pts = pts
        diffs = np.diff(pts, axis=0, append=pts[:1])
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        self.s_nodes = np.concatenate(([0.0], np.cumsum(seg_lens[:-1])))
        self.total_len = float(np.sum(seg_lens))
        self.prev_s = None
        self.laps_offset = 0.0

    def update(self, x: float, y: float):
        d2 = (self.pts[:, 0] - x) ** 2 + (self.pts[:, 1] - y) ** 2
        idx = int(np.argmin(d2))
        s = float(self.s_nodes[idx])
        if self.prev_s is not None:
            ds = s - self.prev_s
            if ds < -0.5 * self.total_len:
                self.laps_offset += self.total_len
            elif ds > 0.5 * self.total_len:
                self.laps_offset -= self.total_len
        self.prev_s = s
        return self.laps_offset + s, s


class LapRecorder(Node):
    """Records 10 consecutive clean laps, collisions, and multi-car overtakes on Zandvoort."""

    def __init__(self):
        super().__init__('lap_recorder')

        self.declare_parameter(
            'centerline_path',
            os.path.expanduser('~/f1tenth_racetracks/Zandvoort/Zandvoort_centerline.csv'),
        )
        self.declare_parameter(
            'output_dir',
            os.path.expanduser('~/F1Tenth-Repository/assignment_results'),
        )
        self.declare_parameter('target_laps', 10)

        centerline_path = self.get_parameter('centerline_path').value
        self.output_dir = self.get_parameter('output_dir').value
        self.target_laps = int(self.get_parameter('target_laps').value)

        has_cl = os.path.exists(centerline_path)
        self.trackers = [CenterlineTracker(centerline_path) if has_cl else None for _ in range(4)]

        self.odom_sub = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.drive_sub = self.create_subscription(AckermannDriveStamped, '/drive', self.drive_callback, 10)

        other_odom_topics = ['/opp_racecar/odom', '/car3_racecar/odom', '/car4_racecar/odom']
        for idx, topic in enumerate(other_odom_topics, start=1):
            self.create_subscription(
                Odometry,
                topic,
                lambda msg, agent_idx=idx: self._other_odom_callback(agent_idx, msg),
                10,
            )

        col_topics = ['/ego_collision', '/opp_collision', '/car3_collision', '/car4_collision']
        for idx, topic in enumerate(col_topics):
            self.create_subscription(
                Bool,
                topic,
                lambda msg, agent_idx=idx: self._collision_callback(agent_idx, msg),
                10,
            )

        self.stop_pub = self.create_publisher(Bool, '/lap_run_stop', 10)

        os.makedirs(self.output_dir, exist_ok=True)
        self.csv_path = os.path.join(self.output_dir, 'lap_times.csv')
        self.report_path = os.path.join(self.output_dir, 'final_report.txt')

        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'lap', 'lap_time_s', 'cumulative_time_s',
            'lap_distance_m', 'avg_speed_mps', 'max_speed_mps',
            'ego_collision_free', 'all_cars_collision_free',
            'overtakes_in_lap', 'total_overtakes',
        ])
        self.csv_file.flush()

        self.initialized = False
        self.armed = False
        self.completed = False

        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_s = 0.0

        self.lap_distance = 0.0
        self.lap_count = 0
        self.consecutive_clean_laps = 0
        self.in_collision = [False] * 4
        self.lap_had_collision = [False] * 4
        self.total_collisions = [0] * 4

        self.total_s = [None] * 4
        self.overtake_armed = [False] * 4
        self.overtakes_in_lap = 0
        self.total_overtakes = 0
        self.overtake_events = []

        self.start_time = None
        self.last_lap_time = None
        self.current_max_speed = 0.0
        self.current_max_cmd = 0.0
        self.lap_records = []

        self.get_logger().info('Multi-Car Lap & Overtake Recorder ready (up to 4 cars).')

    def _collision_callback(self, idx: int, msg: Bool):
        collided = bool(msg.data)
        if collided and not self.in_collision[idx]:
            self.total_collisions[idx] += 1
            self.lap_had_collision[idx] = True
            if idx == 0:
                self.consecutive_clean_laps = 0
            self.get_logger().warn(
                f'CAR {idx + 1} COLLISION! Counts={self.total_collisions}'
            )
        self.in_collision[idx] = collided

    def drive_callback(self, msg: AckermannDriveStamped):
        self.current_max_cmd = max(self.current_max_cmd, abs(float(msg.drive.speed)))

    def _other_odom_callback(self, idx: int, msg: Odometry):
        if self.completed or self.trackers[idx] is None:
            return
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        self.total_s[idx], _ = self.trackers[idx].update(x, y)
        self._check_overtakes()

    def _check_overtakes(self):
        if self.total_s[0] is None or self.trackers[0] is None:
            return
        L = self.trackers[0].total_len
        for j in (1, 2, 3):
            if self.total_s[j] is None:
                continue
            w_gap = ((self.total_s[0] - self.total_s[j] + 0.5 * L) % L) - 0.5 * L
            if -15.0 <= w_gap <= -1.2:
                self.overtake_armed[j] = True
            elif self.overtake_armed[j] and 1.2 <= w_gap <= 15.0:
                self.overtake_armed[j] = False
                self.overtakes_in_lap += 1
                self.total_overtakes += 1
                elapsed = (time.monotonic() - self.start_time) if self.start_time else 0.0
                self.overtake_events.append((self.total_overtakes, j + 1, self.lap_count + 1, round(elapsed, 2)))
                self.get_logger().info(
                    f'CLEAN OVERTAKE #{self.total_overtakes}: Ego passed Car {j + 1} during Lap {self.lap_count + 1} at {elapsed:.1f}s!'
                )

    def odom_callback(self, msg: Odometry):
        if self.completed:
            return

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        speed = abs(float(msg.twist.twist.linear.x))
        self.current_max_speed = max(self.current_max_speed, speed)

        if self.trackers[0] is not None:
            self.total_s[0], _ = self.trackers[0].update(x, y)
            self._check_overtakes()

        if not self.initialized:
            self.start_x, self.start_y, self.start_yaw = x, y, yaw
            self.prev_x, self.prev_y = x, y
            self.prev_s = 0.0
            self.initialized = True
            self.get_logger().info(f'Start line set at x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}')
            return

        step = math.hypot(x - self.prev_x, y - self.prev_y)
        if step > 3.0:
            self.prev_x, self.prev_y = x, y
            return

        self.lap_distance += step

        dx = x - self.start_x
        dy = y - self.start_y
        longitudinal = dx * math.cos(self.start_yaw) + dy * math.sin(self.start_yaw)
        lateral = -dx * math.sin(self.start_yaw) + dy * math.cos(self.start_yaw)
        heading_cos = math.cos(yaw - self.start_yaw)

        if self.start_time is None and (math.hypot(dx, dy) > 0.25 or speed > 0.15):
            self.start_time = time.monotonic()
            self.last_lap_time = self.start_time
            self.get_logger().info('Timer started: vehicle movement detected.')

        if self.start_time is not None and longitudinal > 5.0 and self.lap_distance > 5.0:
            self.armed = True

        crossed_forward = (
            self.armed
            and self.prev_s < 0.0
            and longitudinal >= 0.0
            and abs(lateral) < 3.5
            and heading_cos > 0.4
            and self.lap_distance > 280.0
        )

        if crossed_forward and self.start_time is not None:
            now = time.monotonic()
            lap_time = now - self.last_lap_time
            cumulative = now - self.start_time
            avg_speed = self.lap_distance / lap_time if lap_time > 0.0 else 0.0
            ego_clean = not self.lap_had_collision[0]
            all_clean = not any(self.lap_had_collision)

            self.lap_count += 1
            if ego_clean:
                self.consecutive_clean_laps += 1
            else:
                self.consecutive_clean_laps = 0

            self.lap_records.append({
                'lap': self.lap_count,
                'time': lap_time,
                'cumulative': cumulative,
                'distance': self.lap_distance,
                'avg_speed': avg_speed,
                'max_speed': self.current_max_speed,
                'ego_clean': ego_clean,
                'all_clean': all_clean,
                'overtakes': self.overtakes_in_lap,
                'total_overtakes': self.total_overtakes,
            })

            self.csv_writer.writerow([
                self.lap_count, f'{lap_time:.3f}', f'{cumulative:.3f}',
                f'{self.lap_distance:.3f}', f'{avg_speed:.3f}', f'{self.current_max_speed:.3f}',
                ego_clean, all_clean, self.overtakes_in_lap, self.total_overtakes,
            ])
            self.csv_file.flush()

            self.get_logger().info(
                f'LAP {self.lap_count} | Clean Streak: {self.consecutive_clean_laps}/{self.target_laps} | '
                f'Time: {lap_time:.2f}s | Avg: {avg_speed:.2f} m/s | Dist: {self.lap_distance:.1f}m | '
                f'Overtakes: {self.overtakes_in_lap} (Total: {self.total_overtakes})'
            )

            self.last_lap_time = now
            self.lap_distance = 0.0
            self.current_max_speed = speed
            self.current_max_cmd = 0.0
            self.lap_had_collision = [False] * 4
            self.overtakes_in_lap = 0
            self.armed = False

            if self.consecutive_clean_laps >= self.target_laps:
                self.completed = True
                self.write_final_report(cumulative)
                stop_msg = Bool()
                stop_msg.data = True
                self.stop_pub.publish(stop_msg)

        self.prev_x, self.prev_y = x, y
        self.prev_s = longitudinal

    def write_final_report(self, total_time: float):
        clean_laps = [r for r in self.lap_records if r['ego_clean']][-self.target_laps:]
        fastest = min(r['time'] for r in clean_laps)
        with open(self.report_path, 'w') as f:
            f.write('F1TENTH ZANDVOORT MULTI-CAR OVERTAKING REACTIVE CONTROLLER REPORT\n')
            f.write('=================================================================\n\n')
            f.write('Track: Zandvoort (6 Static Obstacles + 4 Cars Inside Track)\n')
            f.write(f'Consecutive Collision-Free Laps (Ego): {self.consecutive_clean_laps}/{self.target_laps}\n')
            f.write(f'Fastest Clean Lap: {fastest:.3f} s\n')
            f.write(f'Total Elapsed Time: {total_time:.3f} s\n')
            f.write(f'Total Collisions Per Car (C1..C4): {self.total_collisions}\n')
            f.write(f'Total Clean Overtakes Inside Track: {self.total_overtakes}\n\n')
            for r in clean_laps:
                f.write(
                    f"Lap {r['lap']}: {r['time']:.3f} s | "
                    f"Avg: {r['avg_speed']:.2f} m/s | Dist: {r['distance']:.2f} m | "
                    f"Overtakes: {r['overtakes']}\n"
                )
            if self.overtake_events:
                f.write('\nOvertake Events:\n')
                for idx, target_car, lap_num, t_s in self.overtake_events:
                    f.write(f'  Overtake #{idx}: Ego passed Car {target_car} on Lap {lap_num} at {t_s:.2f} s\n')
        self.get_logger().info(
            f'{self.target_laps} CONSECUTIVE CLEAN LAPS DONE! '
            f'Fastest: {fastest:.3f}s | Overtakes: {self.total_overtakes} -> {self.report_path}'
        )

    def destroy_node(self):
        if hasattr(self, 'csv_file') and not self.csv_file.closed:
            self.csv_file.close()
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
