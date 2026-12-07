# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import Twist
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Transform
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster

import gym
import numpy as np
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        self.declare_parameter('ego_namespace', 'ego_racecar')
        self.declare_parameter('ego_odom_topic', 'odom')
        self.declare_parameter('ego_opp_odom_topic', 'opp_odom')
        self.declare_parameter('ego_scan_topic', 'scan')
        self.declare_parameter('ego_drive_topic', 'drive')

        self.declare_parameter('opp_namespace', 'opp_racecar')
        self.declare_parameter('opp_odom_topic', 'odom')
        self.declare_parameter('opp_ego_odom_topic', 'opp_odom')
        self.declare_parameter('opp_scan_topic', 'opp_scan')
        self.declare_parameter('opp_drive_topic', 'opp_drive')

        self.declare_parameter('car3_namespace', 'car3_racecar')
        self.declare_parameter('car3_odom_topic', 'odom')
        self.declare_parameter('car3_scan_topic', 'car3_scan')
        self.declare_parameter('car3_drive_topic', 'car3_drive')

        self.declare_parameter('car4_namespace', 'car4_racecar')
        self.declare_parameter('car4_odom_topic', 'odom')
        self.declare_parameter('car4_scan_topic', 'car4_scan')
        self.declare_parameter('car4_drive_topic', 'car4_drive')

        self.declare_parameter('scan_distance_to_base_link', 0.0)
        self.declare_parameter('scan_fov', 0.0)
        self.declare_parameter('scan_beams', 0)

        self.declare_parameter('map_path', '')
        self.declare_parameter('map_img_ext', '')

        self.declare_parameter('num_agent', 0)

        self.declare_parameter('sx', 0.0)
        self.declare_parameter('sy', 0.0)
        self.declare_parameter('stheta', 0.0)

        self.declare_parameter('sx1', 0.0)
        self.declare_parameter('sy1', 0.0)
        self.declare_parameter('stheta1', 0.0)

        self.declare_parameter('sx2', 0.0)
        self.declare_parameter('sy2', 0.0)
        self.declare_parameter('stheta2', 0.0)

        self.declare_parameter('sx3', 0.0)
        self.declare_parameter('sy3', 0.0)
        self.declare_parameter('stheta3', 0.0)

        self.declare_parameter('kb_teleop', False)

        num_agents = self.get_parameter('num_agent').value
        if type(num_agents) != int:
            raise ValueError('num_agents should be an int.')
        if num_agents < 1 or num_agents > 4:
            raise ValueError('num_agents should be between 1 and 4.')
        self.num_agents = num_agents

        self.env = gym.make(
            'f110_gym:f110-v0',
            map=self.get_parameter('map_path').value,
            map_ext=self.get_parameter('map_img_ext').value,
            num_agents=num_agents,
        )

        scan_fov = self.get_parameter('scan_fov').value
        scan_beams = self.get_parameter('scan_beams').value
        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / scan_beams
        self.scan_distance_to_base_link = self.get_parameter('scan_distance_to_base_link').value

        prefixes = ['ego', 'opp', 'car3', 'car4']
        pose_keys = [
            ('sx', 'sy', 'stheta'),
            ('sx1', 'sy1', 'stheta1'),
            ('sx2', 'sy2', 'stheta2'),
            ('sx3', 'sy3', 'stheta3'),
        ]
        collision_topics = ['/ego_collision', '/opp_collision', '/car3_collision', '/car4_collision']

        self.agents = []
        init_poses = []
        for idx in range(num_agents):
            pref = prefixes[idx]
            kx, ky, kth = pose_keys[idx]
            pose = [
                float(self.get_parameter(kx).value),
                float(self.get_parameter(ky).value),
                float(self.get_parameter(kth).value),
            ]
            init_poses.append(pose)
            ns = self.get_parameter(f'{pref}_namespace').value
            scan_topic = self.get_parameter(f'{pref}_scan_topic').value
            odom_topic = ns + '/' + self.get_parameter(f'{pref}_odom_topic').value
            drive_topic = self.get_parameter(f'{pref}_drive_topic').value

            self.agents.append({
                'idx': idx,
                'prefix': pref,
                'namespace': ns,
                'pose': list(pose),
                'speed': [0.0, 0.0, 0.0],
                'requested_speed': 0.0,
                'steer': 0.0,
                'drive_published': False,
                'scan': [],
                'scan_pub': self.create_publisher(LaserScan, scan_topic, 10),
                'odom_pub': self.create_publisher(Odometry, odom_topic, 10),
                'collision_pub': self.create_publisher(Bool, collision_topics[idx], 10),
            })

            self.create_subscription(
                AckermannDriveStamped,
                drive_topic,
                lambda msg, agent_idx=idx: self._agent_drive_callback(agent_idx, msg),
                10,
            )

        self.has_opp = num_agents >= 2
        self.ego_namespace = self.agents[0]['namespace']
        self.ego_pose = self.agents[0]['pose']

        self.obs, _, self.done, _ = self.env.reset(np.array(init_poses))
        for idx in range(num_agents):
            self.agents[idx]['scan'] = list(self.obs['scans'][idx])

        if self.has_opp:
            ego_opp_odom_topic = self.ego_namespace + '/' + self.get_parameter('ego_opp_odom_topic').value
            opp_ego_odom_topic = self.agents[1]['namespace'] + '/' + self.get_parameter('opp_ego_odom_topic').value
            self.ego_opp_odom_pub = self.create_publisher(Odometry, ego_opp_odom_topic, 10)
            self.opp_ego_odom_pub = self.create_publisher(Odometry, opp_ego_odom_topic, 10)

        self.br = TransformBroadcaster(self)
        self._publish_collision_status()

        self.ego_reset_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.ego_reset_callback, 10
        )
        if self.has_opp:
            self.opp_reset_sub = self.create_subscription(
                PoseStamped, '/goal_pose', self.opp_reset_callback, 10
            )
        if self.get_parameter('kb_teleop').value:
            self.teleop_sub = self.create_subscription(
                Twist, '/cmd_vel', self.teleop_callback, 10
            )

        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.timer = self.create_timer(0.004, self.timer_callback)

    def _agent_drive_callback(self, idx, drive_msg):
        self.agents[idx]['requested_speed'] = drive_msg.drive.speed
        self.agents[idx]['steer'] = drive_msg.drive.steering_angle
        self.agents[idx]['drive_published'] = True

    def ego_reset_callback(self, pose_msg):
        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        rqx = pose_msg.pose.pose.orientation.x
        rqy = pose_msg.pose.pose.orientation.y
        rqz = pose_msg.pose.pose.orientation.z
        rqw = pose_msg.pose.pose.orientation.w
        _, _, rtheta = euler.quat2euler([rqw, rqx, rqy, rqz], axes='sxyz')

        self.agents[0]['requested_speed'] = 0.0
        self.agents[0]['steer'] = 0.0
        self.agents[0]['drive_published'] = True

        poses = [[rx, ry, rtheta]]
        for idx in range(1, self.num_agents):
            poses.append([
                self.obs['poses_x'][idx],
                self.obs['poses_y'][idx],
                self.obs['poses_theta'][idx],
            ])
        self.obs, _, self.done, _ = self.env.reset(np.array(poses))
        self._update_sim_state()
        self._publish_collision_status()

    def opp_reset_callback(self, pose_msg):
        if self.has_opp:
            rx = pose_msg.pose.position.x
            ry = pose_msg.pose.position.y
            rqx = pose_msg.pose.orientation.x
            rqy = pose_msg.pose.orientation.y
            rqz = pose_msg.pose.orientation.z
            rqw = pose_msg.pose.orientation.w
            _, _, rtheta = euler.quat2euler([rqw, rqx, rqy, rqz], axes='sxyz')
            poses = [list(self.agents[0]['pose']), [rx, ry, rtheta]]
            for idx in range(2, self.num_agents):
                poses.append(list(self.agents[idx]['pose']))
            self.obs, _, self.done, _ = self.env.reset(np.array(poses))
            self._update_sim_state()
            self._publish_collision_status()

    def teleop_callback(self, twist_msg):
        self.agents[0]['drive_published'] = True
        self.agents[0]['requested_speed'] = twist_msg.linear.x
        if twist_msg.angular.z > 0.0:
            self.agents[0]['steer'] = 0.3
        elif twist_msg.angular.z < 0.0:
            self.agents[0]['steer'] = -0.3
        else:
            self.agents[0]['steer'] = 0.0

    def _publish_collision_status(self):
        for idx, ag in enumerate(self.agents):
            msg = Bool()
            msg.data = bool(self.obs['collisions'][idx])
            ag['collision_pub'].publish(msg)

    def drive_timer_callback(self):
        if all(ag['drive_published'] for ag in self.agents):
            actions = np.array([[ag['steer'], ag['requested_speed']] for ag in self.agents])
            self.obs, _, self.done, _ = self.env.step(actions)
        self._publish_collision_status()
        self._update_sim_state()

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()

        for ag in self.agents:
            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = ag['namespace'] + '/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.0
            scan.range_max = 30.0
            scan.ranges = ag['scan']
            ag['scan_pub'].publish(scan)

        self._publish_odom(ts)
        self._publish_transforms(ts)
        self._publish_laser_transforms(ts)
        self._publish_wheel_transforms(ts)

    def _update_sim_state(self):
        for idx, ag in enumerate(self.agents):
            ag['scan'] = list(self.obs['scans'][idx])
            ag['pose'][0] = self.obs['poses_x'][idx]
            ag['pose'][1] = self.obs['poses_y'][idx]
            ag['pose'][2] = self.obs['poses_theta'][idx]
            ag['speed'][0] = self.obs['linear_vels_x'][idx]
            ag['speed'][1] = self.obs['linear_vels_y'][idx]
            ag['speed'][2] = self.obs['ang_vels_z'][idx]

    def _build_odom_msg(self, ag, ts):
        odom = Odometry()
        odom.header.stamp = ts
        odom.header.frame_id = 'map'
        odom.child_frame_id = ag['namespace'] + '/base_link'
        odom.pose.pose.position.x = ag['pose'][0]
        odom.pose.pose.position.y = ag['pose'][1]
        quat = euler.euler2quat(0.0, 0.0, ag['pose'][2], axes='sxyz')
        odom.pose.pose.orientation.x = quat[1]
        odom.pose.pose.orientation.y = quat[2]
        odom.pose.pose.orientation.z = quat[3]
        odom.pose.pose.orientation.w = quat[0]
        odom.twist.twist.linear.x = ag['speed'][0]
        odom.twist.twist.linear.y = ag['speed'][1]
        odom.twist.twist.angular.z = ag['speed'][2]
        return odom

    def _publish_odom(self, ts):
        odoms = [self._build_odom_msg(ag, ts) for ag in self.agents]
        for ag, odom in zip(self.agents, odoms):
            ag['odom_pub'].publish(odom)
        if self.has_opp:
            self.opp_ego_odom_pub.publish(odoms[0])
            self.ego_opp_odom_pub.publish(odoms[1])

    def _publish_transforms(self, ts):
        for ag in self.agents:
            t = Transform()
            t.translation.x = ag['pose'][0]
            t.translation.y = ag['pose'][1]
            t.translation.z = 0.0
            quat = euler.euler2quat(0.0, 0.0, ag['pose'][2], axes='sxyz')
            t.rotation.x = quat[1]
            t.rotation.y = quat[2]
            t.rotation.z = quat[3]
            t.rotation.w = quat[0]

            t_stamped = TransformStamped()
            t_stamped.transform = t
            t_stamped.header.stamp = ts
            t_stamped.header.frame_id = 'map'
            t_stamped.child_frame_id = ag['namespace'] + '/base_link'
            self.br.sendTransform(t_stamped)

    def _publish_wheel_transforms(self, ts):
        for ag in self.agents:
            wheel_ts = TransformStamped()
            wheel_quat = euler.euler2quat(0.0, 0.0, ag['steer'], axes='sxyz')
            wheel_ts.transform.rotation.x = wheel_quat[1]
            wheel_ts.transform.rotation.y = wheel_quat[2]
            wheel_ts.transform.rotation.z = wheel_quat[3]
            wheel_ts.transform.rotation.w = wheel_quat[0]
            wheel_ts.header.stamp = ts
            wheel_ts.header.frame_id = ag['namespace'] + '/front_left_hinge'
            wheel_ts.child_frame_id = ag['namespace'] + '/front_left_wheel'
            self.br.sendTransform(wheel_ts)
            wheel_ts.header.frame_id = ag['namespace'] + '/front_right_hinge'
            wheel_ts.child_frame_id = ag['namespace'] + '/front_right_wheel'
            self.br.sendTransform(wheel_ts)

    def _publish_laser_transforms(self, ts):
        for ag in self.agents:
            scan_ts = TransformStamped()
            scan_ts.transform.translation.x = self.scan_distance_to_base_link
            scan_ts.transform.rotation.w = 1.0
            scan_ts.header.stamp = ts
            scan_ts.header.frame_id = ag['namespace'] + '/base_link'
            scan_ts.child_frame_id = ag['namespace'] + '/laser'
            self.br.sendTransform(scan_ts)


def main(args=None):
    rclpy.init(args=args)
    gym_bridge = GymBridge()
    rclpy.spin(gym_bridge)


if __name__ == '__main__':
    main()
