import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run without RViz GUI when true',
    )
    headless = LaunchConfiguration('headless')

    pkg_dir = get_package_share_directory('f1tenth_gym_ros')
    config = os.path.join(pkg_dir, 'config', 'sim.yaml')
    config_dict = yaml.safe_load(open(config, 'r'))
    num_agent = int(config_dict['bridge']['ros__parameters']['num_agent'])

    bridge_node = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        parameters=[config],
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', os.path.join(pkg_dir, 'launch', 'gym_bridge.rviz')],
        condition=UnlessCondition(headless),
    )
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        parameters=[
            {'yaml_filename': config_dict['bridge']['ros__parameters']['map_path'] + '.yaml'},
            {'topic': 'map'},
            {'frame_id': 'map'},
            {'output': 'screen'},
            {'use_sim_time': True},
        ],
    )
    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['map_server']},
        ],
    )

    ld = LaunchDescription([headless_arg])
    ld.add_action(rviz_node)
    ld.add_action(bridge_node)
    ld.add_action(nav_lifecycle_node)
    ld.add_action(map_server_node)

    robot_specs = [
        ('ego_robot_state_publisher', 'ego_racecar.xacro', 'ego_robot_description'),
        ('opp_robot_state_publisher', 'opp_racecar.xacro', 'opp_robot_description'),
        ('car3_robot_state_publisher', 'car3_racecar.xacro', 'car3_robot_description'),
        ('car4_robot_state_publisher', 'car4_racecar.xacro', 'car4_robot_description'),
    ]
    for idx in range(num_agent):
        node_name, xacro_file, desc_topic = robot_specs[idx]
        ld.add_action(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name=node_name,
                parameters=[{
                    'robot_description': Command(['xacro ', os.path.join(pkg_dir, 'launch', xacro_file)])
                }],
                remappings=[('/robot_description', desc_topic)],
            )
        )

    ld.add_action(
        Node(
            package='controllers',
            executable='gap_node',
            name='reactive_node',
            output='screen',
        )
    )

    pace_specs = [
        ('opp_pace_node', '/opp_scan', '/opp_drive', 'opp_racecar/base_link', 2.20, 1.90, 1.60, 1.20, -0.06),
        ('car3_pace_node', '/car3_scan', '/car3_drive', 'car3_racecar/base_link', 2.25, 1.95, 1.60, 1.25, -0.05),
        ('car4_pace_node', '/car4_scan', '/car4_drive', 'car4_racecar/base_link', 2.30, 2.00, 1.65, 1.25, -0.04),
    ]
    for idx in range(max(0, num_agent - 1)):
        n_name, s_top, d_top, f_id, v_max, v_mid, v_turn, v_sharp, bias = pace_specs[idx]
        ld.add_action(
            Node(
                package='controllers',
                executable='opp_node',
                name=n_name,
                output='screen',
                parameters=[{
                    'scan_topic': s_top,
                    'drive_topic': d_top,
                    'frame_id': f_id,
                    'max_speed': v_max,
                    'mid_speed': v_mid,
                    'turn_speed': v_turn,
                    'sharp_turn_speed': v_sharp,
                    'lane_bias': bias,
                }],
            )
        )

    ld.add_action(
        Node(
            package='controllers',
            executable='lap_recorder',
            name='lap_recorder',
            output='screen',
        )
    )
    return ld
