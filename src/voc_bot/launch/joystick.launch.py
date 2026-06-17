import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # 1. JOY NODE
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'device_id': 0,
            'deadzone': 0.20,
            'autorepeat_rate': 20.0,
            'use_sim_time': use_sim_time
        }]
    )

    # 2. TELEOP NODE (Structured nested parameter dictionary)
    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        parameters=[{
            'axis_linear': {
                'x': 1
            },
            'scale_linear': {
                'x': 0.4
            },
            'axis_angular': {
                'yaw': 3
            },
            'scale_angular': {
                'yaw': 0.8
            },
            'require_enable_button': False,
            'use_sim_time': use_sim_time
        }],
        remappings=[('/cmd_vel', '/cmd_vel')]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'),
        joy_node,
        teleop_node
    ])