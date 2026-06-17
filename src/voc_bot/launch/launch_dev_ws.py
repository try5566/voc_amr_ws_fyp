import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'voc_bot'

    # 1. Robot State Publisher (Static TF structures from URDF)
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory(package_name), 'launch', 'rsp.launch.py'
        )]),
        launch_arguments={'use_sim_time': 'false', 'use_ros2_control': 'false'}.items()
    )

    # 2. ESP32 Bridge (Hardware interface providing true /joint_states)
    esp32_bridge = Node(
        package=package_name,
        executable="esp32_bridge.py",
        output="screen"
    )

    # 3. Odometry Node (Calculates metrics and broadcasts 'odom' -> 'base_footprint')
    odometry_node = Node(
        package=package_name,
        executable="odometry_node.py",
        output="screen",
        parameters=[{
            'wheel_radius': 0.033,
            'wheel_base': 0.190,
            'ticks_per_rev': 616,
            'use_sim_time': False
        }]
    )

    # 4. LiDAR Driver Launch (Runs your YDLidar X2)
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ydlidar_ros2_driver'), 'launch', 'ydlidar_launch.py'
        )])
    )

    # 5. Twist Mux (Clean configuration routing)
    twist_mux_params = os.path.join(get_package_share_directory(package_name), 'config', 'twist_mux.yaml')
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        parameters=[twist_mux_params],
        remappings=[('/cmd_vel_out', '/cmd_vel')]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'),
        rsp,
        esp32_bridge,
        odometry_node,
        lidar_launch,
        twist_mux
    ])