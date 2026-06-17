import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    package_name = 'voc_bot'
    
    # Create a LaunchConfiguration variable for strict clock syncing
    use_sim_time = LaunchConfiguration('use_sim_time')

    # 1. Robot State Publisher (Broadcasts the static URDF transforms)
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory(package_name), 'launch', 'rsp.launch.py'
        )]),
        # Pass the variable directly instead of the string 'false' to prevent split-brain clock bugs
        launch_arguments={'use_sim_time': use_sim_time, 'use_ros2_control': 'false'}.items()
    )

    # 2. ESP32 Bridge (Communicates with Hardware, publishes /joint_states AND /odom)
    esp32_bridge = Node(
        package=package_name,
        executable="esp32_bridge.py",
        output="screen"
    )

    # NOTE: odometry_node.py has been completely removed to prevent TF tree conflicts!

    # 3. LiDAR Launch (Pointed to the YDLidar X2 driver in your workspace)
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ydlidar_ros2_driver'), 'launch', 'ydlidar_launch.py'
        )]),
        # Force the LiDAR to use the same clock as the rest of the robot
        launch_arguments={'use_sim_time': use_sim_time}.items() 
    )

    # 4. Twist Mux (Velocity Multiplexer)
    twist_mux_params = os.path.join(get_package_share_directory(package_name), 'config', 'twist_mux.yaml')
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        parameters=[twist_mux_params, {'use_sim_time': use_sim_time}],
        remappings=[('/cmd_vel_out', '/cmd_vel')]
    )

    # Return the clean Launch Description
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        
        rsp,
        esp32_bridge,
        lidar_launch,
        twist_mux
    ])