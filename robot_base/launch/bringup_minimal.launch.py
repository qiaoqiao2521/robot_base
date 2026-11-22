import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    drive_node = Node(
        package='robot_base',
        executable='drive_node',
        name='drive_node',
        output='screen'
    )
    
    sllidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('sllidar_ros2'),
                'launch',
                'sllidar_c1_launch.py'
            )
        ]),
        launch_arguments={'serial_port': LaunchConfiguration('laser_port')}.items()
    )
    
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', '0.05', '--y', '0.0', '--z', '1.35', '--roll', '0.0', '--pitch', '-0.244346', '--yaw', LaunchConfiguration('laser_yaw'), '--frame-id', 'base_link', '--child-frame-id', 'laser'],
        name='static_tf_laser'
    )
    
    return LaunchDescription([
        DeclareLaunchArgument('laser_yaw', description='Required calibrated laser yaw in radians; historical launches disagreed (0 vs pi).'),
        drive_node,
        DeclareLaunchArgument('laser_port', description='Stable laser serial device path'),
        sllidar_launch,
        static_tf,
    ])
