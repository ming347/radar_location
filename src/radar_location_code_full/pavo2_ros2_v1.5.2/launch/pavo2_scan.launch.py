from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import launch_ros.actions


import os
from launch import LaunchDescription
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare(package='pavo2_ros').find('pavo2_ros')
   
    return LaunchDescription([
        launch_ros.actions.Node(
            package = 'pavo2_ros', 
            executable = 'pavo2_scan_node',
            name = 'pavo2_scan_node',
            parameters = [{   
                            'lidar_ip': '192.168.0.220',
                            'lidar_port': int(2368),
                            'frame_id': 'pavo2_frame',
                            'topic': 'pavo2_scan',
                            'angle_start': int(4000),
                            'angle_end':int(32000),
                            'motor_speed': int(50),
                            'angle_resolution': int(32),
                            'intensity': bool(True),
                            'echo_mode': bool(True),
                            'ptp_en': bool(False),
                            'tail_filter': int(0),
                            'front_filter': int(0),
                            'hr_filter': int(0),
                            'range_min': float(0.10),
                            'range_max': float(100.0),
                            'inverted': bool(False),
                            'timeout': int(180),
                            }],
            output='screen'),
    ])

