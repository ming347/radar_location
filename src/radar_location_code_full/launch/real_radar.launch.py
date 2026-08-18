#!/usr/bin/env python3
"""直连真实 Pavo2 雷达测试定位 —— 驱动 + 定位 + 可视化 一键启动（无 Gazebo）。

启动角落两套方案（场地对称），标定数据放 config/calib.yaml：
    ros2 launch launch/real_radar.launch.py corner:=sw    # 西南角启动（默认）
    ros2 launch launch/real_radar.launch.py corner:=se    # 东南角启动
    # 其余参数可覆盖，例如：
    ros2 launch launch/real_radar.launch.py lidar_ip:=192.168.1.50 show_view:=false
    ros2 launch launch/real_radar.launch.py west_min_deg:=-40 ...   # 临时调试：覆盖 yaml

参数说明：
    corner      启动角落：sw=西南角 / se=东南角（默认 sw）。窗口角度从
                config/calib.yaml 的 scenarios.<corner> 读取（calib_file 可换路径）
    calib_file  标定数据文件（默认 config/calib.yaml，相对项目目录）
    lidar_ip    雷达 IP（Simiview 里设置；本机网卡须与雷达同网段，当前 = 192.168.0.221/24）
    west_*_deg  窗口角度覆盖（度，/pavo2_scan 发布角约定；显式给则覆盖 yaml）
    south_*_deg 同上
    show_view   是否同时打开 localize_view 可视化窗口（默认 true）

前置：雷达上电、网线连接、网卡 IP 与雷达同网段；两套窗口已标定（见 yaml 头注释）。
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# y 轴墙 / x 轴墙 两个角色，对应 calib.yaml 里每组 4 个窗口角度
WINDOW_KEYS = ('west_min_deg', 'west_max_deg', 'south_min_deg', 'south_max_deg')


def _pick(context, key, calib):
    """命令行显式给 → 覆盖 yaml；否则用 yaml 值。统一 float() 强制，
    避免 '140' 被当 int、节点声明 double 收到 int 而崩。"""
    cmd = LaunchConfiguration(key).perform(context)
    if cmd.strip():
        return float(cmd)
    return float(calib[key])


def launch_setup(context):
    corner = LaunchConfiguration('corner').perform(context)
    calib_file = LaunchConfiguration('calib_file').perform(context)
    if not os.path.isabs(calib_file):
        calib_file = os.path.join(PROJECT_DIR, calib_file)
    with open(calib_file) as f:
        calib = yaml.safe_load(f)['scenarios'][corner]

    window_params = {key: _pick(context, key, calib) for key in WINDOW_KEYS}
    common = {'scan_topic': 'pavo2_scan', **window_params}

    return [
        # ---------- 1. Pavo2 雷达驱动（发布 /pavo2_scan）----------
        Node(
            package='pavo2_ros',
            executable='pavo2_scan_node',
            name='pavo2_scan_node',
            parameters=[{
                'lidar_ip': LaunchConfiguration('lidar_ip'),
                'lidar_port': LaunchConfiguration('lidar_port'),
                'frame_id': 'pavo2_frame',
                'topic': 'pavo2_scan',
                # 有效区 40°~320°（Pavo2 原生角；倒装 → 盲区在发布角 0°±40°）
                'angle_start': int(4000),
                'angle_end': int(32000),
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
            output='screen',
        ),

        # ---------- 2. 雷达自建坐标系定位（输出 [定位] x=.. y=..）----------
        Node(
            package='radar_loc',
            executable='localize_demo',
            name='localize_demo',
            parameters=[common],
            output='screen',
        ),

        # ---------- 3. 定位可视化（OpenCV 双栏窗口，可选）----------
        Node(
            package='radar_loc',
            executable='localize_view',
            name='localize_view',
            parameters=[common],
            output='screen',
            condition=IfCondition(LaunchConfiguration('show_view')),
        ),

        Node(
            package='radar_loc',
            executable='serial_sender',
            name='serial_sender',
            parameters=[{
                'serial_port': LaunchConfiguration('serial_port'),
                'baud_rate': LaunchConfiguration('serial_baud'),
                'send_rate_hz': LaunchConfiguration('serial_rate_hz'),
                'manual_out_topic': LaunchConfiguration('manual_out_topic'),
                'camera_out_topic': LaunchConfiguration('camera_out_topic'),
                'out_timeout_sec': LaunchConfiguration('out_timeout_sec'),
            }],
            output='screen',
            condition=IfCondition(LaunchConfiguration('serial_enabled')),
        ),
        Node(
            package='radar_loc',
            executable='color_out_detector',
            name='color_out_detector',
            parameters=[{
                'camera_device': LaunchConfiguration('color_camera_device'),
                'out_topic': LaunchConfiguration('camera_out_topic'),
                'field_side': LaunchConfiguration('color_field_side'),
                'roi_mode': LaunchConfiguration('color_roi_mode'),
                'show_view': LaunchConfiguration('color_show_view'),
            }],
            output='screen',
            condition=IfCondition(LaunchConfiguration('color_enabled')),
        ),
        Node(
            package='radar_loc',
            executable='pick_sender',
            name='pick_sender',
            parameters=[{'out_topic': LaunchConfiguration('manual_out_topic')}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('pick_enabled')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='localization_rviz',
            arguments=['-d', os.path.join(PROJECT_DIR, 'rviz', 'localization_windows.rviz')],
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz_enabled')),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        # ---------- 可调参数 ----------
        DeclareLaunchArgument('corner', default_value='sw',
                              description='启动角落：sw=西南角 / se=东南角（窗口从 calib.yaml 对应组读取）'),
        DeclareLaunchArgument('calib_file', default_value='config/calib.yaml',
                              description='标定数据文件（yaml，scenarios.<corner> 为窗口参数）'),
        DeclareLaunchArgument('lidar_ip', default_value='192.168.0.220',
                              description='雷达 IP（本机网卡 enp1s0 = 192.168.0.221/24，雷达 = .220）'),
        DeclareLaunchArgument('lidar_port', default_value='2368',
                              description='雷达端口'),
        # 窗口角度：默认空 = 从 calib.yaml 取；显式给（如 west_min_deg:=140）则覆盖
        DeclareLaunchArgument('west_min_deg', default_value='',
                              description='y 轴墙窗口下界（度；空=用 calib.yaml）'),
        DeclareLaunchArgument('west_max_deg', default_value='',
                              description='y 轴墙窗口上界（度；空=用 calib.yaml）'),
        DeclareLaunchArgument('south_min_deg', default_value='',
                              description='x 轴墙窗口下界（度；空=用 calib.yaml）'),
        DeclareLaunchArgument('south_max_deg', default_value='',
                              description='x 轴墙窗口上界（度；空=用 calib.yaml）'),
        DeclareLaunchArgument('show_view', default_value='true',
                              description='是否打开 localize_view 可视化'),
        DeclareLaunchArgument('serial_enabled', default_value='false',
                              description='是否启动二进制串口发送节点'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0',
                              description='串口设备'),
        DeclareLaunchArgument('serial_baud', default_value='115200',
                              description='串口波特率'),
        DeclareLaunchArgument('serial_rate_hz', default_value='20.0',
                              description='串口帧发送频率'),
        DeclareLaunchArgument('manual_out_topic', default_value='skip_pos',
                              description='人工 OUT 选择话题'),
        DeclareLaunchArgument('camera_out_topic', default_value='target_out',
                              description='摄像头 OUT 识别话题'),
        DeclareLaunchArgument('out_timeout_sec', default_value='0.5',
                              description='OUT 输入有效期，超时后发送 0'),
        DeclareLaunchArgument('color_enabled', default_value='false',
                              description='是否启动摄像头颜色识别节点'),
        DeclareLaunchArgument('color_camera_device', default_value='/dev/video0',
                              description='摄像头设备'),
        DeclareLaunchArgument('color_field_side', default_value='west',
                              description='颜色场地：west=一红三蓝，east=三红一蓝'),
        DeclareLaunchArgument('color_roi_mode', default_value='load',
                              description='颜色识别 ROI 模式；默认 load 使用已保存标定'),
        DeclareLaunchArgument('color_show_view', default_value='false',
                              description='颜色识别时是否显示摄像头窗口'),
        DeclareLaunchArgument('pick_enabled', default_value='false',
                              description='是否启动人工 OUT 选择窗口'),
        DeclareLaunchArgument('rviz_enabled', default_value='false',
                              description='是否启动显示标定窗口点云的 RViz'),

        OpaqueFunction(function=launch_setup),
    ])
