###################################
PAVO2 ROS2 package 1.5.2
###################################
修改记录：
1. [20240423] 修复应为读取不到"电机转速寄存器"、“分辨率能力寄存器”、“角度范围寄存器”，导致ROS Driver不能与老版本雷达兼容的问题。
2. [20240423] 对ROS Driver工作过程中出现的提示信息进行规范化
3. [20240422 v1.3.5] 对所有的参数进行确认和检查
4. [20240422 v1.3.6] 解决关闭强度信息后，解析不正确的问题
5. [20240508 V1.4.6] 增加ptp功能
6. [20240520 V1.5.0] 
   (1). 增加Node: pavo2_pcd2, 以发布PointCloud2格式数据
   (2). 对ROS代码进行重新组织，提高可读性
   (3). frame_id由“laser_frame”更改为"pavo2_frame"
   (4). topic由"laser_scan"更改为"pavo2_scan"; 由"cloud"更改为"pavo2_cloud"
7. [20240521 V1.5.1] 
    Update "rviz2" config to make it compatible to all platforms.
8. [20240527 V1.5.2] 
    (1) 对launch文件中，参数数据类型进行限定。
    (2) 解决pcd2_node中，timeout值在启动时，没有输出的问题。

使用方法：
1.在系统中安装ros环境，具体安装方法参考下面连接：
  安装链接：https://www.guyuehome.com/10226
  或 https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Binary.html
 
2.将pavo2_ros复制到pavo_ws工作目录下的src目录

3.编译工程
  colcon build
  如果提示colcon没有安装的话，可以使用如下命令安装：
  sudo apt install python3-colcon-common-extensions
  
4.设置环境变量
  source install/setup.sh
  
5.配置上位机IP
  与雷达连接的网卡IP：默认上位机IP配置为 10.10.10.100
  
6.配置雷达参数
  打开pavo_ros/launch/pavo2_scan.launch.py文件，进行参数配置
  参数说明：
  1.frame_id 雷达id，default=laser_frame
  2.scan_topic 雷达的topic名称，default=scan
  3.range_min 最小距离，单位米，default=0.10
  4.range_max 最大距离，单位米，default=50.0
  5.angle_start 雷达起始角度，default=4000，即40度
  6.angle_end 雷达结束角度，default=32000，即320度
  7.motor_speed 雷达转速，单位Hz，default=50Hz
  10.inverted 是否设置翻转，取值范围true，false . default=false
  11.intensity 强度使能，取值范围true，false . default=true
  12.angle_resolution 雷达角分辨率，单位0.01度，default=32，即0.32度
  13.lidar_ip 所要连接的雷达IP地址，即通过Simiview设置的雷达IP地址，默认为10.10.10.121.
  14.lidar_port 所要连接的雷达端口号，默认为2368.
  15.echo_mode 二回波使能，使能二回波true，不使能二回波false，default=true 

7.启动PAVO2 ros节点
  1)发布LaserScan消息
    1.ros2 launch pavo2_ros pavo2_scan.launch.py
    2.ros2 launch pavo2_ros pavo2_scan_view.launch.py (使用rviz显示）
  2)发布PointCloud消息
    1.ros2 launch pavo2_ros pavo2_pcd.launch.py
    2.ros2 launch pavo2_ros pavo2_pcd_view.launch.py (使用rviz显示）

