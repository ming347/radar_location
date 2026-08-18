# PAVO2 雷达定位与相机 OUT 识别

ROS 2 Humble 工程：PAVO2 雷达发布扫描数据，`radar_loc` 通过两面垂直墙计算 x/y 位置；相机识别三个标定 ROI 的颜色，输出 `OUT=1..4`；串口节点持续发送定位和 OUT 数据。

## 先做什么

1. 每个新终端先加载环境。
2. 首次使用相机时，先完成一次 ROI 标定。
3. 以后使用“全局启动”命令，默认读取保存的 ROI 标定数据。

## 每个终端先执行

```bash
source /opt/ros/humble/setup.bash
source /home/ricky/ros2_ws/src/install/setup.bash
```

若工程不在 `/home/ricky/ros2_ws`，将第二行替换为实际路径。

## 首次相机 ROI 标定

相机默认设备为 `/dev/video0`。西侧场地使用“一红三蓝”规则，执行：

```bash
ros2 run radar_loc color_out_detector --ros-args \
  -p camera_device:=/dev/video0 \
  -p field_side:=west \
  -p roi_mode:=select \
  -p show_view:=true
```

节点会先预热相机 2 秒，再平均后续 15 帧作为标定参考图，避免自动曝光和首帧不稳定导致选框偏差。

东侧场地使用“三红一蓝”规则，执行：

```bash
ros2 run radar_loc color_out_detector --ros-args \
  -p camera_device:=/dev/video0 \
  -p field_side:=east \
  -p roi_mode:=select \
  -p show_view:=true
```

按顺序框选三个可见方块：`OUT=1`、`OUT=2`、`OUT=3`，然后按 `S` 保存。两侧标定文件分别保存为：

```text
~/.ros/radar_color_rois_west.yaml
~/.ros/radar_color_rois_east.yaml
```

以后全局启动会按场地自动使用对应文件。需要重新标定时重复本节命令。

规则如下：西侧为三个可见 ROI 中唯一红色块对应 `OUT=1..3`，三个都是蓝色时推理 `OUT=4`；东侧完全相反，唯一蓝色块对应 `OUT=1..3`，三个都是红色时推理 `OUT=4`。

## 全局启动

默认加载已保存的相机 ROI，启动雷达、定位、串口、相机颜色识别和 RViz：

```bash
ros2 launch radar_loc real_radar.launch.py \
  corner:=sw \
  show_view:=false \
  rviz_enabled:=true \
  serial_enabled:=true \
  serial_port:=/dev/ttyUSB0 \
  serial_baud:=115200 \
  color_enabled:=true \
  color_camera_device:=/dev/video0 \
  color_field_side:=west \
  color_roi_mode:=load \
  color_show_view:=false
```

`corner:=sw` 用于西南角；若在东南角启动，改为 `corner:=se`。颜色场地为东侧时，将 `color_field_side:=east`，它会加载 east ROI 并改用“三红一蓝”识别规则。未连接控制器时，将 `serial_enabled:=false`，避免尝试打开串口。

## 登录后自启动

工程提供两份无界面启动脚本，均默认加载已保存的 ROI：

| 场地 | 脚本 | 雷达角落 | 颜色规则 | ROI 文件 |
|---|---|---|---|---|
| 西侧 | `scripts/start_west.sh` | `sw` | 一红三蓝 | `radar_color_rois_west.yaml` |
| 东侧 | `scripts/start_east.sh` | `se` | 三红一蓝 | `radar_color_rois_east.yaml` |

脚本也可先手动验证：

```bash
/home/ricky/ros2_ws/src/radar_location_code_full/scripts/start_west.sh
```

使用 GNOME 的“Startup Applications”时，添加一个启动项并将 Command 设置为对应脚本路径即可。也可复制随工程提供的自启动配置，例如西侧：

```bash
mkdir -p ~/.config/autostart
cp /home/ricky/ros2_ws/src/radar_location_code_full/autostart/radar-loc-west.desktop ~/.config/autostart/
```

东侧则复制 `radar-loc-east.desktop`。两份 `.desktop` 都会在登录桌面后延迟 10 秒启动，只应保留其中一个。

下面的 systemd 方式用于“未登录也启动”的部署；如果使用 Startup Applications，不需要安装或启用 systemd 服务。

对应的 systemd 服务文件在 `systemd/` 目录。安装并启用西侧服务：

```bash
sudo install -m 644 /home/ricky/ros2_ws/src/radar_location_code_full/systemd/radar-loc-west.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now radar-loc-west.service
```

切换到东侧时，先关闭西侧，再启用东侧：

```bash
sudo systemctl disable --now radar-loc-west.service
sudo install -m 644 /home/ricky/ros2_ws/src/radar_location_code_full/systemd/radar-loc-east.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now radar-loc-east.service
```

只能启用其中一个服务。查看运行日志：

```bash
sudo journalctl -u radar-loc-west.service -f
```

服务默认要求 `/dev/video0` 存在；相机尚未枚举时会等待并在 5 秒后重试。脚本和服务文件中的用户名、工作区路径、串口和相机路径均可按部署机器调整。

启动成功后：

- 雷达扫描话题为 `/pavo2_scan`。
- 定位结果为 `/radar_pose`，类型 `geometry_msgs/msg/Pose2D`。
- 摄像头 OUT 话题为 `/target_out`，类型 `std_msgs/msg/UInt8`。
- RViz 中绿色和红色点云分别表示两组墙面角度窗口。

## 人工覆盖 OUT

另开一个已加载环境的终端：

```bash
ros2 run radar_loc pick_sender
```

点击或按 `1` 到 `4` 选择 OUT。人工 `/skip_pos` 优先于相机 `/target_out`；人工选择窗口关闭后，串口会自动回退到仍有效的相机结果。两个输入话题都在 0.5 秒内没有有效值时，串口发送 `OUT=0`。

## 雷达墙面标定

雷达装车方向、场地或启动角落变化后，需要重标定角度窗口。

终端 1，启动雷达和定位但不打开 OpenCV：

```bash
ros2 launch radar_loc real_radar.launch.py show_view:=false rviz_enabled:=true
```

终端 2，运行对应角落的标定工具：

```bash
cd /home/ricky/ros2_ws/src/radar_location_code_full
python3 scripts/calib_windows.py --scenario sw
```

东南角使用：

```bash
python3 scripts/calib_windows.py --scenario se
```

将输出的 YAML 片段写入 `config/calib.yaml` 后，重启 launch 即可，无需重新编译。

## RViz 观察拟合失败

即使两面墙未拟合成功，定位节点也会持续发布角度窗口内的点云：

| 话题 | RViz 颜色 | 含义 |
|---|---|---|
| `/loc/west_window_points` | 绿色 | y 轴墙窗口 |
| `/loc/south_window_points` | 红色 | x 轴墙窗口 |

使用全局启动中的 `rviz_enabled:=true` 即可打开配置好的 RViz，固定坐标系为 `pavo2_frame`。

- 两组点云为空：对应角度范围内没有有效雷达回波。
- 有点但无法建系：窗口内不是目标墙，或点数不足；检查 `corner` 并重新标定 `calib.yaml`。
- 想查看全部扫描：在 RViz Displays 中启用 `Raw scan`。

## 常用命令

只启动雷达驱动：

```bash
ros2 launch pavo2_ros pavo2_scan.launch.py
```

查看一帧扫描：

```bash
ros2 topic echo /pavo2_scan --once
```

查看定位和 OUT：

```bash
ros2 topic echo /radar_pose
ros2 topic echo /target_out
```

不接真实串口时检查报文：

```bash
ros2 run radar_loc serial_sender --ros-args \
  -p dry_run:=true \
  -p send_rate_hz:=2.0
```

只运行已标定的相机颜色识别：

```bash
ros2 run radar_loc color_out_detector --ros-args \
  -p camera_device:=/dev/video0 \
  -p field_side:=west \
  -p roi_mode:=load \
  -p show_view:=true
```

## 编译

首次构建、修改 C++ 或 CMake 后执行：

```bash
cd /home/ricky/ros2_ws/src
source /opt/ros/humble/setup.bash
colcon build \
  --base-paths radar_location_code_full \
  --packages-select pavo2_ros radar_loc \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source /home/ricky/ros2_ws/src/install/setup.bash
```

修改 `config/calib.yaml`、`launch/real_radar.launch.py` 或相机 ROI 文件后，只需重启相关节点。

## 网络配置

默认雷达网络参数：

| 项目 | 默认值 |
|---|---|
| 雷达 IP | `192.168.0.220` |
| 雷达端口 | `2368` |
| 电脑网卡 IP | `192.168.0.221/24` |

启动前检查：

```bash
ip -4 addr
ping 192.168.0.220
```

雷达 IP 不同时，在启动命令后追加例如：

```bash
lidar_ip:=192.168.1.50
```

## 关键参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `corner` | `sw` | `sw` 西南角，`se` 东南角 |
| `lidar_ip` | `192.168.0.220` | 雷达 IP |
| `show_view` | `true` | OpenCV 定位窗口 |
| `rviz_enabled` | `false` | 标定窗口点云 RViz |
| `serial_enabled` | `false` | 二进制串口发送 |
| `color_enabled` | `false` | 相机颜色识别 |
| `color_field_side` | `west` | `west` 一红三蓝；`east` 三红一蓝 |
| `color_roi_mode` | `load` | 默认读取已保存 ROI |
| `color_camera_device` | `/dev/video0` | 相机设备 |
| `camera_warmup_sec` | `2.0` | 相机预热时长（秒） |
| `startup_average_frames` | `15` | 标定前平均的稳定帧数 |
| `stable_frames` | `15` | 连续一致后才发布 OUT 的帧数 |
| `out_timeout_sec` | `0.5` | OUT 输入超时后发送 0 |

## 排障

`Read motor_speed error`：通常是雷达未上电、网线未接通、IP 不正确或电脑网卡不在同网段。

窗口内点不足：先在 RViz 查看红绿点云，再确认 `corner` 与 `calib.yaml` 的角度范围。

颜色节点提示无法加载 ROI：先执行“首次相机 ROI 标定”，或使用 `color_roi_mode:=select` 重新标定。

键盘遥控只发布 `/cmd_vel`，尚未接入底盘控制器。正式运行前应先断开执行器或将机器人架空，并保留硬件急停。
