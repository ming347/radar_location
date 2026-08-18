# 雷达定位 · 真实 Pavo2 直连测试（ROS2 Humble）

直连真实 Pavo2 雷达做墙面直线拟合定位：**只用雷达点云自建坐标系，零 IMU/odom 依赖**。
本机无 Gazebo 仿真环境（已移除）。

支持**两套启动方案**（场地对称，见下方"装车标定"）：西南角（`corner:=sw`）与
东南角（`corner:=se`），标定数据统一放 `config/calib.yaml`，改文件即可，**无需重编译**。

## 快速开始（顺序执行）

```bash
# 0. 每次新开终端先 source 环境
source /opt/ros/humble/setup.bash
source ~/ros2_ws/src/install/setup.bash

# 1. 编译（改过 C++ 代码后；工作区根 = ~/ros2_ws/src）
cd ~/ros2_ws/src
colcon build --packages-select radar_loc --base-paths radar_location_code_full --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
# 注意：必须指定系统 python3（conda 的缺 catkin_pkg）；若报 ModuleNotFoundError：
# rm -rf build/radar_loc 再编
# 驱动（pavo2_ros）已编译好；改它的话 --packages-select radar_loc pavo2_ros

# 2. 网络配置：网卡 IP 与雷达同网段（本机当前：雷达 192.168.0.220，网卡 enp1s0 192.168.0.221/24）
#    雷达 IP 用 Simiview 确认/设置；验证：
#    ip -4 addr show                     # 看网卡 IP
#    ping 192.168.0.220                  # 能通再继续（不通就改 launch 的 lidar_ip）

# 3. 一键启动：雷达驱动 + 定位 + 可视化（在项目目录下；corner 选启动角落）
cd ~/ros2_ws/src/radar_location_code_full
ros2 launch launch/real_radar.launch.py corner:=sw    # 西南角启动
# ros2 launch launch/real_radar.launch.py corner:=se  # 东南角启动
#   窗口角度从 config/calib.yaml 的 scenarios.<corner> 读取（无需重编译）
#   驱动日志出现连接成功 → localize_demo 打印 scan_topic 与窗口 → 等 /pavo2_scan
#   只有可视化窗口时：LocalizeView 左=点云、右=墙线+位置（红点=估计位置）

# 4. 定位输出（localize_demo 每 100 帧一行，真机双回波 ~100Hz → 1Hz）：
#    [定位] x=.. y=.. 南=N 西=N
#    （无 odom → 没有"真/差"对比段，属正常）
#    x = 到 y 轴墙距离，y = 到 x 轴墙距离（恒为正）
```

## 装车标定（提前做一次，两套角落各一次）

定位的"y 轴墙 / x 轴墙"是两个角度窗口（`config/calib.yaml` 里 `scenarios.sw` /
`scenarios.se` 两组，launch 用 `corner:=sw|se` 选择）。雷达**倒装**（绕轴转 180°，
原生角读数 +180° 抵消驱动的 −180° 偏移）→ **盲区在发布角 0°±40°**，窗口必须实测：

| 方案 | 机器人位置 | y 轴墙（≈180°±40°） | x 轴墙 |
|---|---|---|---|
| `sw` | 西南角 | 140°~220°（默认） | **270°±40°** = 230°~310° |
| `se` | 东南角 | 140°~220°（默认） | **90°±40°** = 50°~130° |

标定步骤（每套角落做一次）：

```bash
# 1. 机器人放在能看到两墙的位置（角落或走廊，距离不限）
# 2. 起驱动：ros2 launch launch/real_radar.launch.py show_view:=false
# 3. 新终端：
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws/src/radar_location_code_full
python3 scripts/calib_windows.py --scenario sw    # 在西南角时
# python3 scripts/calib_windows.py --scenario se  # 在东南角时
# 4. 脚本按方案期望角自动匹配最近的墙段，打印 yaml 片段 → 贴进 config/calib.yaml
#    对应组（改完重启 launch，无需重编译；跨 0° 的段自动写成负下界）
#    也可手动填：取墙段中心角 ± 半宽，数值 = 发布角约定（度）
```

临时调试可命令行覆盖 yaml：`ros2 launch launch/real_radar.launch.py west_min_deg:=150 ...`。

## 定位原理（radar_loc，C++）

1. **装车标定**：角度窗口写在 `config/calib.yaml`（两套方案）—— y 轴墙（≈180°）拟合
   竖直线 x=c、x 轴墙（≈90°/270°）拟合水平线 y=c；方向已经写在窗口里，不需要判向、
   不需要 IMU。
2. **启动建系**：窗口筛点 → 固定法线一维 RANSAC → 交点 = 墙角 = 原点；轴方向按 c 的
   符号自动指向机器人（墙在左/后 c<0 → 朝东/朝北；墙在右/前 c>0 → 自动反向）→
   **机器人恒在第一象限，坐标恒正**（SW/SE 两套都成立）。建好锁定（只建一次）。
   **启动位置不限距离**：墙在哪个角度区间是标定写死的，与距离无关 —— 窗口方向
   能看到两墙即可启动（角落、西走廊测距几米到几十米都能直接起）。
3. **每帧跟踪**（机器人不旋转 → 墙线方向不变）：窗口筛点 + 固定法线 1D RANSAC。
   两道防线：偏移一帧跳 >0.5m 的候选拒绝（平行墙冒充，宁可滞后不瞬移）；内点数
   < 上一帧 1/5 拒绝（快速移动时点云剪切畸变的伪簇）。
4. 位置 = 到两墙距离：`x = |c_y轴墙|`，`y = |c_x轴墙|`（完全无偏）。

验证（仿真，噪声 σ=1cm，供参考）：静态 ≤6mm，运动中 ≤12mm，穿内墙不瞬移。
核心逻辑另有独立数值自检（wall_fit.hpp，g++ 直接跑，覆盖两种装车方向）。

## 参数说明（launch/real_radar.launch.py）

| 参数 | 默认 | 说明 |
|---|---|---|
| `corner` | sw | 启动角落：`sw`=西南角 / `se`=东南角（窗口从 calib.yaml 对应组读取） |
| `calib_file` | config/calib.yaml | 标定数据文件（yaml，相对项目目录） |
| `lidar_ip` | 192.168.0.220 | 雷达 IP（Simiview 里设置；网卡同网段） |
| `lidar_port` | 2368 | 雷达端口 |
| `west_min_deg` / `west_max_deg` | 空 = 用 yaml | y 轴墙窗口（度，发布角约定；显式给则覆盖 yaml） |
| `south_min_deg` / `south_max_deg` | 空 = 用 yaml | x 轴墙窗口（度，同上） |
| `show_view` | true | 是否打开 localize_view 可视化 |

节点参数（localize_demo / localize_view 相同）：`scan_topic`（默认 `pavo2_scan`）、
四个窗口角度参数。文件结构：`config/calib.yaml` 里 `scenarios: {sw: {...}, se: {...}}`，
每组 4 个窗口角（yaml 里必须带小数点，如 `140.0`）。

## 驱动要点（pavo2_ros，随包附 SDK）

- 节点 `pavo2_scan_node`：发布 `/pavo2_scan`（LaserScan，frame `pavo2_frame`，
  双回波 ~100Hz，断线自动重连）
- 角度约定：驱动发布角 = 雷达原生角 − 180°；本机**倒装**（原生角读数 +180°）→
  净效果发布角 ≈ 物理方向，**盲区在发布角 0°±40°**。窗口直接按发布角填即可，
  算法内部不做任何假设；若以后改回正装，盲区会回到 ±180°，用 calib 工具重新
  标定即可（改 yaml，不用改代码）
- 单看数据：`ros2 topic echo /pavo2_scan --once`；rviz 可用驱动自带的
  `ros2 launch pavo2_ros pavo2_scan_view.launch.py`
- 网口直连：雷达网线直插本机网卡即可（192.168.0.x 网段）

## 节点与文件

| 文件 | 作用 |
|---|---|
| `radar_loc/src/wall_fit.hpp` | 共用墙线拟合：窗口筛点 + 固定法线 1D RANSAC + 连续性 + 符号自适应 |
| `radar_loc/src/localize_demo.cpp` | 定位节点：订阅 /pavo2_scan，输出 `[定位] x=.. y=..` |
| `radar_loc/src/localize_view.cpp` | OpenCV 可视化（左点云 / 右墙线+位置），q/ESC 退出 |
| `radar_loc/src/keyboard_straight.cpp` | 键盘遥控（w/s 前后、a/d 横移，发 /cmd_vel；真车运动控制待接入） |
| `launch/real_radar.launch.py` | 一键启动：驱动 + 定位 + 可视化（corner 选 SW/SE 方案） |
| `config/calib.yaml` | 装车标定数据（两套方案的窗口角度，改这里不用重编译） |
| `scripts/calib_windows.py` | 标定工具：打印墙面角度峰值 + 生成 yaml 片段 |

## 常见问题

- **`[定位]` 一直不输出 / 打印"启动帧窗口内点不足"**：启动位置窗口方向没有墙
  （如长走廊里 x 轴墙方向看不到墙），或角落方案选错（SW 角用 `corner:=sw`、SE 角用
  `corner:=se`），或窗口没标定（先跑 `calib_windows.py --scenario <corner>`）。
- **标定脚本提示"某轴墙离期望角差太多"**：机器人放错角落，或窗口方向有近处障碍物
  （挡住墙），或雷达装法变了（重新确认盲区方向）。
- **无雷达时节点表现**：等 /pavo2_scan，不崩溃，恢复后自动开始。
- **雷达连不上**：先 ping 雷达 IP；Simiview 确认雷达 IP 与网卡同网段；
  驱动日志 `Read motor_speed error` = 链路不通。
- **真机适配 todo**：把 localize_demo 的 printf 换成串口发送（`$EST,x,y\r\n` 之类）；
  输出可再接卡尔曼/均值滤波做平滑。
