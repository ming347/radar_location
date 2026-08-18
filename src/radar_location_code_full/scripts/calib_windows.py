#!/usr/bin/env python3
"""雷达角度标定：找出墙面在哪些角度（真机装车标定的实测工具）。

背景：定位算法把"y 轴墙 / x 轴墙"定义成两个角度窗口（config/calib.yaml 里
scenarios.sw / scenarios.se 两组，launch 用 corner:=sw|se 选择）。雷达倒装 →
盲区在发布角 0°±40°，窗口角度必须实测（默认值是理论值 180°±40° / 270°±40°
/ 90°±40°）。

判据：墙 = "该角度方向距离短"。雷达扫描在每个角度都有均匀的点（~3 点/度），
点数多少说明不了墙 —— 看平均/最短距离：距离短且连续的角度区间就是墙面。

用法：
    1. 机器人放在能看到两墙的位置（角落或走廊，距离不限）
    2. 先启动雷达驱动：ros2 launch launch/real_radar.launch.py show_view:=false
    3. 新终端跑本脚本（--scenario 选方案，脚本会按该方案的期望角度自动挑墙段）：
       source /opt/ros/humble/setup.bash && source ~/ros2_ws/src/install/setup.bash
       python3 scripts/calib_windows.py --scenario sw     # 在西南角
       python3 scripts/calib_windows.py --scenario se     # 在东南角
    4. 把打印的片段贴进 config/calib.yaml 对应组，重启 launch 即可（无需重编译）

可选参数：
    --topic <名>     订阅主题（默认 pavo2_scan）
    --max_range <m>  平均距离低于此值算"墙"（默认 6）
    --top N          打印多少段墙区域（默认 10）
    --scenario <sw|se>  按哪个方案的期望角（180°/270° 或 180°/90°）挑墙段
"""
import argparse
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

# 两套方案的期望角度（度，发布角约定）：y 轴墙 ≈ 180°，x 轴墙按角落不同
SCENARIO_EXPECT = {
    'sw': {'west': 180.0, 'south': 270.0},   # 西南角：x 轴墙在 270°±40°
    'se': {'west': 180.0, 'south': 90.0},    # 东南角：x 轴墙在 90°±40°
}
MATCH_TOL = 50.0   # 墙段中心离期望角超过此值视为没找到（会打印警告）


def _ang_diff(a, b):
    """圆形角度差（度）∈ [0,180]"""
    d = abs(a - b) % 360.0
    return d if d <= 180 else 360.0 - d


class CalibNode(Node):
    def __init__(self, topic, wall_max, top, scenario):
        super().__init__('calib_windows')
        self.wall_max = wall_max
        self.top = top
        self.scenario = scenario
        self.n = [0] * 360          # 每 1° 箱的点数
        self.sum = [0.0] * 360      # 每箱距离和
        self.mn = [math.inf] * 360  # 每箱最短距离
        self.n_frames = 0
        self.sub = self.create_subscription(LaserScan, topic, self.on_scan, 10)
        self.timer = self.create_timer(1.0, self.print_walls)

    def on_scan(self, msg):
        ang = msg.angle_min
        n = len(msg.ranges)
        for i in range(n):
            r = msg.ranges[i]
            if math.isfinite(r) and r > msg.range_min and r < msg.range_max:
                a = int(math.degrees(ang)) % 360
                self.n[a] += 1
                self.sum[a] += r
                if r < self.mn[a]:
                    self.mn[a] = r
            ang += msg.angle_increment
        self.n_frames += 1

    def print_walls(self):
        if self.n_frames == 0:
            print(f'未收到数据（{self.n_frames} 帧）—— 检查驱动是否在跑、主题名对不对')
            return
        mean = [self.sum[i] / self.n[i] if self.n[i] >= 2 else math.inf for i in range(360)]
        wall = [m < self.wall_max for m in mean]

        # 连续"墙"段：把 360 展开成 720 找段，跨 0° 自然归并
        runs = []
        i = 0
        w2 = wall + wall
        while i < 720:
            if w2[i]:
                j = i
                while j < 720 and w2[j]:
                    j += 1
                if j - i >= 5 and j - i <= 360:   # 至少 5° 宽才算一段墙
                    runs.append((i, j - 1))
                i = j
            else:
                i += 1

        # 每段取"平均距离最小"的位置做中心；按最短距离排序
        info = []
        for s, e in runs:
            span = e - s + 1
            if span > 180:
                continue                       # 超过半圈不可能是单面墙
            # 段内最短平均距离的角度 = 墙最贴脸的位置
            mid = min(range(s, e + 1), key=lambda k: mean[k % 360])
            center = mid % 360
            lo = s % 360
            hi = e % 360
            mn_m = min(self.mn[k % 360] for k in range(s, e + 1))
            avg_m = sum(mean[k % 360] for k in range(s, e + 1)) / span
            info.append((center, lo, hi, mn_m, avg_m, span))
        info.sort(key=lambda t: t[3])

        print(f'\n--- 已收 {self.n_frames} 帧 ---')
        print(f'墙区域（平均距离 < {self.wall_max:.0f}m；中心角 / 角度范围 / 最近距离 / 平均距离 / 宽度）：')
        if not info:
            print('  （没找到墙 —— 周围太开阔？把 --max_range 调大，或离墙近一点）')
        for center, lo, hi, mn_m, avg_m, span in info[:self.top]:
            print(f'  中心 {center:5.1f}°   范围 {lo}°~{hi}°   最近 {mn_m:5.2f}m   平均 {avg_m:5.2f}m   宽 {span}°')

        # 每 10° 一格的 ASCII 示意图：'#'=墙（平均距离<阈值），'.'=开阔
        bar = ''.join('#' if (sum(mean[k] for k in range(d, d + 10)) / 10) < self.wall_max else '.'
                      for d in range(0, 360, 10))
        print(f'  0°         90°        180°       270°        360°')
        print(f'  {bar}')

        self.print_yaml_snippet(info)

    def print_yaml_snippet(self, info):
        """按方案期望角挑最近的墙段，打印可粘贴进 calib.yaml 的片段"""
        expect = SCENARIO_EXPECT[self.scenario]
        print(f'\n== 按方案 {self.scenario}（期望角：y 轴墙 ≈{expect["west"]:.0f}°，'
              f'x 轴墙 ≈{expect["south"]:.0f}°）匹配墙段 ==')
        if not info:
            print('  没有墙段可匹配 —— 先解决上面"没找到墙"的问题')
            return
        lines = []
        ok = True
        for role in ('west', 'south'):
            want = expect[role]
            center, lo, hi, mn_m, avg_m, span = min(info, key=lambda t: _ang_diff(t[0], want))
            diff = _ang_diff(center, want)
            if diff > MATCH_TOL:
                print(f'  ✗ {role} 轴墙：最近墙段中心 {center:.0f}° 离期望 {want:.0f}° 差 {diff:.0f}°'
                      f'（> {MATCH_TOL:.0f}°）—— 机器人没在这个角落？还是窗口内有近处障碍？')
                ok = False
                continue
            # 跨 0° 的段（lo>hi）写成负下界，如 350°~10° → -10 10
            if lo > hi:
                vmin, vmax = -(360 - lo), hi
                cross = '（跨 0°）'
            else:
                vmin, vmax = lo, hi
                cross = ''
            print(f'  ✓ {role} 轴墙 → 墙段中心 {center:.0f}°（{lo}°~{hi}°{cross}，'
                  f'最近 {mn_m:.2f}m）')
            lines.append(f'    {role}_min_deg: {vmin:.1f}')
            lines.append(f'    {role}_max_deg: {vmax:.1f}')
        if ok:
            print('  贴进 config/calib.yaml 的 scenarios.%s 组：' % self.scenario)
            print('\n'.join(lines))
            print('  改完重启 launch（corner:=%s），无需重编译' % self.scenario)


def main():
    ap = argparse.ArgumentParser(description='雷达墙面角度标定（真机装车，两套角落方案）')
    ap.add_argument('--topic', default='pavo2_scan')
    ap.add_argument('--max_range', type=float, default=6.0, help='平均距离低于此值算墙 (m)')
    ap.add_argument('--top', type=int, default=10)
    ap.add_argument('--scenario', choices=('sw', 'se'), default='sw',
                    help='启动角落方案：sw=西南角（y≈180°/x≈270°），se=东南角（y≈180°/x≈90°）')
    args = ap.parse_args()
    rclpy.init()
    node = CalibNode(args.topic, args.max_range, args.top, args.scenario)
    exp = SCENARIO_EXPECT[args.scenario]
    print(f'标定中：订阅 {args.topic}，方案 {args.scenario}'
          f'（期望 y 轴墙≈{exp["west"]:.0f}°、x 轴墙≈{exp["south"]:.0f}°），'
          f'按角度统计距离（1° 分箱，墙 = 平均距离 < {args.max_range:.0f}m）')
    print('机器人放在能看到两墙的位置（距离不限），等几秒看结果 —— Ctrl+C 退出')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
