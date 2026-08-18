// 墙线拟合公共代码：localize_demo 与 localize_view 共用
// 自建坐标系定位（零 IMU/odom 依赖）：
//   1. 装车标定：角度窗口由 launch 参数传入（默认=仿真标定值，已随真机实测替换）。
//      窗口含义：西墙/南墙在激光系（即 /pavo2_scan 发布的角度约定）里各占哪两个
//      角度区间 —— 方向不需要 IMU/odom 提供，已经写在窗口里。
//      实测方法：机器人在两面垂直墙前（角落或走廊，距离不限），跑
//      scripts/calib_windows.py 看墙峰值角度。
//   2. 建系（启动帧）：窗口筛点 → 各窗口固定法线一维 RANSAC（西墙 x=c、南墙 y=c）→
//      两墙交点 = 西南角 = 原点。坐标轴由标定窗口隐含：X 轴沿南墙、Y 轴沿西墙，
//      法线方向见 build_frame —— 机器人在第一象限，坐标恒正。
//   3. 每帧跟踪：窗口筛点 + 固定法线 1D RANSAC。窗口物理上排除其他障碍；
//      平行墙（如较远的那面同向墙）方位角也在窗口里，靠连续性排除：
//      偏移一帧跳 >0.5m 的候选不是锁定的那面墙 → 拒绝，宁可位置滞后不瞬移。
// 前提：机器人基本不旋转（墙线在激光系里的方向才恒定）。转弯中定位会失真，转完恢复。
#pragma once

#include <array>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

constexpr double RANSAC_THRESH = 0.05;  // RANSAC 内点阈值：点到线距离 < 5cm 算墙上的点
constexpr int RANSAC_ITERS = 80;
constexpr double MIN_INLIERS = 10.0;    // 内点不足视为拟合失败
// 墙线偏移一帧最多能动的物理上限 (m)：机器人最快 ~1m/s × 10Hz = 10cm/帧，留 5 倍余量。
// 超过说明这面"墙"不是锁定的那面（平行的远处墙方位角也在窗口里，投影上离旧偏移最近
// 且点数很大，会冒充原墙让位置瞬移）——拒绝，宁可位置滞后。
constexpr double MAX_WALL_STEP = 0.5;
// 建系（build_frame）不做距离限制：启动位置任意，窗口已按角度定向（墙在哪个角度区间
// 是标定写死的，跟距离无关），起点取窗口内离雷达最近的簇 = 该方向的墙。西走廊测距、
// 离墙几米到几十米都能直接起（旧版限 1m，墙稍远就建不了系）。
constexpr double BUILD_MAX_STEP = 1e9;

// —— 装车标定窗口（度，默认=仿真标定值；真机装好后用 calib_windows.py 实测替换）——
// 仿真约定（盲区正中=激光系 0°）：西墙 = 180°±40°、南墙 = 270°±40°。
// 真实 Pavo2 驱动发布角度 = 雷达原生角 − 180°（盲区在 ±180°），所以真机窗口值不同；
// 若真机装法与仿真相同（雷达原生 0° 朝右），西墙在发布角 0°±40°（跨 0°，min 为负）、
// 南墙在 90°±40° —— 具体以实测为准，launch 参数里改即可，无需重编译。
constexpr double DEFAULT_WEST_MIN_DEG = 140.0;
constexpr double DEFAULT_WEST_MAX_DEG = 220.0;
constexpr double DEFAULT_SOUTH_MIN_DEG = 230.0;
constexpr double DEFAULT_SOUTH_MAX_DEG = 310.0;

struct Pt {
  double x, y;
};

// 一个角度窗口（弧度）。min 可为负（跨 0° 的窗口，如真实西墙在发布角 0°±40°）。
struct AngleWindow {
  double min, max;
};

// 角度 a（已归一化到 [0,2π)）是否在窗口内。窗口跨 0°（min>max）时取两段。
inline bool in_window(double a, const AngleWindow& w) {
  double lo = w.min, hi = w.max;
  // 两界各归到 [0,2π)：只负下界（如 [-40,40]）→ lo>hi → 取两段（跨 0°）；
  // 两界都负（如 [-40,-10]）→ 连续区间；全正 → 原样。注意不能把正上界也加 2π
  // （那样 lo≤hi 会误走"连续"分支，窗口变成 [320°,360°)，0°~40° 反而丢了）。
  if (lo < 0) lo += 2 * M_PI;
  if (hi < 0) hi += 2 * M_PI;
  return lo <= hi ? (a >= lo && a <= hi) : (a >= lo || a <= hi);
}

// 一条墙线（激光坐标系，法线式）：n·p = c，n 为单位法线且指向机器人一侧（原点侧）。
// 于是"机器人到墙的距离"= |c|。法线方向由装车标定固定，之后恒定。
struct WallLine {
  double nx = 0, ny = 0, c = 0;
  size_t count = 0;
};

// 固定法线的一维 RANSAC（建系/跟踪共用）：
// 法线方向 (nx, ny) 已固定（西墙 (1,0)、南墙 (0,1)，来自装车标定窗口），
// 每帧只需找"偏移量"：把所有点投影到法线上，墙 = 投影最密集的位置。
// 取"离上一帧偏移 prev_c 最近"的候选簇（墙不会一帧跳走）。
// 两道防线防止"跟丢后锁死在小簇上"：
//   1) 点数下限：候选簇点数必须 ≥ 上一帧点数的 1/5（prev_count>0 时）。
//      快速横移时激光点云被拉成剪切畸变，墙的投影散开、点数暴跌，
//      残存的十几点小簇不是墙 —— 拒绝它，宁可这帧不更新（位置滞后），
//      等点云恢复正常后再追上去；伪簇从此永远不够格，不会锁死。
//   2) 偏移上限：|候选偏移 − prev_c| > max_step 的候选（平行内墙冒充）直接拒绝。
//      跟踪用默认 MAX_WALL_STEP=0.5（一帧最多动 0.5m）；建系传 BUILD_MAX_STEP
//      （无距离限制 —— 墙由角度窗口定向，见 build_frame）。
// 找到则用内点投影均值精化；找不到（count==0）保持上一帧偏移（或建系失败）。
inline WallLine ransac_wall_fixed(const std::vector<Pt>& pts, double nx, double ny,
                                  double prev_c, size_t prev_count, double max_step = MAX_WALL_STEP) {
  WallLine out{nx, ny, prev_c, 0};
  if (pts.size() < 4) return out;
  std::vector<double> proj;
  proj.reserve(pts.size());
  for (const auto& p : pts) proj.push_back(nx * p.x + ny * p.y);

  struct Cand { double c; size_t cnt; };
  std::vector<Cand> cands;
  std::mt19937 rng(7);
  std::uniform_int_distribution<size_t> pick(0, pts.size() - 1);
  for (int it = 0; it < RANSAC_ITERS; ++it) {
    double c = proj[pick(rng)];
    bool dup = false;
    for (const auto& cd : cands)
      if (std::abs(cd.c - c) < RANSAC_THRESH) { dup = true; break; }
    if (dup) continue;
    size_t cnt = 0;
    for (double v : proj)
      if (std::abs(v - c) < RANSAC_THRESH) cnt++;
    cands.push_back({c, cnt});
  }
  if (cands.empty()) return out;

  const Cand* best = nullptr;
  double best_d = 1e9;
  for (const auto& cd : cands) {
    if (cd.cnt < MIN_INLIERS) continue;                  // 太小的簇不算墙
    if (prev_count > 0 && cd.cnt < prev_count / 5) continue;  // 点数暴跌 → 不是同一面墙
    if (std::abs(cd.c - prev_c) > max_step) continue;    // 偏移超上限 → 是别的墙，不是锁定的这面
    double d = std::abs(cd.c - prev_c);
    if (d < best_d) { best_d = d; best = &cd; }
  }
  if (!best) return out;
  // 精化：全部内点的投影均值（比单个种子更稳）
  double sum = 0;
  size_t m = 0;
  for (double v : proj)
    if (std::abs(v - best->c) < RANSAC_THRESH) { sum += v; m++; }
  out = {nx, ny, sum / m, m};
  return out;
}

// 按装车标定窗口把一帧点分成"西墙窗口 / 南墙窗口"两组（方位角从激光系 0° 起算，
// 即 /pavo2_scan 发布的角度约定）。每个点至多归一组；窗口外的点不参与拟合。
inline void split_wall_windows(const std::vector<Pt>& pts,
                               const AngleWindow& west_w, const AngleWindow& south_w,
                               std::vector<Pt>& west_pts, std::vector<Pt>& south_pts) {
  west_pts.clear();
  south_pts.clear();
  for (const auto& p : pts) {
    double a = std::atan2(p.y, p.x);
    if (a < 0) a += 2 * M_PI;
    if (in_window(a, west_w)) west_pts.push_back(p);
    else if (in_window(a, south_w)) south_pts.push_back(p);
  }
}

// 自建坐标系：原点（两墙交点）+ X 轴（沿南墙）+ Y 轴（沿西墙），
// 全部在激光坐标系里表示。建立后锁定，仅"原点在激光系里的位置"随估计移动。
// 轴方向 = 从对应墙指向机器人（build_frame 里按 c 的符号定）：墙在左/后（c<0，
// 仿真约定）→ X 朝东、Y 朝北，与旧版一致；墙在右/前（c>0，真实 Pavo2 驱动发布角
// = 原生角−180°，同款装法下墙就落在这边）→ 轴自动反向 —— 机器人始终在第一象限，
// 坐标恒正。不是判向判出来的。
struct SelfFrame {
  bool ok = false;
  double ox = 0, oy = 0;    // 原点（两墙交点）在启动帧激光系里的坐标
  double xx = 1, xy = 0;    // X 轴单位向量（沿南墙，从西墙指向机器人）
  double yx = 0, yy = 1;    // Y 轴单位向量（沿西墙，从南墙指向机器人）
  double rx = 0, ry = 0;    // 启动时机器人在自建系里的坐标（= 到两墙的距离，恒正）
  WallLine south, west;     // 锁定的两面墙（法线方向恒定，c 每帧更新）
};

// 用一帧激光点建立坐标系（零 IMU/odom）：
//   1. 按标定窗口筛点：西墙窗口 / 南墙窗口（方向已写在窗口里，无需判向）
//   2. 各窗口固定法线 1D RANSAC：西墙 = 竖直线 x=c、南墙 = 水平线 y=c。
//      |c| = 到墙距离；c 的符号（墙在机器人哪一侧）由装车方式决定，不预设
//   3. 原点（两墙交点）激光系 (west.c, south.c)
//   4. 坐标轴方向 = 从对应墙指向机器人（见下）→ 机器人在第一象限，坐标恒正
// 启动位置不限距离：在标定窗口方向能看到两面垂直墙即可（角落、西走廊测距都行；
// 窗口内点密度与距离无关）。
inline SelfFrame build_frame(const std::vector<Pt>& pts,
                             const AngleWindow& west_w, const AngleWindow& south_w) {
  SelfFrame f;
  std::vector<Pt> wp, sp;
  split_wall_windows(pts, west_w, south_w, wp, sp);
  // 建系不做距离限制（BUILD_MAX_STEP，见顶部）：墙由角度窗口定向，跟距离无关；
  // 取窗口内离雷达最近的簇 = 该方向的墙。角落、西走廊测距（几米到几十米）都能起。
  WallLine west = ransac_wall_fixed(wp, 1, 0, 0, 0, BUILD_MAX_STEP);   // 法线朝东：竖直线 x = c
  WallLine south = ransac_wall_fixed(sp, 0, 1, 0, 0, BUILD_MAX_STEP);  // 法线朝北：水平线 y = c
  if (west.count < MIN_INLIERS || south.count < MIN_INLIERS) return f;
  f.ox = west.c;    // 角点激光系坐标（c 可正可负，看装车方向）
  f.oy = south.c;
  // 轴方向 = 从墙指向机器人：c<0（墙在左/后，仿真约定）→ X 朝东、Y 朝北，同旧版；
  // c>0（真实驱动发布角=原生角−180°，同款装法墙就在右/前）→ 自动反向。
  // 两种情况下机器人都落在第一象限，坐标恒正，角点仍是两墙交点。
  f.xx = west.c < 0 ? 1.0 : -1.0;  f.xy = 0;   // X 轴（沿南墙，从西墙指向机器人）
  f.yx = 0;                        f.yy = south.c < 0 ? 1.0 : -1.0;   // Y 轴（沿西墙）
  f.rx = std::fabs(west.c);   f.ry = std::fabs(south.c);   // 到两墙距离，恒正
  f.south = south;
  f.west = west;
  f.ok = true;
  return f;
}

// 每帧跟踪（窗口筛点 + 固定法线 1D RANSAC + 连续性）：
//   窗口物理上排除其他障碍；连续性 + MAX_WALL_STEP 排除平行墙冒充
//   （方位角也在窗口里，但偏移一帧跳 0.5m+ → 拒绝，宁可位置滞后）。
//   点数暴跌保护在 ransac_wall_fixed 里。
//   位置 = 到两墙距离：x = |c_w|，y = |c_s|（c 符号由装车方向决定，见 build_frame）。
inline void track_walls(const std::vector<Pt>& pts,
                        const AngleWindow& west_w, const AngleWindow& south_w,
                        double& c_w, size_t& c_w_cnt,
                        double& c_s, size_t& c_s_cnt) {
  std::vector<Pt> wp, sp;
  split_wall_windows(pts, west_w, south_w, wp, sp);
  WallLine w = ransac_wall_fixed(wp, 1, 0, c_w, c_w_cnt);
  WallLine s = ransac_wall_fixed(sp, 0, 1, c_s, c_s_cnt);
  if (w.count > 0) { c_w = w.c; c_w_cnt = w.count; }
  if (s.count > 0) { c_s = s.c; c_s_cnt = s.count; }
}

// 由当前估计位置 (x, y) 推算西南角在当前激光系里的坐标。
// 激光系原点随机器人移动，角点在激光系里的坐标也在变：
// 角点 = 机器人 - (x·X + y·Y)（X/Y 方向恒定，来自装车标定）。
inline Pt corner_in_laser(const SelfFrame& f, double x, double y) {
  return {-x * f.xx - y * f.yx, -x * f.xy - y * f.yy};
}

// 激光坐标系点 → 自建坐标系（角点位置由估计位置给出，见 corner_in_laser）
inline Pt to_self_at(const Pt& p, const SelfFrame& f, const Pt& corner) {
  double dx = p.x - corner.x, dy = p.y - corner.y;
  return {dx * f.xx + dy * f.xy, dx * f.yx + dy * f.yy};
}

// 自建坐标系点 → 激光坐标系（画 rviz 标记用）
inline Pt from_self_at(const Pt& p, const SelfFrame& f, const Pt& corner) {
  return {corner.x + p.x * f.xx + p.y * f.yx, corner.y + p.x * f.xy + p.y * f.yy};
}
