// 定位可视化 demo（双栏窗口，OpenCV）—— 自建坐标系版
//   左半：雷达点云俯视图（自建坐标系，以机器人为中心 ±5m）
//   右半：南墙线(红)/西墙线(绿) + 估计位置(红点) + 真实位置(橙点, 仅仿真有) + 数值
// 坐标系由雷达自己建立（装车标定窗口，参数传入，默认=仿真值；真机装好后用
// scripts/calib_windows.py 实测替换），交点 = 西南角 = 原点；
// 零 IMU/odom 依赖；odom 仅用于橙色"真实位置"对比点（真机没有 → 不显示）。
// 与 localize_demo 共用同一套跟踪（wall_fit.hpp）。
//
// 运行：ros2 run radar_loc localize_view   （需先启动雷达驱动）
//   q 或 ESC 退出窗口
#include <opencv2/opencv.hpp>

#include <cstdio>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "wall_fit.hpp"

constexpr int VIEW_PX = 700;          // 单栏边长 (px)，窗口共 1400×700
constexpr double VIEW_RANGE = 5.0;    // 视野半宽 (m)：机器人居中，±5m
constexpr double SCALE = VIEW_PX / (2 * VIEW_RANGE);   // px/m

class ViewNode : public rclcpp::Node {
public:
  ViewNode() : Node("localize_view") {
    // odom 仅用于橙色"真实位置"对比（仿真里有，真机没有）
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // —— 参数：订阅主题 + 装车标定窗口（度），与 localize_demo 完全一致 ——
    declare_parameter<std::string>("scan_topic", "pavo2_scan");
    declare_parameter<double>("west_min_deg", DEFAULT_WEST_MIN_DEG);
    declare_parameter<double>("west_max_deg", DEFAULT_WEST_MAX_DEG);
    declare_parameter<double>("south_min_deg", DEFAULT_SOUTH_MIN_DEG);
    declare_parameter<double>("south_max_deg", DEFAULT_SOUTH_MAX_DEG);
    std::string scan_topic = get_parameter("scan_topic").as_string();
    west_w_ = {get_parameter("west_min_deg").as_double() * M_PI / 180.0,
               get_parameter("west_max_deg").as_double() * M_PI / 180.0};
    south_w_ = {get_parameter("south_min_deg").as_double() * M_PI / 180.0,
                get_parameter("south_max_deg").as_double() * M_PI / 180.0};
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, 10, [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { on_scan(msg); });
  }

  // 有可显示的新帧时返回 true 并填充画布
  bool render(cv::Mat& canvas) {
    Frame f;
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (!frame_.ok) return false;
      f = frame_;
    }
    cv::Mat left = canvas(cv::Rect(0, 0, VIEW_PX, VIEW_PX));
    cv::Mat right = canvas(cv::Rect(VIEW_PX, 0, VIEW_PX, VIEW_PX));

    // —— 左半：点云（黑底白点）+ 机器人十字（绿）——
    left = cv::Scalar(10, 10, 10);
    for (const auto& p : f.pts)
      set_px(left, p.x, p.y, f.rx, f.ry, cv::Scalar(220, 220, 220));
    draw_robot_cross(left, f.rx, f.ry, f.rx, f.ry, cv::Scalar(0, 255, 0));
    cv::putText(left, "point cloud (self-built frame, +/-5m around robot)", cv::Point(12, 28),
                cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(140, 140, 140), 1, cv::LINE_AA);

    // —— 右半：拟合结果 ——
    right = cv::Scalar(20, 20, 20);
    for (const auto& p : f.pts)   // 淡点云作背景
      set_px(right, p.x, p.y, f.rx, f.ry, cv::Scalar(60, 60, 60));
    // 自建系里南墙就是 y=0 的 X 轴（红，水平）、西墙就是 x=0 的 Y 轴（绿，竖直）
    draw_line(right, f.rx - VIEW_RANGE, 0, f.rx + VIEW_RANGE, 0, f.rx, f.ry, cv::Scalar(0, 0, 255), 3);
    draw_line(right, 0, f.ry - VIEW_RANGE, 0, f.ry + VIEW_RANGE, f.rx, f.ry, cv::Scalar(0, 255, 0), 3);
    // 位置点：红=估计，橙=真实（仿真对比，无 odom 时省略）
    // 自建系 = odom 系 → 两点在画布中心重合 = 定位正确
    draw_robot_cross(right, f.rx, f.ry, f.rx, f.ry, cv::Scalar(0, 0, 255));
    if (f.true_ok)
      draw_robot_cross(right, f.tx, f.ty, f.rx, f.ry, cv::Scalar(0, 165, 255));   // 橙
    // 数值文本
    char buf[160];
    snprintf(buf, sizeof(buf), "est  (%.3f, %.3f)", f.rx, f.ry);
    cv::putText(right, buf, cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
    if (f.true_ok) {
      snprintf(buf, sizeof(buf), "true (%.3f, %.3f)", f.tx, f.ty);
      cv::putText(right, buf, cv::Point(12, 54), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                  cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
      snprintf(buf, sizeof(buf), "err  x=%.1fmm y=%.1fmm", std::abs(f.rx - f.tx) * 1000,
               std::abs(f.ry - f.ty) * 1000);
    } else {
      cv::putText(right, "true (odom: n/a)", cv::Point(12, 54), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                  cv::Scalar(120, 120, 120), 1, cv::LINE_AA);
      snprintf(buf, sizeof(buf), "err  x=-- y=--");
    }
    cv::putText(right, buf, cv::Point(12, 80), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
    snprintf(buf, sizeof(buf), "pts  south=%zu west=%zu", f.ns, f.nw);
    cv::putText(right, buf, cv::Point(12, 106), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(200, 200, 200), 1, cv::LINE_AA);
    cv::putText(right, "frame: self-built (calibrated windows, no IMU/odom)", cv::Point(12, 132),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(120, 120, 120), 1, cv::LINE_AA);
    cv::putText(right, "left: raw scan | right: fitted walls + pose", cv::Point(12, VIEW_PX - 12),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(120, 120, 120), 1, cv::LINE_AA);
    return true;
  }

private:
  struct Frame {
    std::vector<Pt> pts;   // 自建系全部激光点
    double rx = 0, ry = 0; // 估计位置（画布中心 = 机器人）
    size_t ns = 0, nw = 0; // 两墙内点数
    double tx = 0, ty = 0; // 真实坐标（odom，仅仿真对比；自建系 = odom 系，直接相等）
    bool true_ok = false;
    bool ok = false;
  };

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // 1) 激光点 → 笛卡尔（laser_link 系，不经任何 TF）
    std::vector<Pt> pts;
    const size_t n = msg->ranges.size();
    pts.reserve(n);
    double ang = msg->angle_min;
    for (size_t i = 0; i < n; ++i, ang += msg->angle_increment) {
      double r = msg->ranges[i];
      if (!std::isfinite(r) || r <= msg->range_min || r >= msg->range_max) continue;
      pts.push_back({r * std::cos(ang), r * std::sin(ang)});
    }

    // 2) 自建坐标系（启动时按标定窗口取两墙 = 西墙+南墙，交点 = 西南角），
    //    建好后锁定。方向 = 标定窗口，不需要 odom/IMU 提供"哪面是南墙"。
    if (!sf_.ok) {
      sf_ = build_frame(pts, west_w_, south_w_);
      if (!sf_.ok) {
        if (++init_tries_ % 10 == 1)
          printf("⚠ 启动帧西墙/南墙窗口内点不足 —— 请在两窗口方向能看到两面垂直墙的"
                 "位置启动（距离不限，西走廊测距可直接起；必要时用 calib_windows.py "
                 "重新标定窗口）\n");
        return;
      }
      c_s_ = sf_.south.c;
      c_w_ = sf_.west.c;
      printf("✓ 自建坐标系：原点 laser(%.3f, %.3f)（西南角），机器人位置 (%.3f, %.3f)\n",
             sf_.ox, sf_.oy, sf_.rx, sf_.ry);
    }

    // 3) 每帧：窗口筛点 + 固定法线 1D RANSAC 跟踪两面墙（连续性 + 跳变上限排除
    //    平行墙冒充；点数暴跌保护在 ransac_wall_fixed 里）
    track_walls(pts, west_w_, south_w_, c_w_, c_w_cnt_, c_s_, c_s_cnt_);
    const double ex = std::fabs(c_w_), ey = std::fabs(c_s_);   // 到两墙距离，恒正

    // 4) 点云转进自建系显示（角点位置由当前估计给出）
    Pt corner = corner_in_laser(sf_, ex, ey);
    std::vector<Pt> self;
    self.reserve(pts.size());
    for (const auto& p : pts) self.push_back(to_self_at(p, sf_, corner));

    Frame f;
    f.pts = std::move(self);
    f.rx = ex;
    f.ry = ey;
    f.ns = c_s_cnt_;
    f.nw = c_w_cnt_;
    // 真实位置（odom，仅仿真对比）：自建系与 odom 系重合（原点=西南角、轴=东/北），
    // 所以真实位置 = odom 坐标本身，不做任何旋转。
    if (tf_buffer_->canTransform("odom", "laser_link", tf2::TimePointZero)) {
      try {
        auto tr = tf_buffer_->lookupTransform("odom", "laser_link", tf2::TimePointZero);
        f.tx = tr.transform.translation.x;
        f.ty = tr.transform.translation.y;
        f.true_ok = true;
      } catch (const tf2::TransformException&) {}
    }
    f.ok = true;
    {
      std::lock_guard<std::mutex> lk(mu_);
      frame_ = std::move(f);
    }
  }

  // 世界坐标 (x, y) → 画布像素；返回是否在画布内
  bool to_px(double x, double y, double rx, double ry, int& px, int& py) const {
    px = (int)std::lround(VIEW_PX / 2 + (x - rx) * SCALE);
    py = (int)std::lround(VIEW_PX / 2 - (y - ry) * SCALE);   // y 向上
    return px >= 0 && px < VIEW_PX && py >= 0 && py < VIEW_PX;
  }

  void set_px(cv::Mat& img, double x, double y, double rx, double ry, cv::Scalar c) const {
    int px, py;
    if (to_px(x, y, rx, ry, px, py)) img.at<cv::Vec3b>(py, px) = cv::Vec3b((uchar)c[0], (uchar)c[1], (uchar)c[2]);
  }

  void draw_line(cv::Mat& img, double x1, double y1, double x2, double y2,
                 double rx, double ry, cv::Scalar c, int thick) const {
    // 端点可能落在画布外（墙线画满视野时很常见）：
    // 用 cv::clipLine 把线段裁剪到画布内，避免画到画布外或产生垃圾坐标
    cv::Point p1((int)std::lround(VIEW_PX / 2 + (x1 - rx) * SCALE),
                 (int)std::lround(VIEW_PX / 2 - (y1 - ry) * SCALE));
    cv::Point p2((int)std::lround(VIEW_PX / 2 + (x2 - rx) * SCALE),
                 (int)std::lround(VIEW_PX / 2 - (y2 - ry) * SCALE));
    cv::Rect view(0, 0, VIEW_PX, VIEW_PX);
    if (cv::clipLine(view, p1, p2)) cv::line(img, p1, p2, c, thick, cv::LINE_AA);
  }

  void draw_robot_cross(cv::Mat& img, double x, double y, double rx, double ry, cv::Scalar c) const {
    int px, py;
    if (!to_px(x, y, rx, ry, px, py)) return;
    cv::circle(img, cv::Point(px, py), 6, c, 2, cv::LINE_AA);
    cv::line(img, cv::Point(px - 12, py), cv::Point(px + 12, py), c, 1, cv::LINE_AA);
    cv::line(img, cv::Point(px, py - 12), cv::Point(px, py + 12), c, 1, cv::LINE_AA);
  }

  SelfFrame sf_;                       // 自建坐标系 + 锁定的两面墙
  AngleWindow west_w_, south_w_;       // 装车标定窗口（launch 参数，弧度）
  double c_s_ = 0, c_w_ = 0;           // 两面墙当前偏移
  size_t c_s_cnt_ = 0, c_w_cnt_ = 0;   // 两墙最后成功跟踪的内点数
  uint64_t init_tries_ = 0;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  std::mutex mu_;
  Frame frame_;
};

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ViewNode>();
  printf("  localize_view：左=点云，右=拟合墙线（红=南墙 绿=西墙，红点=估计 橙点=真实）\n");
  printf("  坐标系自建（标定窗口=launch 参数，默认仿真值），零 IMU/odom\n");
  printf("  q / ESC 退出窗口。等待 /pavo2_scan ...\n");
  cv::Mat canvas(VIEW_PX, VIEW_PX * 2, CV_8UC3);
  bool shown = false, saved = false;
  const char* save_path = getenv("LOCALIZE_VIEW_SAVE");   // 调试/截图用：自动存第一帧
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    if (node->render(canvas)) {
      cv::imshow("localize_view", canvas);
      shown = true;
      if (save_path && !saved) {
        cv::imwrite(save_path, canvas);
        saved = true;
        printf("  saved %s\n", save_path);
      }
    } else if (!shown) {
      cv::imshow("localize_view", canvas);   // 先建窗口，等数据
    }
    int k = cv::waitKey(30);
    if (k == 'q' || k == 27) break;
  }
  cv::destroyAllWindows();
  rclcpp::shutdown();
  return 0;
}
