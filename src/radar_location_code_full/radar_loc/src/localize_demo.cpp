// 雷达直线拟合定位 demo（C++）—— 自建坐标系版，零 odom/IMU 依赖
//
// 思路（真机雷达遮挡 → 只用朝向 west/south 两面的点做定位）：
//   1. 装车标定：角度窗口由参数传入（scan_topic、west/south_min/max_deg，
//      默认=仿真标定值）。窗口含义 = 西墙/南墙在 /pavo2_scan 角度约定里各占哪两个
//      区间；方向不需要 IMU/odom 提供，已经写在窗口里（装车后实测替换，见
//      scripts/calib_windows.py，改 launch 参数即可，无需重编译）。
//   2. 启动帧：窗口筛点 + 固定法线 RANSAC（西墙 x=c、南墙 y=c）→ 交点 = 西南角 =
//      原点；X 轴 = 西墙法线（沿南墙）、Y 轴 = 南墙法线（沿西墙）
//      → 机器人在第一象限。建好锁定。
//   3. 每帧：窗口筛点 + 固定法线一维 RANSAC 跟踪（连续性 + 0.5m 跳变上限排除
//      平行墙冒充），位置 = 到两墙距离：x = |c_west|，y = |c_south|
//   4. odom 只用于打印"真实"坐标做效果对比；真机没有 odom → 自动省略（真/差两段）。
//      rviz marker（/loc_wall_lines）仅在有 odom 时发布，真机用 localize_view 可视化。
//
// 运行：
//   source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
//   ros2 launch launch/real_radar.launch.py   # 驱动 + 本节点 + 可视化 一键起
//   或：ros2 run radar_loc localize_demo

#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose2_d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "wall_fit.hpp"

constexpr int PRINT_EVERY = 100;      // 每 N 帧打印一次（真机双回波 ~100Hz → 1Hz 打印）
constexpr double LINE_LEN = 3.0;      // rviz 里墙线的显示长度 (m)

class LocalizeNode : public rclcpp::Node {
public:
  LocalizeNode() : Node("localize_demo") {
    // odom 只用于打印真实坐标做对比，定位算法本身不用它（真机上没有 odom 也能跑）
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/loc_wall_lines", 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::Pose2D>("/radar_pose", 10);
    west_window_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/loc/west_window_points", 10);
    south_window_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/loc/south_window_points", 10);

    // —— 参数：订阅主题 + 装车标定窗口（度）。窗口默认=仿真标定值，
    //    真机装好后用 scripts/calib_windows.py 实测墙峰值角度，改 launch 参数即可 ——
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
    printf("  scan_topic=%s  窗口: 西墙 %.0f°~%.0f°  南墙 %.0f°~%.0f°\n",
           scan_topic.c_str(),
           get_parameter("west_min_deg").as_double(), get_parameter("west_max_deg").as_double(),
           get_parameter("south_min_deg").as_double(), get_parameter("south_max_deg").as_double());
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, 10, [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { on_scan(msg); });
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // 1) 激光点 → 笛卡尔（雷达系，自建坐标系的原始数据，不经任何 TF）
    std::vector<Pt> pts;
    const size_t n = msg->ranges.size();
    pts.reserve(n);
    double ang = msg->angle_min;
    for (size_t i = 0; i < n; ++i, ang += msg->angle_increment) {
      double r = msg->ranges[i];
      if (!std::isfinite(r) || r <= msg->range_min || r >= msg->range_max) continue;
      pts.push_back({r * std::cos(ang), r * std::sin(ang)});
    }

    // 始终发布两个标定窗口内的点，即使两面墙尚未拟合成功也可在 RViz 中观察。
    std::vector<Pt> west_pts, south_pts;
    split_wall_windows(pts, west_w_, south_w_, west_pts, south_pts);
    publish_window_cloud(*msg, west_pts, west_window_pub_);
    publish_window_cloud(*msg, south_pts, south_window_pub_);

    // 2) 坐标系未建立：用这一帧建系（窗口筛点 + 两墙交点 = 西南角），建好后锁定。
    //    方向 = 标定窗口，不需要 odom/IMU 提供"哪面是南墙"。
    if (!sf_.ok) {
      sf_ = build_frame(pts, west_w_, south_w_);
      if (!sf_.ok) {
        if (++init_tries_ % 10 == 1)
          printf("⚠ 启动帧西墙/南墙窗口内点不足 —— 请在两窗口方向能看到两面垂直墙的"
                 "位置启动（距离不限，西走廊测距可直接起；必要时用 calib_windows.py "
                 "重新标定窗口）\n");
        return;
      }
      c_s_ = sf_.south.c;   // 南墙偏移（|c| = 到南墙距离 = y，c 符号看装车方向）
      c_w_ = sf_.west.c;    // 西墙偏移（|c| = 到西墙距离 = x）
      printf("✓ 自建坐标系：原点 laser(%.3f, %.3f)（西南角），机器人位置 (%.3f, %.3f)\n",
             sf_.ox, sf_.oy, sf_.rx, sf_.ry);
    }

    // 3) 每帧：窗口筛点 + 固定法线 1D RANSAC 跟踪两面墙（连续性 + 跳变上限
    //    排除平行墙冒充；点数暴跌保护在 ransac_wall_fixed 里）
    track_walls(pts, west_w_, south_w_, c_w_, c_w_cnt_, c_s_, c_s_cnt_);
    const double ex = std::fabs(c_w_);   // 估计位置（到两墙距离，恒为正）
    const double ey = std::fabs(c_s_);
    geometry_msgs::msg::Pose2D pose;
    pose.x = ex;
    pose.y = ey;
    pose.theta = 0.0;
    pose_pub_->publish(pose);

    // odom 真值（仅仿真对比用；真机没有 → "--"）
    double tx = 0, ty = 0;
    bool have_true = false;
    if (tf_buffer_->canTransform("odom", "laser_link", tf2::TimePointZero)) {
      try {
        auto tr = tf_buffer_->lookupTransform("odom", "laser_link", tf2::TimePointZero);
        tx = tr.transform.translation.x;
        ty = tr.transform.translation.y;
        have_true = true;
      } catch (const tf2::TransformException&) {}
    }

    frame_cnt_++;
    if (frame_cnt_ % PRINT_EVERY == 0) {
      // 紧凑格式：坐标打头、短标签、无括号（真机无 odom 时省略"真/差"两段）
      if (have_true)
        printf("[定位] x=%.3f y=%.3f 真=%.3f %.3f 差=%.1f %.1fmm 南=%zu 西=%zu\n",
               ex, ey, tx, ty, std::abs(ex - tx) * 1000, std::abs(ey - ty) * 1000,
               c_s_cnt_, c_w_cnt_);
      else
        printf("[定位] x=%.3f y=%.3f 南=%zu 西=%zu\n", ex, ey, c_s_cnt_, c_w_cnt_);
    }
    publish_lines(have_true);
  }

  static void publish_window_cloud(
      const sensor_msgs::msg::LaserScan& scan, const std::vector<Pt>& pts,
      const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = scan.header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto& point : pts) {
      *x = static_cast<float>(point.x);
      *y = static_cast<float>(point.y);
      *z = 0.0F;
      ++x;
      ++y;
      ++z;
    }
    publisher->publish(cloud);
  }

  // rviz 标记（odom 系，仅显示用，算法不用 odom）：
  // 自建系与 odom 系重合（原点=西南角、轴=东/北）→ 估计的西南角恒在 odom (0,0)。
  // 红球=估计西南角、蓝球=真实西南角，重合 = 装车标定正确。
  void publish_lines(bool have_true) {
    visualization_msgs::msg::MarkerArray arr;
    if (have_true) {
      arr.markers.push_back(line_marker(-LINE_LEN, 0, LINE_LEN, 0,
                                        "odom", 1.0, 0.3, 0.3, "south_fit"));
      arr.markers.push_back(line_marker(0, -LINE_LEN, 0, LINE_LEN,
                                        "odom", 0.3, 1.0, 0.3, "west_fit"));
      arr.markers.push_back(point_marker(0, 0, "odom", 1.0, 0.2, 0.2, "est_corner"));
      arr.markers.push_back(point_marker(0, 0, "odom", 0.2, 0.6, 1.0, "true_corner"));
    }
    marker_pub_->publish(arr);
  }

  static visualization_msgs::msg::Marker point_marker(double x, double y, const std::string& frame,
                                                      double r, double g, double b,
                                                      const std::string& ns) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    m.ns = ns;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = m.scale.y = m.scale.z = 0.1;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = 1.0;
    m.pose.position.x = x;
    m.pose.position.y = y;
    m.pose.position.z = 0.1;
    return m;
  }

  static visualization_msgs::msg::Marker line_marker(double x1, double y1, double x2, double y2,
                                                     const std::string& frame,
                                                     double r, double g, double b,
                                                     const std::string& ns) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    m.ns = ns;
    m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.05;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = 1.0;
    geometry_msgs::msg::Point p1, p2;
    p1.x = x1;
    p1.y = y1;
    p1.z = 0.05;
    p2.x = x2;
    p2.y = y2;
    p2.z = 0.05;
    m.points = {p1, p2};
    return m;
  }

  SelfFrame sf_;                      // 自建坐标系 + 锁定的两面墙（启动时建立，之后不变）
  AngleWindow west_w_, south_w_;      // 装车标定窗口（launch 参数，弧度）
  double c_s_ = 0, c_w_ = 0;          // 两面墙当前偏移（每帧更新；|c| = 距离）
  size_t c_s_cnt_ = 0, c_w_cnt_ = 0;  // 两墙最后成功跟踪的内点数（点数暴跌判据）
  uint64_t frame_cnt_ = 0;
  uint64_t init_tries_ = 0;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr west_window_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr south_window_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);
  rclcpp::init(argc, argv);
  printf("  直连真实雷达定位（10Hz）—— 请先启动驱动：ros2 launch launch/real_radar.launch.py\n");
  printf("  坐标系由雷达自建：装车标定窗口（launch 参数，默认=仿真值），零 IMU/odom\n");
  printf("  位置 = 到 west wall 距离(x) / 到 south wall 距离(y)，等待 /pavo2_scan ...\n");
  printf("  可视化：ros2 run radar_loc localize_view（或 launch 里 show_view:=true）\n");
  rclcpp::spin(std::make_shared<LocalizeNode>());
  rclcpp::shutdown();
  return 0;
}
