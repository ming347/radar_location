// 平面键盘遥控（C++ 版，复刻 nodes/keyboard_straight.py）
//
// 前进/后退/左移/右移（横向平移），不旋转 —— 对应实际比赛场景
// （机器人直行定位，必要时横移调整位置）。
// 按住 w/s 前后走、a/d 左右平移（无 angular.z，永不旋转），松开自动停；
// q/e 调速；空格急停；Ctrl+C 退出。
// 按之前先点击本终端窗口获得焦点（不要点 Gazebo 窗口，按键会被它吃掉）。
//
// 运行：
//   source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
//   ros2 run radar_loc keyboard_straight
//   （需先启动 run_demo.launch.py）

#include <sys/select.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

constexpr double SPEED_INIT = 0.3;   // 初始速度 m/s
constexpr double SPEED_STEP = 0.1;   // q/e 速度步进
constexpr double SPEED_MIN = 0.05;
constexpr double SPEED_MAX = 1.0;
constexpr double IDLE_STOP = 0.25;   // 松开按键后多久自动停（秒）
constexpr double POLL = 0.05;        // 轮询间隔（秒）

// 按键 → 平移轴；w/a 为正向（前进/左移），s/d 为负向
const std::map<char, std::string> KEY_AXIS{{'w', "x"}, {'s', "x"}, {'a', "y"}, {'d', "y"}};

static void print_help(double speed) {
  printf("【平面遥控 · 不旋转】\n");
  printf("  按住 w / s  前进 / 后退\n");
  printf("  按住 a / d  左移 / 右移（横移，不旋转）\n");
  printf("  q / e       减速 / 加速（当前 %.1f m/s）\n", speed);
  printf("  空格         急停\n");
  printf("  Ctrl+C       退出\n");
  printf("※ 按之前先点本终端窗口，别点 Gazebo 窗口\n");
}

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);   // 管道/终端都即时输出
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("keyboard_straight");
  auto pub = node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

  double speed = SPEED_INIT;
  double axes_x = 0.0, axes_y = 0.0;            // 当前目标速度（x 前后 / y 左右，独立）
  double last_x = 0.0, last_y = 0.0;            // 各轴最后一次按键时刻（steady 秒）

  print_help(speed);
  printf("  按键会发布到 /cmd_vel（linear.x/y，永不旋转）—— 真车运动控制待接入\n");
  printf("  按 w 试试 —— 这里会显示 \"→ vx=0.30\" 说明按键生效\n");

  // 非规范终端模式（不 echo、回车即读），仅 tty 下；管道模式保持原样
  struct termios orig{};
  bool tty = isatty(STDIN_FILENO) != 0;
  if (tty) {
    tcgetattr(STDIN_FILENO, &orig);
    struct termios raw = orig;
    raw.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
  }

  auto send = [&]() {
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = axes_x;
    msg.linear.y = axes_y;
    msg.angular.z = 0.0;   // 永远不旋转
    pub->publish(msg);
    if (axes_x != 0.0 || axes_y != 0.0)
      printf("  → vx=%.2f vy=%.2f m/s\n", axes_x, axes_y);
  };

  while (rclcpp::ok()) {
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(STDIN_FILENO, &fds);
    struct timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = (useconds_t)(POLL * 1e6);
    int ready = select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv);
    if (ready < 0) {
      if (rclcpp::ok()) continue;   // EINTR（如 SIGINT 触发）
      break;
    }
    if (ready > 0) {                // 有按键
      char c;
      ssize_t n = read(STDIN_FILENO, &c, 1);
      if (n <= 0) break;            // EOF / 终端关闭
      double now = std::chrono::duration<double>(
                       std::chrono::steady_clock::now().time_since_epoch())
                       .count();
      if (c == 'w' || c == 'a') {
        (c == 'w' ? axes_x : axes_y) = speed;
        (c == 'w' ? last_x : last_y) = now;
        send();
      } else if (c == 's' || c == 'd') {
        (c == 's' ? axes_x : axes_y) = -speed;
        (c == 's' ? last_x : last_y) = now;
        send();
      } else if (c == ' ') {
        axes_x = axes_y = 0.0;
        printf("  急停\n");
        send();
      } else if (c == 'q' || c == 'e') {
        speed = std::max(SPEED_MIN, std::min(SPEED_MAX, speed + (c == 'e' ? SPEED_STEP : -SPEED_STEP)));
        printf("  速度 → %.1f m/s\n", speed);
      } else if (c == '\n') {
        axes_x = axes_y = 0.0;      // 管道（测试）模式视为"松开"
        send();
      } else if (c == 3) {          // Ctrl+C 字符（无 ISIG 时可能收到）
        axes_x = axes_y = 0.0;
        send();
        break;
      }
    } else {
      // 无按键：各轴独立，超过 IDLE_STOP 没按键 → 该轴归零
      double now = std::chrono::duration<double>(
                       std::chrono::steady_clock::now().time_since_epoch())
                       .count();
      bool stopped = false;
      if (axes_x != 0.0 && now - last_x > IDLE_STOP) { axes_x = 0.0; stopped = true; }
      if (axes_y != 0.0 && now - last_y > IDLE_STOP) { axes_y = 0.0; stopped = true; }
      if (stopped) send();
    }
  }

  if (tty) tcsetattr(STDIN_FILENO, TCSANOW, &orig);
  axes_x = axes_y = 0.0;
  send();
  rclcpp::shutdown();
  return 0;
}
