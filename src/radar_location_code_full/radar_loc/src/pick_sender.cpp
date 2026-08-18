// 人工 OUT 选择器：点击 1~4 后持续发布 skip_pos，供 serial_sender 作为优先输入。
#include <chrono>
#include <string>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace {
constexpr char kWindow[] = "Manual OUT selector";
constexpr int kWidth = 760;
constexpr int kHeight = 540;
}

class PickSender : public rclcpp::Node {
public:
  PickSender() : Node("pick_sender") {
    declare_parameter<std::string>("out_topic", "skip_pos");
    declare_parameter<double>("publish_rate_hz", 10.0);
    declare_parameter<bool>("show_view", true);
    out_topic_ = get_parameter("out_topic").as_string();
    publish_rate_hz_ = get_parameter("publish_rate_hz").as_double();
    show_view_ = get_parameter("show_view").as_bool();
    if (publish_rate_hz_ <= 0.0) publish_rate_hz_ = 10.0;

    publisher_ = create_publisher<std_msgs::msg::UInt8>(out_topic_, 10);
    const int button_width = 320;
    const int button_height = 160;
    constexpr int gap = 24;
    const int left = (kWidth - button_width * 2 - gap) / 2;
    for (int index = 0; index < 4; ++index) {
      buttons_[index] = cv::Rect(left + (index % 2) * (button_width + gap),
                                 90 + (index / 2) * (button_height + gap),
                                 button_width, button_height);
    }
    if (show_view_) {
      cv::namedWindow(kWindow, cv::WINDOW_NORMAL);
      cv::resizeWindow(kWindow, kWidth, kHeight);
      cv::setMouseCallback(kWindow, &PickSender::on_mouse, this);
    }
    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                               [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "Manual OUT selector: %s; choose 1-4, Q/Esc exits.",
                out_topic_.c_str());
  }

  ~PickSender() override {
    if (show_view_) cv::destroyWindow(kWindow);
  }

private:
  void select(uint8_t value) {
    selected_out_ = value;
    RCLCPP_INFO(get_logger(), "Manual OUT=%u selected.", value);
  }

  void tick() {
    if (selected_out_ != 0) {
      std_msgs::msg::UInt8 message;
      message.data = selected_out_;
      publisher_->publish(message);
    }
    if (!show_view_) return;
    cv::Mat image(kHeight, kWidth, CV_8UC3, cv::Scalar(36, 36, 36));
    cv::putText(image, "MANUAL OUT", {250, 50}, cv::FONT_HERSHEY_SIMPLEX, 1.0,
                {245, 245, 245}, 2, cv::LINE_AA);
    for (int index = 0; index < 4; ++index) {
      const uint8_t value = static_cast<uint8_t>(index + 1);
      const bool selected = selected_out_ == value;
      cv::rectangle(image, buttons_[index], selected ? cv::Scalar(45, 170, 45)
                                                       : cv::Scalar(85, 70, 55), -1);
      cv::rectangle(image, buttons_[index], cv::Scalar(220, 220, 220), 2);
      cv::putText(image, std::to_string(value), {buttons_[index].x + 132, buttons_[index].y + 100},
                  cv::FONT_HERSHEY_SIMPLEX, 3.0, {255, 255, 255}, 5, cv::LINE_AA);
    }
    cv::putText(image, "Click or press 1-4. Q / Esc = quit.", {180, 520},
                cv::FONT_HERSHEY_SIMPLEX, 0.65, {190, 190, 190}, 1, cv::LINE_AA);
    cv::imshow(kWindow, image);
    const int key = cv::waitKey(1) & 0xff;
    if (key >= '1' && key <= '4') select(static_cast<uint8_t>(key - '0'));
    if (key == 'q' || key == 'Q' || key == 27) rclcpp::shutdown();
  }

  static void on_mouse(int event, int x, int y, int, void* userdata) {
    if (event != cv::EVENT_LBUTTONDOWN) return;
    auto* self = static_cast<PickSender*>(userdata);
    for (int index = 0; index < 4; ++index) {
      if (self->buttons_[index].contains(cv::Point(x, y))) {
        self->select(static_cast<uint8_t>(index + 1));
        return;
      }
    }
  }

  std::string out_topic_;
  double publish_rate_hz_ = 10.0;
  bool show_view_ = true;
  uint8_t selected_out_ = 0;
  cv::Rect buttons_[4];
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PickSender>());
  rclcpp::shutdown();
  return 0;
}
