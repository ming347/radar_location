// 三个可见方块的颜色识别：西侧场地为一红三蓝，东侧场地为三红一蓝。
// 前三个通过 ROI 识别，第 4 个由场地颜色规则推理。
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace {

enum class Color { kRed, kBlue, kUnknown };

struct RoiConfig {
  cv::Size reference_size;
  std::array<cv::Rect2d, 3> normalized_rois{};
};

struct RoiSelectionState {
  cv::Mat image;
  std::vector<cv::Rect> rectangles;
  bool dragging = false;
  cv::Point start;
  cv::Point current;
};

std::string expand_home(std::string path) {
  if (path.rfind("~/", 0) != 0) return path;
  const char* home = std::getenv("HOME");
  return home ? std::string(home) + path.substr(1) : path;
}

cv::Rect to_pixel_rect(const cv::Rect2d& normalized, const cv::Size& size) {
  const int x = std::clamp(cvRound(normalized.x * size.width), 0, size.width - 1);
  const int y = std::clamp(cvRound(normalized.y * size.height), 0, size.height - 1);
  const int right = std::clamp(
      cvRound((normalized.x + normalized.width) * size.width), x + 1, size.width);
  const int bottom = std::clamp(
      cvRound((normalized.y + normalized.height) * size.height), y + 1, size.height);
  return {x, y, right - x, bottom - y};
}

cv::Rect make_clamped_rectangle(const cv::Point& a, const cv::Point& b,
                                const cv::Size& size) {
  const int left = std::clamp(std::min(a.x, b.x), 0, size.width - 1);
  const int top = std::clamp(std::min(a.y, b.y), 0, size.height - 1);
  const int right = std::clamp(std::max(a.x, b.x), left + 1, size.width);
  const int bottom = std::clamp(std::max(a.y, b.y), top + 1, size.height);
  return {left, top, right - left, bottom - top};
}

cv::Scalar roi_color(size_t index) {
  static const cv::Scalar colors[] = {{0, 255, 255}, {255, 120, 0}, {255, 0, 255}};
  return colors[index % 3];
}

void on_roi_mouse(int event, int x, int y, int, void* userdata) {
  auto& state = *static_cast<RoiSelectionState*>(userdata);
  const cv::Point point(x, y);
  if (event == cv::EVENT_LBUTTONDOWN && state.rectangles.size() < 3) {
    state.dragging = true;
    state.start = point;
    state.current = point;
  } else if (event == cv::EVENT_MOUSEMOVE && state.dragging) {
    state.current = point;
  } else if (event == cv::EVENT_LBUTTONUP && state.dragging) {
    state.dragging = false;
    state.current = point;
    const cv::Rect rectangle = make_clamped_rectangle(
        state.start, state.current, state.image.size());
    if (rectangle.width >= 15 && rectangle.height >= 15) {
      state.rectangles.push_back(rectangle);
    }
  }
}

cv::Mat make_roi_preview(const RoiSelectionState& state) {
  cv::Mat preview = state.image.clone();
  for (size_t i = 0; i < state.rectangles.size(); ++i) {
    const cv::Scalar color = roi_color(i);
    cv::rectangle(preview, state.rectangles[i], color, 3);
    cv::putText(preview, "OUT " + std::to_string(i + 1),
                {state.rectangles[i].x + 6, std::max(25, state.rectangles[i].y + 26)},
                cv::FONT_HERSHEY_SIMPLEX, 0.70, color, 2, cv::LINE_AA);
  }
  if (state.dragging) {
    cv::rectangle(preview, make_clamped_rectangle(
        state.start, state.current, state.image.size()),
        roi_color(state.rectangles.size()), 2);
  }
  cv::rectangle(preview, {0, 0}, {preview.cols - 1, 76}, cv::Scalar(0, 0, 0), cv::FILLED);
  const std::string instruction = state.rectangles.size() < 3
      ? "Draw OUT " + std::to_string(state.rectangles.size() + 1)
      : "3 ROIs ready - press S to save";
  cv::putText(preview, instruction, {15, 31}, cv::FONT_HERSHEY_SIMPLEX,
              0.75, {0, 255, 0}, 2, cv::LINE_AA);
  cv::putText(preview, "Mouse drag | U undo | R reset | S save | Q cancel",
              {15, 61}, cv::FONT_HERSHEY_SIMPLEX, 0.58,
              {0, 255, 255}, 2, cv::LINE_AA);
  return preview;
}

bool save_rois(const std::string& path, const RoiConfig& config) {
  cv::FileStorage storage(path, cv::FileStorage::WRITE);
  if (!storage.isOpened()) return false;
  cv::Mat matrix(3, 4, CV_64F);
  for (int i = 0; i < 3; ++i) {
    const cv::Rect2d& roi = config.normalized_rois[i];
    matrix.at<double>(i, 0) = roi.x;
    matrix.at<double>(i, 1) = roi.y;
    matrix.at<double>(i, 2) = roi.width;
    matrix.at<double>(i, 3) = roi.height;
  }
  storage << "reference_width" << config.reference_size.width;
  storage << "reference_height" << config.reference_size.height;
  storage << "roi_order" << "1,2,3";
  storage << "station_rois" << matrix;
  return true;
}

bool load_rois(const std::string& path, RoiConfig& config) {
  cv::FileStorage storage(path, cv::FileStorage::READ);
  if (!storage.isOpened()) return false;
  cv::Mat matrix;
  storage["reference_width"] >> config.reference_size.width;
  storage["reference_height"] >> config.reference_size.height;
  storage["station_rois"] >> matrix;
  if (matrix.rows != 3 || matrix.cols != 4) return false;
  matrix.convertTo(matrix, CV_64F);
  for (int i = 0; i < 3; ++i) {
    const cv::Rect2d roi(matrix.at<double>(i, 0), matrix.at<double>(i, 1),
                         matrix.at<double>(i, 2), matrix.at<double>(i, 3));
    if (roi.x < 0.0 || roi.y < 0.0 || roi.width <= 0.0 || roi.height <= 0.0 ||
        roi.x + roi.width > 1.0001 || roi.y + roi.height > 1.0001) {
      return false;
    }
    config.normalized_rois[i] = roi;
  }
  return true;
}

const char* color_name(Color color) {
  switch (color) {
    case Color::kRed: return "RED";
    case Color::kBlue: return "BLUE";
    default: return "UNKNOWN";
  }
}

cv::Scalar color_bgr(Color color) {
  switch (color) {
    case Color::kRed: return {0, 0, 255};
    case Color::kBlue: return {255, 120, 0};
    default: return {0, 255, 255};
  }
}

}  // namespace

class ColorOutDetectorNode : public rclcpp::Node {
public:
  ColorOutDetectorNode() : Node("color_out_detector") {
    declare_parameter<std::string>("camera_device", "/dev/video0");
    declare_parameter<int>("camera_width", 1280);
    declare_parameter<int>("camera_height", 720);
    declare_parameter<int>("camera_fps", 30);
    declare_parameter<std::string>("out_topic", "target_out");
    declare_parameter<std::string>("field_side", "west");
    declare_parameter<std::string>("roi_file", "");
    declare_parameter<std::string>("roi_mode", "ask");
    declare_parameter<bool>("show_view", true);
    declare_parameter<double>("process_rate_hz", 15.0);
    declare_parameter<double>("camera_warmup_sec", 2.0);
    declare_parameter<int>("startup_average_frames", 15);
    declare_parameter<int>("stable_frames", 15);
    declare_parameter<double>("minimum_color_ratio", 0.025);
    declare_parameter<double>("minimum_dominance", 1.30);
    declare_parameter<int>("red_s_min", 90);
    declare_parameter<int>("red_v_min", 45);
    declare_parameter<int>("blue_s_min", 65);
    declare_parameter<int>("blue_v_min", 35);

    camera_device_ = get_parameter("camera_device").as_string();
    out_topic_ = get_parameter("out_topic").as_string();
    field_side_ = get_parameter("field_side").as_string();
    if (field_side_ != "west" && field_side_ != "east") {
      throw std::runtime_error("field_side must be west or east.");
    }
    roi_file_ = expand_home(get_parameter("roi_file").as_string());
    if (roi_file_.empty()) {
      roi_file_ = expand_home("~/.ros/radar_color_rois_" + field_side_ + ".yaml");
    }
    roi_mode_ = get_parameter("roi_mode").as_string();
    show_view_ = get_parameter("show_view").as_bool();
    process_rate_hz_ = get_parameter("process_rate_hz").as_double();
    camera_warmup_sec_ = get_parameter("camera_warmup_sec").as_double();
    startup_average_frames_ = static_cast<int>(
        std::max<int64_t>(1, get_parameter("startup_average_frames").as_int()));
    stable_frames_ = static_cast<int>(
        std::max<int64_t>(1, get_parameter("stable_frames").as_int()));
    minimum_color_ratio_ = get_parameter("minimum_color_ratio").as_double();
    minimum_dominance_ = get_parameter("minimum_dominance").as_double();
    red_s_min_ = get_parameter("red_s_min").as_int();
    red_v_min_ = get_parameter("red_v_min").as_int();
    blue_s_min_ = get_parameter("blue_s_min").as_int();
    blue_v_min_ = get_parameter("blue_v_min").as_int();
    if (process_rate_hz_ <= 0.0) process_rate_hz_ = 15.0;
    if (camera_warmup_sec_ < 0.0) camera_warmup_sec_ = 0.0;

    out_pub_ = create_publisher<std_msgs::msg::UInt8>(out_topic_, 10);
    open_camera();
    configure_rois(wait_for_stable_frame());

    if (show_view_) cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
    const auto period = std::chrono::duration<double>(1.0 / process_rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { process_frame(); });
    RCLCPP_INFO(get_logger(),
                "Color detector ready: side=%s, %s -> %s, ROI file: %s, stable_frames=%d",
                field_side_.c_str(), camera_device_.c_str(), out_topic_.c_str(), roi_file_.c_str(),
                stable_frames_);
  }

  ~ColorOutDetectorNode() override {
    capture_.release();
    if (show_view_) cv::destroyWindow(window_name_);
  }

private:
  void open_camera() {
    const bool numeric_device = !camera_device_.empty() &&
        std::all_of(camera_device_.begin(), camera_device_.end(),
                    [](unsigned char c) { return std::isdigit(c) != 0; });
    if (numeric_device)
      capture_.open(std::stoi(camera_device_), cv::CAP_V4L2);
    else
      capture_.open(camera_device_, cv::CAP_V4L2);
    if (!capture_.isOpened()) {
      throw std::runtime_error("Cannot open camera: " + camera_device_);
    }
    capture_.set(cv::CAP_PROP_FRAME_WIDTH, get_parameter("camera_width").as_int());
    capture_.set(cv::CAP_PROP_FRAME_HEIGHT, get_parameter("camera_height").as_int());
    capture_.set(cv::CAP_PROP_FPS, get_parameter("camera_fps").as_int());
    capture_.set(cv::CAP_PROP_BUFFERSIZE, 1);
  }

  cv::Mat wait_for_stable_frame() {
    RCLCPP_INFO(get_logger(), "Camera warm-up: %.1f s, then average %d frames.",
                camera_warmup_sec_, startup_average_frames_);
    const auto warmup = std::chrono::duration<double>(camera_warmup_sec_);
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(warmup);
    cv::Mat frame;
    while (std::chrono::steady_clock::now() < deadline) {
      if (!capture_.read(frame) || frame.empty()) {
        throw std::runtime_error("Camera frame unavailable during warm-up.");
      }
    }

    cv::Mat sum;
    int valid_frames = 0;
    for (int i = 0; i < startup_average_frames_; ++i) {
      if (!capture_.read(frame) || frame.empty()) {
        throw std::runtime_error("Camera frame unavailable while building stable reference.");
      }
      if (sum.empty()) {
        frame.convertTo(sum, CV_32FC3);
      } else {
        cv::accumulate(frame, sum);
      }
      ++valid_frames;
    }
    cv::Mat average;
    sum.convertTo(average, frame.type(), 1.0 / valid_frames);
    return average;
  }

  void configure_rois(const cv::Mat& frame) {
    if (roi_mode_ == "load") {
      if (!load_rois(roi_file_, rois_))
        throw std::runtime_error("Cannot load ROI file: " + roi_file_);
      return;
    }
    if (roi_mode_ == "select") {
      select_rois(frame);
      return;
    }
    if (roi_mode_ != "ask") {
      throw std::runtime_error("roi_mode must be ask, load, or select.");
    }
    if (!show_view_) {
      if (!load_rois(roi_file_, rois_))
        throw std::runtime_error("show_view=false requires an existing ROI file.");
      return;
    }

    cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
    while (rclcpp::ok()) {
      cv::Mat preview = frame.clone();
      cv::rectangle(preview, {0, 0}, {preview.cols - 1, 80}, cv::Scalar(0, 0, 0), cv::FILLED);
      cv::putText(preview, "S: select 3 ROIs   L: load saved ROIs   Q: cancel",
                  {15, 32}, cv::FONT_HERSHEY_SIMPLEX, 0.72, {0, 255, 255}, 2, cv::LINE_AA);
      cv::putText(preview, "Select order = OUT 1, OUT 2, OUT 3",
                  {15, 62}, cv::FONT_HERSHEY_SIMPLEX, 0.60, {0, 255, 0}, 2, cv::LINE_AA);
      cv::imshow(window_name_, preview);
      const int key = cv::waitKey(30) & 0xff;
      if (key == 'l' || key == 'L') {
        if (load_rois(roi_file_, rois_)) return;
        RCLCPP_WARN(get_logger(), "No valid saved ROI file: %s", roi_file_.c_str());
      } else if (key == 's' || key == 'S') {
        select_rois(frame);
        return;
      } else if (key == 'q' || key == 'Q' || key == 27) {
        throw std::runtime_error("ROI selection cancelled.");
      }
    }
    throw std::runtime_error("ROS shutdown during ROI selection.");
  }

  void select_rois(const cv::Mat& frame) {
    RoiSelectionState state;
    state.image = frame.clone();
    constexpr char selection_window[] = "Select OUT ROIs";
    cv::namedWindow(selection_window, cv::WINDOW_NORMAL);
    cv::setMouseCallback(selection_window, on_roi_mouse, &state);
    while (rclcpp::ok()) {
      cv::imshow(selection_window, make_roi_preview(state));
      const int key = cv::waitKey(20) & 0xff;
      if (key == 'u' || key == 'U') {
        if (!state.rectangles.empty()) state.rectangles.pop_back();
      } else if (key == 'r' || key == 'R') {
        state.rectangles.clear();
      } else if (key == 's' || key == 'S') {
        if (state.rectangles.size() == 3) break;
        RCLCPP_WARN(get_logger(), "Please draw exactly three ROIs before saving.");
      } else if (key == 'q' || key == 'Q' || key == 27) {
        cv::destroyWindow(selection_window);
        throw std::runtime_error("ROI selection cancelled.");
      }
    }
    cv::destroyWindow(selection_window);
    if (state.rectangles.size() != 3) {
      throw std::runtime_error("Exactly three ROIs are required.");
    }
    rois_.reference_size = frame.size();
    for (int i = 0; i < 3; ++i) {
      const cv::Rect& roi = state.rectangles[i];
      if (roi.width < 15 || roi.height < 15) {
        throw std::runtime_error("ROI is too small.");
      }
      rois_.normalized_rois[i] = {
          roi.x / static_cast<double>(frame.cols),
          roi.y / static_cast<double>(frame.rows),
          roi.width / static_cast<double>(frame.cols),
          roi.height / static_cast<double>(frame.rows)};
    }
    if (!save_rois(roi_file_, rois_)) {
      throw std::runtime_error("Cannot save ROI file: " + roi_file_);
    }
    RCLCPP_INFO(get_logger(), "Saved three ROIs to %s", roi_file_.c_str());
  }

  void process_frame() {
    cv::Mat frame;
    if (!capture_.read(frame) || frame.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Camera frame unavailable.");
      return;
    }

    cv::Mat blurred, hsv, red_low, red_high, red_mask, blue_mask;
    cv::GaussianBlur(frame, blurred, {5, 5}, 0.0);
    cv::cvtColor(blurred, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(0, red_s_min_, red_v_min_), cv::Scalar(12, 255, 255), red_low);
    cv::inRange(hsv, cv::Scalar(168, red_s_min_, red_v_min_), cv::Scalar(179, 255, 255), red_high);
    cv::bitwise_or(red_low, red_high, red_mask);
    cv::inRange(hsv, cv::Scalar(98, blue_s_min_, blue_v_min_),
                cv::Scalar(132, 255, 255), blue_mask);
    const cv::Mat open_kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});
    const cv::Mat close_kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {9, 9});
    cv::morphologyEx(red_mask, red_mask, cv::MORPH_OPEN, open_kernel);
    cv::morphologyEx(red_mask, red_mask, cv::MORPH_CLOSE, close_kernel);
    cv::morphologyEx(blue_mask, blue_mask, cv::MORPH_OPEN, open_kernel);
    cv::morphologyEx(blue_mask, blue_mask, cv::MORPH_CLOSE, close_kernel);

    std::array<Color, 3> colors{};
    std::array<double, 3> red_ratios{};
    std::array<double, 3> blue_ratios{};
    for (int i = 0; i < 3; ++i) {
      const cv::Rect roi = to_pixel_rect(rois_.normalized_rois[i], frame.size());
      const double area = std::max(1, roi.area());
      red_ratios[i] = cv::countNonZero(red_mask(roi)) / area;
      blue_ratios[i] = cv::countNonZero(blue_mask(roi)) / area;
      const double strongest = std::max(red_ratios[i], blue_ratios[i]);
      const double weakest = std::min(red_ratios[i], blue_ratios[i]);
      const double dominance = strongest / std::max(weakest, 1e-6);
      colors[i] = (strongest >= minimum_color_ratio_ && dominance >= minimum_dominance_)
          ? (red_ratios[i] > blue_ratios[i] ? Color::kRed : Color::kBlue)
          : Color::kUnknown;
    }

    const int candidate_out = infer_out(colors);
    update_output(candidate_out);
    if (show_view_) show_result(frame, colors, red_ratios, blue_ratios, candidate_out);
  }

  int infer_out(const std::array<Color, 3>& colors) const {
    if (std::any_of(colors.begin(), colors.end(),
                    [](Color color) { return color == Color::kUnknown; })) {
      return 0;
    }
    const Color target_color = field_side_ == "east" ? Color::kBlue : Color::kRed;
    int target_count = 0;
    int target_index = 0;
    for (int i = 0; i < 3; ++i) {
      if (colors[i] == target_color) {
        ++target_count;
        target_index = i + 1;
      }
    }
    if (target_count == 1) return target_index;
    return target_count == 0 ? 4 : 0;
  }

  void update_output(int candidate_out) {
    if (candidate_out == 0) {
      pending_out_ = 0;
      pending_count_ = 0;
      return;
    }
    if (candidate_out == pending_out_)
      ++pending_count_;
    else {
      pending_out_ = candidate_out;
      pending_count_ = 1;
    }
    if (pending_count_ < stable_frames_) return;

    std_msgs::msg::UInt8 message;
    message.data = static_cast<uint8_t>(candidate_out);
    out_pub_->publish(message);
    if (candidate_out != published_out_) {
      RCLCPP_INFO(get_logger(), "Publish OUT=%d", candidate_out);
      published_out_ = candidate_out;
    }
  }

  void show_result(const cv::Mat& frame, const std::array<Color, 3>& colors,
                   const std::array<double, 3>& red_ratios,
                   const std::array<double, 3>& blue_ratios, int candidate_out) {
    cv::Mat view = frame.clone();
    for (int i = 0; i < 3; ++i) {
      const cv::Rect roi = to_pixel_rect(rois_.normalized_rois[i], view.size());
      const cv::Scalar color = color_bgr(colors[i]);
      cv::rectangle(view, roi, color, 3);
      const std::string label = "OUT " + std::to_string(i + 1) + " " +
          color_name(colors[i]) + " R=" + cv::format("%.3f", red_ratios[i]) +
          " B=" + cv::format("%.3f", blue_ratios[i]);
      cv::putText(view, label, {roi.x + 5, std::max(26, roi.y + 25)},
                  cv::FONT_HERSHEY_SIMPLEX, 0.52, color, 2, cv::LINE_AA);
    }
    const std::string result = candidate_out
        ? "OUT=" + std::to_string(candidate_out) +
              (candidate_out == 4 ? " (INFERRED)"
                                  : (field_side_ == "east" ? " (BLUE)" : " (RED)"))
        : "OUT=WAITING";
    cv::rectangle(view, {0, 0}, {view.cols - 1, 55}, cv::Scalar(0, 0, 0), cv::FILLED);
    cv::putText(view, result + "   R: reselect   L: reload saved ROI   Q: quit",
                {14, 35}, cv::FONT_HERSHEY_SIMPLEX, 0.70, {0, 255, 0}, 2, cv::LINE_AA);
    cv::imshow(window_name_, view);
    const int key = cv::waitKey(1) & 0xff;
    if (key == 'r' || key == 'R') {
      select_rois(frame);
      pending_out_ = 0;
      pending_count_ = 0;
    } else if (key == 'l' || key == 'L') {
      if (load_rois(roi_file_, rois_)) {
        pending_out_ = 0;
        pending_count_ = 0;
        RCLCPP_INFO(get_logger(), "Reloaded ROI file: %s", roi_file_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Cannot load ROI file: %s", roi_file_.c_str());
      }
    } else if (key == 'q' || key == 'Q' || key == 27) {
      rclcpp::shutdown();
    }
  }

  static constexpr char window_name_[] = "Color OUT detector";
  cv::VideoCapture capture_;
  RoiConfig rois_;
  std::string camera_device_;
  std::string out_topic_;
  std::string field_side_;
  std::string roi_file_;
  std::string roi_mode_;
  bool show_view_ = true;
  double process_rate_hz_ = 15.0;
  double camera_warmup_sec_ = 2.0;
  int startup_average_frames_ = 15;
  int stable_frames_ = 15;
  double minimum_color_ratio_ = 0.025;
  double minimum_dominance_ = 1.30;
  int red_s_min_ = 90;
  int red_v_min_ = 45;
  int blue_s_min_ = 65;
  int blue_v_min_ = 35;
  int pending_out_ = 0;
  int pending_count_ = 0;
  int published_out_ = 0;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr out_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ColorOutDetectorNode>());
  } catch (const std::exception& error) {
    std::fprintf(stderr, "color_out_detector: %s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
