cmake_minimum_required(VERSION 3.8)
project(radar_loc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(CURL REQUIRED)

# —— 平面键盘遥控（前进/后退/左移/右移，不旋转）——
add_executable(keyboard_straight src/keyboard_straight.cpp)
ament_target_dependencies(keyboard_straight rclcpp geometry_msgs)
install(TARGETS keyboard_straight DESTINATION lib/${PROJECT_NAME})

# —— 定位结果串口发送（订阅 radar_pose，按二进制协议持续发送）——
add_executable(serial_sender src/serial_sender.cpp)
ament_target_dependencies(serial_sender rclcpp geometry_msgs std_msgs)
install(TARGETS serial_sender DESTINATION lib/${PROJECT_NAME})

# —— 人工 OUT 选择器（发布 skip_pos，供 serial_sender 作为人工优先输入）——
add_executable(pick_sender src/pick_sender.cpp)
ament_target_dependencies(pick_sender rclcpp std_msgs)
target_include_directories(pick_sender PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pick_sender ${OpenCV_LIBS})
install(TARGETS pick_sender DESTINATION lib/${PROJECT_NAME})

# —— 方块颜色识别（发布 target_out，供 serial_sender 写入协议 OUT 字节）——
add_executable(color_out_detector src/color_out_detector.cpp)
ament_target_dependencies(color_out_detector rclcpp std_msgs)
target_include_directories(color_out_detector PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(color_out_detector ${OpenCV_LIBS} CURL::libcurl)
install(TARGETS color_out_detector DESTINATION lib/${PROJECT_NAME})

# —— 雷达定位 demo（west/south 墙 RANSAC 直线拟合）——
add_executable(localize_demo src/localize_demo.cpp)
ament_target_dependencies(localize_demo rclcpp sensor_msgs geometry_msgs tf2_ros visualization_msgs)
install(TARGETS localize_demo DESTINATION lib/${PROJECT_NAME})

# —— 定位可视化（双栏窗口：左=点云，右=拟合墙线）——
add_executable(localize_view src/localize_view.cpp)
ament_target_dependencies(localize_view rclcpp sensor_msgs tf2_ros)
target_include_directories(localize_view PRIVATE ${OpenCV_INCLUDE_DIRS})
# OpenCV 依赖链里 libnetcdf 需要 libcurl 符号，显式链入
target_link_libraries(localize_view ${OpenCV_LIBS} CURL::libcurl)
install(TARGETS localize_view DESTINATION lib/${PROJECT_NAME})

# 安装 launch、标定配置和 Python 标定工具，使其可以通过包名启动。
set(PROJECT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")
install(
  DIRECTORY "${PROJECT_ROOT}/launch/"
  DESTINATION share/${PROJECT_NAME}/launch
)
install(
  DIRECTORY "${PROJECT_ROOT}/config/"
  DESTINATION share/${PROJECT_NAME}/config
)
install(
  DIRECTORY "${PROJECT_ROOT}/rviz/"
  DESTINATION share/${PROJECT_NAME}/rviz
)
install(
  PROGRAMS "${PROJECT_ROOT}/scripts/calib_windows.py"
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
