#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <pavo2_driver.h>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/empty.hpp>

#include "pavo2_utils.h"


#define MIN_RANGE (0.10f)
#define MAX_RANGE (100.0f)
#define DISTANCES_UINT (0.002f)
#define SCAN_PUB_BUFFER_SIZE (10)
#define DEF_TIMEOUT (180)

#define DEG2RAD(x) ((x) * M_PI / 180.0f)


void publish_msg(rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub,
                 std::vector<pavo_response_scan_t> &nodes_vec, rclcpp::Time start,
                 double scan_time, std::string frame_id,
                 bool inverted, double range_min, double range_max)
{
    sensor_msgs::msg::LaserScan scanMsg;
    size_t counts = nodes_vec.size();
    scanMsg.ranges.resize(counts);
    scanMsg.intensities.resize(counts);
  
    float range = 0.0;
    float intensity = 0.0;
  
    for (size_t i = 0; i < counts; i++) 
    {
        range = nodes_vec[i].distance * DISTANCES_UINT;
        intensity = nodes_vec[i].intensity;
        if ((range > range_max) || (range < range_min)) 
        {
            range = 0.0;
            intensity = 0.0;
        }
        if (!inverted) 
        {
            scanMsg.ranges[i] = range;
            scanMsg.intensities[i] = intensity;
        } 
        else 
        {
            scanMsg.ranges[counts - 1 - i] = range;
            scanMsg.intensities[counts - 1 - i] = intensity;
        }
    }
    scanMsg.header.stamp = start;
    scanMsg.header.frame_id = frame_id;
    scanMsg.angle_min = DEG2RAD(nodes_vec[0].angle / 100.0f) - M_PI;
    scanMsg.angle_max = DEG2RAD(nodes_vec[counts - 1].angle/100.0f) - M_PI;;
    scanMsg.angle_increment = (scanMsg.angle_max - scanMsg.angle_min) / (counts - 1);
    scanMsg.scan_time = scan_time;
    scanMsg.time_increment = scan_time / (counts - 1);
    scanMsg.range_min = range_min;
    scanMsg.range_max = range_max;
    scan_pub->publish(scanMsg);
}


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    std::string lidar_ip;
    int lidar_port;

    std::string frame_id;
    std::string topic;

    double range_min, range_max;

    bool inverted;
    int timeout;

    rclcpp::Node::SharedPtr node_handle = rclcpp::Node::make_shared("pavo2_scan_node");

    //------------------declare parameters-----------------
    node_handle->declare_parameter<std::string>("frame_id", "pavo2_frame");
    node_handle->declare_parameter<std::string>("topic", "pavo2_scan");

    node_handle->declare_parameter<double>("range_min", MIN_RANGE);
    node_handle->declare_parameter<double>("range_max", MAX_RANGE);

    node_handle->declare_parameter<bool>("inverted", false);
    node_handle->declare_parameter<int>("timeout", DEF_TIMEOUT);


    //-------------------get parameters-------------------
    node_handle->get_parameter_or<std::string>("lidar_ip", lidar_ip, "10.10.10.121");
    node_handle->get_parameter_or<int>("lidar_port", lidar_port, 2368);

    node_handle->get_parameter_or<std::string>("frame_id", frame_id, "pavo2_frame");
    node_handle->get_parameter_or<std::string>("topic", topic, "pavo2_scan");

    node_handle->get_parameter_or<double>("range_min", range_min, MIN_RANGE);
    node_handle->get_parameter_or<double>("range_max", range_max, MAX_RANGE);

    node_handle->get_parameter_or<bool>("inverted", inverted, false);
    node_handle->get_parameter_or<int>("timeout", timeout, DEF_TIMEOUT);

    
    //-----------------------------Init Lidar---------------------------------------
    std::unique_ptr<pavo2::pavo2_driver> drv = init_lidar(node_handle);
    if(!drv)
    {
        RCLCPP_FATAL(node_handle->get_logger(),
                     "Initialize Lidar Error. Exit!");
        return -1;
    }


    //--------------frame id, topic--------------------------
    RCLCPP_INFO(node_handle->get_logger(),
                "Using frame id [%s].",
                frame_id.c_str());
    RCLCPP_INFO(node_handle->get_logger(),
                "Using topic [%s].",
                topic.c_str());
    

    //----------range_min, range_max check-------------
    if(!bCheckMin(range_min, MIN_RANGE))
    {
        RCLCPP_WARN(node_handle->get_logger(),
                    "Invalid parameter range_min [%f], use default value [%f].",
                    range_min, MIN_RANGE);
        range_min = MIN_RANGE;
    }

    if(!bCheckMax(range_max, MAX_RANGE))
    {
        RCLCPP_WARN(node_handle->get_logger(),
                    "Invalid parameter range_max [%f], use default value [%f].",
                    range_max, MAX_RANGE);
        range_max = MAX_RANGE;
    }

    if(range_min >= range_max)
    {
        RCLCPP_WARN(node_handle->get_logger(),
                    "range_min [%f] is greater than range_max [%f]. Use default value: range_min [%f], range_max [%f].",
                    range_min, range_max, MIN_RANGE, MAX_RANGE);
        range_min = MIN_RANGE;
        range_max = MAX_RANGE;
    }
    RCLCPP_INFO(node_handle->get_logger(),
                "Using range [%f, %f] for distance.",
                range_min, range_max);


    //---------------inverted-------------------------
    const char* inverted_str = inverted ? "true" : "false";
    RCLCPP_INFO(node_handle->get_logger(),
                "Using inverted [%s].",
                inverted_str);

    
    //---------------timeout--------------------------
    if(timeout < 0)
    {
        RCLCPP_WARN(node_handle->get_logger(),
                    "Invalid parameter timeout [%d], use default value [%d].",
                    timeout, DEF_TIMEOUT);
        timeout = DEF_TIMEOUT;
    }
    else
    {
        RCLCPP_INFO(node_handle->get_logger(),
                    "Using timeout [%d].",
                    timeout);
    }


    uint8_t motor_speed;
    if(!drv->get_motor_speed(motor_speed))
    {
        RCLCPP_FATAL(node_handle->get_logger(),
                     "Read motor_speed error. Please Check Link. Exit!");
        return -1;
    }

    if(!drv->enable_data(true))
    {
        RCLCPP_FATAL(node_handle->get_logger(),
                     "Enable data sending error. Exit!");
        return -1;
    }
  
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr
            scan_pub = node_handle->create_publisher<sensor_msgs::msg::LaserScan>(topic, SCAN_PUB_BUFFER_SIZE);
    

    uint32_t errCount = 0;

    while (rclcpp::ok()) 
    {
        rclcpp::Time start_scan_time = node_handle->now();
        std::vector<pavo_response_scan_t> scan_vec;
        if(!drv->get_scanned_data(scan_vec, timeout))
        {
            errCount++;
            if(errCount > 1)
            {
                RCLCPP_ERROR(node_handle->get_logger(),
                             "Get scanned data error!");
            }
            if(errCount > 6)
            {
                RCLCPP_INFO(node_handle->get_logger(),
                            "Close link to lidar.");
                drv->pavo2_close();
                std::this_thread::sleep_for(std::chrono::milliseconds(100));

                if(drv->pavo2_open(lidar_ip, lidar_port))
                {
                    errCount = 0;
                    drv->enable_data(true);
                    RCLCPP_INFO(node_handle->get_logger(),
                                "Open lidar success.");
                }
                else
                {
                    RCLCPP_ERROR(node_handle->get_logger(),
                                 "Open lidar error, try again!");
                }
            }
            continue;
        }
        errCount = 0;

        if(scan_vec.size() < 2)
        {
            continue;
        }

        double scan_duration = 1 / (double)motor_speed;

        publish_msg(scan_pub,
                    scan_vec, start_scan_time, scan_duration, frame_id,
                    inverted, range_min, range_max);
        rclcpp::spin_some(node_handle);
    }
    return 0;
}

