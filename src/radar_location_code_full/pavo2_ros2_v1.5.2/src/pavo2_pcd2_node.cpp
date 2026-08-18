#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/empty.hpp>

#include "pavo2_utils.h"

#define DISTANCES_UINT (0.002f)
#define SCAN_PUB_BUFFER_SIZE (10)
#define DEF_TIMEOUT (180)


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    std::string lidar_ip;
    int lidar_port;

    std::string frame_id, topic;

    bool inverted;
    int timeout;

    rclcpp::Node::SharedPtr node_handle = rclcpp::Node::make_shared("pavo2_pcd2_node");

    //------------------------declare parameters---------------------------
    node_handle->declare_parameter<std::string>("frame_id", "pavo2_frame");
    node_handle->declare_parameter<std::string>("topic", "pavo2_cloud2");

    node_handle->declare_parameter<bool>("inverted", false);
    node_handle->declare_parameter<int>("timeout", DEF_TIMEOUT);


    //-----------------------get parameters-----------------------------------------
    node_handle->get_parameter_or<std::string>("lidar_ip", lidar_ip, "10.10.10.121");
    node_handle->get_parameter_or<int>("lidar_port", lidar_port, 2368);

    node_handle->get_parameter_or<std::string>("frame_id", frame_id, "pavo2_frame");
    node_handle->get_parameter_or<std::string>("topic", topic, "pavo2_cloud2");

    node_handle->get_parameter_or<bool>("inverted", inverted, false);
    node_handle->get_parameter_or<int>("timeout", timeout, DEF_TIMEOUT);


    //-----------------------------Init Lidar---------------------------------------
    std::unique_ptr<pavo2::pavo2_driver> drv = init_lidar(node_handle);
    if(!drv)
    {
        RCLCPP_FATAL(node_handle->get_logger(), "Initialize Lidar Error. Exit!");
        return -1;
    }


    //-------------------------------frame id, topic-------------------------------------
    RCLCPP_INFO(node_handle->get_logger(), "Using frame id [%s].", frame_id.c_str());
    RCLCPP_INFO(node_handle->get_logger(), "Using topic [%s].", topic.c_str());


    //-----------------------------------inverted------------------------------------------
    const char* inverted_str = inverted ? "true" : "false";
    RCLCPP_INFO(node_handle->get_logger(),
                "Using inverted [%s].",
                inverted_str);

    //-------------------------------outtime--------------------------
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


    //-----------------------------prepare for publish------------------------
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

    auto cloud_pub = node_handle->create_publisher<sensor_msgs::msg::PointCloud2>(topic, SCAN_PUB_BUFFER_SIZE);

    uint32_t errCount = 0;
    while (rclcpp::ok())
    {
        std::vector<pavo_response_pcd_t> pcd_vec;
        if(!drv->get_scanned_data(pcd_vec, timeout))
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

        std::size_t num_points = pcd_vec.size();

        sensor_msgs::msg::PointCloud2 cloud;

        cloud.header.stamp = node_handle->now(); 
        cloud.header.frame_id = frame_id; 
    
        cloud.fields.resize(4); //x, y, z, intensities
        cloud.fields[0].name = "x";
        cloud.fields[0].offset = 0;
        cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
        cloud.fields[0].count = 1;

        cloud.fields[1].name = "y";
        cloud.fields[1].offset = 4;
        cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
        cloud.fields[1].count = 1;

        cloud.fields[2].name = "z";
        cloud.fields[2].offset = 8;
        cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
        cloud.fields[2].count = 1;
        
        cloud.fields[3].name = "intensities";
        cloud.fields[3].offset = 12;
        cloud.fields[3].datatype = sensor_msgs::msg::PointField::UINT16;
        cloud.fields[3].count = 1;
        
        cloud.width = num_points;
        cloud.height = 1;
        
        cloud.is_bigendian = true;
        cloud.point_step = 14;
        cloud.row_step = cloud.point_step * num_points;
        cloud.is_dense = true;

        cloud.data.resize(cloud.row_step * cloud.height);

        if (!inverted)
        {
            for(std::size_t i = 0; i < num_points; i++)
            {
                float& x = *reinterpret_cast<float*>(&cloud.data[i * cloud.point_step]); 
                float& y = *reinterpret_cast<float*>(&cloud.data[i * cloud.point_step + 4]); 
                float& z = *reinterpret_cast<float*>(&cloud.data[i * cloud.point_step + 8]); 
                uint16_t& intensity = *reinterpret_cast<uint16_t*>(&cloud.data[i * cloud.point_step + 12]); 
                x = -pcd_vec[i].x * DISTANCES_UINT;
                y = -pcd_vec[i].y * DISTANCES_UINT;
                z = pcd_vec[i].z;
                intensity = pcd_vec[i].intensity;
            }
        }
        else
        {
            for(std::size_t i = 0; i < num_points; i++)
            {
                std::size_t inv_idx = num_points - 1 -i;
                float& x = *reinterpret_cast<float*>(&cloud.data[inv_idx * cloud.point_step]); 
                float& y = *reinterpret_cast<float*>(&cloud.data[inv_idx * cloud.point_step + 4]); 
                float& z = *reinterpret_cast<float*>(&cloud.data[inv_idx * cloud.point_step + 8]); 
                uint16_t& intensity = *reinterpret_cast<uint16_t*>(&cloud.data[inv_idx * cloud.point_step + 12]); 
                x = -pcd_vec[i].x * DISTANCES_UINT;
                y = pcd_vec[i].y * DISTANCES_UINT;
                z = pcd_vec[i].z;
                intensity = pcd_vec[i].intensity;
            }
        }
        cloud_pub->publish(cloud);
        rclcpp::spin_some(node_handle);
    }

    return 0;
}

