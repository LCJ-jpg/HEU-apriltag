#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <camera_info_manager/camera_info_manager.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

namespace identify
{
class GetPhotoNode : public rclcpp::Node
{
public :
    
    explicit GetPhotoNode(const rclcpp::NodeOptions &options) : Node("identify", options)
    {
        const auto qos = rclcpp::SensorDataQoS().keep_last(1);
        image_sub = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/front/capture" , qos , std::bind(&GetPhotoNode::the_image_callback , this , std::placeholders::_1)
        );
        info_sub = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/front/camera_info" , qos , std::bind(&GetPhotoNode::the_info_callback , this , std::placeholders::_1)
        );
    }

private:
    //接受图像，
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
    sensor_msgs::msg::Image::SharedPtr output_image_ptr = nullptr;
    void the_image_callback (const sensor_msgs::msg::Image::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->header.frame_id.c_str()); 
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        cv::Mat the_cvphoto = cv_ptr->image;
    }

    //标定
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
    sensor_msgs::msg::CameraInfo::SharedPtr output_info_ptr = nullptr;
    void the_info_callback (const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->header.frame_id.c_str());
        output_info_ptr = msg;
    }
};



std::shared_ptr<rclcpp::Node> make_source_node(const rclcpp::NodeOptions &options)
{
  return std::make_shared<GetPhotoNode>(options);
};
}
RCLCPP_COMPONENTS_REGISTER_NODE(identify::GetPhotoNode);