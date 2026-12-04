#ifndef __PUB_NODE_HPP
#define __PUB_NODE_HPP
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "interfaces/msg/board_observation.hpp"
namespace identify
{
class pub_node : public rclcpp::Node
{
public:


private:
    rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr board_pub;

}

}

#endif