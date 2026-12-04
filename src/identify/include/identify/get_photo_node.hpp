#ifndef __GET_PHOTO_NODE
#define __GET_PHOTO_NODE

#include <memory>
#include <rclcpp/rclcpp.hpp>
namespace identify
{
    std::shared_ptr<rclcpp::Node> make_get_photo_node(const rclcpp::NodeOptions &options);
}
#endif  