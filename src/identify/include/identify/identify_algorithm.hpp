// #ifndef __IDENTIFY_ALGORITHM_HPP
// #define __IDENTIFY_ALGORITHM_HPP
// #include "rclcpp/rclcpp.hpp"

// #include <chrono>
// #include <cmath>
// #include <filesystem>
// #include <memory>
// #include <stdexcept>
// #include <string>
// #include <utility>

// #include <opencv2/opencv.hpp>
// #include <opencv2/aruco.hpp>
// #include <opencv2/aruco/charuco.hpp>
// #include <sensor_msgs/msg/camera_info.hpp>
// #include <sensor_msgs/msg/image.hpp>

// namespace identify
// {
// class identify
// {
// private :
//     std::string dictionary_name = {};   
//     int squares_x = 0;
//     int squares_y = 0;
//     double square_length_m = 0.0;
//     double marker_length_m = 0.0;
//     // double marker_separation_m = 0.0;
//     cv::Ptr<cv::aruco::CharucoBoard> cboard;


//     uint32_t image_width = 0;
//     uint32_t image_height = 0;
//     cv::Mat camera_matrix = cv::Mat::zeros(3, 3, CV_64F);
//     cv::Mat distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);
//     std::string distortion_model = {};
//     cv::Mat rectification_matrix = cv::Mat::zeros(3, 3, CV_64F);
//     cv::Mat projection_matrix = cv::Mat::zeros(3, 4, CV_64F);
//     cv::Ptr<cv::aruco::Dictionary> dictionary;
//     cv::Ptr<cv::aruco::DetectorParameters> detectorParams;
    


// public :
//     identify(const std::string & board_path);       //构造函数
//     void identify_algorithm(cv::Mat i_image);
//     void get_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg);//获取标定
// };
// }
// #endif