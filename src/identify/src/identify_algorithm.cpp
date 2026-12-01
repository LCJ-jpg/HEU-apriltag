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


namespace identify
{
class identify
{
private :
    std::string dictionary_name = {};   
    int squares_x = 0;
    int squares_y = 0;
    double square_length_m = 0.0;
    double marker_length_m = 0.0;
    // double marker_separation_m = 0.0;
    cv::Ptr<cv::aruco::CharucoBoard> cboard;


    uint32_t image_width = 0;
    uint32_t image_height = 0;
    cv::Mat camera_matrix = cv::Mat::zeros(3, 3, CV_64F);
    cv::Mat distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);
    std::string distortion_model = {};
    cv::Mat rectification_matrix = cv::Mat::zeros(3, 3, CV_64F);
    cv::Mat projection_matrix = cv::Mat::zeros(3, 4, CV_64F);
    cv::Ptr<cv::aruco::Dictionary> dictionary;
    cv::Ptr<cv::aruco::DetectorParameters> detectorParams;
    


public :
    explicit identify(const std::string & board_path)       //构造函数
    {
        cv::FileStorage fs(board_path, cv::FileStorage::READ);
        fs["dictionary"] >> this->dictionary_name;
        fs["squares_x"] >> this->squares_x;
        fs["squares_y"] >> this->squares_y;
        fs["square_length_m"] >> this->square_length_m;
        fs["marker_length_m"] >> this->marker_length_m;
        //this->marker_separation_m = this->square_length_m - this->marker_length_m ;
        if(dictionary_name == "DICT_4X4_50")
        {
            this->dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
        }
        this->cboard =  cv::aruco::CharucoBoard::create(
        this->squares_x, this->squares_y, this->square_length_m, this->marker_length_m, this->dictionary);
        this->detectorParams = cv::aruco::DetectorParameters::create();
    }


    void identify_algorithm(cv::Mat i_image)
    {
        cv::Mat o_image ; //处理，输出图片
        // cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));  //
        cv::cvtColor(i_image , o_image , cv::COLOR_BGR2GRAY); //转为灰度图        

        std::vector<int> marker_id , charuco_ids;   //码值id和插值id
        std::vector<std::vector<cv::Point2f>> corners;//码值坐标
        std::vector<cv::Point2f> charuco_corners;//插值坐标
        detectorParams->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;//开启亚像素精度
        cv::aruco::detectMarkers(o_image, dictionary, corners, marker_id, detectorParams);//识别码值
        cv::aruco::drawDetectedMarkers(o_image, corners, marker_id);//标出码值
        cv::aruco::interpolateCornersCharuco(
                corners, marker_id, o_image, cboard,
                charuco_corners, charuco_ids, camera_matrix, distortion_coefficients, 2);
                //插值
        cv::Vec3d rvec, tvec;
        bool judge = cv::aruco::estimatePoseCharucoBoard(
            charuco_corners , charuco_ids , cboard,
            camera_matrix , distortion_coefficients , rvec , tvec);//pnp计算
        if (judge) 
        {
            std::cout << "==== 位姿解算成功 ====" << std::endl;
            std::cout << "X (米): " << tvec[0] << std::endl;
            std::cout << "Y (米): " << tvec[1] << std::endl;
            std::cout << "Z (米): " << tvec[2] << std::endl;

            cv::drawFrameAxes(o_image, camera_matrix, distortion_coefficients, rvec, tvec, 0.1f);
            //画坐标
    }

    }

    void get_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)//获取标定
    {
        std::memcpy(this->camera_matrix.data, msg->k.data(), 9 * sizeof(double));
        std::memcpy(this->distortion_coefficients.data, msg->d.data(), 5 * sizeof(double));
        distortion_model = msg->distortion_model;
        this->image_height = msg->height;
        this->image_width = msg->width;
        std::memcpy(this->rectification_matrix.data, msg->r.data(), 9 * sizeof(double));
        std::memcpy(this->projection_matrix.data, msg->p.data(), 12 * sizeof(double));
    }
};











}