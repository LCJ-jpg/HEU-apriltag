#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <thread>
#include <functional>

#include <camera_info_manager/camera_info_manager.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include "ament_index_cpp/get_package_share_directory.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "interfaces/msg/board_observation.hpp"




namespace identify
{
    class GetPhotoNode : public rclcpp::Node
    {
    public :
        
        explicit GetPhotoNode(const rclcpp::NodeOptions &options) : Node("identify", options)
        {
///////////////////////////////////////识别算法部分初始化///////////////////////////////  

//获取板子初始消息，建立板子模型
            std::string package_path = ament_index_cpp::get_package_share_directory("identify");
            std::string board_yaml_path = package_path + "/config/board.yaml";
            cv::FileStorage fs(board_yaml_path, cv::FileStorage::READ);
            fs["dictionary"] >> this->dictionary_name;
            fs["squares_x"] >> this->squares_x;
            fs["squares_y"] >> this->squares_y;
            fs["square_length_m"] >> this->square_length_m;
            fs["marker_length_m"] >> this->marker_length_m;
            if(dictionary_name == "DICT_4X4_50")
            {
                this->dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
            }
            this->cboard =  cv::aruco::CharucoBoard::create(
            this->squares_x, this->squares_y, this->square_length_m, this->marker_length_m, this->dictionary);
            double half_w = (this->squares_x * this->square_length_m) / 2.0;
            double half_h = (this->squares_y * this->square_length_m) / 2.0;
            this->offset_board = (cv::Mat_<double>(3, 1) << half_w, half_h, 0.0);
//////////////////开启亚像素精度

            this->detectorParams = cv::aruco::DetectorParameters::create();
            detectorParams->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
            detectorParams->cornerRefinementWinSize = 7;//邻域范围大小
            detectorParams->cornerRefinementMaxIterations = 30;//最大迭代次数
            detectorParams->cornerRefinementMinAccuracy = 0.01;//收敛精度

///////////////////观测状态初始化

            this->obv_state.has_last_pose = false;
            this->obv_state.pose_age_sec = -1;

///////////////////publisher的初始化

            const auto qos = rclcpp::SensorDataQoS().keep_last(1);
            obv_state_pub = this->create_publisher<interfaces::msg::BoardObservation>("/interfaces/msg/boardobservation", qos);
            ide_img_pub =  this->create_publisher<sensor_msgs::msg::Image>("/recognition/debug_image", qos);
            pnp_pub = this->create_publisher<geometry_msgs::msg::PoseStamped>("/recognition/board_pose", qos);

////////////////////定时器检测超时初始化
            this->my_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);//防止时钟不匹配
            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(100), 
                [this](){
                    if( ((this->my_clock->now() - had_seen_clock).seconds()) >= 0.2 )
                    {
                        obv_state.input_stale = true;
                        if(obv_state.has_last_pose)
                        {
                            rclcpp::Time now_time = this->my_clock->now();
                            obv_state.pose_age_sec = (now_time - had_seen_clock).seconds(); // 计算秒数差值
                            obv_state_pub->publish(obv_state);
                        }
                    }
                }
            );

/////////////////////subscriber的初始化

            image_sub = this->create_subscription<sensor_msgs::msg::Image>(
                "/camera/front/capture" , qos , std::bind(&GetPhotoNode::the_image_callback , this , std::placeholders::_1)
            );
            info_sub = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "/camera/front/camera_info" , qos , std::bind(&GetPhotoNode::the_info_callback , this , std::placeholders::_1)
            );

        }



    private:
        //接受图像，识别发布
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;

        rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr obv_state_pub;
        interfaces::msg::BoardObservation obv_state;

        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr ide_img_pub;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pnp_pub;

        rclcpp::Time had_seen_clock;
        rclcpp::Clock::SharedPtr my_clock;



        void the_image_callback (const sensor_msgs::msg::Image::SharedPtr msg)
        {
            had_seen_clock = this->my_clock->now();
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
            cv::Mat the_cvphoto = cv_ptr->image;            
            //obv_state，观测状态消息赋值
            if(identify_algorithm(the_cvphoto))///////////主要识别算法放在这里做判断条件
            {
                obv_state.header = msg->header;
                obv_state.tag_ids = this->marker_id;
                obv_state.has_last_pose = true;
                obv_state.input_stale = false;
                obv_state.pose_valid = true;
                if(filter_judge > 1)
                {
                    obv_state.last_pose.position.x = obv_state.last_pose.position.x * (1 - alpha) + center_tvec[0] * alpha;
                    obv_state.last_pose.position.y = obv_state.last_pose.position.y * (1 - alpha) + center_tvec[1] * alpha;
                    obv_state.last_pose.position.z = obv_state.last_pose.position.z * (1 - alpha) + center_tvec[2] * alpha;
                }
                else 
                {
                    obv_state.last_pose.position.x = center_tvec[0];
                    obv_state.last_pose.position.y = center_tvec[1];
                    obv_state.last_pose.position.z = center_tvec[2];
                }
                
                //旋转向量直接转为四元数     AI
                geometry_msgs::msg::Quaternion temp_value;
                double angle = cv::norm(rvec);
                if (angle < 1e-6)
                {
                    temp_value.x = 0.0;
                    temp_value.y = 0.0;
                    temp_value.z = 0.0;
                    temp_value.w = 1.0;
                }
                else
                {
                    double x = rvec[0] / angle;
                    double y = rvec[1] / angle;
                    double z = rvec[2] / angle;
                    double half_angle = angle / 2.0;
                    double s = std::sin(half_angle);
                    
                    temp_value.x = x * s;
                    temp_value.y = y * s;
                    temp_value.z = z * s;
                    temp_value.w = std::cos(half_angle);
                }
                //滤波
                if(filter_judge > 1)
                {
                    double dot = 
                        temp_value.x * obv_state.last_pose.orientation.x + 
                        temp_value.y * obv_state.last_pose.orientation.y + 
                        temp_value.z * obv_state.last_pose.orientation.z + 
                        temp_value.w * obv_state.last_pose.orientation.w;
                    if(dot < 0.0)
                    {
                        temp_value.x = -temp_value.x;
                        temp_value.y = -temp_value.y;
                        temp_value.z = -temp_value.z;
                        temp_value.w = -temp_value.w;
                        dot = -dot;
                    }
                    obv_state.last_pose.orientation.x = alpha * temp_value.x + (1 - alpha) * obv_state.last_pose.orientation.x; 
                    obv_state.last_pose.orientation.y = alpha * temp_value.y + (1 - alpha) * obv_state.last_pose.orientation.y;
                    obv_state.last_pose.orientation.z = alpha * temp_value.z + (1 - alpha) * obv_state.last_pose.orientation.z;
                    obv_state.last_pose.orientation.w = alpha * temp_value.w + (1 - alpha) * obv_state.last_pose.orientation.w;
                    double norm = 
                    std::sqrt(obv_state.last_pose.orientation.x * obv_state.last_pose.orientation.x +
                              obv_state.last_pose.orientation.y * obv_state.last_pose.orientation.y + 
                              obv_state.last_pose.orientation.z * obv_state.last_pose.orientation.z + 
                              obv_state.last_pose.orientation.w * obv_state.last_pose.orientation.w);
                    if(norm >= 1e-6)
                    {
                       obv_state.last_pose.orientation.x /= norm; 
                       obv_state.last_pose.orientation.y /= norm; 
                       obv_state.last_pose.orientation.z /= norm; 
                       obv_state.last_pose.orientation.w /= norm; 
                    }
                }
                else
                {
                    obv_state.last_pose.orientation.x = temp_value.x;
                    obv_state.last_pose.orientation.y = temp_value.y;
                    obv_state.last_pose.orientation.z = temp_value.z;
                    obv_state.last_pose.orientation.w = temp_value.w;
                }

                // 3. 时间
                obv_state.last_pose_stamp = msg->header.stamp;
                rclcpp::Time last_time(obv_state.last_pose_stamp,  RCL_SYSTEM_TIME);
                rclcpp::Time now_time = this->my_clock->now();
                
                // 计算秒数差值
                obv_state.pose_age_sec = (now_time - last_time).seconds();

                //pnp位姿的发布
                auto output_pnp_ptr = std::make_unique<geometry_msgs::msg::PoseStamped>();
                output_pnp_ptr->header = msg->header;
                output_pnp_ptr->pose = obv_state.last_pose;
                pnp_pub->publish(std::move(output_pnp_ptr));
            }
            else
            {
                obv_state.header = msg->header;
                obv_state.pose_valid = false;
                obv_state.input_stale = false;
                if(obv_state.has_last_pose)
                {
                    rclcpp::Time last_time(obv_state.last_pose_stamp , RCL_SYSTEM_TIME);
                    rclcpp::Time now_time = this->my_clock->now();  // 计算秒数差值                      
                    obv_state.pose_age_sec = (now_time - last_time).seconds();
                }
            }        
            obv_state_pub->publish(obv_state);

            //识别完成后的调试图像的发布
            auto output_image_ptr = std::make_unique<sensor_msgs::msg::Image>();
            cv_bridge::CvImage(msg->header, "bgr8", this->temp_image).toImageMsg(*output_image_ptr);
            ide_img_pub->publish(std::move(output_image_ptr)); 

            
        }

        //标定
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
        sensor_msgs::msg::CameraInfo::SharedPtr output_info_ptr = nullptr;
        bool info_in_judge = false;
        void the_info_callback (const sensor_msgs::msg::CameraInfo::SharedPtr msg)
        {
            output_info_ptr = msg;
            get_info(msg);
            info_in_judge = true ;
        }

/////////////////////////////////识别计算部分/////////////////////////////////////////////////

        std::string dictionary_name = {};   
        int squares_x = 0;
        int squares_y = 0;
        double square_length_m = 0.0;
        double marker_length_m = 0.0;
        cv::Ptr<cv::aruco::CharucoBoard> cboard;
        std::vector<int> marker_id;
        cv::Vec3d rvec, tvec;
        int lost_count = 0;
        cv::Mat temp_image;
        bool useExtrinsicGuess = false;//上次值的预测开关位
        int filter_judge = 0;////滤波判断位

        cv::Vec3d center_tvec;
        cv::Mat offset_board;

        uint32_t image_width = 0;
        uint32_t image_height = 0;
        cv::Mat camera_matrix = cv::Mat::zeros(3, 3, CV_64F);
        cv::Mat distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);
        std::string distortion_model = {};
        cv::Mat rectification_matrix = cv::Mat::zeros(3, 3, CV_64F);
        cv::Mat projection_matrix = cv::Mat::zeros(3, 4, CV_64F);
        cv::Ptr<cv::aruco::Dictionary> dictionary;
        cv::Ptr<cv::aruco::DetectorParameters> detectorParams;
        

        bool identify_algorithm(cv::Mat i_image)
        {
            cv::Mat p_image ; //处理图
            cv::cvtColor(i_image , p_image , cv::COLOR_BGR2GRAY); //转为灰度图        
            this->marker_id.clear();
            std::vector<std::vector<cv::Point2f>> corners;//码值坐标            
            cv::aruco::detectMarkers(p_image, dictionary, corners, this->marker_id, detectorParams);//识别码值
            cv::aruco::drawDetectedMarkers(i_image, corners, this->marker_id);//标出码值      

            if(!this->info_in_judge){return false;}//五标定

            int used_point = cv::aruco::estimatePoseBoard(
                corners, this->marker_id, this->cboard, camera_matrix, distortion_coefficients, this->rvec, this->tvec, this->useExtrinsicGuess);
            
            if (used_point >= 4) 
            {
                lost_count = 0;
                useExtrinsicGuess = true;//开启根据上次值的预测      

                cv::Mat R_mat;
                cv::Rodrigues(rvec, R_mat); 
                cv::Mat offset_camera = R_mat * this->offset_board;
                this->center_tvec[0] = tvec[0] + offset_camera.at<double>(0, 0);
                this->center_tvec[1] = tvec[1] + offset_camera.at<double>(1, 0);
                this->center_tvec[2] = tvec[2] + offset_camera.at<double>(2, 0);
                /////修正坐标原点
                cv::drawFrameAxes(i_image, camera_matrix, distortion_coefficients, rvec, this->center_tvec, 0.1f);//画坐biao
                this->temp_image = i_image;  
                filter_judge++;
                return true;
            }
            else
            {
                rclcpp::Time last_time(obv_state.last_pose_stamp, RCL_SYSTEM_TIME);
                rclcpp::Time now_time = this->my_clock->now();       // 计算秒数差值                     
                double stale_time = (now_time - last_time).seconds();
                if(stale_time >= 1){stale_time = -10086;}
                cv::putText(i_image, cv::format("STALE %.2f s", stale_time), cv::Point(600, 400), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255));
                lost_count++;
                if(lost_count >= 3)
                {
                    useExtrinsicGuess = false;
                    filter_judge = 0;
                }
                //关闭根据上次值的预测,关闭滤波
                this->temp_image = i_image;                
                return false;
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

        rclcpp::TimerBase::SharedPtr timer_;//定时检测的的时钟

        const double alpha = 0.4;


};

std::shared_ptr<rclcpp::Node> make_source_node(const rclcpp::NodeOptions &options)
{
  return std::make_shared<GetPhotoNode>(options);
};
}
RCLCPP_COMPONENTS_REGISTER_NODE(identify::GetPhotoNode);