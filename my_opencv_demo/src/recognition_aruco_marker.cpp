#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/opencv.hpp>
#include <image_transport/image_transport.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

using namespace std::chrono_literals;

std::pair<cv::Point2f, cv::Point2f> recognizeArMarker(cv::Mat input_img)
{
    cv::Ptr<cv::aruco::DetectorParameters> parameters = cv::aruco::DetectorParameters::create();
    cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_100);

    std::vector<std::vector<cv::Point2f>> corners, rejectedCandidates;
    std::vector<int> ids;

    cv::Point2f center;
    cv::Point2f corner_1;

    // ArUcoマーカの検出
    cv::aruco::detectMarkers(input_img, dictionary, corners, ids, parameters, rejectedCandidates);

    if(ids.size() > 0)
    {
        cv::Mat output_img = input_img.clone();
        // ArUcoマーカの検出結果の描画
        cv:: aruco::drawDetectedMarkers(output_img, corners, ids);
        //cv::imshow("recognition aruco marker", output_img);
        std::cout << "検出されたマーカーの情報:\n";
        for (size_t i = 0; i < ids.size(); ++i) 
        {
            std::cout << "id_i" << i << "\n";
            std::cout << "マーカーID: " << ids[i] << "\n";
            std::cout << "コーナー座標:\n";
            for (size_t j = 0; j < corners[i].size(); ++j) {
                std::cout << "  コーナー " << j + 1 << ": (" 
                          << corners[i][j].x << ", " 
                          << corners[i][j].y << ")\n";
            }
            std::cout << "----------------------\n";

            corner_1.x = corners[i][0].x;
            corner_1.y = corners[i][0].y;

            // コーナー座標を取得
            const auto& corner = corners[i];

            // コーナーの4点を線で結んで四角形を描画
            for (size_t j = 0; j < 4; ++j) 
            {
                cv::line(output_img, corner[j], corner[(j + 1) % 4], cv::Scalar(0, 255, 0), 2);
            }

            // マーカーIDを画像上に描画
            cv::Point2f center_13 = (corner[0] + corner[2]) * 0.5; 
            cv::Point2f center_24 = (corner[1] + corner[3]) * 0.5; // 対角線の中点を計算
            center = (center_13 + center_24) * 0.5;
            cv::putText(output_img, std::to_string(ids[i]), center, cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255), 2);

            std::cout << "中心 : ( " << center.x << " , " << center.y << " )" << std::endl;
        }
        cv::imshow("recognition aruco marker", output_img);
        cv::waitKey(1);
    }
    else 
    {
        std::cout << "マーカーが検出されませんでした。\n";
    }

    return std::make_pair(corner_1, center);
    /*
    for(int i = 0; i < cnt + 1; i++)
    {
        // 入力ファイル名
        std::string input_file_nm = "ar" + std::to_string(i) + ".png";
        // 出力ファイル名
        std::string output_file_nm = "ar_detection" + std::to_string(i) + ".png";
        // 入力ファイルの読み込み
        cv::Mat input_img = cv::imread(input_file_nm, cv::IMREAD_COLOR);

        std::vector<std::vector<cv::Point2f>> corners, rejectedCandidates;
        std::vector<int> ids;

        // ArUcoマーカの検出
        cv::aruco::detectMarkers(input_img, dictionary, corners, ids, parameters, rejectedCandidates);

        if(ids.size() > 0)
        {
            cv::Mat output_img = input_img.clone();
            // ArUcoマーカの検出結果の描画
            cv:: aruco::drawDetectedMarkers(output_img, corners, ids);
            // ArUcoマーカの検出結果をファイル出力
            cv::imwrite(output_file_nm, output_img);
        }
    }
    */
}

pcl::PointCloud<pcl::PointXYZRGB> generatePointCloud(cv::Mat color_image, cv::Mat depth_image, cv::Point2f corner_1, cv::Point2f center)
{
    pcl::PointCloud<pcl::PointXYZRGB> cloud;
    cloud.clear();
    const float depth_scale = 0.01f; // 深度スケール
    const float fx = 430.06646728515625f; // カメラの焦点距離
    const float fy = 430.06646728515625f;
    const float cx = 416.6250305175781f; // 画像中心のx座標
    const float cy = 239.69935607910156f; // 画像中心のy座標
    //const float adj_x = 410.0f;
    std::vector<std::vector<float>> coordinate;
    std::vector<float> coordinate_a;        

    coordinate = {};

    if ((center.x == 0.0f && center.y == 0.0f) or (corner_1.x == 0.0f && corner_1.y == 0.0f))
    {}
    else
    {
        const float aruco_center_width = center.x;
        const float aruco_center_height = center.y;
        uint16_t depth_center_value = depth_image.at<uint16_t>(aruco_center_height, aruco_center_width);
        
        std::cout << "Depth at (" << aruco_center_width << ", " << aruco_center_height << ") = " << depth_center_value << " meters" << std::endl;

        pcl::PointXYZRGB aruco_center_point;
        aruco_center_point.z = depth_center_value * depth_scale;
        aruco_center_point.x = (aruco_center_width - cx) *aruco_center_point.z/ fx;
        aruco_center_point.y = (aruco_center_height - cy) *aruco_center_point.z/ fy;

        const float aruco_corner_1_width = corner_1.x;
        const float aruco_corner_1_height = corner_1.y;
        uint16_t depth_corner_1_value = depth_image.at<uint16_t>(aruco_corner_1_height, aruco_corner_1_width);
        pcl::PointXYZRGB aruco_corner_1_point;
        aruco_corner_1_point.z = depth_corner_1_value * depth_scale;
        aruco_corner_1_point.x = (aruco_corner_1_width - cx) *aruco_corner_1_point.z/ fx;
        aruco_corner_1_point.y = (aruco_corner_1_height - cy) *aruco_corner_1_point.z/ fy;

        for (int v = 0; v < color_image.rows; v++)
        {
            for (int u = 0; u < color_image.cols; u++)//float distance=0; distance<depth_image_.cols; distance+,
            {
                //std::cout << "Point [ " << v << " ," << u << " ]" << std::endl;
                //座標ごとのdepthの算出

                uint16_t depth_value = depth_image.at<uint16_t>(v, u);
                //if (depth_value == 0) continue;
                pcl::PointXYZRGB point;
                point.z = depth_value * depth_scale;
                point.x = (u - cx) *point.z/ fx;
                point.y = (v - cy) *point.z/ fy;
                //point.z = point.z * (-1) + 4.15;
                //point.x = point.x * (-1);
                point.x = point.x - aruco_center_point.x;
                point.y = point.y - aruco_center_point.y;
                point.z = point.z - aruco_center_point.z;

                if (aruco_center_width > aruco_corner_1_width)
                {
                    point.z = - point.z;
                    point.x = - point.x;
                }
                coordinate_a = {point.x, point.y, point.z};
                coordinate.push_back(coordinate_a);
                
                point.b = color_image.at<cv::Vec3b>(v, u)[0];
                point.g = color_image.at<cv::Vec3b>(v, u)[1];
                point.r = color_image.at<cv::Vec3b>(v, u)[2];
                
                cloud.push_back(point);
        
            }
        }
    }
    return cloud;
}

void save_point_cloud_PCD(pcl::PointCloud<pcl::PointXYZRGB> point_cloud)
{
    std::string cloudFile = "Captured_Frame_camera2.pcd";
    pcl::io::savePCDFile(cloudFile, point_cloud);
}

class MinimalImageSubscriber : public rclcpp::Node
{
    public:
        cv::Mat cv_color_image;
        cv::Mat cv_depth_image;
        cv::Point2f aruco_corner_1;
        cv::Point2f aruco_center;
        pcl::PointCloud<pcl::PointXYZRGB> point_cloud;
        MinimalImageSubscriber() : Node("opencv_image_subscriber")
        {
            // Initialize subscriber
            color_subscriber_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera1/camera/color/image_rect_raw", 10, std::bind(&MinimalImageSubscriber::Color_image_callback, this, std::placeholders::_1));
            depth_subscriber_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera1/camera/depth/image_rect_raw", 10, std::bind(&MinimalImageSubscriber::Depth_image_callback, this, std::placeholders::_1));
            point_publisher_ =
                this->create_publisher<sensor_msgs::msg::PointCloud2>("/image_processing/point_cloud", 10);
            timer_ = this->create_wall_timer(
                500ms, std::bind(&MinimalImageSubscriber::timer_callback, this));
            input_thread_ = std::thread(&MinimalImageSubscriber::keyInputThread, this);
        }

        ~MinimalImageSubscriber()
        {
            // Ensure the thread is properly stopped
            // keep_running_ = false;
            if (input_thread_.joinable())
            {
                input_thread_.join();
            }
        }

    private:
        void Color_image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
        {
            try 
            {
                // Convert ROS image message to OpenCV image
                cv_color_image = cv_bridge::toCvCopy(msg, "bgr8")->image;

                // Display image
                cv::imshow("Subscribed Image", cv_color_image);
                cv::waitKey(1); // Wait for a key press for 1 millisecond to allow UI events to process

                std::pair<cv::Point2f, cv::Point2f> aruco = recognizeArMarker(cv_color_image);
                aruco_corner_1 = aruco.first;
                aruco_center = aruco.second;

            } 
            catch (cv_bridge::Exception& e) 
            {
                RCLCPP_ERROR(this->get_logger(), "Could not convert from '%s' to 'bgr8'.", msg->encoding.c_str());
            }
        }

        void Depth_image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
        {
            try 
            {
                // Convert ROS image message to OpenCV image
                cv_depth_image = cv_bridge::toCvCopy(msg)->image;

                // Display image
                cv::imshow("Subscribed Depth Image", cv_depth_image);
                cv::waitKey(1); // Wait for a key press for 1 millisecond to allow UI events to process
            } 
            catch (cv_bridge::Exception& e) 
            {
                RCLCPP_ERROR(this->get_logger(), "Could not convert from '%s' to 'bgr8' in depth.", msg->encoding.c_str());
            }

            //point_cloud = generatePointCloud(cv_color_image, cv_depth_image, cv_real_image);
        }

        void timer_callback()
        {
            point_cloud = generatePointCloud(cv_color_image, cv_depth_image, aruco_corner_1, aruco_center);
            //RCLCPP_INFO(this->get_logger(), "success point cloud");
            point_cloud.header.frame_id = "camera_link";
            point_cloud.header.stamp = pcl_conversions::toPCL(rclcpp::Clock(RCL_STEADY_TIME).now());

            sensor_msgs::msg::PointCloud2 point_msg;
            if (point_cloud.empty())
            {
                std::cout << "PointCloud is empty!" << std::endl;
            }
            else
            {
                std::cout << "PointCloud is not empty!" << std::endl;
                pcl::toROSMsg(point_cloud, point_msg);
                point_publisher_->publish(point_msg);
            }
        }

        void keyInputThread()
        {
            char key;
            std::cin >> key;
            if (key == 's')
            {
                if (!point_cloud.empty())
                {
                    save_point_cloud_PCD(point_cloud);
                    RCLCPP_INFO(this->get_logger(), "Save request received.");
                }
            }
        }

        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_subscriber_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscriber_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr point_publisher_;
        std::thread input_thread_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MinimalImageSubscriber>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

