#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/opencv.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

using namespace std::chrono_literals;

pcl::PointCloud<pcl::PointXYZRGB> generatePointCloud(cv::Mat color_image, cv::Mat depth_image)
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
            point.z = point.z * (-1) + 4.15;
            point.x = point.x * (-1);
            coordinate_a = {point.x, point.y, point.z};
            coordinate.push_back(coordinate_a);
            
            point.b = color_image.at<cv::Vec3b>(v, u)[0];
            point.g = color_image.at<cv::Vec3b>(v, u)[1];
            point.r = color_image.at<cv::Vec3b>(v, u)[2];
            
            cloud.push_back(point);
      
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
    pcl::PointCloud<pcl::PointXYZRGB> point_cloud;
    MinimalImageSubscriber() : Node("opencv_image_subscriber")
    {
        // Initialize subscriber
        Color_image_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera1/camera/color/image_rect_raw", 10, std::bind(&MinimalImageSubscriber::Color_image_callback, this, std::placeholders::_1));
        Depth_image_ = this->create_subscription<sensor_msgs::msg::Image>(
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
        if (msg->data.empty()) 
        {
            RCLCPP_ERROR(this->get_logger(), "Received empty image data.");
            return;
        }

        else
        {
            try 
            {
                // Convert ROS image message to OpenCV image
                cv_color_image = cv_bridge::toCvCopy(msg, "bgr8")->image;

                // Display image
                cv::imshow("Subscribed Color Image", cv_color_image);
                cv::waitKey(1); // Wait for a key press for 1 millisecond to allow UI events to process
            } 
            catch (cv_bridge::Exception& e) 
            {
                RCLCPP_ERROR(this->get_logger(), "Could not convert from '%s' to 'bgr8' in color.", msg->encoding.c_str());
            }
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
        point_cloud = generatePointCloud(cv_color_image, cv_depth_image);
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

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr Color_image_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr Depth_image_;
    rclcpp::TimerBase::SharedPtr timer_;
    sensor_msgs::msg::Image::SharedPtr msg_;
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

