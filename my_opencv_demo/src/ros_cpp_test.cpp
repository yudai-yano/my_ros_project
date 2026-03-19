#include <chrono>
#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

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

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);  // ROSノードの初期化
    auto node = std::make_shared<rclcpp::Node>("ros_cpp_test");

    cv::Point2f point;
    std::cout << "point x : " << point.x << "& point y : " << point.y << std::endl;

    rclcpp::shutdown();  // ROSノードのシャットダウン
    return 0;
}