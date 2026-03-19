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

class pub_sub_point_cloud : public rclcpp::Node
{
    public:
        pub_sub_point_cloud() : Node("pub_sub_point_cloud")
        {
            point_publisher_ =
                this->create_publisher<sensor_msgs::msg::PointCloud2>("/save2/point_cloud", 10);
            timer_ = this->create_wall_timer(
                500ms, std::bind(&pub_sub_point_cloud::timer_callback, this));
        }

    private:
        void timer_callback()
        {
            pcl::PointCloud<pcl::PointXYZRGB> cloud;
            std::string file_path = "Captured_Frame_camera2.pcd";
            pcl::io::loadPCDFile<pcl::PointXYZRGB>(file_path, cloud);
            if (cloud.empty()) 
            {
                RCLCPP_ERROR(this->get_logger() , "Error: Could not read the PCD file: " );
                return;
            }
            else
            {
                sensor_msgs::msg::PointCloud2 point_msg;
                cloud.header.frame_id = "camera_link";
                cloud.header.stamp = pcl_conversions::toPCL(rclcpp::Clock(RCL_STEADY_TIME).now());
                pcl::toROSMsg(cloud, point_msg);
                point_publisher_->publish(point_msg);
            }
        }
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr point_publisher_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<pub_sub_point_cloud>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
