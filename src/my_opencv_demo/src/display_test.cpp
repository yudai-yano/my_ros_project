#include <memory>
#include <chrono>

// ROS 2
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "pcl_conversions/pcl_conversions.h"

// PCL
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// usingエイリアス
using PointT = pcl::PointXYZ;
using PointCloudT = pcl::PointCloud<PointT>;

// =================================================================
// ROS 2ノードクラス
// =================================================================
class PointCloudPublisherNode : public rclcpp::Node
{
public:
    PointCloudPublisherNode() : Node("pointcloud_publisher_node")
    {
        // Publisherを初期化
        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/sample_point_cloud", 10);

        // 点群データを作成
        create_box_cloud();

        // 1秒ごとに publish_point_cloud 関数を呼び出すタイマーを設定
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&PointCloudPublisherNode::publish_point_cloud, this));

        RCLCPP_INFO(this->get_logger(), "Publisher started. Publishing a box point cloud on '/sample_point_cloud'.");
    }

private:
    // 立方体の点群を生成する関数
    void create_box_cloud()
    {
        // --- 設定値 ---
        const double width = 0.5;  // 幅 (m)
        const double height = 0.5; // 高さ (m)
        const double depth = 0.3;  // 奥行 (m)
        const double step = 0.01;  // 点の間隔 (m)
        double tx = 0.0;
        double ty = 0.5;
        double tz = 2.2;

        // forループで各辺の点を生成
        for (double x = 0; x <= width; x += step) {
            for (double y = 0; y <= depth; y += step) {
                // 上面と下面
                cloud_data_->points.emplace_back(x + tx, y + ty, 0 + tz);
                cloud_data_->points.emplace_back(x + tx, y + ty, height + tz);
            }
        }
        for (double x = 0; x <= width; x += step) {
            for (double z = 0; z <= height; z += step) {
                // 前面と後面
                cloud_data_->points.emplace_back(x + tx, 0 + ty, z + tz);
                cloud_data_->points.emplace_back(x + tx, depth + ty, z + tz);
            }
        }
        for (double y = 0; y <= depth; y += step) {
            for (double z = 0; z <= height; z += step) {
                // 右面と左面
                cloud_data_->points.emplace_back(0 + tx, y + ty, z + tz);
                cloud_data_->points.emplace_back(width + tx, y + ty, z + tz);
            }
        }
    }

    // 点群をPublishする関数
    void publish_point_cloud()
    {
        // PCL形式からROSメッセージ形式に変換
        sensor_msgs::msg::PointCloud2 output_msg;
        pcl::toROSMsg(*cloud_data_, output_msg);

        // ヘッダー情報を設定
        output_msg.header.stamp = this->get_clock()->now();
        output_msg.header.frame_id = "camera_link"; // RVizの基準座標系

        // メッセージをPublish
        publisher_->publish(output_msg);
    }

    // --- メンバー変数 ---
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    PointCloudT::Ptr cloud_data_{new PointCloudT};
};


// --- プログラムの実行部分 ---
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PointCloudPublisherNode>());
    rclcpp::shutdown();
    return 0;
}