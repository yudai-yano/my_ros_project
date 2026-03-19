#include <iomanip>
#include <iostream>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <Eigen/Dense>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <open3d/Open3D.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath> 

using std::placeholders::_1;
using namespace open3d;
using namespace Eigen;
using namespace std::chrono_literals;
using namespace open3d::geometry;
using namespace open3d::pipelines::registration;
using Eigen::Vector3d;
using Eigen::VectorXd;
using Eigen::Matrix4d;

Eigen::Matrix4d PoseToEigenMatrix(const geometry_msgs::msg::Pose & pose)
{
    Eigen::Quaterniond q(pose.orientation.w,
                         pose.orientation.x,
                         pose.orientation.y,
                         pose.orientation.z);

    Eigen::Matrix3d rotation = q.toRotationMatrix();

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3,3>(0,0) = rotation;
    transform(0,3) = pose.position.x;
    transform(1,3) = pose.position.y;
    transform(2,3) = pose.position.z;

    return transform;
}

void parallelpointcloud(open3d::geometry::PointCloud &cloud, Eigen::Matrix<float, 3, 1> parallel_vector)
{
    Eigen::Vector3d translation(
        static_cast<double>(parallel_vector(0)),
        static_cast<double>(parallel_vector(1)),
        static_cast<double>(parallel_vector(2))
    );

    cloud.Translate(translation);
}

void RotatePointCloud(open3d::geometry::PointCloud &cloud, Eigen::Matrix<int, 3, 1> rotation_degree, Eigen::Vector3d coordinate)
{
    // ラジアン変換
    Eigen::Matrix<double, 3, 1> rotation_radians = rotation_degree.cast<double>() * M_PI / 180.0;

    // Z軸回転（例）
    Eigen::Matrix3d R;
    Eigen::Matrix3d R_x = Eigen::AngleAxisd(rotation_radians(0), Eigen::Vector3d::UnitX()).toRotationMatrix();
    Eigen::Matrix3d R_y = Eigen::AngleAxisd(rotation_radians(1), Eigen::Vector3d::UnitY()).toRotationMatrix();
    Eigen::Matrix3d R_z = Eigen::AngleAxisd(rotation_radians(2), Eigen::Vector3d::UnitZ()).toRotationMatrix();

    R = R_z * R_y * R_x;
    // 特定の座標基準で回転
    cloud.Rotate(R, coordinate);
}

open3d::geometry::PointCloud parallelpointcloud_trial(open3d::geometry::PointCloud &cloud, Eigen::Matrix<float, 3, 1> parallel_vector)
{
    open3d::geometry::PointCloud cloud_copy = cloud;

    Eigen::Vector3d translation(
        static_cast<double>(parallel_vector(0)),
        static_cast<double>(parallel_vector(1)),
        static_cast<double>(parallel_vector(2))
    );

    cloud_copy.Translate(translation);

    return cloud_copy;
}

open3d::geometry::PointCloud RotatePointCloud_trial(open3d::geometry::PointCloud &cloud, Eigen::Matrix<int, 3, 1> rotation_degree, Eigen::Vector3d coordinate)
{
    // ラジアン変換
    Eigen::Matrix<double, 3, 1> rotation_radians = rotation_degree.cast<double>() * M_PI / 180.0;
    open3d::geometry::PointCloud cloud_copy = cloud;

    // Z軸回転（例）
    Eigen::Matrix3d R;
    Eigen::Matrix3d R_x = Eigen::AngleAxisd(rotation_radians(0), Eigen::Vector3d::UnitX()).toRotationMatrix();
    Eigen::Matrix3d R_y = Eigen::AngleAxisd(rotation_radians(1), Eigen::Vector3d::UnitY()).toRotationMatrix();
    Eigen::Matrix3d R_z = Eigen::AngleAxisd(rotation_radians(2), Eigen::Vector3d::UnitZ()).toRotationMatrix();

    R = R_z * R_y * R_x;
    // 特定の座標基準で回転
    cloud_copy.Rotate(R, coordinate);

    return cloud_copy;
}

std::shared_ptr<open3d::geometry::PointCloud> TransformPointCloudByPose(const open3d::geometry::PointCloud& input_cloud, const geometry_msgs::msg::Pose & pose)
{
    Eigen::Matrix4d transform = PoseToEigenMatrix(pose);

    // 点群をコピーして変換を適用
    auto transformed_cloud = std::make_shared<open3d::geometry::PointCloud>(input_cloud);
    transformed_cloud->Transform(transform);

    return transformed_cloud;
}

sensor_msgs::msg::PointCloud2 ConvertOpen3DToROS2(const std::shared_ptr<open3d::geometry::PointCloud>& cloud)
{
    sensor_msgs::msg::PointCloud2 msg;

    // 点の数
    size_t num_points = cloud->points_.size();

    msg.height = 1;
    msg.width = static_cast<uint32_t>(num_points);
    msg.is_bigendian = false;
    msg.is_dense = true;

    // フィールドの設定 (x, y, z, rgb)
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    modifier.resize(num_points);

    // イテレータで書き込み
    sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_rgb(msg, "rgb");

    bool has_colors = cloud->HasColors();

    for (size_t i = 0; i < num_points; ++i, ++iter_x, ++iter_y, ++iter_z, ++iter_rgb)
    {
        *iter_x = static_cast<float>(cloud->points_[i].x());
        *iter_y = static_cast<float>(cloud->points_[i].y());
        *iter_z = static_cast<float>(cloud->points_[i].z());

        if (has_colors) {
            // Open3Dは0.0-1.0のdouble, ROSは0-255のuint8
            // 順序は通常 B, G, R (Little Endian) または R, G, B
            iter_rgb[0] = static_cast<uint8_t>(cloud->colors_[i].z() * 255.0); // B
            iter_rgb[1] = static_cast<uint8_t>(cloud->colors_[i].y() * 255.0); // G
            iter_rgb[2] = static_cast<uint8_t>(cloud->colors_[i].x() * 255.0); // R
        } else {
            // 色がない場合は白にする
            iter_rgb[0] = 255; 
            iter_rgb[1] = 255; 
            iter_rgb[2] = 255;
        }
    }

    return msg;
}

Eigen::Vector3d GetLayerColor(int layer_idx) {
    // 0:赤 -> 9:紫 へのグラデーションや、識別しやすい色リスト
    static const std::vector<Eigen::Vector3d> palette = {
        {1.0, 0.0, 0.0}, // Layer 0: 赤 (外側)
        {1.0, 0.5, 0.0}, // Layer 1: オレンジ
        {1.0, 1.0, 0.0}, // Layer 2: 黄
        {0.5, 1.0, 0.0}, // Layer 3: 黄緑
        {0.0, 1.0, 0.0}, // Layer 4: 緑
        {0.0, 1.0, 0.5}, // Layer 5: 青緑
        {0.0, 1.0, 1.0}, // Layer 6: シアン
        {0.0, 0.5, 1.0}, // Layer 7: 薄青
        {0.0, 0.0, 1.0}, // Layer 8: 青
        {0.5, 0.0, 1.0}  // Layer 9: 紫 (内側)
    };
    
    // 範囲外チェック
    if (layer_idx < 0) return palette[0];
    if (layer_idx >= static_cast<int>(palette.size())) return palette.back();
    
    return palette[layer_idx];
}

class CADconfimation : public rclcpp::Node 
{
    public:
        open3d::geometry::PointCloud cad_cloud_;
        std::shared_ptr<open3d::geometry::PointCloud> transformed_cad_cloud_;
        sensor_msgs::msg::PointCloud2 cad_point_cloud_;

        CADconfimation() : Node("CAD_data_confimation")
        {
            declare_parameter<std::string>("cad_path", "/home/umelab2720/CAD_data/finger_pp_t_A.STL");
            get_parameter("cad_path", cad_path_);
            
        auto cad_mesh_ = std::make_shared<open3d::geometry::TriangleMesh>();
        if (open3d::io::ReadTriangleMesh(cad_path_, *cad_mesh_))
        {
            // スケールダウン (1/100)
            cad_mesh_->Scale(0.01, Eigen::Vector3d(0, 0, 0));

            // --- 変更点3: 色付きで中身を埋める多層サンプリング ---
            std::vector<Eigen::Vector3d> merged_points;
            std::vector<Eigen::Vector3d> merged_colors; // 色保存用
            int layers = 10;
            int total_points = 50000;
            // int points_per_layer = total_points / layers;
            int points_per_layer = total_points / layers;

            for (int i = 0; i < layers; ++i)
            {
                // double layer_scale = 1.0 - (static_cast<double>(i) / layers)/5;
                double layer_scale = 1.0 - (static_cast<double>(i) / layers);
                // 中心付近で潰れすぎないように制限
                if (layer_scale < 0.05) break; 

                auto temp_mesh = *cad_mesh_;
                temp_mesh.Scale(layer_scale, temp_mesh.GetCenter());
                
                auto sub_cloud = temp_mesh.SamplePointsUniformly(points_per_layer);
                
                // この層の色を取得して塗る
                Eigen::Vector3d color = GetLayerColor(i);
                sub_cloud->PaintUniformColor(color);

                // 点と色を統合用リストに追加
                merged_points.insert(merged_points.end(), sub_cloud->points_.begin(), sub_cloud->points_.end());
                merged_colors.insert(merged_colors.end(), sub_cloud->colors_.begin(), sub_cloud->colors_.end());
            }
            cad_cloud_.points_ = merged_points;
            cad_cloud_.colors_ = merged_colors; // 色情報を保存
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to load CAD 1: %s", cad_path_.c_str());
        }

            /*
            // float 並行変換
            Eigen::Matrix<float, 3, 1> parallel_vec;
            parallel_vec << 0.10, 0.19, -0.16;
            // 0.10, -0.18, 0.09;

            // int 回転変換
            Eigen::Matrix<int, 3, 1> rotation_vec;
            rotation_vec << 90, 270, 0;
            // 270, 90, 0;

            Eigen::Vector3d rotation_center(0.0, 0.0, 0.0);
            RotatePointCloud(cad_cloud_, rotation_vec, rotation_center);
            parallelpointcloud(cad_cloud_, parallel_vec);
            */
            
            point_publisher_ =
                this->create_publisher<sensor_msgs::msg::PointCloud2>("/test/CAD_confimation", 10);
            timer_ = this->create_wall_timer(
                100ms, std::bind(&CADconfimation::timer_callback, this));
        }
    private:
        std::string cad_path_;

        void timer_callback()
        {
            // float 並行変換
            Eigen::Matrix<float, 3, 1> parallel_vec;
            parallel_vec << -0.15, -0.15, 2.65;
            // 赤2(n=3,n=6)　部品5,6
            // 0.95, 0.4, 2.3;
            // 0.73, 0.85, 2.3;
            // 赤1(部品n=2，n=5)　部品3,4
            // -0.5, 0.5, 2.5;
            // -0.38, 0.95, 2.52;
            // 青　部品1,2
            // 0.18, 0.45, 1.2;
            // 0.21, 0.95, 1.25;

            // 0.10, -0.18, 0.09;
            // 0.9, 0.5, 2.3;
            // -0.1, 0.4, 2.55;
            // -0.56, -0.105, 2.59;

            // int 回転変換
            Eigen::Matrix<int, 3, 1> rotation_vec;
            rotation_vec << -90, 0, 0;
            // 赤2
            // 90, -88, -35;
            // 90, -88, 20;
            // 赤1
            // 90, 90, 30;
            // 90, 90, -12;
            // 青
            // 50, 0, 0;
            // 95, 0, 0;
            
            // 270, 90, 0;
            // 90, -90, -12;
            // 180, 90, 90;
            // 45, 111, -9;

            Eigen::Vector3d rotation_center(0.0, 0.0, 0.0);
            open3d::geometry::PointCloud rotate_cloud;
            open3d::geometry::PointCloud parallel_cloud;
            rotate_cloud = RotatePointCloud_trial(cad_cloud_, rotation_vec, rotation_center);
            parallel_cloud = parallelpointcloud_trial(rotate_cloud, parallel_vec);

            std::shared_ptr<open3d::geometry::PointCloud> transformed_cad_cloud_ = std::make_shared<open3d::geometry::PointCloud>(parallel_cloud);
            // transformed_cad_cloud_ = TransformPointCloudByPose(cad_cloud_, pose);
            cad_point_cloud_ = ConvertOpen3DToROS2(transformed_cad_cloud_);

            cad_point_cloud_.header.frame_id = "camera_link";
            cad_point_cloud_.header.stamp = this->now();

            point_publisher_->publish(cad_point_cloud_);

            std::cout << std::flush;
        }

        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr point_publisher_;
        rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) 
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CADconfimation>());
  rclcpp::shutdown();
  return 0;
}