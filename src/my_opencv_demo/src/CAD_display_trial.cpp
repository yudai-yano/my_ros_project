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
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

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

    // フィールドの設定 (x, y, z float32 それぞれ4byte)
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(num_points);

    // イテレータで書き込み
    sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");

    for (size_t i = 0; i < num_points; ++i, ++iter_x, ++iter_y, ++iter_z)
    {
        *iter_x = static_cast<float>(cloud->points_[i].x());
        *iter_y = static_cast<float>(cloud->points_[i].y());
        *iter_z = static_cast<float>(cloud->points_[i].z());
    }

    return msg;
}

Eigen::Affine3f Matrix_computation(Eigen::Matrix<float, 3, 1> parallel_vec, Eigen::Matrix<int, 3, 1> rotation_vec_degree) 
{
    // Eigenの回転計算はラジアン単位で行うため、「度」からラジアンに変換します
    float angle_x_rad = static_cast<float>(rotation_vec_degree.x()) * M_PI / 180.0f;
    float angle_y_rad = static_cast<float>(rotation_vec_degree.y()) * M_PI / 180.0f;
    float angle_z_rad = static_cast<float>(rotation_vec_degree.z()) * M_PI / 180.0f;

    // 各軸周りの回転を表現するオブジェクトを作成します
    Eigen::AngleAxisf rot_x(angle_x_rad, Eigen::Vector3f::UnitX());
    Eigen::AngleAxisf rot_y(angle_y_rad, Eigen::Vector3f::UnitY());
    Eigen::AngleAxisf rot_z(angle_z_rad, Eigen::Vector3f::UnitZ());

    // 回転を合成して一つの回転(クォータニオン)にします
    // ⚠️ 回転を掛ける順番は重要です。ここでは一般的な Z -> Y -> X の順で合成します
    Eigen::Quaternionf rotation_q = rot_z * rot_y * rot_x;

    // 4x4の変換行列 M1 を作成します
    Eigen::Affine3f M1 = Eigen::Affine3f::Identity();

    // 次に並行移動を適用します
    M1.translate(parallel_vec);

    // まず回転を適用します
    M1.rotate(rotation_q);

    return M1;
}

Eigen::Affine3f poseToAffine(const geometry_msgs::msg::Pose& pose)
{
    // 1. 姿勢(orientation)をEigenのクォータニオンに変換
    // ROSのPoseの各要素はdouble型なので、float型にキャスト(変換)します
    Eigen::Quaternionf rotation_q;
    rotation_q.x() = static_cast<float>(pose.orientation.x);
    rotation_q.y() = static_cast<float>(pose.orientation.y);
    rotation_q.z() = static_cast<float>(pose.orientation.z);
    rotation_q.w() = static_cast<float>(pose.orientation.w);
    rotation_q.normalize(); // 念のため正規化して純粋な回転を保証

    // 2. 位置(position)をEigenのベクトルに変換
    Eigen::Vector3f translation_vec(
        static_cast<float>(pose.position.x),
        static_cast<float>(pose.position.y),
        static_cast<float>(pose.position.z)
    );

    // 3. 回転と移動を組み合わせてアフィン変換行列を作成
    Eigen::Affine3f M2 = Eigen::Affine3f::Identity();

    // M2.rotate(rotation_q);

    M2.translate(translation_vec);
    M2.rotate(rotation_q);

    return M2;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr convertOpen3DToPCL(const std::shared_ptr<open3d::geometry::PointCloud>& open3d_pcd)
{   
    auto pcl_pcd = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl_pcd->points.resize(open3d_pcd->points_.size());
    for (size_t i = 0; i < open3d_pcd->points_.size(); ++i)
    {
        pcl_pcd->points[i].x = static_cast<float>(open3d_pcd->points_[i].x());
        pcl_pcd->points[i].y = static_cast<float>(open3d_pcd->points_[i].y());
        pcl_pcd->points[i].z = static_cast<float>(open3d_pcd->points_[i].z());
    }
    return pcl_pcd;
}

class CADconfimation : public rclcpp::Node 
{
    public:
        open3d::geometry::PointCloud cad_cloud_;
        std::shared_ptr<open3d::geometry::PointCloud> transformed_cad_cloud_;
        sensor_msgs::msg::PointCloud2 cad_point_cloud_;

        CADconfimation() : Node("CAD_data_confimation")
        {
            declare_parameter<std::string>("cad_path", "/home/umelab2720/CAD_data/finger_pp_t_B.STL");
            get_parameter("cad_path", cad_path_);
            
            // STL → 点群に変換
            auto mesh = *open3d::io::CreateMeshFromFile(cad_path_);
            cad_cloud_ = *(mesh.SamplePointsUniformly(10000));
            for (auto& pt : cad_cloud_.points_) 
            {
                pt /= 100.0;  // 1/1000スケールダウン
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
                this->create_publisher<sensor_msgs::msg::PointCloud2>("/CAD_confimation", 10);
            trial_point_publisher_ =
                this->create_publisher<sensor_msgs::msg::PointCloud2>("/trial/CAD_confimation", 10);
            timer_ = this->create_wall_timer(
                100ms, std::bind(&CADconfimation::timer_callback, this));
        }
    private:
        std::string cad_path_;

        void timer_callback()
        {
            // -------------------------------------------------------------------
            // 移動の座標
            // -------------------------------------------------------------------
            // float 並行変換
            /*
            Eigen::Matrix<float, 3, 1> parallel_vec;
            parallel_vec << 0.2, 0.9, 1.8;
            // 0.10, -0.18, 0.09;

            // int 回転変換
            Eigen::Matrix<int, 3, 1> rotation_vec;
            rotation_vec << 90, 180, -45;
            // 270, 90, 0;

             // 1. geometry_msgs::msg::Pose 型の変数を1つ宣言します
            geometry_msgs::msg::Pose my_pose;

            // 2. 位置 (position) の各成分に値を設定します
            my_pose.position.x = 1.2;
            my_pose.position.y = -0.9;
            my_pose.position.z = 0.4;

            // 3. 姿勢 (orientation) の各成分に値を設定します
            my_pose.orientation.x = -0.194;
            my_pose.orientation.y = -0.392;
            my_pose.orientation.z = 0.255;
            my_pose.orientation.w = 0.869;
            */

            // float 並行変換
            Eigen::Matrix<float, 3, 1> parallel_vec;
            parallel_vec << 0, 0, 0;
            // 0.10, -0.18, 0.09;

            // int 回転変換
            Eigen::Matrix<int, 3, 1> rotation_vec;
            rotation_vec << 0, 0, 0;
            // 270, 90, 0;

             // 1. geometry_msgs::msg::Pose 型の変数を1つ宣言します
            geometry_msgs::msg::Pose my_pose;

            // 2. 位置 (position) の各成分に値を設定します
            my_pose.position.x = 0;
            my_pose.position.y = 0;
            my_pose.position.z = 0;

            // 3. 姿勢 (orientation) の各成分に値を設定します
            my_pose.orientation.x = 0;
            my_pose.orientation.y = 0;
            my_pose.orientation.z = 0;
            my_pose.orientation.w = 1;
            

            Eigen::Vector3d rotation_center(0.0, 0.0, 0.0);
            open3d::geometry::PointCloud rotate_cloud;
            open3d::geometry::PointCloud parallel_cloud;
            rotate_cloud = RotatePointCloud_trial(cad_cloud_, rotation_vec, rotation_center);
            parallel_cloud = parallelpointcloud_trial(rotate_cloud, parallel_vec);
            auto test_Cloud = TransformPointCloudByPose(parallel_cloud, my_pose);
            // auto test_Cloud = TransformPointCloudByPose(cad_cloud_, my_pose);

            // std::shared_ptr<open3d::geometry::PointCloud> transformed_cad_cloud_ = std::make_shared<open3d::geometry::PointCloud>(parallel_cloud);
            // transformed_cad_cloud_ = TransformPointCloudByPose(cad_cloud_, pose);
            cad_point_cloud_ = ConvertOpen3DToROS2(test_Cloud);

            cad_point_cloud_.header.frame_id = "camera_link";
            cad_point_cloud_.header.stamp = this->now();

            point_publisher_->publish(cad_point_cloud_);

            auto pcd = std::make_shared<open3d::geometry::PointCloud>(cad_cloud_);
            auto M1 = Matrix_computation(parallel_vec, rotation_vec);
            auto M2 = poseToAffine(my_pose);

            // float型のM1をdouble型にキャストします。
            Eigen::Matrix4d M1_double = M1.matrix().cast<double>();
            Eigen::Matrix4d M2_double = M2.matrix().cast<double>();

            Eigen::Matrix4d M_total = M2_double * M1_double;
            pcd->Transform(M_total);

            // 点群に変換を適用します
            // pcd->Transform(M1_double);
            // pcd->Transform(M2_double);

            // Open3DからPCLへ
            pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud = convertOpen3DToPCL(pcd);

            // PCLからROSメッセージへ
            sensor_msgs::msg::PointCloud2 output_msg;
            pcl::toROSMsg(*pcl_cloud, output_msg);
            output_msg.header.frame_id = "camera_link";
            output_msg.header.stamp = this->now();

            trial_point_publisher_->publish(output_msg);

            std::cout << std::flush;
        }

        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr point_publisher_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr trial_point_publisher_;
        rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) 
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CADconfimation>());
  rclcpp::shutdown();
  return 0;
}