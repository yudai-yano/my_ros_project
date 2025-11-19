#include <iostream>
#include <memory>
#include <vector>

// ROS 2
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "pcl_conversions/pcl_conversions.h"

// PCL (Point Cloud Library)
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

// Eigen (行列・ベクトル計算ライブラリ)
#include <Eigen/Core>
#include <Eigen/Geometry>

// Ceres Solver (最適化ライブラリ)
#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <open3d/Open3D.h>

// --- 使用するデータ型のエイリアス ---
using PointT = pcl::PointXYZ;
using PointCloudT = pcl::PointCloud<PointT>;
using Vector3d = Eigen::Vector3d;
using Matrix4d = Eigen::Matrix4d;

// --- Ceres Solverのためのコスト計算用 構造体 ---
struct ICPSolverCostFunctor {
    ICPSolverCostFunctor(const PointT& sensor_point, const PointT& cad_point, const Eigen::Vector4f& floor_plane, double weight)
        : sensor_point_(sensor_point), cad_point_(cad_point), floor_plane_(floor_plane), weight_(weight) {}

    template <typename T>
    bool operator()(const T* const pose, T* residual) const {
        T p_cad[3] = {T(cad_point_.x), T(cad_point_.y), T(cad_point_.z)};
        T p_transformed[3];
        ceres::AngleAxisRotatePoint(pose, p_cad, p_transformed);
        p_transformed[0] += pose[3]; p_transformed[1] += pose[4]; p_transformed[2] += pose[5];
        residual[0] = p_transformed[0] - T(sensor_point_.x);
        residual[1] = p_transformed[1] - T(sensor_point_.y);
        residual[2] = p_transformed[2] - T(sensor_point_.z);
        T floor_distance = p_transformed[0] * T(floor_plane_[0]) + p_transformed[1] * T(floor_plane_[1]) + p_transformed[2] * T(floor_plane_[2]) + T(floor_plane_[3]);
        residual[3] = (floor_distance < T(0.0)) ? (T(weight_) * floor_distance) : T(0.0);
        return true;
    }
private:
    const PointT& sensor_point_;
    const PointT& cad_point_;
    const Eigen::Vector4f& floor_plane_;
    const double weight_;
};

// --- 床ペナルティ付きICPを実行する関数 ---
Matrix4d MatchPointCloudWithICP(const std::vector<Vector3d>& cad_data, const PointCloudT& sensor_data, const Matrix4d& initial_transform, double penalty_weight, int max_iterations) {
    PointCloudT::Ptr cad_cloud(new PointCloudT);
    cad_cloud->points.reserve(cad_data.size());
    for (const auto& p : cad_data) {
        cad_cloud->points.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
    }
    cad_cloud->width = static_cast<uint32_t>(cad_cloud->points.size()); cad_cloud->height = 1;
    pcl::search::KdTree<PointT>::Ptr kdtree(new pcl::search::KdTree<PointT>);
    kdtree->setInputCloud(sensor_data.makeShared());
    Eigen::Vector4f floor_plane(0.0f, 0.0f, 1.0f, 0.0f);
    Matrix4d final_transform = initial_transform;
    PointCloudT::Ptr transformed_cad_cloud(new PointCloudT);
    for (int i = 0; i < max_iterations; ++i) {
        pcl::transformPointCloud(*cad_cloud, *transformed_cad_cloud, final_transform.cast<float>());
        std::vector<std::pair<int, int>> correspondences;
        for (size_t j = 0; j < transformed_cad_cloud->size(); ++j) {
            std::vector<int> idx(1); std::vector<float> dist(1);
            if (kdtree->nearestKSearch(transformed_cad_cloud->points[j], 1, idx, dist) > 0) {
                correspondences.emplace_back(idx[0], j);
            }
        }
        double pose[6] = {0,0,0,0,0,0};
        ceres::Problem problem;
        for (const auto& corr : correspondences) {
            const PointT& sensor_point = sensor_data.points[corr.first];
            const PointT& cad_point = cad_cloud->points[corr.second];
            problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ICPSolverCostFunctor,4,6>(new ICPSolverCostFunctor(sensor_point,cad_point,floor_plane,penalty_weight)),nullptr,pose);
        }
        ceres::Solver::Options options; options.linear_solver_type = ceres::DENSE_QR; options.minimizer_progress_to_stdout = false;
        ceres::Solver::Summary summary; ceres::Solve(options, &problem, &summary);
        Matrix4d step_transform = Matrix4d::Identity();
        Eigen::Vector3d angle_axis_vec(pose[0], pose[1], pose[2]);
        if (angle_axis_vec.norm() > 1e-9) {
             Eigen::AngleAxisd angle_axis(angle_axis_vec.norm(), angle_axis_vec.normalized());
             step_transform.block<3,3>(0,0) = angle_axis.toRotationMatrix();
        }
        step_transform.block<3,1>(0,3) = Eigen::Vector3d(pose[3],pose[4],pose[5]);
        final_transform = step_transform * final_transform;
    }
    return final_transform;
}

// =================================================================
// ROS 2ノードクラス
// =================================================================
class MatcherNode : public rclcpp::Node
{
public:
    MatcherNode() : Node("matcher_node")
    {
        // パラメータを宣言（ファイルパス、ダウンサンプリング設定など）
        this->declare_parameter<std::string>("cad_path", "/home/umelab2720/CAD_data/green_monster.STL");
        this->declare_parameter<double>("leaf_size", 0.01);
        this->declare_parameter<double>("penalty_weight", 100.0);
        this->declare_parameter<int>("max_iterations", 8);

        // ▼▼▼ 初回初期値用のパラメータを追加 ▼▼▼
        this->declare_parameter<double>("initial_pose.x", 0.5);
        this->declare_parameter<double>("initial_pose.y", 0.0);
        this->declare_parameter<double>("initial_pose.z", 2.0);
        this->declare_parameter<double>("initial_pose.roll", 0.0);
        this->declare_parameter<double>("initial_pose.pitch", 0.0);
        this->declare_parameter<double>("initial_pose.yaw", 0.0);

        // CADモデルをファイルから読み込み
        load_cad_model();

        // Publisher
        aligned_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/aligned_cloud", 10);

        // Subscriber
        sub_1_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/image_processing/point_cloud_1", 10, std::bind(&MatcherNode::pointcloud_callback_1, this, std::placeholders::_1));
        sub_2_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/image_processing/point_cloud_2", 10, std::bind(&MatcherNode::pointcloud_callback_2, this, std::placeholders::_1));
    }

private:
    void load_cad_model()
    {
        std::string cad_path = this->get_parameter("cad_path").as_string();
        if (cad_path.empty()) {
            RCLCPP_ERROR(this->get_logger(), "CAD file path is not set! Please set 'cad_path' parameter.");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Loading CAD model from: %s", cad_path.c_str());
        
        // Open3Dを使ってメッシュファイルを読み込み、点群にサンプリング
        open3d::geometry::TriangleMesh mesh;
        open3d::io::ReadTriangleMesh(cad_path, mesh);
        auto cad_o3d_cloud = mesh.SamplePointsUniformly(10000);

        // std::vector<Vector3d> 形式に変換して保持
        cad_data_.clear();
        cad_data_.reserve(cad_o3d_cloud->points_.size());
        for (const auto& p : cad_o3d_cloud->points_) {
            cad_data_.push_back(p);
        }
        RCLCPP_INFO(this->get_logger(), "CAD model loaded and sampled into %zu points.", cad_data_.size());
    }

    void pointcloud_callback_1(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pcl::fromROSMsg(*msg, *cloud1_);
        has_cloud1_ = true;
        last_sensor_header_ = msg->header; // ヘッダーを保存
        runMatching();
    }

    void pointcloud_callback_2(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pcl::fromROSMsg(*msg, *cloud2_);
        has_cloud2_ = true;
        runMatching();
    }

    void runMatching()
    {
        // 両方の点群が届いていなければ処理しない
        if (!(has_cloud1_ && has_cloud2_)) 
        {
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Both sensor clouds received. Running matching...");

        // 2つの点群を1つに結合
        PointCloudT::Ptr merged_cloud(new PointCloudT);
        *merged_cloud = *cloud1_ + *cloud2_;

        // ダウンサンプリング
        PointCloudT::Ptr downsampled_cloud(new PointCloudT);
        pcl::VoxelGrid<PointT> sor;
        sor.setInputCloud(merged_cloud);
        sor.setLeafSize(this->get_parameter("leaf_size").as_double(), this->get_parameter("leaf_size").as_double(), this->get_parameter("leaf_size").as_double());
        sor.filter(*downsampled_cloud);
        
        RCLCPP_INFO(this->get_logger(), "Merged points: %zu -> Downsampled: %zu", merged_cloud->size(), downsampled_cloud->size());

        // ICP実行
        Matrix4d initial_pose = (is_first_run_) ? Matrix4d::Identity() : last_pose_;
        Matrix4d result_pose = MatchPointCloudWithICP(
            cad_data_,
            *downsampled_cloud,
            initial_pose,
            this->get_parameter("penalty_weight").as_double(),
            this->get_parameter("max_iterations").as_int()
        );

        // 結果を保存・Publish
        last_pose_ = result_pose;
        is_first_run_ = false;
        publishAlignedCloud(result_pose);

        // フラグをリセットして次のペアを待つ
        has_cloud1_ = false;
        has_cloud2_ = false;
    }
    
    void publishAlignedCloud(const Matrix4d& pose)
    {
        // 元のCADデータをPCL形式に変換
        PointCloudT::Ptr cad_cloud(new PointCloudT);
        cad_cloud->points.reserve(cad_data_.size());
        for (const auto& p : cad_data_) {
            cad_cloud->points.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
        }
        cad_cloud->width = static_cast<uint32_t>(cad_cloud->points.size()); cad_cloud->height = 1;

        // 計算された姿勢を適用
        PointCloudT::Ptr aligned_cloud(new PointCloudT);
        pcl::transformPointCloud(*cad_cloud, *aligned_cloud, pose.cast<float>());

        // ROSメッセージに変換
        sensor_msgs::msg::PointCloud2 output_msg;
        pcl::toROSMsg(*aligned_cloud, output_msg);
        
        // ヘッダー情報を設定 (センサーデータのフレームに合わせる)
        output_msg.header = last_sensor_header_;
        output_msg.header.stamp = this->get_clock()->now();

        // Publish
        aligned_cloud_pub_->publish(output_msg);
        RCLCPP_INFO(this->get_logger(), "Published aligned cloud on topic '/aligned_cloud'.");
    }

    // --- メンバー変数 ---
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_cloud_pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_1_, sub_2_;

    std::vector<Vector3d> cad_data_;
    PointCloudT::Ptr cloud1_{new PointCloudT}, cloud2_{new PointCloudT};
    bool has_cloud1_ = false, has_cloud2_ = false;
    
    Matrix4d last_pose_ = Matrix4d::Identity();
    bool is_first_run_ = true;
    std_msgs::msg::Header last_sensor_header_;
};


// --- プログラムの実行部分 ---
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MatcherNode>());
    rclcpp::shutdown();
    return 0;
}