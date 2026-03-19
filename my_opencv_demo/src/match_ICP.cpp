#include <iostream>
#include <memory>
#include <vector>
#include <thread>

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

#include <pcl/registration/icp.h>

// --- 使用するデータ型のエイリアス ---
using PointT = pcl::PointXYZ;
using PointCloudT = pcl::PointCloud<PointT>;
using Vector3d = Eigen::Vector3d;
using Matrix4d = Eigen::Matrix4d;

void movePointCloud(
    const PointCloudT::Ptr& input_cloud,
    const Eigen::Matrix4d& transform_matrix,
    PointCloudT::Ptr& output_cloud)
{
    Eigen::Matrix4f transform_matrix_f = transform_matrix.cast<float>();
    pcl::transformPointCloud(*input_cloud, *output_cloud, transform_matrix_f);
}


// --- Ceres Solverのためのコスト計算用 構造体 ---
// ▼▼▼ 変更点: 床ペナルティ関連を削除 ▼▼▼
struct ICPSolverCostFunctor {
    // コンストラクタから floor_plane と weight を削除
    ICPSolverCostFunctor(const PointT& sensor_point, const PointT& cad_point)
        : sensor_point_(sensor_point), cad_point_(cad_point) {}

    template <typename T>
    bool operator()(const T* const pose, T* residual) const {
        T p_cad[3] = {T(cad_point_.x), T(cad_point_.y), T(cad_point_.z)};
        T p_transformed[3];
        ceres::AngleAxisRotatePoint(pose, p_cad, p_transformed);
        p_transformed[0] += pose[3]; p_transformed[1] += pose[4]; p_transformed[2] += pose[5];
        
        // 誤差をXYZの3次元のみ計算
        residual[0] = p_transformed[0] - T(sensor_point_.x);
        residual[1] = p_transformed[1] - T(sensor_point_.y);
        residual[2] = p_transformed[2] - T(sensor_point_.z);

        // residual[3] の床ペナルティ計算を削除
        return true;
    }
private:
    const PointT& sensor_point_;
    const PointT& cad_point_;
    // floor_plane_ と weight_ を削除
};
// ▲▲▲ 変更点 ▲▲▲

// --- ICPを実行する関数 ---
// ▼▼▼ 変更点: penalty_weight を引数から削除 ▼▼▼
Matrix4d MatchPointCloudWithICP(const std::vector<Vector3d>& cad_data, const PointCloudT& sensor_data, const Matrix4d& initial_transform, int max_iterations) {
    PointCloudT::Ptr cad_cloud(new PointCloudT);
    cad_cloud->points.reserve(cad_data.size());
    for (const auto& p : cad_data) {
        cad_cloud->points.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
    }
    cad_cloud->width = static_cast<uint32_t>(cad_cloud->points.size()); cad_cloud->height = 1;
    pcl::search::KdTree<PointT>::Ptr kdtree(new pcl::search::KdTree<PointT>);
    kdtree->setInputCloud(sensor_data.makeShared());
    // floor_plane の定義を削除
    Matrix4d final_transform = initial_transform;
    PointCloudT::Ptr transformed_cad_cloud(new PointCloudT);
    for (int i = 0; i < max_iterations; ++i) 
    {
        pcl::transformPointCloud(*cad_cloud, *transformed_cad_cloud, final_transform.cast<float>());
        std::vector<std::pair<int, int>> correspondences;

        const double max_correspondence_distance = 0.4; // 5cm以上離れたペアは無視
        const double max_correspondence_distance_sq = max_correspondence_distance * max_correspondence_distance;

        std::cout << "ここ行ける" << std::endl;

        for (size_t j = 0; j < transformed_cad_cloud->size(); ++j) 
        {
            std::vector<int> idx(1); 
            std::vector<float> dist_sq(1); // 二乗距離で比較
            if (kdtree->nearestKSearch(transformed_cad_cloud->points[j], 1, idx, dist_sq) > 0) 
            {
                // ペア間の距離をチェック
                if (dist_sq[0] < max_correspondence_distance_sq) 
                {
                    // 距離がしきい値以下の「質の良い」ペアのみ採用
                    correspondences.emplace_back(idx[0], j);
                }
            }
        }

        if (correspondences.empty()) 
        {
            RCLCPP_WARN(rclcpp::get_logger("MatcherNode"), "No valid correspondences found in iteration. Stopping.");
            break; 
        }

        double pose[6] = {0,0,0,0,0,0};
        ceres::Problem problem;
        for (const auto& corr : correspondences) 
        {
            const PointT& sensor_point = sensor_data.points[corr.first];
            const PointT& cad_point = cad_cloud->points[corr.second];
            // ▼▼▼ 変更点: コスト関数と残差の次元を変更 ▼▼▼
            problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ICPSolverCostFunctor,3,6>(new ICPSolverCostFunctor(sensor_point,cad_point)),nullptr,pose);
            // ▲▲▲ 変更点 ▲▲▲
        }
        ceres::Solver::Options options; options.linear_solver_type = ceres::DENSE_QR; options.minimizer_progress_to_stdout = false;
        // ▼▼▼ 変更点: 並列化設定を追加 ▼▼▼
        options.num_threads = std::thread::hardware_concurrency();
        // ▲▲▲ 変更点 ▲▲▲
        ceres::Solver::Summary summary; ceres::Solve(options, &problem, &summary);
        Matrix4d step_transform = Matrix4d::Identity();
        Eigen::Vector3d angle_axis_vec(pose[0], pose[1], pose[2]);
        if (angle_axis_vec.norm() > 1e-9) 
        {
             Eigen::AngleAxisd angle_axis(angle_axis_vec.norm(), angle_axis_vec.normalized());
             step_transform.block<3,3>(0,0) = angle_axis.toRotationMatrix();
        }
        step_transform.block<3,1>(0,3) = Eigen::Vector3d(pose[3],pose[4],pose[5]);
        final_transform = step_transform * final_transform;
    }
    return final_transform;
}

Eigen::Matrix4d matchICP(const std::vector<Eigen::Vector3d>& cad_model,
                         const PointCloudT::Ptr& input_cloud,
                         PointCloudT::Ptr& aligned_output,
                         double max_corr_distance = 0.05,
                         int max_iterations = 50)
{
    // 1. CADデータをPCL形式に変換
    PointCloudT::Ptr cad_cloud(new PointCloudT);
    for (const auto& pt : cad_model) {
        cad_cloud->points.emplace_back(PointT(pt.x(), pt.y(), pt.z()));
    }
    cad_cloud->width = cad_cloud->points.size();
    cad_cloud->height = 1;
    cad_cloud->is_dense = true;

    // 2. ICP設定
    pcl::IterativeClosestPoint<PointT, PointT> icp;
    icp.setInputSource(input_cloud);
    icp.setInputTarget(cad_cloud);
    icp.setMaxCorrespondenceDistance(max_corr_distance);
    icp.setMaximumIterations(max_iterations);
    icp.align(*aligned_output);  // 結果を aligned_output に格納

    // 3. 結果の確認
    if (icp.hasConverged()) {
        std::cout << "ICP converged. Score: " << icp.getFitnessScore() << std::endl;
    } else {
        std::cerr << "ICP did not converge." << std::endl;
    }

    // 4. 変換行列を Matrix4d にして返す
    return icp.getFinalTransformation().cast<double>();
}
// ▲▲▲ 変更点 ▲▲▲

// =================================================================
// ROS 2ノードクラス
// =================================================================
class MatcherNode : public rclcpp::Node
{
public:
    MatcherNode() : Node("matcher_node")
    {
        // ▼▼▼ 変更点: penalty_weight パラメータを削除 ▼▼▼
        this->declare_parameter<std::string>("cad_path", "/home/umelab2720/CAD_data/green_monster.STL");
        this->declare_parameter<double>("leaf_size", 0.01);
        this->declare_parameter<int>("max_iterations", 100);

                // ▼▼▼ 初回初期値用のパラメータを追加 ▼▼▼
        this->declare_parameter<double>("initial_pose.x", 0.0);
        this->declare_parameter<double>("initial_pose.y", 0.5);
        this->declare_parameter<double>("initial_pose.z", 2.0);
        this->declare_parameter<double>("initial_pose.roll", 0.0);
        this->declare_parameter<double>("initial_pose.pitch", 0.0);
        this->declare_parameter<double>("initial_pose.yaw", 0.0);
        // ▲▲▲ 変更点 ▲▲▲

        // CADモデルをファイルから読み込み
        load_cad_model();

        // Publisher
        aligned_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/aligned_cloud", 10);

        initial_pose_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/initial_pose_cloud", 10);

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

        // CADデータの大きさ変更
        const double scale_factor = 0.01;
        mesh.Scale(scale_factor, Eigen::Vector3d(0, 0, 0)); // モデルを原点中心にスケーリング
        RCLCPP_INFO(this->get_logger(), "CAD model scaled by a factor of %f", scale_factor);
        // ▲▲▲ ここまで追加 ▲▲▲
        
        auto cad_o3d_cloud = mesh.SamplePointsUniformly(10000);

        // std::vector<Vector3d> 形式に変換して保持
        cad_data_.clear();
        cad_data_.reserve(cad_o3d_cloud->points_.size());
        for (const auto& p : cad_o3d_cloud->points_) 
        {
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

        // 初期値の決定
        Matrix4d initial_pose;
        Matrix4d initial_pose_return;
        Matrix4d start_pose_vector;
        Matrix4d result_pose;
        if (is_first_run_) 
        {
            RCLCPP_INFO(this->get_logger(), "First run. Using initial parameters for pose.");
            // パラメータから初期値を取得
            double x = this->get_parameter("initial_pose.x").as_double();
            double y = this->get_parameter("initial_pose.y").as_double();
            double z = this->get_parameter("initial_pose.z").as_double();
            double roll = this->get_parameter("initial_pose.roll").as_double();
            double pitch = this->get_parameter("initial_pose.pitch").as_double();
            double yaw = this->get_parameter("initial_pose.yaw").as_double();
            
            // 回転を4x4行列に変換
            Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
            Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
            Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitZ());
            Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;
            
            // 初期姿勢の4x4行列を作成
            initial_pose = Matrix4d::Identity();
            initial_pose.block<3,3>(0,0) = q.toRotationMatrix();
            initial_pose.block<3,1>(0,3) = Eigen::Vector3d(x, y, z);
            
            // ▼▼▼ ここが初期姿勢のCADをPublishする部分です ▼▼▼
            // 元のCADデータをPCL形式に変換
            
            start_pose_vector = initial_pose;

            /*
            PointCloudT::Ptr initial_cad_cloud(new PointCloudT);
            for (const auto& p : cad_data_) 
            {
                initial_cad_cloud->points.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
            }
            // 計算した初期姿勢を適用
            pcl::transformPointCloud(*initial_cad_cloud, *initial_cad_cloud, initial_pose.cast<float>());
            
            // ROSメッセージに変換してPublish
            sensor_msgs::msg::PointCloud2 output_msg;
            pcl::toROSMsg(*initial_cad_cloud, output_msg);
            output_msg.header = last_sensor_header_; // センサーデータと同じフレームに設定
            output_msg.header.stamp = this->get_clock()->now();
            initial_pose_pub_->publish(output_msg); // メンバー変数のPublisherで配信
            RCLCPP_INFO(this->get_logger(), "Published initial CAD pose on /initial_pose_cloud for debugging.");
            // ▲▲▲ ここまで ▲▲▲
            */

            result_pose = MatchPointCloudWithICP(
                cad_data_,
                *downsampled_cloud,
                initial_pose,
                this->get_parameter("max_iterations").as_int()
            );
        } 
        else 
        {
            // 2回目以降は前回の結果を使用
            initial_pose_return = last_pose_;

            result_pose = MatchPointCloudWithICP(
                cad_data_,
                *downsampled_cloud,
                initial_pose_return,
                this->get_parameter("max_iterations").as_int()
            );
        }

        /*
        // ICP実行
        Matrix4d result_pose = MatchPointCloudWithICP(
            cad_data_,
            *downsampled_cloud,
            initial_pose_return,
            this->get_parameter("max_iterations").as_int()
        );
        */

        PointCloudT::Ptr initial_cad_cloud(new PointCloudT);
        for (const auto& p : cad_data_) 
        {
            initial_cad_cloud->points.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
        }
        PointCloudT::Ptr transformed_cloud(new PointCloudT);
        movePointCloud(initial_cad_cloud, start_pose_vector, transformed_cloud);
        sensor_msgs::msg::PointCloud2 start_output_msg;
        pcl::toROSMsg(*transformed_cloud, start_output_msg);
        start_output_msg.header = last_sensor_header_; // センサーデータと同じフレームに設定
        start_output_msg.header.stamp = this->get_clock()->now();
        initial_pose_pub_->publish(start_output_msg); // メンバー変数のPublisherで配信
        RCLCPP_INFO(this->get_logger(), "Published initial CAD pose on /initial_pose_cloud for debugging.");

        // ... (結果のコンソール表示) ...

        // 実行後処理
        last_pose_ = result_pose;
        is_first_run_ = false;
        publishAlignedCloud(result_pose);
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
        RCLCPP_INFO(this->get_logger(), "--- Header Info ---");
        RCLCPP_INFO(this->get_logger(), "Timestamp: %d seconds, %u nanoseconds", 
            last_sensor_header_.stamp.sec, 
            last_sensor_header_.stamp.nanosec);
        RCLCPP_INFO(this->get_logger(), "Frame ID: '%s'", last_sensor_header_.frame_id.c_str());
        output_msg.header = last_sensor_header_;
        output_msg.header.stamp = this->get_clock()->now();

        // Publish
        aligned_cloud_pub_->publish(output_msg);
        RCLCPP_INFO(this->get_logger(), "Published aligned cloud on topic '/aligned_cloud'.");
    }

    // --- メンバー変数 ---
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr initial_pose_pub_; 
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