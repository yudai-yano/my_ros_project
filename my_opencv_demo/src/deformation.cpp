#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

// Open3D Headers
#include <open3d/Open3D.h>

// Eigen
#include <Eigen/Geometry>

class DeformableObjectNode : public rclcpp::Node
{
public:
    DeformableObjectNode() : Node("deformable_object_node")
    {
        // --- 1. パラメータ宣言 ---
        this->declare_parameter<std::string>("hand_cad_path", "/home/umelab2720/CAD_data/sponge.STL");
        this->declare_parameter<std::string>("object_cad_path", "/home/umelab2720/CAD_data/ball_5cm.STL");
        
        declare_pose_params("hand_pose", 0.0, 0.0, 0.2, 0.0, 0.0, 0.0);
        declare_pose_params("object_pose", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        // --- 2. CADデータの読み込み処理 ---
        std::string hand_path, object_path;
        this->get_parameter("hand_cad_path", hand_path);
        this->get_parameter("object_cad_path", object_path);

        RCLCPP_INFO(this->get_logger(), "Loading HAND CAD...");
        if (!load_cad_as_cloud(hand_path, original_hand_cloud_)) return; 

        RCLCPP_INFO(this->get_logger(), "Loading OBJECT CAD...");
        if (!load_cad_as_cloud(object_path, original_object_cloud_)) return;

        // --- 3. Publisher & Timer ---
        obj_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/deformed_object/pointcloud", 10);
        hand_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/hand_debug/pointcloud", 10);
        
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), 
            std::bind(&DeformableObjectNode::timer_callback, this));
            
        RCLCPP_INFO(this->get_logger(), "Node started.");
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obj_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr hand_pub_;

    open3d::geometry::PointCloud original_hand_cloud_;
    open3d::geometry::PointCloud original_object_cloud_;

    // 中身の詰まった点群として読み込む関数
    // 中身の詰まった点群として読み込む関数 (修正版)
    // 中身の詰まった点群を作る「玉ねぎ法」バージョン
    bool load_cad_as_cloud(const std::string& path, open3d::geometry::PointCloud& out_cloud) {
        // 1. ベースとなるメッシュを読み込み
        auto base_mesh = open3d::io::CreateMeshFromFile(path);
        if (base_mesh->IsEmpty()) return false;

        // 2. 原点移動と基本スケール (mm -> m)
        base_mesh->Translate(-base_mesh->GetCenter());
        base_mesh->Scale(0.01, Eigen::Vector3d(0, 0, 0));

        out_cloud.Clear();

        // 3. 玉ねぎ法：サイズを変えながら重ねる
        int layers = 8;         // 層の数（多いほど密度が高い）
        int points_per_layer = 3000; // 1層あたりの点数

        for (int i = 0; i < layers; ++i) {
            // スケールを 1.0, 0.8, 0.6 ... と小さくしていく
            double scale_factor = 1.0 - ((double)i / layers);
            if (scale_factor <= 0.05) break; // 小さすぎたら終了

            // メッシュをコピーして縮小
            auto layer_mesh = std::make_shared<open3d::geometry::TriangleMesh>(*base_mesh);
            layer_mesh->Scale(scale_factor, Eigen::Vector3d(0,0,0)); // 中心に向かって縮小

            // そのサイズで表面をサンプリング
            auto layer_pcd = layer_mesh->SamplePointsUniformly(points_per_layer);

            // メインの点群に追加結合
            out_cloud += *layer_pcd;
        }

        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), 
            "Generated SOLID cloud with %lu points (Layers: %d)", 
            out_cloud.points_.size(), layers);

        return true;
    }

    void declare_pose_params(std::string prefix, double x, double y, double z, double r, double p, double yaw) {
        this->declare_parameter<double>(prefix + ".x", x);
        this->declare_parameter<double>(prefix + ".y", y);
        this->declare_parameter<double>(prefix + ".z", z);
        this->declare_parameter<double>(prefix + ".roll", r);
        this->declare_parameter<double>(prefix + ".pitch", p);
        this->declare_parameter<double>(prefix + ".yaw", yaw);
    }

    Eigen::Matrix4d get_transform_matrix(std::string prefix) {
        double x = this->get_parameter(prefix + ".x").as_double();
        double y = this->get_parameter(prefix + ".y").as_double();
        double z = this->get_parameter(prefix + ".z").as_double();
        double roll = this->get_parameter(prefix + ".roll").as_double();
        double pitch = this->get_parameter(prefix + ".pitch").as_double();
        double yaw = this->get_parameter(prefix + ".yaw").as_double();

        Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitZ());
        Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;

        Eigen::Matrix4d mat = Eigen::Matrix4d::Identity();
        mat.block<3,3>(0,0) = q.matrix();
        mat.block<3,1>(0,3) = Eigen::Vector3d(x, y, z);
        return mat;
    }

    void publish_open3d_cloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher,
                              const open3d::geometry::PointCloud& cloud, const std::string& frame_id) 
    {
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = frame_id;
        msg.height = 1;
        msg.width = cloud.points_.size();
        msg.is_dense = true;
        msg.is_bigendian = false;
        sensor_msgs::PointCloud2Modifier modifier(msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");

        sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");

        for (const auto& point : cloud.points_) {
            *iter_x = static_cast<float>(point.x());
            *iter_y = static_cast<float>(point.y());
            *iter_z = static_cast<float>(point.z());
            ++iter_x; ++iter_y; ++iter_z;
        }
        publisher->publish(msg);
    }

    void timer_callback()
    {
        // 1. 座標変換行列の取得
        Eigen::Matrix4d hand_mat = get_transform_matrix("hand_pose");
        Eigen::Matrix4d obj_mat = get_transform_matrix("object_pose");

        // 2. 点群をコピーして移動 (毎回オリジナルの形状からスタート)
        auto hand_cloud = original_hand_cloud_;
        hand_cloud.Transform(hand_mat);

        auto object_cloud = original_object_cloud_;
        object_cloud.Transform(obj_mat);

        // --- 3. 削除処理 (Carving / Boolean Subtraction) ---
        
        // 物体の各点から、ハンドまでの最短距離を計算
        auto dists = object_cloud.ComputePointCloudDistance(hand_cloud);

        // 削除する距離の閾値
        // ハンドの表面から 5mm 以内にある点は「かぶっている」とみなして消す
        double delete_threshold = 0.05; 

        // 残す点を格納する新しいリスト
        std::vector<Eigen::Vector3d> surviving_points;
        surviving_points.reserve(object_cloud.points_.size());

        for (size_t i = 0; i < object_cloud.points_.size(); ++i) {
            // 「距離が閾値より遠い」場合だけ、点リストに残す
            if (dists[i] > delete_threshold) {
                surviving_points.push_back(object_cloud.points_[i]);
            }
            // 閾値より近い（かぶっている）点は、リストに追加しない = 削除される
        }

        // 点群データを更新（残った点だけで上書き）
        object_cloud.points_ = surviving_points;
        // ---------------------------------------------------

        // 4. Publish
        publish_open3d_cloud(obj_pub_, object_cloud, "camera_link");
        publish_open3d_cloud(hand_pub_, hand_cloud, "camera_link");

        // std::cout << "終わり" << std::endl;
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DeformableObjectNode>());
    rclcpp::shutdown();
    return 0;
}