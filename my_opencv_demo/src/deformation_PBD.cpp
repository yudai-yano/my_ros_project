#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

// Open3D Headers
#include <open3d/Open3D.h>

// Eigen
#include <Eigen/Geometry>

// 構造体: バネ（距離拘束）
struct Constraint {
    int p1_idx;
    int p2_idx;
    double rest_length; // 本来あるべき距離
};

class DeformablePBDNode : public rclcpp::Node
{
public:
    DeformablePBDNode() : Node("deformable_pbd_node")
    {
        // --- 1. パラメータ宣言 ---
        this->declare_parameter<std::string>("hand_cad_path", "/home/umelab2720/CAD_data/hand.STL");
        this->declare_parameter<std::string>("object_cad_path", "/home/umelab2720/CAD_data/sponge.STL");
        
        // ハンドの初期位置
        declare_pose_params("hand_pose", 0.0, 0.0, 0.15, 0.0, 0.0, 0.0);
        // 物体は物理演算で動くため、初期配置としてのみ使用
        declare_pose_params("object_pose", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        // --- 2. 読み込み & PBD初期化 ---
        std::string hand_path, object_path;
        this->get_parameter("hand_cad_path", hand_path);
        this->get_parameter("object_cad_path", object_path);

        // ハンド読み込み (こちらは剛体として扱うので単なる点群)
        if (!load_cad_as_cloud(hand_path, hand_cloud_base_)) return;

        // 物体読み込み & 物理モデル構築
        if (!init_pbd_object(object_path)) return;

        // --- 3. Publisher & Timer ---
        obj_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/deformed_object/pointcloud", 10);
        hand_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/hand_debug/pointcloud", 10);
        
        // 物理シミュレーションのステップ (例: 30Hz = 0.033s)
        // PBDは時間刻みが重要なので、固定周期で行います
        dt_ = 0.033;
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(33), 
            std::bind(&DeformablePBDNode::simulation_loop, this));
            
        RCLCPP_INFO(this->get_logger(), "PBD Simulation Started.");
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obj_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr hand_pub_;
    double dt_;

    // --- データ ---
    open3d::geometry::PointCloud hand_cloud_base_;   // ハンドの形状（原点）
    open3d::geometry::PointCloud hand_cloud_world_;  // ハンドの現在地
    
    // PBD用オブジェクトデータ
    open3d::geometry::PointCloud object_cloud_;      // 現在の位置(pos)
    std::vector<Eigen::Vector3d> velocities_;        // 速度(vel)
    std::vector<Constraint> constraints_;            // 構造維持バネ
    std::vector<bool> is_fixed_;                     // 固定点のフラグ

    // --- ヘルパー関数群 ---

    // CAD読み込み (玉ねぎ法 + 原点補正)
    bool load_cad_as_cloud(const std::string& path, open3d::geometry::PointCloud& out_cloud) {
        auto base_mesh = open3d::io::CreateMeshFromFile(path);
        if (base_mesh->IsEmpty()) return false;

        base_mesh->Translate(-base_mesh->GetCenter());
        // mm -> m 変換 (1/1000)
        base_mesh->Scale(0.01, Eigen::Vector3d(0, 0, 0));

        out_cloud.Clear();
        int layers = 5; // PBDは計算量が多いので点を減らし気味にする
        int points_per_layer = 1500; 

        for (int i = 0; i < layers; ++i) {
            double scale = 1.0 - (0.9 * i / (layers - 1));
            auto layer_mesh = std::make_shared<open3d::geometry::TriangleMesh>(*base_mesh);
            layer_mesh->Scale(scale, Eigen::Vector3d(0,0,0)); 
            out_cloud += *layer_mesh->SamplePointsUniformly(points_per_layer);
        }
        return true;
    }

    // PBDの初期化 (トポロジー構築)
    bool init_pbd_object(const std::string& path) {
        if (!load_cad_as_cloud(path, object_cloud_)) return false;

        size_t N = object_cloud_.points_.size();
        velocities_.assign(N, Eigen::Vector3d(0, 0, 0));
        is_fixed_.assign(N, false);
        constraints_.clear();

        // 1. 固定点の設定 (底面を固定して動かないようにする)
        // 物体の最下部(Zが小さい点)を見つけて固定する
        double min_z = 1000.0;
        for (const auto& pt : object_cloud_.points_) if (pt.z() < min_z) min_z = pt.z();
        
        for (size_t i = 0; i < N; ++i) {
            // 底面から 5mm 以内の点は固定
            if (object_cloud_.points_[i].z() < min_z + 0.005) {
                is_fixed_[i] = true;
            }
        }

        // 2. 距離拘束（バネ）の構築 (KDTreeで近傍探索)
        open3d::geometry::KDTreeFlann kdtree(object_cloud_);
        
        // 探索半径 (これ以内の距離にある点同士をつなぐ)
        // 点密度によりますが、0.005 (5mm) ~ 0.01 (1cm) 程度
        double search_radius = 0.01; 

        for (size_t i = 0; i < N; ++i) {
            std::vector<int> indices;
            std::vector<double> dists;
            kdtree.SearchRadius(object_cloud_.points_[i], search_radius, indices, dists);

            for (size_t j : indices) {
                if (i < j) { // 重複防止 (i < j のペアだけ登録)
                    Constraint c;
                    c.p1_idx = i;
                    c.p2_idx = j;
                    c.rest_length = (object_cloud_.points_[i] - object_cloud_.points_[j]).norm();
                    constraints_.push_back(c);
                }
            }
        }

        RCLCPP_INFO(this->get_logger(), "PBD Init: %lu points, %lu constraints.", N, constraints_.size());
        
        // パラメータで指定された初期位置へ移動
        Eigen::Matrix4d init_pose = get_transform_matrix("object_pose");
        object_cloud_.Transform(init_pose);

        return true;
    }

    // --- PBDソルバーの中核 ---
    void simulation_loop() {
        // 1. ハンドの現在位置を更新
        Eigen::Matrix4d hand_mat = get_transform_matrix("hand_pose");
        hand_cloud_world_ = hand_cloud_base_;
        hand_cloud_world_.Transform(hand_mat);

        // 2. 外力の適用 (重力など) & 速度による仮移動
        Eigen::Vector3d gravity(0, 0, -9.8);
        std::vector<Eigen::Vector3d> predicted_pos = object_cloud_.points_;

        for (size_t i = 0; i < object_cloud_.points_.size(); ++i) {
            if (is_fixed_[i]) continue; // 固定点は動かさない

            velocities_[i] += gravity * dt_;
            // 簡易的な空気抵抗 (Damping)
            velocities_[i] *= 0.95; 
            
            predicted_pos[i] += velocities_[i] * dt_;
        }

        // 3. 拘束の解決 (このループ回数が多いほど物体が硬くなる)
        int solver_iterations = 3; 
        
        // ハンドとの衝突判定用にKDTree作成 (高速化)
        // ハンドの点が多い場合は重いので、本来はハンドもボクセル近似やSDFを使うと良い
        open3d::geometry::KDTreeFlann hand_tree(hand_cloud_world_);

        for (int iter = 0; iter < solver_iterations; ++iter) {
            
            // (A) 構造維持 (Distance Constraint)
            // 隣り合う点同士が、元の距離を保とうとする
            for (const auto& c : constraints_) {
                Eigen::Vector3d p1 = predicted_pos[c.p1_idx];
                Eigen::Vector3d p2 = predicted_pos[c.p2_idx];
                
                Eigen::Vector3d delta = p1 - p2;
                double dist = delta.norm();
                if (dist < 1e-6) continue; // ゼロ除算防止

                double diff = dist - c.rest_length;
                
                // 補正ベクトル (剛性 Stiffness = 0.5 くらい)
                Eigen::Vector3d correction = delta.normalized() * (diff * 0.5 * 0.5);

                if (!is_fixed_[c.p1_idx]) predicted_pos[c.p1_idx] -= correction;
                if (!is_fixed_[c.p2_idx]) predicted_pos[c.p2_idx] += correction;
            }

            // (B) 衝突判定 (Collision Constraint)
            // ハンドの中にめり込んでいたら押し出す
            // 簡易実装: ハンドの最近傍点を探し、距離が閾値以下なら押し出す
            double collision_radius = 0.015; // ハンドの「厚み」とみなす半径

            for (size_t i = 0; i < predicted_pos.size(); ++i) {
                if (is_fixed_[i]) continue;

                std::vector<int> idx;
                std::vector<double> dist_sq;
                // predicted_pos[i] に一番近いハンドの点を1つ探す
                if (hand_tree.SearchKNN(predicted_pos[i], 1, idx, dist_sq) > 0) {
                    double dist = std::sqrt(dist_sq[0]);
                    
                    if (dist < collision_radius) {
                        // めり込んでいる！ -> ハンド表面（最近傍点）の外側へ押し出す
                        Eigen::Vector3d nearest_hand_pt = hand_cloud_world_.points_[idx[0]];
                        Eigen::Vector3d dir = (predicted_pos[i] - nearest_hand_pt).normalized();
                        
                        // 強制的に表面位置まで移動
                        predicted_pos[i] = nearest_hand_pt + dir * collision_radius;
                    }
                }
            }
            
            // (C) 床との衝突 (Z=0より下に落ちないように)
            for (size_t i = 0; i < predicted_pos.size(); ++i) {
                if (predicted_pos[i].z() < 0.0) {
                    predicted_pos[i].z() = 0.0;
                }
            }
        }

        // 4. 速度と位置の更新
        for (size_t i = 0; i < object_cloud_.points_.size(); ++i) {
            if (is_fixed_[i]) {
                velocities_[i] = Eigen::Vector3d(0,0,0);
            } else {
                velocities_[i] = (predicted_pos[i] - object_cloud_.points_[i]) / dt_;
                object_cloud_.points_[i] = predicted_pos[i];
            }
        }

        // 5. Publish
        publish_open3d_cloud(obj_pub_, object_cloud_, "camera_link");
        publish_open3d_cloud(hand_pub_, hand_cloud_world_, "camera_link");

        std::cout << "終わり" << std::endl;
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
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DeformablePBDNode>());
    rclcpp::shutdown();
    return 0;
}