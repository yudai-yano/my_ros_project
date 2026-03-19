#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

class ImageProcessor : public rclcpp::Node {
public:
    ImageProcessor() : Node("image_processor"), last_image_(nullptr) {
        // サブスクライバーを作成
        image_subscriber_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/input/image", 10,
            std::bind(&ImageProcessor::image_callback, this, std::placeholders::_1)
        );

        // パブリッシャーを作成
        result_publisher_ = this->create_publisher<std_msgs::msg::String>("/output/result", 10);

        // タイマーを設定して定期的に処理を実行
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&ImageProcessor::process_and_publish, this)
        );
    }

private:
    // 画像受信時に呼ばれるコールバック関数
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Image received");
        last_image_ = msg; // 最後に受信した画像を保存
    }

    // 画像がある場合に処理してパブリッシュする
    void process_and_publish() {
        if (last_image_ != nullptr) {
            RCLCPP_INFO(this->get_logger(), "Processing and publishing result");

            // 画像を処理（例: ダミーの結果を生成）
            std::string processed_result = process_image(last_image_);

            // 結果をパブリッシュ
            auto output_msg = std_msgs::msg::String();
            output_msg.data = processed_result;
            result_publisher_->publish(output_msg);

            // 処理後、画像をクリア
            last_image_ = nullptr;
        } else {
            RCLCPP_INFO(this->get_logger(), "No image to process");
        }
    }

    // 画像処理ロジック（ダミー例）
    std::string process_image(const sensor_msgs::msg::Image::SharedPtr /*image*/) {
        // 本来の画像処理をここに実装
        return "Processed image successfully";
    }

    // メンバ変数
    sensor_msgs::msg::Image::SharedPtr last_image_; // 最後に受信した画像
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscriber_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImageProcessor>());
    rclcpp::shutdown();
    return 0;
}
