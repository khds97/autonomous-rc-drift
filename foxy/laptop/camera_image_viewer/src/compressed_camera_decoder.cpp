#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

class CompressedCameraDecoder : public rclcpp::Node
{
public:
  CompressedCameraDecoder()
  : Node("compressed_camera_decoder")
  {
    const auto qos = rclcpp::SensorDataQoS();

    fixed_publisher_ = create_publisher<sensor_msgs::msg::Image>(
      "/camera/fixed/image_raw_decoded", qos);
    rotating_publisher_ = create_publisher<sensor_msgs::msg::Image>(
      "/camera/rotating/image_raw_decoded", qos);

    fixed_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/fixed/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {
        decode_and_publish(message, fixed_publisher_, "fixed");
      });

    rotating_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/rotating/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {
        decode_and_publish(message, rotating_publisher_, "rotating");
      });

    RCLCPP_INFO(
      get_logger(),
      "Compressed camera decoder started (Best Effort in/out).");
  }

private:
  void decode_and_publish(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr & input,
    const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr & publisher,
    const std::string & camera_name)
  {
    if (input->data.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "%s camera received an empty compressed frame.", camera_name.c_str());
      return;
    }

    try {
      const cv::Mat encoded(
        1, static_cast<int>(input->data.size()), CV_8UC1,
        const_cast<uint8_t *>(input->data.data()));
      const cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);

      if (decoded.empty() || decoded.type() != CV_8UC1) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "%s camera JPEG decode failed.", camera_name.c_str());
        return;
      }

      sensor_msgs::msg::Image output;
      output.header = input->header;
      output.height = static_cast<uint32_t>(decoded.rows);
      output.width = static_cast<uint32_t>(decoded.cols);
      output.encoding = "mono8";
      output.is_bigendian = false;
      output.step = static_cast<sensor_msgs::msg::Image::_step_type>(decoded.cols);
      output.data.assign(
        decoded.datastart, decoded.dataend);

      publisher->publish(std::move(output));
    } catch (const cv::Exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "%s camera decode exception: %s",
        camera_name.c_str(), error.what());
    }
  }

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr fixed_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rotating_publisher_;

  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr
    fixed_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr
    rotating_subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CompressedCameraDecoder>());
  rclcpp::shutdown();
  return 0;
}
