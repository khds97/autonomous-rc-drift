#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "dagger_data_collection/record.hpp"
#include "driftmodel_msg/msg/policy_input.hpp"
#include "driftmodel_msg/msg/sensors.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace
{
constexpr int kImageWidth = 160;
constexpr int kImageHeight = 120;
constexpr std::size_t kImageBytes = kImageWidth * kImageHeight;
constexpr int64_t kRotatingToleranceNs = 50000000LL;
constexpr int64_t kImuToleranceNs = 10000000LL;
constexpr int64_t kSensorsToleranceNs = 20000000LL;
constexpr int64_t kSyncWaitNs = 50000000LL;

int64_t steadyNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

template<typename T>
struct TimedValue
{
  int64_t receive_ns{0};
  T value;
};
}  // namespace

class PolicyInputBridgeNode : public rclcpp::Node
{
public:
  PolicyInputBridgeNode()
  : Node("dagger_policy_input_bridge")
  {
    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(5);

    fixed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/fixed/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        if (fixed_pending_.size() >= 8) {
          fixed_pending_.pop_front();
          ++dropped_fixed_;
        }
        fixed_pending_.push_back({steadyNowNs(), std::move(msg)});
      });

    rotating_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/rotating/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        appendBounded(rotating_, TimedValue<sensor_msgs::msg::CompressedImage::ConstSharedPtr>{
          steadyNowNs(), std::move(msg)}, 32);
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data_raw", qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        std::array<float, 6> values{{
          static_cast<float>(msg->linear_acceleration.x),
          static_cast<float>(msg->linear_acceleration.y),
          static_cast<float>(msg->linear_acceleration.z),
          static_cast<float>(msg->angular_velocity.x),
          static_cast<float>(msg->angular_velocity.y),
          static_cast<float>(msg->angular_velocity.z)}};
        appendBounded(imu_, TimedValue<std::array<float, 6>>{
          steadyNowNs(), values}, 256);
      });

    sensors_sub_ = create_subscription<driftmodel_msg::msg::Sensors>(
      "/sensors", qos,
      [this](driftmodel_msg::msg::Sensors::ConstSharedPtr msg) {
        std::array<float, 7> values{{
          msg->rpm, static_cast<float>(msg->tire_pwm), msg->fl_speed,
          msg->fr_speed, msg->rl_speed, msg->rr_speed, msg->current}};
        appendBounded(sensors_, TimedValue<std::array<float, 7>>{
          steadyNowNs(), values}, 64);
      });

    input_pub_ = create_publisher<driftmodel_msg::msg::PolicyInput>(
      "/dagger/policy_input", rclcpp::QoS(1).best_effort());

    process_timer_ = create_wall_timer(
      std::chrono::milliseconds(2),
      std::bind(&PolicyInputBridgeNode::processPending, this));

    RCLCPP_INFO(get_logger(),
      "C++ bridge receiving camera/IMU/vehicle streams; publishing "
      "160x120 grayscale synchronized inputs on /dagger/policy_input");
  }

private:
  template<typename T>
  static void appendBounded(
    std::deque<TimedValue<T>> & buffer, TimedValue<T> value, std::size_t capacity)
  {
    if (buffer.size() >= capacity) {
      buffer.pop_front();
    }
    buffer.push_back(std::move(value));
  }

  template<typename T>
  static const TimedValue<T> * nearest(
    const std::deque<TimedValue<T>> & buffer, int64_t anchor_ns, int64_t tolerance_ns)
  {
    const TimedValue<T> * best = nullptr;
    int64_t best_delta = tolerance_ns + 1;
    for (const auto & item : buffer) {
      const int64_t delta = item.receive_ns > anchor_ns ?
        item.receive_ns - anchor_ns : anchor_ns - item.receive_ns;
      if (delta < best_delta) {
        best = &item;
        best_delta = delta;
      }
    }
    return best_delta <= tolerance_ns ? best : nullptr;
  }

  static bool decodeAndResize(
    const sensor_msgs::msg::CompressedImage & message,
    std::array<uint8_t, kImageBytes> & output)
  {
    if (message.data.empty()) {
      return false;
    }
    cv::Mat encoded(
      1, static_cast<int>(message.data.size()), CV_8UC1,
      const_cast<uint8_t *>(message.data.data()));
    cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
    if (decoded.empty()) {
      return false;
    }
    cv::Mat resized;
    cv::resize(decoded, resized, cv::Size(kImageWidth, kImageHeight),
      0.0, 0.0, cv::INTER_AREA);
    if (!resized.isContinuous()) {
      resized = resized.clone();
    }
    std::copy(resized.data, resized.data + kImageBytes, output.begin());
    return true;
  }

  void processPending()
  {
    const int64_t now_ns = steadyNowNs();
    while (!fixed_pending_.empty()) {
      const auto fixed = fixed_pending_.front();
      if (now_ns - fixed.receive_ns < kSyncWaitNs) {
        break;
      }
      fixed_pending_.pop_front();

      const auto * rotating = nearest(
        rotating_, fixed.receive_ns, kRotatingToleranceNs);
      const auto * imu = nearest(imu_, fixed.receive_ns, kImuToleranceNs);
      const auto * sensors = nearest(sensors_, fixed.receive_ns, kSensorsToleranceNs);
      if (rotating == nullptr || imu == nullptr || sensors == nullptr) {
        ++dropped_unsynchronized_;
        continue;
      }

      driftmodel_msg::msg::PolicyInput output;
      output.header = fixed.value->header;
      output.imu = imu->value;
      output.vehicle = sensors->value;
      if (!decodeAndResize(*fixed.value, output.fixed_image) ||
        !decodeAndResize(*rotating->value, output.rotating_image))
      {
        ++dropped_decode_;
        continue;
      }

      input_pub_->publish(std::move(output));
      ++published_;
    }

    // Retain only samples that could still match a not-yet-processed fixed frame.
    const int64_t oldest_needed = fixed_pending_.empty() ?
      now_ns - kSyncWaitNs - kRotatingToleranceNs :
      fixed_pending_.front().receive_ns - kRotatingToleranceNs;
    pruneOld(rotating_, oldest_needed);
    pruneOld(imu_, oldest_needed);
    pruneOld(sensors_, oldest_needed);

    if (now_ns - last_report_ns_ >= 5000000000LL) {
      RCLCPP_INFO(get_logger(),
        "bridge published=%lu dropped_unsynced=%lu dropped_decode=%lu dropped_fixed_queue=%lu",
        static_cast<unsigned long>(published_),
        static_cast<unsigned long>(dropped_unsynchronized_),
        static_cast<unsigned long>(dropped_decode_),
        static_cast<unsigned long>(dropped_fixed_));
      last_report_ns_ = now_ns;
    }
  }

  template<typename T>
  static void pruneOld(std::deque<TimedValue<T>> & buffer, int64_t cutoff_ns)
  {
    while (!buffer.empty() && buffer.front().receive_ns < cutoff_ns) {
      buffer.pop_front();
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr fixed_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr rotating_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<driftmodel_msg::msg::Sensors>::SharedPtr sensors_sub_;
  rclcpp::Publisher<driftmodel_msg::msg::PolicyInput>::SharedPtr input_pub_;
  rclcpp::TimerBase::SharedPtr process_timer_;

  std::deque<TimedValue<sensor_msgs::msg::CompressedImage::ConstSharedPtr>> fixed_pending_;
  std::deque<TimedValue<sensor_msgs::msg::CompressedImage::ConstSharedPtr>> rotating_;
  std::deque<TimedValue<std::array<float, 6>>> imu_;
  std::deque<TimedValue<std::array<float, 7>>> sensors_;

  uint64_t published_{0};
  uint64_t dropped_unsynchronized_{0};
  uint64_t dropped_decode_{0};
  uint64_t dropped_fixed_{0};
  int64_t last_report_ns_{steadyNowNs()};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PolicyInputBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
