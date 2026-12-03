#include <chrono>
#include <cstdint>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "driftmodel_msg/msg/sensors.hpp"

class SensorSubscriber : public rclcpp::Node
{
public:
  SensorSubscriber()
  : Node("dagger_sensor_subscriber"),
    last_report_time_(std::chrono::steady_clock::now())
  {
    rclcpp::SensorDataQoS qos;
    qos.keep_last(10);

    fixed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/fixed/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        record(fixed_, msg->header.stamp);
      });

    rotating_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/rotating/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        record(rotating_, msg->header.stamp);
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data_raw", qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        record(imu_, msg->header.stamp);
      });

    sensors_sub_ = create_subscription<driftmodel_msg::msg::Sensors>(
      "/sensors", qos,
      [this](driftmodel_msg::msg::Sensors::ConstSharedPtr msg) {
        record(sensors_, msg->header.stamp);
      });

    report_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&SensorSubscriber::reportRates, this));

    RCLCPP_INFO(
      get_logger(),
      "Subscribed: fixed camera, rotating camera, raw IMU and vehicle sensors");
  }

private:
  struct StreamStats
  {
    uint64_t count = 0;
    uint64_t non_increasing_stamps = 0;
    int64_t last_stamp_ns = 0;
    bool has_stamp = false;
  };

  StreamStats fixed_;
  StreamStats rotating_;
  StreamStats imu_;
  StreamStats sensors_;

  uint64_t previous_fixed_count_ = 0;
  uint64_t previous_rotating_count_ = 0;
  uint64_t previous_imu_count_ = 0;
  uint64_t previous_sensors_count_ = 0;

  std::chrono::steady_clock::time_point last_report_time_;

  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr fixed_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr rotating_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<driftmodel_msg::msg::Sensors>::SharedPtr sensors_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;

  static void record(StreamStats & stats, const builtin_interfaces::msg::Time & stamp)
  {
    ++stats.count;

    const int64_t stamp_ns =
      static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;

    if (stats.has_stamp && stamp_ns <= stats.last_stamp_ns) {
      ++stats.non_increasing_stamps;
    }

    stats.last_stamp_ns = stamp_ns;
    stats.has_stamp = true;
  }

  void reportRates()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
      std::chrono::duration<double>(now - last_report_time_).count();

    if (elapsed <= 0.0) {
      return;
    }

    const double fixed_hz = (fixed_.count - previous_fixed_count_) / elapsed;
    const double rotating_hz =
      (rotating_.count - previous_rotating_count_) / elapsed;
    const double imu_hz = (imu_.count - previous_imu_count_) / elapsed;
    const double sensors_hz =
      (sensors_.count - previous_sensors_count_) / elapsed;

    RCLCPP_INFO(
      get_logger(),
      "Receive rate [Hz] fixed=%.1f rotating=%.1f imu=%.1f sensors=%.1f | "
      "non-increasing header stamps fixed=%lu rotating=%lu imu=%lu sensors=%lu",
      fixed_hz, rotating_hz, imu_hz, sensors_hz,
      static_cast<unsigned long>(fixed_.non_increasing_stamps),
      static_cast<unsigned long>(rotating_.non_increasing_stamps),
      static_cast<unsigned long>(imu_.non_increasing_stamps),
      static_cast<unsigned long>(sensors_.non_increasing_stamps));

    previous_fixed_count_ = fixed_.count;
    previous_rotating_count_ = rotating_.count;
    previous_imu_count_ = imu_.count;
    previous_sensors_count_ = sensors_.count;
    last_report_time_ = now;
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorSubscriber>());
  rclcpp::shutdown();
  return 0;
}
