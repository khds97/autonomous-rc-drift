#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "dagger_data_collection/async_writer.hpp"
#include "driftmodel_msg/msg/sensors.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/imu.hpp"

class DaggerDataCollectionNode : public rclcpp::Node
{
public:
  DaggerDataCollectionNode()
  : Node("dagger_data_collection"),
    last_report_time_(std::chrono::steady_clock::now())
  {
    const std::string session_dir =
      declare_parameter<std::string>("session_dir", "dagger_data/session_test");
    writer_ = std::make_unique<dagger_data_collection::AsyncWriter>(session_dir);
    if (!writer_->good()) {
      throw std::runtime_error("Failed to initialize data writer: " + writer_->error());
    }

    rclcpp::SensorDataQoS qos;
    qos.keep_last(10);

    fixed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/fixed/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        const auto receive_ns = get_clock()->now().nanoseconds();
        updateStats(fixed_, msg->header.stamp);
        dagger_data_collection::CameraRecord record;
        record.timestamp = makeTimestamp(msg->header.stamp, receive_ns);
        record.message = msg;
        if (!writer_->enqueueFixedCamera(std::move(record))) ++enqueue_rejected_fixed_;
      });

    rotating_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/rotating/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        const auto receive_ns = get_clock()->now().nanoseconds();
        updateStats(rotating_, msg->header.stamp);
        dagger_data_collection::CameraRecord record;
        record.timestamp = makeTimestamp(msg->header.stamp, receive_ns);
        record.message = msg;
        if (!writer_->enqueueRotatingCamera(std::move(record))) ++enqueue_rejected_rotating_;
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data_raw", qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        const auto receive_ns = get_clock()->now().nanoseconds();
        updateStats(imu_, msg->header.stamp);
        dagger_data_collection::ImuRecord record;
        record.timestamp = makeTimestamp(msg->header.stamp, receive_ns);
        record.linear_acceleration = {
          msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z};
        record.angular_velocity = {
          msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
        if (!writer_->enqueueImu(std::move(record))) ++enqueue_rejected_imu_;
      });

    sensors_sub_ = create_subscription<driftmodel_msg::msg::Sensors>(
      "/sensors", qos,
      [this](driftmodel_msg::msg::Sensors::ConstSharedPtr msg) {
        const auto receive_ns = get_clock()->now().nanoseconds();
        updateStats(sensors_, msg->header.stamp);
        dagger_data_collection::SensorsRecord record;
        record.timestamp = makeTimestamp(msg->header.stamp, receive_ns);
        record.rpm = msg->rpm;
        record.tire_pwm = msg->tire_pwm;
        record.fl_speed = msg->fl_speed;
        record.fr_speed = msg->fr_speed;
        record.rl_speed = msg->rl_speed;
        record.rr_speed = msg->rr_speed;
        record.current = msg->current;
        if (!writer_->enqueueSensors(std::move(record))) ++enqueue_rejected_sensors_;
      });

    report_timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&DaggerDataCollectionNode::reportRates, this));

    RCLCPP_INFO(get_logger(), "Recording session: %s", session_dir.c_str());
  }

  ~DaggerDataCollectionNode() override
  {
    if (writer_) writer_->stop();
  }

private:
  struct StreamStats
  {
    uint64_t count{0};
    uint64_t non_increasing_stamps{0};
    int64_t last_stamp_ns{0};
    bool has_stamp{false};
  };

  static dagger_data_collection::RecordTimestamp makeTimestamp(
    const builtin_interfaces::msg::Time & stamp, int64_t receive_ns)
  {
    dagger_data_collection::RecordTimestamp result;
    result.stamp_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    result.receive_ns = receive_ns;
    return result;
  }

  static void updateStats(StreamStats & stats, const builtin_interfaces::msg::Time & stamp)
  {
    ++stats.count;
    const int64_t ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    if (stats.has_stamp && ns <= stats.last_stamp_ns) ++stats.non_increasing_stamps;
    stats.last_stamp_ns = ns;
    stats.has_stamp = true;
  }

  void reportRates()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_report_time_).count();
    if (elapsed <= 0.0) return;

    RCLCPP_INFO(get_logger(),
      "RX Hz fixed=%.1f rotating=%.1f imu=%.1f sensors=%.1f | "
      "queue fixed=%zu rotating=%zu imu=%zu sensors=%zu | "
      "dropped fixed=%lu rotating=%lu imu=%lu sensors=%lu",
      (fixed_.count - prev_fixed_) / elapsed,
      (rotating_.count - prev_rotating_) / elapsed,
      (imu_.count - prev_imu_) / elapsed,
      (sensors_.count - prev_sensors_) / elapsed,
      writer_->fixedQueueSize(), writer_->rotatingQueueSize(),
      writer_->imuQueueSize(), writer_->sensorsQueueSize(),
      static_cast<unsigned long>(writer_->fixedDropped() + enqueue_rejected_fixed_),
      static_cast<unsigned long>(writer_->rotatingDropped() + enqueue_rejected_rotating_),
      static_cast<unsigned long>(writer_->imuDropped() + enqueue_rejected_imu_),
      static_cast<unsigned long>(writer_->sensorsDropped() + enqueue_rejected_sensors_));

    prev_fixed_ = fixed_.count; prev_rotating_ = rotating_.count;
    prev_imu_ = imu_.count; prev_sensors_ = sensors_.count;
    last_report_time_ = now;
  }

  std::unique_ptr<dagger_data_collection::AsyncWriter> writer_;
  StreamStats fixed_, rotating_, imu_, sensors_;
  uint64_t prev_fixed_{0}, prev_rotating_{0}, prev_imu_{0}, prev_sensors_{0};
  uint64_t enqueue_rejected_fixed_{0}, enqueue_rejected_rotating_{0};
  uint64_t enqueue_rejected_imu_{0}, enqueue_rejected_sensors_{0};
  std::chrono::steady_clock::time_point last_report_time_;

  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr fixed_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr rotating_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<driftmodel_msg::msg::Sensors>::SharedPtr sensors_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<DaggerDataCollectionNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("dagger_data_collection"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
