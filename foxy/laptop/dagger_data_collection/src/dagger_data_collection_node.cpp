#include <algorithm>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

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
    session_dir_ = declare_parameter<std::string>("session_dir", "dagger_data/session_test");
    session_id_ = declare_parameter<std::string>("session_id", "session_test");
    start_time_ns_ = declare_parameter<int64_t>("start_time_ns", 0);

    writer_ = std::make_unique<dagger_data_collection::AsyncWriter>(session_dir_);
    if (!writer_->good()) {
      throw std::runtime_error("Failed to initialize data writer: " + writer_->error());
    }

    rclcpp::SensorDataQoS qos;
    qos.keep_last(10);

    fixed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/fixed/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        seen_.fixed = true;
        if (!recording_started_) return;
        const auto receive_ns = get_clock()->now().nanoseconds();
        updateStats(fixed_, msg->header.stamp);
        dagger_data_collection::CameraRecord record;
        record.timestamp = makeTimestamp(msg->header.stamp, receive_ns);
        record.message = msg;
        writer_->enqueueFixedCamera(std::move(record));
      });

    rotating_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/rotating/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        seen_.rotating = true;
        if (!recording_started_) return;
        const auto receive_ns = get_clock()->now().nanoseconds();
        updateStats(rotating_, msg->header.stamp);
        dagger_data_collection::CameraRecord record;
        record.timestamp = makeTimestamp(msg->header.stamp, receive_ns);
        record.message = msg;
        writer_->enqueueRotatingCamera(std::move(record));
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data_raw", qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        seen_.imu = true;
        if (!recording_started_) return;
        const auto receive_ns = get_clock()->now().nanoseconds();
        updateStats(imu_, msg->header.stamp);
        dagger_data_collection::ImuRecord record;
        record.timestamp = makeTimestamp(msg->header.stamp, receive_ns);
        record.linear_acceleration = {
          msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z};
        record.angular_velocity = {
          msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
        writer_->enqueueImu(std::move(record));
      });

    sensors_sub_ = create_subscription<driftmodel_msg::msg::Sensors>(
      "/sensors", qos,
      [this](driftmodel_msg::msg::Sensors::ConstSharedPtr msg) {
        seen_.sensors = true;
        if (!recording_started_) return;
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
        writer_->enqueueSensors(std::move(record));
      });

    report_timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&DaggerDataCollectionNode::reportRates, this));
    start_timer_ = create_wall_timer(
      std::chrono::milliseconds(1),
      std::bind(&DaggerDataCollectionNode::checkStartSignal, this));
    ready_timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&DaggerDataCollectionNode::checkReady, this));

    RCLCPP_INFO(get_logger(), "Sensor recorder waiting for the first message on every topic");
  }

  ~DaggerDataCollectionNode() override
  {
    if (writer_) {
      writer_->stop();
      writeStats();
    }
  }

private:
  // READY tells the session manager that every topic is delivering data, so recording
  // can begin as soon as the shared START signal arrives.
  void checkReady()
  {
    if (seen_.fixed && seen_.rotating && seen_.imu && seen_.sensors) {
      writeReadyMarker();
      ready_timer_->cancel();
      return;
    }

    // Topics normally start delivering within a second, so stay quiet at first.
    if (std::chrono::steady_clock::now() - node_start_ < std::chrono::seconds(5)) return;

    std::string missing;
    if (!seen_.fixed) missing += " /camera/fixed/image_raw/compressed";
    if (!seen_.rotating) missing += " /camera/rotating/image_raw/compressed";
    if (!seen_.imu) missing += " /imu/data_raw";
    if (!seen_.sensors) missing += " /sensors";
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Not ready, no message yet on:%s", missing.c_str());
  }

  void writeReadyMarker()
  {
    std::ofstream ready(session_dir_ + "/sensor_data/READY", std::ios::out | std::ios::trunc);
    if (!ready.is_open()) {
      throw std::runtime_error("Could not create sensor READY marker");
    }
    ready << "ready\n";
    ready.close();

    ready_time_ = std::chrono::steady_clock::now();
    ready_written_ = true;
    RCLCPP_INFO(get_logger(), "Sensor recorder ready; waiting for shared START signal");
  }

  void checkStartSignal()
  {
    if (recording_started_) {
      start_timer_->cancel();
      return;
    }
    std::ifstream start(session_dir_ + "/START");
    if (start.good()) {
      recording_started_ = true;
      start_timer_->cancel();
      RCLCPP_INFO(get_logger(), "Shared START signal received; sensor recording started");
    } else if (ready_written_ &&
      std::chrono::steady_clock::now() - ready_time_ > std::chrono::seconds(10)) {
      // Normally START follows READY within milliseconds. This only happens when the
      // node was started by hand instead of through session_manager.py.
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "Still waiting for the START signal; start recording with session_manager.py");
    }
  }

  struct StreamStats
  {
    uint64_t count{0};
    uint64_t non_increasing_stamps{0};
    int64_t last_stamp_ns{0};
    int64_t max_gap_ns{0};     // largest step between two consecutive stamps
    bool has_stamp{false};
  };

  // A large value here means messages were lost between the Raspberry Pi and the laptop.
  static double maxGapMs(const StreamStats & stats)
  {
    return static_cast<double>(stats.max_gap_ns) / 1e6;
  }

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
    if (stats.has_stamp) {
      if (ns <= stats.last_stamp_ns) {
        ++stats.non_increasing_stamps;
      } else {
        stats.max_gap_ns = std::max(stats.max_gap_ns, ns - stats.last_stamp_ns);
      }
    }
    stats.last_stamp_ns = ns;
    stats.has_stamp = true;
  }

  void writeStats()
  {
    std::ofstream out(session_dir_ + "/sensor_data/stats.yaml", std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
      RCLCPP_ERROR(get_logger(), "Could not write sensor_data/stats.yaml");
      return;
    }
    out << "session_id: " << std::quoted(session_id_) << '\n'
        << "start_time_ns: " << start_time_ns_ << '\n'
        << "status: " << (writer_->good() ? "completed" : "failed") << '\n'
        << "writer_error: " << std::quoted(writer_->error()) << '\n'
        << "streams:\n"
        << "  fixed_camera:\n"
        << "    received: " << fixed_.count << '\n'
        << "    non_increasing_stamps: " << fixed_.non_increasing_stamps << '\n'
        << "    max_gap_ms: " << maxGapMs(fixed_) << '\n'
        << "    queue_dropped: " << writer_->fixedDropped() << '\n'
        << "  rotating_camera:\n"
        << "    received: " << rotating_.count << '\n'
        << "    non_increasing_stamps: " << rotating_.non_increasing_stamps << '\n'
        << "    max_gap_ms: " << maxGapMs(rotating_) << '\n'
        << "    queue_dropped: " << writer_->rotatingDropped() << '\n'
        << "  imu:\n"
        << "    received: " << imu_.count << '\n'
        << "    non_increasing_stamps: " << imu_.non_increasing_stamps << '\n'
        << "    max_gap_ms: " << maxGapMs(imu_) << '\n'
        << "    queue_dropped: " << writer_->imuDropped() << '\n'
        << "  sensors:\n"
        << "    received: " << sensors_.count << '\n'
        << "    non_increasing_stamps: " << sensors_.non_increasing_stamps << '\n'
        << "    max_gap_ms: " << maxGapMs(sensors_) << '\n'
        << "    queue_dropped: " << writer_->sensorsDropped() << '\n';
  }

  void reportRates()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_report_time_).count();
    if (elapsed <= 0.0) return;

    if (!writer_->good()) {
      RCLCPP_ERROR(get_logger(),
        "Writer failed, the recording is incomplete: %s", writer_->error().c_str());
    }

    RCLCPP_INFO(get_logger(),
      "RX Hz fixed=%.1f rotating=%.1f imu=%.1f sensors=%.1f | "
      "queue fixed=%zu rotating=%zu imu=%zu sensors=%zu | "
      "dropped fixed=%lu rotating=%lu imu=%lu sensors=%lu | "
      "non_increasing_stamp fixed=%lu rotating=%lu imu=%lu sensors=%lu",
      (fixed_.count - prev_fixed_) / elapsed,
      (rotating_.count - prev_rotating_) / elapsed,
      (imu_.count - prev_imu_) / elapsed,
      (sensors_.count - prev_sensors_) / elapsed,
      writer_->fixedQueueSize(), writer_->rotatingQueueSize(),
      writer_->imuQueueSize(), writer_->sensorsQueueSize(),
      static_cast<unsigned long>(writer_->fixedDropped()),
      static_cast<unsigned long>(writer_->rotatingDropped()),
      static_cast<unsigned long>(writer_->imuDropped()),
      static_cast<unsigned long>(writer_->sensorsDropped()),
      static_cast<unsigned long>(fixed_.non_increasing_stamps),
      static_cast<unsigned long>(rotating_.non_increasing_stamps),
      static_cast<unsigned long>(imu_.non_increasing_stamps),
      static_cast<unsigned long>(sensors_.non_increasing_stamps));

    prev_fixed_ = fixed_.count; prev_rotating_ = rotating_.count;
    prev_imu_ = imu_.count; prev_sensors_ = sensors_.count;
    last_report_time_ = now;
  }

  std::string session_dir_;
  std::string session_id_;
  int64_t start_time_ns_{0};
  std::unique_ptr<dagger_data_collection::AsyncWriter> writer_;
  StreamStats fixed_, rotating_, imu_, sensors_;
  uint64_t prev_fixed_{0}, prev_rotating_{0}, prev_imu_{0}, prev_sensors_{0};
  std::chrono::steady_clock::time_point last_report_time_;

  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr fixed_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr rotating_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<driftmodel_msg::msg::Sensors>::SharedPtr sensors_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::TimerBase::SharedPtr start_timer_;
  rclcpp::TimerBase::SharedPtr ready_timer_;
  bool recording_started_{false};

  // Set by the subscription callbacks, also before recording starts.
  struct FirstData
  {
    bool fixed{false};
    bool rotating{false};
    bool imu{false};
    bool sensors{false};
  };
  FirstData seen_;
  bool ready_written_{false};
  std::chrono::steady_clock::time_point ready_time_;
  const std::chrono::steady_clock::time_point node_start_{std::chrono::steady_clock::now()};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<DaggerDataCollectionNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("dagger_data_collection"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
