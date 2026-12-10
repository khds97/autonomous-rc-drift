#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "driftmodel_msg/msg/policy_input.hpp"

#include "dagger_data_collection/async_writer.hpp"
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
// Longest time a frame can wait for its partners: the largest stream tolerance.
constexpr int64_t kMaxSyncWaitNs = kRotatingToleranceNs;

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

class DaggerDataCollectionNode : public rclcpp::Node
{
private:
  struct InferenceJob
  {
    sensor_msgs::msg::CompressedImage::ConstSharedPtr fixed;
    sensor_msgs::msg::CompressedImage::ConstSharedPtr rotating;
    std::array<float, 6> imu{};
    std::array<float, 7> vehicle{};
  };

public:
  DaggerDataCollectionNode()
  : Node("dagger_data_collection"),
    last_report_time_(std::chrono::steady_clock::now())
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "dagger_data/session_test");
    session_id_ = declare_parameter<std::string>("session_id", "session_test");
    start_time_ns_ = declare_parameter<int64_t>("start_time_ns", 0);
    record_enabled_ = declare_parameter<bool>("enable_recording", true);
    inference_enabled_ = declare_parameter<bool>("enable_inference", false);
    if (!record_enabled_ && !inference_enabled_) {
      throw std::runtime_error("At least one of enable_recording or enable_inference must be true");
    }

    if (record_enabled_) {
      writer_ = std::make_unique<dagger_data_collection::AsyncWriter>(session_dir_);
      if (!writer_->good()) {
        throw std::runtime_error("Failed to initialize data writer: " + writer_->error());
      }
    }

    rclcpp::SensorDataQoS qos;
    qos.keep_last(10);

    fixed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      "/camera/fixed/image_raw/compressed", qos,
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
        seen_.fixed = true;
        const auto steady_ns = steadyNowNs();
        if (inference_enabled_) {
          if (fixed_pending_.size() >= 8) {
            fixed_pending_.pop_front();
            ++dropped_fixed_;
          }
          fixed_pending_.push_back({steady_ns, msg});
        }
        if (!record_enabled_ || !recording_started_) return;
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
        const auto steady_ns = steadyNowNs();
        if (inference_enabled_) {
          appendBounded(rotating_buffer_, TimedValue<sensor_msgs::msg::CompressedImage::ConstSharedPtr>{
            steady_ns, msg}, 32);
        }
        if (!record_enabled_ || !recording_started_) return;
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
        const auto steady_ns = steadyNowNs();
        if (inference_enabled_) {
          std::array<float, 6> values{{
            static_cast<float>(msg->linear_acceleration.x),
            static_cast<float>(msg->linear_acceleration.y),
            static_cast<float>(msg->linear_acceleration.z),
            static_cast<float>(msg->angular_velocity.x),
            static_cast<float>(msg->angular_velocity.y),
            static_cast<float>(msg->angular_velocity.z)}};
          appendBounded(imu_buffer_, TimedValue<std::array<float, 6>>{steady_ns, values}, 256);
        }
        if (!record_enabled_ || !recording_started_) return;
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
        const auto steady_ns = steadyNowNs();
        if (inference_enabled_) {
          std::array<float, 7> values{{
            msg->rpm, static_cast<float>(msg->tire_pwm), msg->fl_speed,
            msg->fr_speed, msg->rl_speed, msg->rr_speed, msg->current}};
          appendBounded(sensors_buffer_, TimedValue<std::array<float, 7>>{steady_ns, values}, 64);
        }
        if (!record_enabled_ || !recording_started_) return;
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

    if (record_enabled_) {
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

    if (inference_enabled_) {
      input_pub_ = create_publisher<driftmodel_msg::msg::PolicyInput>(
        "/dagger/policy_input", rclcpp::QoS(1));
      process_timer_ = create_wall_timer(
        std::chrono::milliseconds(2),
        std::bind(&DaggerDataCollectionNode::processPending, this));
      inference_worker_ = std::thread(&DaggerDataCollectionNode::inferenceWorker, this);
      RCLCPP_INFO(get_logger(),
        "Live policy input enabled; publishing 160x120 grayscale inputs on /dagger/policy_input");
    }
  }

  ~DaggerDataCollectionNode() override
  {
    {
      std::lock_guard<std::mutex> lock(inference_mutex_);
      inference_stopping_ = true;
    }
    inference_condition_.notify_all();
    if (inference_worker_.joinable()) inference_worker_.join();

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

  template<typename T>
  static void appendBounded(
    std::deque<TimedValue<T>> & buffer, TimedValue<T> value, std::size_t capacity)
  {
    if (buffer.size() >= capacity) buffer.pop_front();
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

  // True when the nearest sample for this anchor can no longer change.
  template<typename T>
  static bool decided(
    const std::deque<TimedValue<T>> & buffer, int64_t anchor_ns, int64_t tolerance_ns,
    int64_t now_ns)
  {
    if (!buffer.empty() && buffer.back().receive_ns >= anchor_ns) return true;
    return now_ns - anchor_ns >= tolerance_ns;
  }

  static bool decodeAndResize(
    const sensor_msgs::msg::CompressedImage & message,
    std::array<uint8_t, kImageBytes> & output)
  {
    if (message.data.empty()) return false;
    cv::Mat encoded(
      1, static_cast<int>(message.data.size()), CV_8UC1,
      const_cast<uint8_t *>(message.data.data()));
    cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
    if (decoded.empty()) return false;
    cv::Mat resized;
    cv::resize(decoded, resized, cv::Size(kImageWidth, kImageHeight),
      0.0, 0.0, cv::INTER_AREA);
    if (!resized.isContinuous()) resized = resized.clone();
    std::copy(resized.data, resized.data + kImageBytes, output.begin());
    return true;
  }

  void processPending()
  {
    const int64_t now_ns = steadyNowNs();
    while (!fixed_pending_.empty()) {
      const auto fixed = fixed_pending_.front();
      // A frame is released as soon as the nearest sample of every stream is known,
      // which is the same choice dataset_builder.py makes offline. The nearest one is
      // known once a sample at or after the frame has arrived, or once the stream's
      // tolerance has passed (a later sample could not be close enough any more).
      if (!decided(rotating_buffer_, fixed.receive_ns, kRotatingToleranceNs, now_ns) ||
        !decided(imu_buffer_, fixed.receive_ns, kImuToleranceNs, now_ns) ||
        !decided(sensors_buffer_, fixed.receive_ns, kSensorsToleranceNs, now_ns))
      {
        break;
      }
      fixed_pending_.pop_front();

      const auto * rotating = nearest(rotating_buffer_, fixed.receive_ns, kRotatingToleranceNs);
      const auto * imu = nearest(imu_buffer_, fixed.receive_ns, kImuToleranceNs);
      const auto * sensors = nearest(sensors_buffer_, fixed.receive_ns, kSensorsToleranceNs);
      if (rotating == nullptr || imu == nullptr || sensors == nullptr) {
        ++dropped_unsynchronized_;
        continue;
      }

      InferenceJob job;
      job.fixed = fixed.value;
      job.rotating = rotating->value;
      job.imu = imu->value;
      job.vehicle = sensors->value;
      {
        std::lock_guard<std::mutex> lock(inference_mutex_);
        if (inference_jobs_.size() >= 4) {
          inference_jobs_.pop_front();
          ++dropped_inference_queue_;
        }
        inference_jobs_.push_back(std::move(job));
      }
      inference_condition_.notify_one();
    }

    const int64_t oldest_needed = fixed_pending_.empty() ?
      now_ns - kMaxSyncWaitNs - kRotatingToleranceNs :
      fixed_pending_.front().receive_ns - kRotatingToleranceNs;
    pruneOld(rotating_buffer_, oldest_needed);
    pruneOld(imu_buffer_, oldest_needed);
    pruneOld(sensors_buffer_, oldest_needed);

    if (now_ns - last_inference_report_ns_ >= 5000000000LL) {
      RCLCPP_INFO(get_logger(),
        "policy input published=%lu dropped_unsynced=%lu dropped_decode=%lu "
        "dropped_fixed_queue=%lu dropped_inference_queue=%lu",
        static_cast<unsigned long>(published_.load()),
        static_cast<unsigned long>(dropped_unsynchronized_),
        static_cast<unsigned long>(dropped_decode_.load()),
        static_cast<unsigned long>(dropped_fixed_),
        static_cast<unsigned long>(dropped_inference_queue_.load()));
      last_inference_report_ns_ = now_ns;
    }
  }

  template<typename T>
  static void pruneOld(std::deque<TimedValue<T>> & buffer, int64_t cutoff_ns)
  {
    while (!buffer.empty() && buffer.front().receive_ns < cutoff_ns) buffer.pop_front();
  }

  void inferenceWorker()
  {
    while (true) {
      InferenceJob job;
      {
        std::unique_lock<std::mutex> lock(inference_mutex_);
        inference_condition_.wait(lock, [this]() {
          return inference_stopping_ || !inference_jobs_.empty();
        });
        if (inference_stopping_ && inference_jobs_.empty()) return;
        job = std::move(inference_jobs_.front());
        inference_jobs_.pop_front();
      }

      // An exception must not leave this thread: it would end the whole process
      // and, in record+infer mode, the recording with it.
      try {
        driftmodel_msg::msg::PolicyInput output;
        output.header = job.fixed->header;
        output.imu = job.imu;
        output.vehicle = job.vehicle;
        if (!decodeAndResize(*job.fixed, output.fixed_image) ||
          !decodeAndResize(*job.rotating, output.rotating_image))
        {
          ++dropped_decode_;
          continue;
        }

        input_pub_->publish(std::move(output));
        ++published_;
      } catch (const std::exception & e) {
        ++dropped_decode_;
        // Log the first failure and then every 100th, so a repeating fault stays readable.
        if (worker_errors_++ % 100 == 0) {
          RCLCPP_ERROR(get_logger(), "Policy input preparation failed: %s", e.what());
        }
      }
    }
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
  bool record_enabled_{true};
  bool inference_enabled_{false};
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
  rclcpp::Publisher<driftmodel_msg::msg::PolicyInput>::SharedPtr input_pub_;
  rclcpp::TimerBase::SharedPtr process_timer_;
  bool recording_started_{false};

  std::deque<TimedValue<sensor_msgs::msg::CompressedImage::ConstSharedPtr>> fixed_pending_;
  std::deque<TimedValue<sensor_msgs::msg::CompressedImage::ConstSharedPtr>> rotating_buffer_;
  std::deque<TimedValue<std::array<float, 6>>> imu_buffer_;
  std::deque<TimedValue<std::array<float, 7>>> sensors_buffer_;
  std::deque<InferenceJob> inference_jobs_;
  std::mutex inference_mutex_;
  std::condition_variable inference_condition_;
  std::thread inference_worker_;
  bool inference_stopping_{false};
  std::atomic<uint64_t> published_{0};
  uint64_t dropped_unsynchronized_{0};
  std::atomic<uint64_t> dropped_decode_{0};
  uint64_t worker_errors_{0};  // only touched by the inference worker thread
  uint64_t dropped_fixed_{0};
  std::atomic<uint64_t> dropped_inference_queue_{0};
  int64_t last_inference_report_ns_{steadyNowNs()};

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
