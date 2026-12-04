#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <utility>

#include "sensor_publisher/pubSensorData.hpp"

pubSensorData::pubSensorData(std::shared_ptr<driver> driver)
: rclcpp::Node("driftmodel_node"), driver_(std::move(driver))
{
  this->declare_parameter("publish_rate_hz", 60.0);
  this->declare_parameter("speed_window_s", 0.1);
  this->declare_parameter("motor_counts_per_rev", 6.0);
  this->declare_parameter("magnets_per_wheel", 8.0);
  this->declare_parameter("rpm_timeout_s", 0.5);

  const double rate_hz = this->get_parameter("publish_rate_hz").as_double();
  if (rate_hz <= 0.0) {
    throw std::invalid_argument("publish_rate_hz must be positive");
  }

  wheelSpeed::Config cfg;
  cfg.window_s = this->get_parameter("speed_window_s").as_double();
  cfg.motor_counts_per_rev = this->get_parameter("motor_counts_per_rev").as_double();
  cfg.magnets_per_wheel = this->get_parameter("magnets_per_wheel").as_double();
  cfg.rpm_timeout_s = this->get_parameter("rpm_timeout_s").as_double();

  if (cfg.window_s <= 0.0 || cfg.motor_counts_per_rev <= 0.0 ||
      cfg.magnets_per_wheel <= 0.0 || cfg.rpm_timeout_s <= 0.0) {
    throw std::invalid_argument("speed configuration parameters must be positive");
  }

  sensors_pub_ = this->create_publisher<driftmodel_msg::msg::Sensors>("sensors", 10);

  driver_->setTimestampProvider([this]() -> int64_t {
    return this->now().nanoseconds();
  });
  driver_->configure(cfg);

  if (driver_->init() != 0) {
    RCLCPP_FATAL(this->get_logger(), "driver initialization failed");
    throw std::runtime_error("driver initialization failed");
  }

  const auto period =
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz));
  timer_ = this->create_wall_timer(
    period, std::bind(&pubSensorData::getAllData, this));

  RCLCPP_INFO(this->get_logger(), "successfully initialized");
  RCLCPP_INFO(this->get_logger(), "Publish rate: %.1f Hz", rate_hz);
  RCLCPP_INFO(this->get_logger(), "Motor speed window: %.3f s", cfg.window_s);
}

pubSensorData::~pubSensorData()
{
  deinitialize_driver();
}

void pubSensorData::getAllData()
{
  const rclcpp::Time stamp = this->now();
  const driver::data sensorData = driver_->sample();
  const int64_t now_ns = this->now().nanoseconds();

  if (sensorData.current_stamp_ns > 0) {
    const double adc_age_ms = (now_ns - sensorData.current_stamp_ns) / 1e6;
    const double adc_header_diff_ms =
      (sensorData.current_stamp_ns - stamp.nanoseconds()) / 1e6;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "ADC age: %.3f ms | ADC-Header difference: %.3f ms",
      adc_age_ms, adc_header_diff_ms);
  }

  if (sensorData.tire_pwm_stamp_ns > 0) {
    const double pwm_age_ms = (now_ns - sensorData.tire_pwm_stamp_ns) / 1e6;
    const double pwm_header_diff_ms =
      (sensorData.tire_pwm_stamp_ns - stamp.nanoseconds()) / 1e6;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "PWM age: %.3f ms | PWM-Header difference: %.3f ms",
      pwm_age_ms, pwm_header_diff_ms);
  }

  if (sensorData.speed_sample_ros_ns > 0) {
    const double sample_to_header_ms =
      (sensorData.speed_sample_ros_ns - stamp.nanoseconds()) / 1e6;
    const auto & motor_timing = sensorData.speed_timing.motor;

    if (motor_timing.valid) {
      const double window_ms = motor_timing.duration_s * 1000.0;
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Motor RPM timing: window=%.3f ms | start-Header=%.3f ms | "
        "end-Header=%.3f ms | count_delta=%lld",
        window_ms, sample_to_header_ms - window_ms, sample_to_header_ms,
        static_cast<long long>(motor_timing.delta_count));
    }

    const auto & wheels = sensorData.speed_timing.wheels;
    const auto age_ms = [](const PulsePeriod::Timing & t) -> double {
      return t.has_pulse ? static_cast<double>(t.age_us) / 1000.0 : -1.0;
    };
    const auto period_ms = [](const PulsePeriod::Timing & t) -> double {
      return t.has_period ? static_cast<double>(t.period_us) / 1000.0 : -1.0;
    };
    const auto last_header_ms = [&](const PulsePeriod::Timing & t) -> double {
      return t.has_pulse ? sample_to_header_ms - age_ms(t) : -1.0;
    };

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Wheel timing [age/period/last-Header ms] "
      "FL %.3f/%.3f/%.3f (timeout=%d) | "
      "FR %.3f/%.3f/%.3f (timeout=%d) | "
      "RL %.3f/%.3f/%.3f (timeout=%d) | "
      "RR %.3f/%.3f/%.3f (timeout=%d)",
      age_ms(wheels[wheelSpeed::FL]), period_ms(wheels[wheelSpeed::FL]),
      last_header_ms(wheels[wheelSpeed::FL]), wheels[wheelSpeed::FL].timed_out,
      age_ms(wheels[wheelSpeed::FR]), period_ms(wheels[wheelSpeed::FR]),
      last_header_ms(wheels[wheelSpeed::FR]), wheels[wheelSpeed::FR].timed_out,
      age_ms(wheels[wheelSpeed::RL]), period_ms(wheels[wheelSpeed::RL]),
      last_header_ms(wheels[wheelSpeed::RL]), wheels[wheelSpeed::RL].timed_out,
      age_ms(wheels[wheelSpeed::RR]), period_ms(wheels[wheelSpeed::RR]),
      last_header_ms(wheels[wheelSpeed::RR]), wheels[wheelSpeed::RR].timed_out);
  }

  driftmodel_msg::msg::Sensors message;
  message.header.stamp = stamp;
  message.header.frame_id = "base_link";
  message.rpm = sensorData.rpm;
  message.tire_pwm = static_cast<int32_t>(sensorData.tire_pwm);
  message.fl_speed = sensorData.fl_speed;
  message.fr_speed = sensorData.fr_speed;
  message.rl_speed = sensorData.rl_speed;
  message.rr_speed = sensorData.rr_speed;
  message.current = sensorData.current;
  sensors_pub_->publish(message);
}

void pubSensorData::deinitialize_driver()
{
  if (driver_) {
    driver_->deinit();
    RCLCPP_INFO(this->get_logger(), "driver successfully deinitialized");
  }
}
