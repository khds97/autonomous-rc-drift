#ifndef DRIVER_HPP_
#define DRIVER_HPP_

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "sensor_publisher/ADS1115.h"
#include "sensor_publisher/pwm.hpp"
#include "sensor_publisher/wheelSpeed.hpp"

class driver
{
public:
  driver();
  ~driver();

  using TimestampProvider = std::function<int64_t()>;

  struct data
  {
    float current = 0.0f;
    float rpm = 0.0f;
    float fl_speed = 0.0f;
    float fr_speed = 0.0f;
    float rl_speed = 0.0f;
    float rr_speed = 0.0f;
    float tire_pwm = 0.0f;
    int64_t current_stamp_ns = 0;
    int64_t tire_pwm_stamp_ns = 0;
    wheelSpeed::TimingDiagnostics speed_timing;
    int64_t speed_sample_ros_ns = 0;
  };

  void setTimestampProvider(TimestampProvider provider);
  void configure(const wheelSpeed::Config & cfg);
  int init();
  data sample();
  int deinit();

private:
  struct TimedValue
  {
    float value = 0.0f;
    int64_t stamp_ns = 0;
  };

  int m_pigpio_handle;
  wheelSpeed::Config wheel_cfg_;
  std::shared_ptr<pwm> pwm_;
  std::shared_ptr<wheelSpeed> wheelSpeed_;
  std::shared_ptr<ADS1115> adc0_;
  std::vector<int> callback_ids_;
  TimestampProvider timestamp_provider_;

  void adcLoop();
  std::thread adc_thread_;
  std::atomic<bool> adc_running_{false};
  std::mutex current_mutex_;
  TimedValue last_current_;
};

#endif
