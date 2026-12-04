#include <pigpiod_if2.h>

#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>
#include <utility>

#include "sensor_publisher/driver.hpp"

#define TIRE 21

driver::driver()
: m_pigpio_handle(-1)
{
}

driver::~driver()
{
  deinit();
}

void driver::setTimestampProvider(TimestampProvider provider)
{
  timestamp_provider_ = std::move(provider);
}

void driver::configure(const wheelSpeed::Config & cfg)
{
  wheel_cfg_ = cfg;
}

void driver::adcLoop()
{
  while (adc_running_) {
    float volts = 0.0f;

    if (adc0_->readVoltage(0, &volts)) {
      const int64_t stamp_ns =
        timestamp_provider_ ? timestamp_provider_() : 0;

      {
        std::lock_guard<std::mutex> lock(current_mutex_);
        last_current_.value = volts;
        last_current_.stamp_ns = stamp_ns;
      }
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
}

int driver::init()
{
  if (m_pigpio_handle >= 0) {
    return 0;
  }

  const int pi = pigpio_start(NULL, NULL);
  if (pi < 0) {
    std::cerr
      << "could not connect to pigpiod "
      << "(is `sudo pigpiod` running?)"
      << std::endl;
    return 1;
  }
  m_pigpio_handle = pi;

  pwm_ = std::make_shared<pwm>();
  pwm_->setTimestampProvider(timestamp_provider_);
  wheelSpeed_ = std::make_shared<wheelSpeed>(wheel_cfg_);
  adc0_ = std::make_shared<ADS1115>();

  const unsigned inputs[] = {
    pins::ENCODER_A, pins::ENCODER_B, pins::ENCODER_C,
    pins::HALL_FL, pins::HALL_FR, pins::HALL_RL, pins::HALL_RR,
    TIRE
  };
  for (unsigned gpio : inputs) {
    set_mode(m_pigpio_handle, gpio, PI_INPUT);
  }

  const unsigned pulled_up[] = {
    pins::ENCODER_A, pins::ENCODER_B, pins::ENCODER_C,
    pins::HALL_FL, pins::HALL_FR, pins::HALL_RL, pins::HALL_RR
  };
  for (unsigned gpio : pulled_up) {
    set_pull_up_down(m_pigpio_handle, gpio, PI_PUD_UP);
  }

  wheelSpeed_->setInitialLevels(
    gpio_read(m_pigpio_handle, pins::ENCODER_A),
    gpio_read(m_pigpio_handle, pins::ENCODER_B),
    gpio_read(m_pigpio_handle, pins::ENCODER_C));

  struct Binding
  {
    unsigned gpio;
    unsigned edge;
    CBFuncEx_t func;
    void * user;
  };
  const Binding bindings[] = {
    {pins::ENCODER_A, EITHER_EDGE, wheelSpeed::_pulseEx, wheelSpeed_.get()},
    {pins::ENCODER_B, EITHER_EDGE, wheelSpeed::_pulseEx, wheelSpeed_.get()},
    {pins::ENCODER_C, EITHER_EDGE, wheelSpeed::_pulseEx, wheelSpeed_.get()},
    {pins::HALL_FL, FALLING_EDGE, wheelSpeed::_hallEx, wheelSpeed_.get()},
    {pins::HALL_FR, FALLING_EDGE, wheelSpeed::_hallEx, wheelSpeed_.get()},
    {pins::HALL_RL, FALLING_EDGE, wheelSpeed::_hallEx, wheelSpeed_.get()},
    {pins::HALL_RR, FALLING_EDGE, wheelSpeed::_hallEx, wheelSpeed_.get()},
    {TIRE, EITHER_EDGE, pwm::_pulseExTire, pwm_.get()}
  };

  for (const Binding & b : bindings) {
    const int id = callback_ex(
      m_pigpio_handle, b.gpio, b.edge, b.func, b.user);
    if (id < 0) {
      std::cerr
        << "could not register the callback of GPIO "
        << b.gpio << std::endl;
      deinit();
      return 1;
    }
    callback_ids_.push_back(id);
  }

  adc_running_ = true;
  adc_thread_ = std::thread(&driver::adcLoop, this);
  return 0;
}

driver::data driver::sample()
{
  data d;

  const int64_t ros_before =
    timestamp_provider_ ? timestamp_provider_() : 0;
  const uint32_t now_tick = get_current_tick(m_pigpio_handle);
  const int64_t ros_after =
    timestamp_provider_ ? timestamp_provider_() : 0;

  if (ros_before > 0 && ros_after >= ros_before) {
    d.speed_sample_ros_ns =
      ros_before + (ros_after - ros_before) / 2;
  }

  wheelSpeed_->calcRpm(now_tick);
  d.rpm = wheelSpeed_->getPos();
  d.fl_speed = wheelSpeed_->getWheel(wheelSpeed::FL);
  d.fr_speed = wheelSpeed_->getWheel(wheelSpeed::FR);
  d.rl_speed = wheelSpeed_->getWheel(wheelSpeed::RL);
  d.rr_speed = wheelSpeed_->getWheel(wheelSpeed::RR);

  d.speed_timing = wheelSpeed_->getTimingDiagnostics(
    now_tick,
    static_cast<uint32_t>(wheel_cfg_.rpm_timeout_s * 1e6));

  {
    std::lock_guard<std::mutex> lock(current_mutex_);
    d.current = last_current_.value;
    d.current_stamp_ns = last_current_.stamp_ns;
  }

  pwm_->getTireData(d.tire_pwm, d.tire_pwm_stamp_ns);
  return d;
}

int driver::deinit()
{
  if (m_pigpio_handle < 0) {
    return 0;
  }

  adc_running_ = false;
  if (adc_thread_.joinable()) {
    adc_thread_.join();
  }

  for (int id : callback_ids_) {
    callback_cancel(id);
  }
  callback_ids_.clear();

  std::cout << "shutting down RPi" << std::endl;
  pigpio_stop(m_pigpio_handle);
  m_pigpio_handle = -1;
  return 0;
}
