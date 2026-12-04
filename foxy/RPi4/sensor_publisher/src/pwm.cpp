#include "sensor_publisher/pwm.hpp"

#include <utility>

std::atomic<float> pwm::pwm_tire{0.0f};
std::atomic<int64_t> pwm::pwm_stamp_ns{0};

pwm::pwm() {}

pwm::~pwm() {}

void pwm::setTimestampProvider(TimestampProvider provider)
{
  timestamp_provider_ = std::move(provider);
}

float pwm::getTire()
{
  return pwm_tire.load(std::memory_order_relaxed);
}

void pwm::getTireData(float & value, int64_t & stamp_ns)
{
  value = pwm_tire.load(std::memory_order_relaxed);
  stamp_ns = pwm_stamp_ns.load(std::memory_order_relaxed);
}

void pwm::getTirePWM(int, unsigned, unsigned level, std::uint32_t tick)
{
  static std::uint32_t start_tick = 0;

  if (level == 1) {
    start_tick = tick;
  } else if (level == 0) {
    pwm_tire.store(
      static_cast<float>(tick - start_tick),
      std::memory_order_relaxed);
    const int64_t stamp =
      timestamp_provider_ ? timestamp_provider_() : 0;
    pwm_stamp_ns.store(stamp, std::memory_order_relaxed);
  }
}

void pwm::_pulseExTire(int pi, unsigned gpio, unsigned level, std::uint32_t tick, void * user)
{
  static_cast<pwm *>(user)->getTirePWM(pi, gpio, level, tick);
}
