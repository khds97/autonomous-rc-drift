#ifndef PWM_HPP_
#define PWM_HPP_

#include <atomic>
#include <cstdint>
#include <functional>

class pwm
{
public:
  using TimestampProvider = std::function<int64_t()>;

  pwm();
  ~pwm();

  void setTimestampProvider(TimestampProvider provider);
  void getTirePWM(int pi, unsigned gpio, unsigned level, std::uint32_t tick);
  static void _pulseExTire(int pi, unsigned gpio, unsigned level, std::uint32_t tick, void * user);

  float getTire();
  void getTireData(float & value, int64_t & stamp_ns);

private:
  static std::atomic<float> pwm_tire;
  static std::atomic<int64_t> pwm_stamp_ns;
  TimestampProvider timestamp_provider_;
};

#endif
