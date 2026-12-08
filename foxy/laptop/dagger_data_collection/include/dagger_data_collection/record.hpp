#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include "sensor_msgs/msg/compressed_image.hpp"

namespace dagger_data_collection
{

struct RecordTimestamp
{
  int64_t stamp_ns{0};
  int64_t receive_ns{0};
};

struct CameraRecord
{
  RecordTimestamp timestamp;
  sensor_msgs::msg::CompressedImage::ConstSharedPtr message;
};

struct ImuRecord
{
  RecordTimestamp timestamp;
  std::array<double, 3> linear_acceleration{};
  std::array<double, 3> angular_velocity{};
};

struct SensorsRecord
{
  RecordTimestamp timestamp;
  float rpm{0.0F};
  int32_t tire_pwm{0};
  float fl_speed{0.0F};
  float fr_speed{0.0F};
  float rl_speed{0.0F};
  float rr_speed{0.0F};
  float current{0.0F};
};

}  // namespace dagger_data_collection
