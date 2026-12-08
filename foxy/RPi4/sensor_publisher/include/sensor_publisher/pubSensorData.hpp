#ifndef PUBSENSORDATA_HPP_
#define PUBSENSORDATA_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "driftmodel_msg/msg/sensors.hpp"
#include "sensor_publisher/driver.hpp"

class pubSensorData : public rclcpp::Node
{
public:
  explicit pubSensorData(std::shared_ptr<driver> driver);
  ~pubSensorData();

  void getAllData();
  void deinitialize_driver();

private:
  std::shared_ptr<driver> driver_;
  rclcpp::Publisher<driftmodel_msg::msg::Sensors>::SharedPtr sensors_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif
