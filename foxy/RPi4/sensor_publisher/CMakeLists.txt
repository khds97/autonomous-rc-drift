cmake_minimum_required(VERSION 3.5)
project(sensor_publisher)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(driftmodel_msg REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

# Dual USB camera publisher (V4L2 / image_transport).
add_executable(dual_camera_publisher
  src/dual_camera_publisher.cpp)

target_include_directories(dual_camera_publisher PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS})

ament_target_dependencies(dual_camera_publisher
  rclcpp
  sensor_msgs
  std_msgs
  image_transport
  cv_bridge)

target_link_libraries(dual_camera_publisher
  ${OpenCV_LIBRARIES}
  Threads::Threads)

# ISM330DHCX IMU publisher (I2C + libgpiod).
add_executable(imu_node
  src/imu_node.cpp)

target_include_directories(imu_node PRIVATE include)

ament_target_dependencies(imu_node
  rclcpp
  sensor_msgs)

target_link_libraries(imu_node
  gpiod
  Threads::Threads)

# Vehicle sensor publisher (ADS1115 + GPIO / pigpio).
# Keep the previous optional-build behavior when pigpiod_if2 is absent.
find_library(PIGPIOD_IF2 pigpiod_if2)

if(PIGPIOD_IF2)
  message(STATUS "pigpiod_if2 found. Building driftmodel_node.")
  add_executable(driftmodel_node
    src/driftmodel_node.cpp
    src/driver.cpp
    src/ADS1115.cpp
    src/pubSensorData.cpp
    src/pwm.cpp
    src/wheelSpeed.cpp)

  target_include_directories(driftmodel_node PRIVATE include)

  ament_target_dependencies(driftmodel_node
    rclcpp
    driftmodel_msg)

  target_link_libraries(driftmodel_node
    ${PIGPIOD_IF2}
    Threads::Threads)

  install(TARGETS driftmodel_node
    DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "pigpiod_if2 not found. Skipping driftmodel_node. Install libpigpiod-if-dev and rebuild.")
endif()

install(TARGETS
  dual_camera_publisher
  imu_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_export_include_directories(include)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME})

ament_package()
