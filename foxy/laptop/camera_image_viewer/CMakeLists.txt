cmake_minimum_required(VERSION 3.5)
project(camera_image_viewer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

add_executable(compressed_camera_decoder
  src/compressed_camera_decoder.cpp
)

target_include_directories(compressed_camera_decoder PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(compressed_camera_decoder
  rclcpp
  sensor_msgs
)

target_link_libraries(compressed_camera_decoder
  ${OpenCV_LIBS}
)

install(TARGETS compressed_camera_decoder
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
