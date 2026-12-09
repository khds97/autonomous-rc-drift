cmake_minimum_required(VERSION 3.5)
project(dagger_data_collection)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(driftmodel_msg REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)

add_executable(dagger_data_collection_node
  src/dagger_data_collection_node.cpp
  src/async_writer.cpp
  src/session_writer.cpp
)
target_include_directories(dagger_data_collection_node PRIVATE include)
ament_target_dependencies(dagger_data_collection_node
  rclcpp sensor_msgs driftmodel_msg
)
target_link_libraries(dagger_data_collection_node Threads::Threads)

add_executable(policy_input_bridge_node
  src/policy_input_bridge_node.cpp
)
target_include_directories(policy_input_bridge_node PRIVATE include ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(policy_input_bridge_node
  rclcpp sensor_msgs driftmodel_msg
)
target_link_libraries(policy_input_bridge_node ${OpenCV_LIBS})

install(TARGETS
  dagger_data_collection_node
  policy_input_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

ament_package()
