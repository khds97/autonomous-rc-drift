cmake_minimum_required(VERSION 3.5)
project(driftmodel)

find_package(ament_cmake REQUIRED)

# Offline model training only. Runtime data collection is handled by
# dagger_data_collection and rc_interface.
install(PROGRAMS
  src/train_agent.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES
  src/model.py
  src/preprocess.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES demo.rviz DESTINATION share/${PROJECT_NAME})

ament_package()
