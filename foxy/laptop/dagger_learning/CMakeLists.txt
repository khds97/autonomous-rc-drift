cmake_minimum_required(VERSION 3.5)
project(dagger_learning)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/session_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
