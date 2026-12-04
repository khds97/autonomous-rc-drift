cmake_minimum_required(VERSION 3.5)
project(rc_interface)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/interface_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Reuse the existing STM32 serial protocol implementation and voltage helpers.
install(FILES
  src/expert_recorder.py
  ../driftmodel/src/usb_receiver.py
  ../driftmodel/src/utils.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
