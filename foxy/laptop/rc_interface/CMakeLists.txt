cmake_minimum_required(VERSION 3.5)
project(rc_interface)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/interface_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install the self-contained STM32 serial protocol implementation.
install(FILES
  src/expert_recorder.py
  src/usb_receiver.py
  src/policy_command.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/policy_command_smoke_test.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
