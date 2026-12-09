cmake_minimum_required(VERSION 3.5)
project(dagger_learning)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/session_manager.py
  src/dataset_builder.py
  src/dataset_loader.py
  src/dataset_validator.py
  src/tire_pwm_ablation.py
  src/torch_dataset.py
  src/torch_dataset_smoke_test.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
