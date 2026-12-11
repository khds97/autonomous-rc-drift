cmake_minimum_required(VERSION 3.5)
project(dagger_learning)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/session_manager.py
  src/dagger_iteration.py
  src/hg_dagger_smoke_test.py
  src/dataset_builder.py
  src/dataset_loader.py
  src/dataset_validator.py
  src/tire_pwm_ablation.py
  src/torch_dataset.py
  src/torch_dataset_smoke_test.py
  src/dataset_split.py
  src/policy_model.py
  src/train_policy.py
  src/evaluate_policy.py
  src/policy_inference.py
  src/policy_inference_node.py
  src/policy_checkpoint_smoke_test.py
  src/model_smoke_test.py
  src/dataset_split_smoke_test.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
