# dagger_learning

This package coordinates DAgger data collection, builds aligned samples, trains a
two-camera multimodal policy, evaluates it on held-out data, and runs inference
from either a recorded sample or the live C++ sensor bridge.

## 1. Record a session

From a sourced ROS 2 Foxy laptop workspace:

```bash
ros2 run dagger_learning session_manager.py
```

Optional recording arguments:

```bash
ros2 run dagger_learning session_manager.py --output-dir ~/dagger_data --serial-port /dev/ACMSTM32
```

Press Ctrl+C to stop. The session manager waits for both recorder writers to
finish, then runs `dataset_builder.py`. The session is marked `completed`
only when recording and dataset generation both succeed.

Start the Raspberry Pi sensor nodes and power the STM32 board before starting
the session manager. Both recorders first wait for valid data and a shared
START marker; samples received before START are discarded.

## 2. Dataset generation and alignment

The builder uses laptop-side `receive_ns` as the common alignment clock and
uses each fixed-camera frame as one candidate sample. It independently selects
the nearest rotating-camera, IMU, vehicle-sensor, and STM32 expert record.
Records outside the configured tolerance are not used; raw files are retained.

Default nearest-record tolerances:

| Stream | Tolerance |
| --- | ---: |
| Rotating camera | 50 ms |
| IMU | 10 ms |
| Vehicle sensors | 20 ms |
| STM32 expert control | 15 ms |

The session manager runs the builder automatically. To rebuild a dataset:

```bash
ros2 run dagger_learning dataset_builder.py --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

## 3. Create train / validation / test splits

Use one or more completed session directories. With three or more sessions,
whole sessions are assigned to separate splits. With one or two sessions,
chronological splits use an embargo gap to reduce adjacent-frame leakage.
Only operator-driven samples (`mode_flag == 0`) are included as expert labels.

```bash
ros2 run dagger_learning dataset_split.py \
  --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

Repeat `--session-dir` for additional sessions. The default manifest is
written to the first session's `dataset/split.json`. For a single session,
the default embargo is 30 samples on each side of both split boundaries.

## 4. Train the policy

```bash
ros2 run dagger_learning train_policy.py \
  --split-manifest ~/dagger_data/session_YYYYMMDD_HHMMSS/dataset/split.json \
  --output-dir ~/dagger_data/models/drift_policy
```

Optional settings include `--epochs`, `--batch-size`, `--learning-rate`,
`--patience`, `--seed`, and `--exclude-tire-pwm`. The default model uses
both grayscale cameras, six IMU values, and seven vehicle values (including
gyro-corrected `tire_pwm`). Use `--exclude-tire-pwm` to ablate that direct
vehicle input; it does not remove steering information visible in the
steering-linked rotating camera.

Training writes `best_policy.pt`, `normalization.json`, and
`training_history.json`. The model predicts
`[steer_voltage, throttle_voltage]` in volts.

## 5. Evaluate on the held-out test split

```bash
ros2 run dagger_learning evaluate_policy.py \
  --split-manifest ~/dagger_data/session_YYYYMMDD_HHMMSS/dataset/split.json \
  --checkpoint ~/dagger_data/models/drift_policy/best_policy.pt \
  --output-dir ~/dagger_data/models/drift_policy/test
```

This writes `test_metrics.json` and `test_predictions.csv`. The test split
is not used for training or normalization.

## 6. Test a real checkpoint on one recorded sample

```bash
ros2 run dagger_learning policy_checkpoint_smoke_test.py \
  --checkpoint ~/dagger_data/models/drift_policy/best_policy.pt \
  --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS \
  --index 0
```

This verifies checkpoint loading, image decoding, normalization, and one
complete prediction using a real recorded sample.

## 7. Live ROS 2 inference

The laptop launches two processes:

1. `policy_input_bridge_node` (C++): subscribes to the two compressed camera
   topics, `/imu/data_raw`, and `/sensors`; timestamps arrivals with the
   laptop's monotonic clock; aligns the nearest samples around each fixed frame;
   decodes and downsizes both grayscale images to 160x120; and publishes one
   compact `driftmodel_msg/msg/PolicyInput` message.
2. `policy_inference_node.py` (Python): subscribes only to
   `/dagger/policy_input`, runs the PyTorch model, and publishes the predicted
   steering/throttle voltages.

Build the laptop workspace after adding the message and C++ bridge, then run:

```bash
ros2 launch dagger_learning policy_inference.launch.py \
  checkpoint:=/home/ubuntu/ros2_ws/dagger_data/models/drift_policy/best_policy.pt
```

The bridge uses the same receive-time matching tolerances as the dataset path:
rotating camera 50 ms, IMU 10 ms, vehicle sensors 20 ms. It waits up to 50 ms
for samples that arrive just after the fixed frame. Frames without all required
inputs or with invalid JPEG data are dropped. The bridge reports published and
dropped counts every five seconds.

Published topics:

| Topic | Type | Data |
| --- | --- | --- |
| `/dagger/policy_input` | `driftmodel_msg/msg/PolicyInput` | 160x120 grayscale images + IMU(6) + vehicle(7) |
| `/dagger/policy_action` | `std_msgs/Float32MultiArray` | `[steer_voltage, throttle_voltage]` |
| `/dagger/policy_status` | `std_msgs/String` | `ok` or inference error |

The Python inference process no longer subscribes directly to the four raw
sensor topics. Image reception, synchronization, JPEG decoding, and resizing
are handled by the C++ bridge. This reduces Python ROS callback work and DDS
message fan-in; it does not by itself prove real-time performance. End-to-end
latency and sustained output rate must still be measured on the laptop with the
Raspberry Pi publishers running.

**Safety boundary:** this node only publishes predictions. It does not open the
STM32 serial port, transmit commands, switch control modes, or actuate the car.
Do not connect its output to the actuator path until offline metrics, live
input synchronization, output range, manual override, and a separate
fail-safe control interface have been validated.

## 8. Development smoke tests

```bash
ros2 run dagger_learning dataset_split_smoke_test.py
ros2 run dagger_learning model_smoke_test.py
ros2 run dagger_learning torch_dataset_smoke_test.py --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

These tests do not require a live car. The checkpoint test additionally
requires a real trained checkpoint and a built session.

## Data schema

Each training sample contains:

- Fixed grayscale JPEG and steering-linked rotating grayscale JPEG.
- IMU: `[accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z]`.
- Vehicle: `[rpm, tire_pwm, fl_speed, fr_speed, rl_speed, rr_speed, current]`.
- Expert target: `[steer_voltage, throttle_voltage]`.

Images remain in the original `sensor_data/*/data.bin` files. The aligned
`dataset/samples.csv` table stores byte offsets and lengths, so image payloads
are not duplicated. Original sensor and expert recordings are retained.
