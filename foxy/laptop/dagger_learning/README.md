# dagger_learning

This package coordinates DAgger data collection, builds aligned samples, trains a
two-camera multimodal policy, evaluates it on held-out data, and runs inference
from either a recorded sample or the unified C++ sensor input node.

## 1. Unified live input and recording

One C++ node subscribes to the four raw sensor topics exactly once. It can
write the asynchronous sensor recording, prepare synchronized policy inputs,
or do both. The Python process is limited to PyTorch inference. Select the
mode through one launch file:

```bash
# Record sensor + STM32 expert data, then build the dataset on shutdown.
ros2 launch dagger_learning dagger.launch.py mode:=record \
  output_dir:=~/ros2_ws/dagger_data serial_port:=/dev/ACMSTM32

# Live policy inference only (requires a trained checkpoint).
ros2 launch dagger_learning dagger.launch.py mode:=infer \
  checkpoint:=~/ros2_ws/dagger_data/models/drift_policy/best_policy.pt

# Record + live inference from the same C++ sensor subscriptions.
ros2 launch dagger_learning dagger.launch.py mode:=both \
  checkpoint:=~/ros2_ws/dagger_data/models/drift_policy/best_policy.pt
```

For `record` and `both`, the launch starts `session_manager.py`, which
coordinates the C++ sensor writer and STM32 expert recorder with a shared
START marker. Ctrl+C stops both recorders, drains the asynchronous queues,
and builds the dataset. For `infer`, the launch starts the same C++ sensor
node without a writer or session manager. In `both`, the C++ node performs
recording and policy-input preparation from the same callbacks; it does not
subscribe to the raw topics twice.

The launch stops with an error message if `mode` is not `record`, `infer` or
`both`, or if `checkpoint` is missing for `infer` and `both`. The session manager
is given up to 300 s to shut down, because it has to drain the recorders and
build the dataset after Ctrl+C.

### Start synchronization

Recording starts only when both recorders are ready. The C++ node writes
`sensor_data/READY` once every sensor topic has delivered a message, and the
STM32 recorder writes its own `READY` after the first valid line. Then
`session_manager.py` writes a shared `START` file, stores `recording_start_ns`
in `metadata.yaml`, and each recorder discards anything older. If a recorder
does not become ready within `ready_timeout` (default 30 s), the session fails
and the message names the recorder that did not report. After a session,
`stats.yaml` lists `max_gap_ms` per stream; a large value means messages were
lost between the Raspberry Pi and the laptop.

Start the Raspberry Pi sensor publishers before launching. Power the STM32
board for `record` and `both`. The `checkpoint` argument is required for
`infer` and `both`. Predictions are published for observation only and are
not sent to the STM32 actuator interface.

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

A checkpoint stores the model architecture version. A checkpoint trained with
an older layout is rejected with a message asking for a new training run.

PyTorch is not installed by the ROS dependencies; install it with pip on the
laptop. The image encoder keeps a coarse 3x4 spatial grid of its last feature
map, so the model can tell where things are in the frame.

### Check `tire_pwm` before choosing the input

`tire_pwm` is the gyro-corrected steering PWM and moves with the operator's
steering, so it can leak the label. `tire_pwm_ablation.py` measures this on
operator rows of a built session (lag correlation and a blocked
cross-validation with and without the column):

```bash
ros2 run dagger_learning tire_pwm_ablation.py \
  --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

It needs at least 300 operator rows and is only meaningful on a session where
the car actually moved. Then compare two full trainings, with and without
`--exclude-tire-pwm`, on the same split.

## 5. Evaluate on the held-out test split

```bash
ros2 run dagger_learning evaluate_policy.py \
  --split-manifest ~/dagger_data/session_YYYYMMDD_HHMMSS/dataset/split.json \
  --checkpoint ~/dagger_data/models/drift_policy/best_policy.pt \
  --output-dir ~/dagger_data/models/drift_policy/test
```

This writes `test_metrics.json` and `test_predictions.csv`. The test split
is not used for training or normalization.

Each output also reports a baseline that always predicts the training mean
(`baseline_rmse`, `baseline_mae`) and `rmse_ratio_to_baseline`. A ratio near
or above 1.0 means the model is no better than the baseline. This matters
because most recorded rows can be the neutral stick position.

## 6. Test a real checkpoint on one recorded sample

```bash
ros2 run dagger_learning policy_checkpoint_smoke_test.py \
  --checkpoint ~/dagger_data/models/drift_policy/best_policy.pt \
  --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS \
  --index 0
```

This verifies checkpoint loading, image decoding, normalization, and one
complete prediction using a real recorded sample. The test fails (status
`FAIL`, exit code 1) if the prediction is outside the DAC range of 0-3.3 V.
`within_training_range` is informational.

## 7. Live policy input and inference

The unified `dagger_data_collection_node` is the only process that subscribes
to the raw camera, IMU, and vehicle topics. When inference is enabled, it
synchronizes around each fixed-camera frame using laptop receive-time,
queues matched frames for a dedicated C++ worker thread to decode both
grayscale JPEG images and resize them to 160x120, then publishes `driftmodel_msg/msg/PolicyInput` on `/dagger/policy_input`.
The Python `policy_inference_node.py` subscribes only to that compact message
and publishes predictions.

The same C++ callbacks enqueue raw sensor records to the asynchronous writer
when recording is enabled. This is the key difference from the former
two-process design: `mode:=both` does not create a second set of DDS
subscriptions to the raw sensor topics.

| Topic | Type | Data |
| --- | --- | --- |
| `/dagger/policy_input` | `driftmodel_msg/msg/PolicyInput` | 160x120 grayscale images + IMU(6) + vehicle(7) |
| `/dagger/policy_action` | `std_msgs/Float32MultiArray` | `[steer_voltage, throttle_voltage]` |
| `/dagger/policy_status` | `std_msgs/String` | `ok`, `ok_outside_training_range`, `out_of_range: ...` or an inference error |

Synchronization tolerances are rotating camera 50 ms, IMU 10 ms, and vehicle
sensors 20 ms. A fixed-camera frame is released as soon as the nearest sample
of every stream is known, which is the same choice `dataset_builder.py` makes
offline. The nearest sample is known once a sample at or after the frame has
arrived, or once the stream's tolerance has passed. The wait is therefore
bounded by the next sample of each stream (about one camera period at most)
and never exceeds 50 ms. Frames without all required inputs or with invalid
JPEG data are dropped. These receive-time tolerances are not a claim of sensor-header-time
synchronization; end-to-end timing and sustained output rate still require
measurement on the laptop.

A prediction outside the DAC range (0-3.3 V) cannot be output. In that case the
node reports `out_of_range` on the status topic and does not publish the
action. `ok_outside_training_range` means the value is more than 10% beyond
the label range seen in training, so the model is extrapolating.

**Safety boundary:** this node only publishes predictions. It does not open
the STM32 serial port, transmit commands, switch control modes, or actuate the
car. Keep policy output disconnected from the actuator path until offline
metrics, live input synchronization, output range, manual override, and a
separate fail-safe control interface have been validated.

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
