# dagger_learning

This package coordinates one DAgger recording session and builds the aligned
training table after both asynchronous recorders have shut down cleanly.

## Run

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

## Start synchronization

Both recorders are started first, but neither stores anything until the session
manager allows it:

1. Each recorder writes a `READY` marker (`sensor_data/READY`, `expert_data/READY`)
   once it is receiving data. The sensor recorder needs one message on each of
   its four topics, the expert recorder one valid STM32 line.
2. When both markers exist, the session manager writes `START` in the session
   directory. It contains the laptop time in nanoseconds, which is also saved as
   `recording_start_ns` in `metadata.yaml`.
3. The recorders see `START` and begin recording. Data received before that is
   discarded and not counted.

If a recorder exits, or does not become ready within 30 s, the session is marked
`failed` and nothing is recorded. The log names the recorder that is still
waiting. Change the limit with `--ready-timeout <seconds>`. Start the Raspberry
Pi nodes and power the STM32 board before the session manager.

Besides the counters, `sensor_data/stats.yaml` has `max_gap_ms` for each stream:
the largest step between two consecutive message stamps. A value far above the
nominal period means messages were lost on the way from the Raspberry Pi.

## Dataset generation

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

Run the builder manually for an existing session, or override tolerances:

```bash
ros2 run dagger_learning dataset_builder.py --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
ros2 run dagger_learning dataset_builder.py --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS --expert-tolerance-ms 10
```

## Checking `tire_pwm` as a model input

`tire_pwm` is the gyro-corrected steering signal and contains the operator's steering
input, so a model that sees it may copy the label. This tool measures how much it tells
about the steering label, using only the numeric columns of built sessions:

```bash
ros2 run dagger_learning tire_pwm_ablation.py --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

It prints the correlation between `tire_pwm` and the steering label at several lags, and
the cross-validated error of a small model that predicts steering and throttle from the IMU
and vehicle sensors with and without `tire_pwm`. Several `--session-dir` options can be
combined. Only operator-driven samples (`mode_flag` = 0) are used, because in laptop mode
the voltages are the model's own commands. The camera images are not used, and the rotating
camera turns with the steering servo, so a clean result here does not rule out a leak
through the images.

To repeat the comparison with the full policy, build it with
`DAggerPolicy(use_tire_pwm=False)`. The `tire_pwm` column is then zeroed before the sensor
encoder, and the rest of the data pipeline stays unchanged.

## Output

```text
session_.../
├── metadata.yaml
├── sensor_data/                 # Original raw recordings; unchanged
├── expert_data/                 # Original STM32 telemetry; unchanged
└── dataset/
    ├── samples.csv              # Aligned training samples and labels
    └── validation.yaml          # Counts, tolerances, and rejected samples
```

Camera payloads remain in the original `data.bin` files. The sample table
contains byte offsets and lengths, so a training loader can retrieve compressed
frames without duplicating image data. Each sample also contains the matched
IMU/sensor values, expert labels, source row indexes, and signed time deltas.


## Inference API

`policy_inference.py` provides `DAggerPolicyRunner` for loading a checkpoint
and predicting from JPEG bytes (or grayscale/BGR NumPy frames), a six-value
IMU vector, and a seven-value vehicle vector:

```python
from policy_inference import DAggerPolicyRunner

policy = DAggerPolicyRunner("~/ros2_ws/dagger_data/models/drift_policy/best_policy.pt")
action = policy.predict(fixed_jpeg, rotating_jpeg, imu_values, vehicle_values)
print(action["steer_voltage"], action["throttle_voltage"])
```

The wrapper is independent of ROS 2 message types so the inference core can be
tested separately from topic subscriptions and actuator publishing. A live
ROS 2 control node should only be added after its topic/QoS and actuator
safety interface are defined and validated.
