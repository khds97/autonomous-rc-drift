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
