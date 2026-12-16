# dagger_data_collection

C++ ROS 2 package for recording the sensor streams used by the autonomous RC drift policy.

## Recorded streams

The recorder subscribes to the Raspberry Pi topics:

| Topic | Data |
| --- | --- |
| `/camera/fixed/image_raw/compressed` | Fixed grayscale camera JPEG frames |
| `/camera/rotating/image_raw/compressed` | Steering-linked rotating camera JPEG frames |
| `/imu/data_raw` | Accelerometer and gyroscope measurements |
| `/sensors` | Vehicle telemetry, including wheel speeds, RPM, current and `tire_pwm` |

The laptop-side expert-control recorder is coordinated by `dagger_learning`; it records the STM32 steering/throttle telemetry and control-source state alongside the sensor session.

## Recording workflow

The package is started and stopped by the unified session manager. Use the launch workflow documented in the [dagger_learning README](../dagger_learning/README.md):

```bash
ros2 launch dagger_learning dagger.launch.py mode:=record \
  output_dir:=~/ros2_ws/dagger_data serial_port:=/dev/ACMSTM32
```

Start the Raspberry Pi sensor publishers and connect the STM32 before recording. The session manager waits until every sensor stream and the expert recorder have received valid data, then starts them against a shared session marker. Press Ctrl+C to stop; queued writes are drained and the dataset is built by the session workflow.

## Asynchronous writing

Camera payloads and sensor records are handed to asynchronous writer queues so disk I/O does not run in the ROS subscription callbacks. Camera images are stored as binary payloads with per-stream indexes; sensor and session metadata are stored alongside them. The dataset builder later aligns fixed-camera frames with the nearest rotating-camera, IMU, vehicle-sensor and expert records using independent time tolerances.

A completed session contains the raw sensor recordings, expert telemetry, metadata and recording statistics. Check `stats.yaml` for per-stream maximum timestamp gaps; large gaps indicate missing messages and should be reviewed before training.

## Recording example

The animation below shows the data-recording workflow.

![Data recording demonstration](images/data_recordong_demo.gif)

## Build

From the laptop ROS 2 workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select dagger_data_collection
source install/setup.bash
```

The package requires ROS 2 Foxy, `rclcpp`, `sensor_msgs`, `driftmodel_msg`, and OpenCV. The session manager, dataset builder, splitting, training and inference commands are documented in the [dagger_learning README](../dagger_learning/README.md).
