# Sensor Publisher (Raspberry Pi 4 / ROS 2 Foxy)

This package publishes the two USB cameras and the ISM330DHCX IMU from the Raspberry Pi 4. The publishers use capture-related timestamps where the drivers provide them: V4L2 buffer timestamps for camera frames and the kernel GPIO data-ready event timestamp for IMU samples. The timestamps are converted to the Raspberry Pi node clock when the kernel clock source can be identified. This provides a common time base for offline comparison, but does not by itself establish physical sensor synchronization. It also contains the vehicle sensor node formerly provided by the separate `driftmodel` package. The custom `driftmodel_msg` interface remains a separate package because it defines the `Sensors` message used by the vehicle sensor node.

## Nodes

| Executable | Description |
|---|---|
| `dual_camera_publisher` | Fixed and rotating camera images (V4L2, MJPEG decoded to `mono8`) |
| `imu_node` | ISM330DHCX accelerometer and gyroscope, read on the data-ready interrupt |
| `driftmodel_node` | Motor RPM, four wheel speeds, steering PWM and ADS1115 current data |

## Published topics

| Topic | Message type | Source |
|---|---|---|
| `/camera/fixed/image_raw` | `sensor_msgs/Image` (mono8) | Fixed camera base topic |
| `/camera/fixed/image_raw/compressed` | `sensor_msgs/CompressedImage` | Fixed camera, compressed image_transport |
| `/camera/rotating/image_raw` | `sensor_msgs/Image` (mono8) | Rotating camera base topic |
| `/camera/rotating/image_raw/compressed` | `sensor_msgs/CompressedImage` | Rotating camera, compressed image_transport |
| `/imu/data_raw` | `sensor_msgs/Imu` | Angular velocity (rad/s) and linear acceleration (m/s^2), unmodified |
| `/sensors` | `driftmodel_msg/msg/Sensors` | Motor, wheel, steering and current measurements |

## Build
## QoS policy

| Topics | Publisher QoS | Rationale |
|---|---|---|
| `/camera/fixed/image_raw` and `/camera/rotating/image_raw` (including `/compressed` transports) | Sensor-data profile with **Reliable** reliability, Keep Last, Volatile | Compatible with visualization tools such as `rqt_image_view` using Reliable subscriptions. Reliable delivery can increase latency or queueing if a consumer cannot keep up; monitor frame rates and end-to-end delay during recording and driving. |
| `/imu/data_raw` | Sensor-data profile with **Reliable** reliability, Keep Last, Volatile | Reliable delivery for IMU samples; monitor queueing and message age at high publish rates. |
| `/sensors` | Default publisher QoS, depth 10: **Reliable** | Keeps reliable delivery for vehicle telemetry. |

The camera publishers start from `rmw_qos_profile_sensor_data` and override only reliability to **Reliable**; the history/depth and Volatile durability settings are retained. This applies to the existing raw and image_transport compressed topics; no additional image streams are created. The IMU publisher starts from `rclcpp::SensorDataQoS()` and overrides reliability to **Reliable**, retaining its sensor-data history/depth and Volatile durability. The vehicle sensor publisher uses the default depth-10 `create_publisher` QoS, which is **Reliable**. Thus all sensor publishers use Reliable delivery. Reliable delivery may cause retransmission or queueing when subscribers fall behind, so measure actual camera rates, message age and recording latency under load.


The IMU node reads GPIO edge events with libgpiod (1.x API):

```bash
sudo apt install libgpiod-dev gpiod pigpio libpigpiod-if-dev
```

```bash
cd ~/autonomous-rc-drift/foxy/RPi4
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to sensor_publisher
source install/setup.bash
```

The `--packages-up-to` option also builds the required `driftmodel_msg` dependency. The vehicle sensor executable is built when `libpigpiod_if2` is installed; otherwise CMake warns and skips `driftmodel_node`.

## Run

The user running the nodes needs access to `/dev/i2c-0` (the `i2c` group), to `/dev/gpiochip0` (the `gpio` group) and to the camera devices (the `video` group). Log out and back in after changing groups.

Start both publishers:

```bash
ros2 launch sensor_publisher sensors.launch.py
```

Or run them separately:

```bash
ros2 launch sensor_publisher dual_camera.launch.py
ros2 run sensor_publisher imu_node
```

Check the streams and rates:

```bash
ros2 topic list
ros2 topic hz /imu/data_raw
ros2 topic hz /camera/fixed/image_raw
```

## Timestamps

The message header uses a capture-related timestamp rather than the time the ROS message is published.

- **IMU:** the kernel timestamp of the GPIO 23 INT1 rising-edge event. This is the data-ready event time; it is not guaranteed to be the exact internal sampling instant or the midpoint of the sensor's measurement interval.
- **Cameras:** the V4L2 buffer timestamp associated with the frame, before JPEG decode. It represents the driver's frame timestamp and should not be interpreted as a measured exposure midpoint.

Kernel event times are on `CLOCK_REALTIME` or `CLOCK_MONOTONIC` depending on the driver. The nodes check which clock gives a plausible event age (up to 50 ms for the IMU and 200 ms for cameras). Camera frames whose V4L2 timestamp cannot be mapped to a known clock within the allowed age are dropped and a warning is printed; they are not published with a substitute read-time stamp. This avoids mixing capture timestamps with delayed read-time timestamps in the camera stream.

The V4L2 time is the start of the frame, not the middle of the exposure, and the USB transfer adds a small delay. A constant shift can be applied with the `fixed_time_offset_s` and `rotating_time_offset_s` parameters once the camera-to-IMU offset has been measured (positive values move the stamps later). The offset itself is not measured by this package.

When both timestamp paths are successfully mapped, stamps are expressed in the Raspberry Pi node clock. In the camera publisher, an invalid or unmappable kernel timestamp produces a warning and the frame is dropped; it is not published with a read-time replacement. To compare stamps from different computers, their clocks must also be synchronized (for example with chrony).

The measured rates, clock drift, gaps and arrival times from a recorded capture, and the chrony setup, are in the [Foxy README](../../README.md#sensor-acquisition-and-timestamp-validation). The IMU stamps show about 221 Hz although 208 Hz is configured; the sensor's internal frequency trim explains the difference.

## Cameras

### Camera arrangement

- **Fixed camera:** mounted to the RC car body and facing forward.
- **Rotating camera:** mounted on a servo so that its viewing direction follows the steering input. The rotating-camera servo receives the same Yokomo Drift Gyro-corrected steering PWM signal as the front steering servo through a Y-cable.

The Y-cable splits the gyro-corrected PWM signal to the two servos. The publisher itself only captures and publishes camera images; it does not command either servo or estimate the camera angle.

<img src="images/camera_rig.jpg" alt="Camera rig on the car" width="590">

Two HBVCAM-W20282GS V11 camera boards (OV9281, monochrome global shutter) are mounted on top of the Raspberry Pi 4.

### Gyro-linked camera test

<img src="images/gyro_linked_camera_tracking_test.gif" alt="Rotating camera turning together with the front wheels">

The steering is turned with the transmitter wheel (left side of the picture). The front wheels and the rotating camera turn together, because both servos get the same gyro-corrected steering signal.

### Camera settings

The source defaults to **640 x 480** and requests **30 FPS** per camera using **MJPEG**. The V4L2 MJPEG frames are decoded to `mono8` before being published on the image_transport base topics; the `compressed` transport plugin provides the corresponding `/compressed` topics. The driver may accept a different rate depending on the exact format and resolution. On the two OV9281 cameras tested in this setup, `v4l2-ctl --list-formats-ext` reported these modes: MJPG 1280 x 720 at 120/60/30/25 FPS, MJPG 640 x 480 at 120 FPS, and YUYV 640 x 480 at 30 FPS. During the latest dual-camera run, both 640 x 480 MJPG devices accepted 120 FPS even though 30 FPS was requested.

The `max_fps` parameter limits the published rate to 30 FPS by dropping extra captured frames before JPEG decoding. Thus, the current configuration captures at about 120 FPS but publishes at about 30 FPS. This is a deliberate choice to retain MJPEG compression and avoid the much higher USB payload of uncompressed YUYV. At 640 x 480, YUYV 4:2:2 carries 2 bytes per pixel: about 18.4 MB/s per camera at 30 FPS, or 36.9 MB/s for two cameras (about 295 Mbps, before USB protocol overhead). The two USB camera streams may share the available USB bus bandwidth, so changing both to YUYV should only be considered after measuring the actual USB topology and sustained transfer behavior. MJPEG bandwidth varies with image content and compression.

Every 5 seconds the node prints the published frame rate and the camera capture rate. A warning shows the rate accepted by the driver when it differs from the requested `fps`. The modes offered by each device can be listed with `v4l2-ctl -d /dev/video0 --list-formats-ext` and `v4l2-ctl -d /dev/video2 --list-formats-ext`.

| Parameter | Default | Description |
|---|---|---|
| `fixed_device` | `/dev/video0` | Fixed camera device |
| `rotating_device` | `/dev/video2` | Rotating camera device |
| `width`, `height` | `640`, `480` | Frame size |
| `fps` | `30` | Requested frame rate |
| `max_fps` | `30.0` | Limit of the published frame rate, `0` = no limit; extra frames are dropped before decode |
| `fixed_time_offset_s` | `0.0` | Constant stamp shift for the fixed camera |
| `rotating_time_offset_s` | `0.0` | Constant stamp shift for the rotating camera |

### Demo

<img src="images/dual_camera_demo.gif" alt="Both camera streams in rqt">

The two streams (`/camera/rotating/image_raw/compressed` on the left, `/camera/fixed/image_raw/compressed` on the right) are viewed in `rqt` while `htop` runs next to it to show the CPU load of the publisher.

## IMU

### Connection

| Signal | Connection |
|---|---|
| I2C device | `/dev/i2c-0`, address `0x6A` (WHO_AM_I `0x6B`) |
| INT1 | GPIO 23 (header pin 16) on `gpiochip0` |

The sensor raises a short pulse on INT1 for every new sample. The node blocks on that GPIO edge, reads the sample over I2C and publishes it. To check the wiring with the node stopped, configure the sensor by hand and watch the pin with `gpiomon --rising-edge gpiochip0 23`.

### Sensor configuration

- Accelerometer: 208 Hz, +/-4 g
- Gyroscope: 208 Hz, +/-1000 dps
- Block data update and register address auto-increment enabled
- The sensor is software-reset at startup
- Gyroscope data-ready is routed to INT1. The node waits for rising-edge events on GPIO 23; on each handled event it reads the gyro and accelerometer output registers. The accelerometer is configured to the same output data rate.

If you change the output rate or the full-scale ranges, update the sensitivity constants in `src/imu_node.cpp` as well.

The frame ID is `imu_link`. Orientation is not estimated (`orientation_covariance[0] = -1`). The node logs the publish rate and the number of missed edge events every 5 seconds. The configured output data rate is 208 Hz, but the observed publish rate should be measured from node logs or message header timestamps rather than assumed to equal the configured ODR. With the IMU lying still, gyroscope values should be near zero and the acceleration magnitude near 9.8 m/s^2.

| Parameter | Default | Description |
|---|---|---|
| `i2c_device` | `/dev/i2c-0` | I2C bus device |
| `frame_id` | `imu_link` | Frame ID of the published messages |
| `gpio_chip` | `gpiochip0` | GPIO chip the INT1 pin is connected to |
| `gpio_line` | `23` | Line offset (BCM number on a Raspberry Pi 4) |
| `event_timeout_ms` | `200` | Warn if no edge arrives for this long |

## Vehicle sensors (formerly driftmodel)

The package also includes the vehicle sensor node. It publishes `/sensors` as `driftmodel_msg/msg/Sensors`.

| Sensor | Pin / address | Notes |
|---|---|---|
| Motor encoder A, B, C | GPIO 7, 25, 8 | 3-phase hall decoder, internal pull-up |
| Wheel hall sensors FL, FR, RL, RR | GPIO 19, 5, 13, 6 | One sensor and 8 magnets per wheel, internal pull-up, falling edge only |
| Steering PWM (`tire_pwm`) | GPIO 21 | Pulse width in microseconds |
| ADS1115 current sensor | I2C bus 1, address 0x48, channel 0 | 128 SPS, read in a background thread |

Start the pigpio daemon once after each boot, then launch the node:

```bash
sudo pigpiod
ros2 launch sensor_publisher driftmodel.launch.py
```

The node defaults to 60 Hz. Parameters are `publish_rate_hz` (60.0), `speed_window_s` (0.1), `motor_counts_per_rev` (6.0), `magnets_per_wheel` (8.0), and `rpm_timeout_s` (0.5). The encoder counts-per-revolution value is an assumption and should be validated against the hardware.

The `/sensors` header timestamp is taken at the start of each sampling cycle. The ADS1115 is read in its own thread because one read blocks for about 10 ms, so `current` can be up to one conversion old. Wheel and motor speeds are computed from pigpio tick times at the moment of sampling.

For wiring details and troubleshooting, see [vehicle_sensors.md](vehicle_sensors.md).

## Current limitations

- The two camera capture threads run independently; hardware synchronization between the streams is not guaranteed.
- The camera-to-IMU time offset is not measured here, only the constant shift parameters are provided.
- `camera_info` calibration messages are not published.
- IMU axes are published as reported by the sensor, with no vehicle-frame rotation, and gyroscope and accelerometer biases are not corrected.
- The rotating camera's actual servo angle is not measured. Sharing a PWM command with the steering servo does not by itself provide a calibrated camera-angle measurement.
