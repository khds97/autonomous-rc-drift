# Sensor Publisher (Raspberry Pi 4 / ROS 2 Foxy)

This is the unified Raspberry Pi sensor package. It publishes the two USB cameras, the ISM330DHCX IMU, and the vehicle sensors previously provided by the separate `driftmodel` package. The custom `driftmodel_msg` interface remains a separate ROS 2 package.

The camera and IMU publishers use capture-related timestamps where the drivers provide them: V4L2 buffer timestamps for camera frames and the kernel GPIO data-ready event timestamp for IMU samples. The vehicle sensor node publishes `/sensors` using the `driftmodel_msg/msg/Sensors` message.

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
| `/imu/data_raw` | `sensor_msgs/Imu` | Raw angular velocity and linear acceleration |
| `/sensors` | `driftmodel_msg/msg/Sensors` | Motor, wheel, steering and current measurements |

## Build and system dependencies

The camera publisher requires OpenCV and the ROS image transport packages. The IMU node reads GPIO edge events with libgpiod 1.x. The vehicle sensor node uses pigpio's daemon interface.

```bash
sudo apt update
sudo apt install -y libgpiod-dev gpiod pigpio libpigpiod-if-dev libopencv-dev
cd ~/autonomous-rc-drift/foxy/RPi4
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to sensor_publisher
source install/setup.bash
```

The `--packages-up-to sensor_publisher` option also builds the required `driftmodel_msg` dependency. The vehicle node is only built when `libpigpiod_if2` is found; if it is missing, CMake prints a warning and skips `driftmodel_node`.

## Run

The user running the nodes needs access to `/dev/i2c-0`, `/dev/gpiochip0`, camera devices and pigpio. Add the user to the appropriate `i2c`, `gpio` and `video` groups, then log out and back in.

### Cameras and IMU

```bash
ros2 launch sensor_publisher sensors.launch.py
```

Or separately:

```bash
ros2 launch sensor_publisher dual_camera.launch.py
ros2 run sensor_publisher imu_node
```

### Vehicle sensors

Start the pigpio daemon once after each boot:

```bash
sudo pigpiod
ros2 launch sensor_publisher driftmodel.launch.py
```

Or run the node directly:

```bash
ros2 run sensor_publisher driftmodel_node
```

Change a parameter on the command line:

```bash
ros2 run sensor_publisher driftmodel_node --ros-args -p publish_rate_hz:=30.0
```

## Check the output

```bash
ros2 topic list
ros2 topic hz /camera/fixed/image_raw
ros2 topic hz /imu/data_raw
ros2 topic echo /sensors
ros2 topic hz /sensors
```

## Vehicle sensor details

| Sensor | Pin / address | Notes |
|---|---|---|
| Motor encoder A, B, C | GPIO 7, 25, 8 | 3-phase hall decoder, internal pull-up |
| Wheel hall sensors FL, FR, RL, RR | GPIO 19, 5, 13, 6 | One sensor and 8 magnets per wheel, internal pull-up, falling edge only |
| Steering PWM (`tire_pwm`) | GPIO 21 | Pulse width in microseconds |
| ADS1115 current sensor | I2C bus 1, address 0x48, channel 0 | 128 SPS, read in a background thread |

### Vehicle sensor parameters

| Parameter | Default | Meaning |
|---|---:|---|
| `publish_rate_hz` | 60.0 | Publish rate |
| `speed_window_s` | 0.1 | Averaging window of motor speed |
| `motor_counts_per_rev` | 6.0 | Encoder steps per motor revolution (assumption) |
| `magnets_per_wheel` | 8.0 | Magnets per wheel revolution |
| `rpm_timeout_s` | 0.5 | No pulse for this long means wheel speed is 0 |

### Vehicle sensor timestamp

The `/sensors` message header timestamp is taken at the start of each sampling cycle. The ADS1115 is read in its own thread because one read blocks for about 10 ms, so `current` can be up to one conversion old. Wheel and motor speeds are computed from pigpio tick times at the moment of sampling.

### Vehicle sensor troubleshooting

| Message / symptom | Cause / action |
|---|---|
| `could not connect to pigpiod` | Start the daemon with `sudo pigpiod` |
| `ADS1115 could not be opened on the I2C bus` | Check that I2C is enabled and the sensor is on bus 1; use `i2cdetect -y 1` to check address 0x48 |
| `pigpiod_if2 not found. Skipping driftmodel_node.` | Install `libpigpiod-if-dev` and rebuild |
| `package 'driftmodel_msg' not found` | Build the workspace with `colcon build --packages-up-to sensor_publisher` and source `install/setup.bash` |

With the wheels lifted and turned by hand, `fl_speed` through `rr_speed` should rise and return to zero 0.5 seconds after the last pulse.
