# Raspberry Pi 4

ROS 2 Foxy packages for the Raspberry Pi 4.

## Packages

| Package | Description |
|---|---|
| `driftmodel_msg` | Custom `Sensors` message definitions |
| `sensor_publisher` | Unified camera, IMU and vehicle sensor drivers (motor RPM, wheel speed, steering PWM and current) |

## Requirements

- Raspberry Pi 4
- Ubuntu 20.04
- ROS 2 Foxy
- Git
- Colcon

## Get the Raspberry Pi packages

The repository uses Git sparse checkout so each device can work with its own part of the `foxy` branch.

Run the following commands on the Raspberry Pi:

```bash
cd ~

git clone -b foxy https://github.com/khds97/autonomous-rc-drift.git

cd ~/autonomous-rc-drift
git sparse-checkout init --cone
git sparse-checkout set foxy/RPi4
```

The Raspberry Pi packages are available under:

```
foxy/RPi4/
```

Check the selected directory with:

```bash
git sparse-checkout list
```

If you already cloned the full repository, you do not need to clone it again. From the repository directory, run:

```bash
git sparse-checkout init --cone
git sparse-checkout set foxy/RPi4
```

Cone-mode sparse checkout also keeps files directly inside the repository root and the `foxy/` parent directory. The device-specific packages themselves remain under `foxy/RPi4/`.

## Install dependencies

Make sure ROS 2 Foxy is installed. Install the Raspberry Pi hardware libraries required by the drivers, then run:

```bash
sudo apt update
sudo apt install -y libgpiod-dev gpiod pigpio libpigpiod-if-dev libopencv-dev
source /opt/ros/foxy/setup.bash
cd ~/autonomous-rc-drift/foxy/RPi4

rosdep update
rosdep install --from-paths . --ignore-src -r -y
```

If `rosdep` is not installed:

```bash
sudo apt update
sudo apt install python3-rosdep
sudo rosdep init
rosdep update
```

## Build

Build the packages in the Raspberry Pi workspace:

```bash
cd ~/autonomous-rc-drift/foxy/RPi4
source /opt/ros/foxy/setup.bash

colcon build --symlink-install
```

Source the workspace after building:

```bash
source install/setup.bash
```

For each new terminal:

```bash
source /opt/ros/foxy/setup.bash
source ~/autonomous-rc-drift/foxy/RPi4/install/setup.bash
```

## Run

### All sensors

To start both cameras, the IMU and the vehicle sensor node together (requires pigpio daemon):

```bash
sudo pigpiod
ros2 launch sensor_publisher all_sensors.launch.py
```

### Cameras and IMU

Start both publishers with one launch file:

```bash
ros2 launch sensor_publisher sensors.launch.py
```

See the [`sensor_publisher` README](sensor_publisher/README.md) for the parameters and the timestamps. The nodes can also be started separately, as described below.

#### IMU

The ISM330DHCX driver uses I2C bus 0 and address `0x6A`. The sensor INT1 pin is wired to Raspberry Pi GPIO 23 (header pin 16). The node uses libgpiod 1.x to wait for rising-edge events on this line:

1. The IMU's gyroscope data-ready signal is routed to INT1.
2. The node waits for a GPIO 23 rising-edge event instead of polling the sensor continuously.
3. On an event, it reads the gyroscope and accelerometer output registers over I2C.
4. The kernel event timestamp is converted to the node's ROS clock and used as the message timestamp when the clock source can be mapped.
5. The node publishes the raw measurements on `/imu/data_raw`.

If multiple edge events are queued before the node reads the sensor, the driver processes the newest event because the sensor output registers contain the latest sample; older queued events are counted as missed. The event timestamp represents the GPIO data-ready edge, not a guaranteed measurement midpoint inside the sensor.

The node needs libgpiod:

```bash
sudo apt install libgpiod-dev gpiod
```

```bash
ros2 run sensor_publisher imu_node
```

Check the published data:

```bash
ros2 topic echo /imu/data_raw
ros2 topic hz /imu/data_raw
```

The user running the node must have permission to access `/dev/i2c-0`. If necessary, add the user to the `i2c` group and log out and back in.

#### Cameras

Start the dual-camera publisher:

```bash
ros2 launch sensor_publisher dual_camera.launch.py
```

Image transport topics:

- Base topic: `/camera/fixed/image_raw`
- Compressed transport: `/camera/fixed/image_raw/compressed`
- Base topic: `/camera/rotating/image_raw`
- Compressed transport: `/camera/rotating/image_raw/compressed`

The camera publisher decodes the V4L2 MJPEG frames to `mono8` images and publishes them with `image_transport`. The compressed topics are provided by the `compressed` transport plugin; they are not separate camera nodes.

Connect both cameras before starting the publisher.

### Vehicle sensors (motor RPM, wheel speed, steering PWM and current)

Start the pigpio daemon once after each boot, then launch the integrated vehicle sensor node:

```bash
sudo pigpiod
ros2 launch sensor_publisher driftmodel.launch.py
```

The node publishes `/sensors` (`driftmodel_msg/msg/Sensors`). See [vehicle sensor wiring and parameters](sensor_publisher/vehicle_sensors.md).

## Sending camera and IMU data to the laptop

The Raspberry Pi publishes the camera base topics with `image_transport` and publishes IMU data on `/imu/data_raw`:

- `/camera/fixed/image_raw/compressed` — fixed camera image
- `/camera/rotating/image_raw/compressed` — rotating camera image
- `/imu/data_raw` — IMU measurements

The compressed image transport topics and IMU topic are transported over ROS 2 DDS to the laptop. A modified OpenVINS subscriber on the laptop consumes the `sensor_msgs/CompressedImage` camera streams and the `sensor_msgs/Imu` stream for visual-inertial odometry. The subscriber modification adds CompressedImage support; the OpenVINS source itself is maintained in a separate external workspace and is not included in this repository. The same topics can also be recorded with rosbag for replay and offline analysis. OpenVINS runs as a separate VIO pipeline, and its output is not currently connected to the DAgger control pipeline.

## Notes

- Run the build and hardware checks on the Raspberry Pi after installing the dependencies.
- Camera and IMU topics are published independently. Their timestamps are converted to the Raspberry Pi ROS clock, but that alone does not prove physical camera-exposure and IMU-sampling alignment.
- In the tested 640 x 480 MJPG mode, both OV9281 cameras accepted 120 FPS although 30 FPS was requested; the publisher limits image publication to 30 FPS. See the sensor_publisher README for the available V4L2 modes and USB bandwidth considerations.
- The IMU publishes raw accelerometer and gyroscope values. It does not estimate orientation or apply bias calibration or a vehicle-frame axis transform.
- The IMU is configured for 208 Hz output; the stamps show about 221 Hz because of the sensor's internal frequency trim. The camera, IMU and clock-drift results of the recorded capture, and the chrony setup, are in the [Foxy README](../README.md#sensor-acquisition-and-timestamp-validation).
