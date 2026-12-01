# Raspberry Pi 4

ROS 2 Foxy sensor drivers for the Raspberry Pi 4.

## Packages

| Package | Description |
|---|---|
| `driftmodel_msg` | Custom `Sensors` message definition |
| `sensor_publisher` | Unified camera, IMU and vehicle-sensor drivers |

The former `driftmodel` package has been merged into `sensor_publisher`. The custom message package `driftmodel_msg` remains separate because it generates the `driftmodel_msg/msg/Sensors` interface used by the vehicle sensor node.

## Requirements

- Raspberry Pi 4
- Ubuntu 20.04
- ROS 2 Foxy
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

The Raspberry Pi packages are available under `foxy/RPi4/`.

If you already cloned the full repository, run the sparse-checkout commands from the repository directory instead of cloning again.

## Install dependencies

```bash
source /opt/ros/foxy/setup.bash
sudo apt update
sudo apt install -y libgpiod-dev gpiod pigpio libpigpiod-if-dev libopencv-dev
cd ~/autonomous-rc-drift/foxy/RPi4
rosdep update
rosdep install --from-paths . --ignore-src -r -y
```

## Build

```bash
cd ~/autonomous-rc-drift/foxy/RPi4
source /opt/ros/foxy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

For each new terminal:

```bash
source /opt/ros/foxy/setup.bash
source ~/autonomous-rc-drift/foxy/RPi4/install/setup.bash
```

## Run

### Cameras and IMU

```bash
ros2 launch sensor_publisher sensors.launch.py
```

This starts:
- `dual_camera_publisher`: fixed and rotating cameras
- `imu_node`: ISM330DHCX accelerometer and gyroscope

### Vehicle sensors (motor RPM, wheel speed, steering PWM and current)

Start the pigpio daemon once after boot, then launch the node:

```bash
sudo pigpiod
ros2 launch sensor_publisher driftmodel.launch.py
```

The node publishes `/sensors` using `driftmodel_msg/msg/Sensors`.

Check the topics:

```bash
ros2 topic list
ros2 topic hz /camera/fixed/image_raw
ros2 topic hz /imu/data_raw
ros2 topic hz /sensors
```

Detailed camera/IMU configuration and timestamp behavior are documented in the [sensor publisher README](sensor_publisher/README.md). Vehicle sensor wiring, sampling and troubleshooting are documented in [vehicle sensors](sensor_publisher/vehicle_sensors.md).

## Data flow

- `/camera/fixed/image_raw/compressed`: fixed forward camera
- `/camera/rotating/image_raw/compressed`: steering-linked rotating camera
- `/imu/data_raw`: ISM330DHCX raw accelerometer and gyroscope
- `/sensors`: motor RPM, wheel speeds, steering PWM and current data

The camera and IMU publishers and the vehicle sensor publisher run as independent ROS 2 nodes in the same package. Their topics and timestamps remain unchanged by this package consolidation.
