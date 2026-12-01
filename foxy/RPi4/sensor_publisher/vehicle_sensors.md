# Vehicle sensors

This document covers the motor RPM, wheel speed, steering PWM and ADS1115 current sensor node now integrated into the `sensor_publisher` package.

For installation and general package commands, see [README.md](README.md).

## Hardware and inputs

| Sensor | Pin / address | Notes |
|---|---|---|
| Motor encoder A, B, C | GPIO 7, 25, 8 | 3-phase hall decoder, internal pull-up |
| Wheel hall sensors FL, FR, RL, RR | GPIO 19, 5, 13, 6 | One sensor and 8 magnets per wheel, internal pull-up, falling edge only |
| Steering PWM (`tire_pwm`) | GPIO 21 | Pulse width in microseconds |
| ADS1115 current sensor | I2C bus 1, address 0x48, channel 0 | 128 SPS, read in a background thread |

## Requirements

- ROS 2 Foxy
- pigpio daemon and development interface: `sudo apt install pigpio libpigpiod-if-dev`
- I2C enabled for the ADS1115
- `driftmodel_msg` built in the same workspace

The CMake configuration only builds `driftmodel_node` when `libpigpiod_if2` is found.

## Run

```bash
sudo pigpiod
ros2 launch sensor_publisher driftmodel.launch.py
```

Without the launch file:

```bash
ros2 run sensor_publisher driftmodel_node
```

Set a different publish rate:

```bash
ros2 run sensor_publisher driftmodel_node --ros-args -p publish_rate_hz:=30.0
```

## Output

The node publishes `/sensors` with type `driftmodel_msg/msg/Sensors`.

```bash
ros2 topic echo /sensors
ros2 topic hz /sensors
```

With the wheels lifted and turned by hand, `fl_speed` through `rr_speed` should rise and return to zero half a second after the last pulse.

## Parameters

| Parameter | Default | Meaning |
|---|---:|---|
| `publish_rate_hz` | 60.0 | Publish rate |
| `speed_window_s` | 0.1 | Averaging window of motor speed |
| `motor_counts_per_rev` | 6.0 | Encoder steps per motor revolution (an assumption, not measured) |
| `magnets_per_wheel` | 8.0 | Magnets per wheel revolution |
| `rpm_timeout_s` | 0.5 | No pulse for this long means wheel speed is 0 |

## Timestamp

The `/sensors` message header timestamp is taken at the start of each sampling cycle. The ADS1115 is read in its own thread because one read blocks for about 10 ms, so `current` can be up to one conversion old. Wheel and motor speeds are computed from pigpio tick times at the moment of sampling.

## Troubleshooting

| Message | Cause / action |
|---|---|
| `could not connect to pigpiod` | Start the daemon with `sudo pigpiod` |
| `ADS1115 could not be opened on the I2C bus` | Check that I2C is enabled and the sensor is on bus 1; use `i2cdetect -y 1` to check address 0x48 |
| `pigpiod_if2 not found. Skipping driftmodel_node.` | Install `libpigpiod-if-dev` and rebuild |
| `package 'driftmodel_msg' not found` | Build with `colcon build --packages-up-to sensor_publisher` and source `install/setup.bash` |
