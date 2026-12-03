# DAgger sensor subscriber

A lightweight ROS 2 Foxy C++ node for checking reception of the Raspberry Pi sensor streams.

## Subscribed topics

| Topic | Type |
|---|---|
| `/camera/fixed/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| `/camera/rotating/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` |
| `/sensors` | `driftmodel_msg/msg/Sensors` |

The node does not decode, copy, log, or save image payloads. Each callback only updates a message counter and checks whether the message header timestamp is strictly increasing. A one-second timer reports the measured receive rate and cumulative non-increasing timestamp count.

The subscriptions use the ROS 2 sensor-data QoS profile (best effort, volatile) with a queue depth of 10. This is compatible with both best-effort and reliable publishers. A single-threaded executor is used; callbacks intentionally perform constant-time bookkeeping only.

This node does not synchronize messages or subscribe to `/ctrl_val`. The latter belongs to the laptop-side operator/USB pipeline in the current architecture.

## Build on the Raspberry Pi

From the Foxy workspace:

```bash
cd ~/autonomous-rc-drift/foxy/RPi4
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-up-to dagger_sensor_subscriber
source install/setup.bash
```

## Run

Start the existing camera, IMU and vehicle-sensor publishers first. Then, in another Raspberry Pi terminal:

```bash
source /opt/ros/foxy/setup.bash
source ~/autonomous-rc-drift/foxy/RPi4/install/setup.bash
ros2 run dagger_sensor_subscriber dagger_sensor_subscriber
```

Expected rates are approximately 30 Hz per camera, 220 Hz for the IMU and 60 Hz for vehicle sensors, subject to actual publisher rates and DDS transport conditions.

## Performance notes

- Compressed camera messages are received as `CompressedImage`; there is no image decode or application-level payload copy.
- No disk I/O, synchronization, image processing, or dynamic memory container growth occurs in callbacks.
- The receive-rate report measures callbacks delivered to this process, not publisher-side production or end-to-end packet loss. Compare with publisher rates and ROS 2 topic statistics when diagnosing transport loss.
