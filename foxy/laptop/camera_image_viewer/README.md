# camera_image_viewer

Laptop-side ROS 2 Foxy node that decodes the Raspberry Pi's compressed grayscale camera streams for RViz2 visualization.

## Data flow

The node subscribes to both compressed camera topics using `SensorDataQoS` (Best Effort), decodes JPEG frames with OpenCV, and republishes `mono8` images using Best Effort QoS.

| Input | Output |
| --- | --- |
| `/camera/fixed/image_raw/compressed` | `/camera/fixed/image_raw_decoded` |
| `/camera/rotating/image_raw/compressed` | `/camera/rotating/image_raw_decoded` |

The original camera publishers and DAgger input topics are not changed.

## Dependencies

On the laptop:

```bash
sudo apt update
sudo apt install ros-foxy-rclcpp ros-foxy-sensor-msgs libopencv-dev
```

## Build

Place this package in `~/ros2_ws/src/camera_image_viewer`, then:

```bash
cd ~/ros2_ws
colcon build --packages-select camera_image_viewer
source install/setup.bash
```

## Run

Start the Raspberry Pi camera publishers first. On the laptop:

```bash
ros2 run camera_image_viewer compressed_camera_decoder
```

In RViz2, add an Image display and select one of these topics:

- `/camera/fixed/image_raw_decoded`
- `/camera/rotating/image_raw_decoded`

No compressed transport hint is needed in RViz2 because the decoder publishes standard `sensor_msgs/msg/Image` messages.

## QoS

Both input subscriptions and output publishers use ROS 2 `SensorDataQoS` (Best Effort). This preserves the camera stream's freshness-oriented QoS and avoids changing the Raspberry Pi publisher or DAgger subscriptions.
