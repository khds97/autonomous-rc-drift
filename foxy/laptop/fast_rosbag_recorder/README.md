# fast_rosbag_recorder

A standalone ROS 2 Foxy recorder that discovers topic names and types at runtime and stores serialized CDR messages in a standard SQLite3 rosbag2.

## Design

- C++ generic subscriptions; message types need not be compiled into this package.
- A bounded queue separates DDS receive callbacks from rosbag2 disk writes.
- A dedicated writer thread owns the SequentialWriter and drains the queue.
- Topics appearing after startup are discovered periodically.
- Serialized CDR is stored without image decoding or recompression.
- No compression is enabled.
- Queue depth, received/written/dropped totals and writer errors are reported every two seconds.
- Ctrl+C stops discovery, drains queued messages, and closes the bag.

## Build (Ubuntu 20.04 / ROS 2 Foxy)

```bash
cd ~/autonomous-rc-drift/foxy/laptop
source /opt/ros/foxy/setup.bash
rosdep install --from-paths . --ignore-src -r -y
colcon build --symlink-install --packages-select fast_rosbag_recorder
source install/setup.bash
```

## Record

```bash
mkdir -p ~/ros2_ws/bags
ros2 run fast_rosbag_recorder recorder_node --ros-args \
  -p output_dir:=/home/ubuntu/ros2_ws/bags \
  -p queue_capacity:=20000
```

The recorder creates a timestamped bag directory under output_dir. Stop with Ctrl+C.

## Inspect and replay

```bash
ros2 bag info /home/ubuntu/ros2_ws/bags/rosbag2_YYYYMMDD_HHMMSS
ros2 bag play /home/ubuntu/ros2_ws/bags/rosbag2_YYYYMMDD_HHMMSS
```

## Limitations to validate

- The queue is bounded. If storage cannot keep up, newest messages are dropped and the dropped counter increases. Increase queue_capacity only if sufficient RAM is available.
- The initial subscription QoS is BEST_EFFORT / VOLATILE. This is generally compatible with reliable and best-effort publishers, but unusual QoS settings need validation.
- The bag timestamp is laptop receive time. Original header timestamps remain unchanged inside the serialized message.
- This implementation must be compiled and stress-tested on the ThinkPad with ROS 2 Foxy before vehicle use.
