# Laptop

ROS 2 Foxy packages and tools intended to run on the Ubuntu laptop.

## Packages

| Package | Description |
|---|---|
| `driftmodel` | Existing vehicle interface, DAgger model and training tools |
| `driftmodel_msg` | Shared ROS message and service definitions |
| `dagger_data_collection` | C++ subscriber and asynchronous sensor recorder |
| `rc_interface` | STM32 USB interface and asynchronous expert-label recorder |
| `dagger_learning` | Unified DAgger session start/stop orchestration |

## Requirements

- Ubuntu 20.04
- ROS 2 Foxy
- Git
- Colcon
- Python 3 and pyserial

## Get the laptop packages

The repository uses Git sparse checkout so the laptop and Raspberry Pi can use separate parts of the `foxy` branch.

Run the following commands on the laptop:

```bash
cd ~
git clone -b foxy https://github.com/khds97/autonomous-rc-drift.git
cd ~/autonomous-rc-drift
git sparse-checkout init --cone
git sparse-checkout set foxy/laptop
```

If you already cloned the full repository, you do not need to clone it again. From the repository directory, run:

```bash
git sparse-checkout init --cone
git sparse-checkout set foxy/laptop
```

## Install dependencies

```bash
source /opt/ros/foxy/setup.bash
cd ~/autonomous-rc-drift/foxy/laptop
rosdep update
rosdep install --from-paths . --ignore-src -r -y
```

If pyserial is not installed:

```bash
sudo apt install python3-serial
```

## Build

```bash
cd ~/autonomous-rc-drift/foxy/laptop
source /opt/ros/foxy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Record a unified DAgger session

After the camera, IMU and vehicle sensor publishers are running on the Raspberry Pi
and the laptop has the STM32 connected over USB:

```bash
ros2 launch dagger_learning dagger.launch.py mode:=record \
  output_dir:=~/ros2_ws/dagger_data serial_port:=/dev/ACMSTM32
```

The launch starts the session manager, which coordinates the C++ sensor recorder
and STM32 expert recorder. It waits for all required streams to become ready,
starts them against a shared session marker, and builds the aligned dataset after
shutdown. Press Ctrl+C to stop the session and flush the recorder queues. See the
[`dagger_learning` README](dagger_learning/README.md) for inference, training,
evaluation, and HG-DAgger workflows.
