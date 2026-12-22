# Autonomous RC Drift Car - ROS 2 Foxy

ROS 2 Foxy implementation of the 1/10-scale autonomous RC drift car. This branch contains the Raspberry Pi and laptop ROS 2 packages, along with the STM32 controller firmware retained from the earlier setup. The ROS 2 software was adapted from the Noetic prototype, and several issues identified in the prototype were corrected.

The Noetic implementation is on the `noetic` branch.

**Status:** The merged `sensor_publisher` package has been built and run on the Raspberry Pi 4. The fixed camera, rotating camera, and IMU streams were captured together on the laptop (`sensor_timestamps.csv`) while the Raspberry Pi followed the laptop clock with chrony. That capture is used for the current timestamp and arrival analysis. The complete vehicle system has not yet been tested as an integrated setup.

## Repository layout

~~~text
foxy/
├── controller/             STM32F401CCU6 firmware (USB CDC, ADC, I2C, MCP4725 DAC)
├── RPi4/
│   ├── driftmodel_msg/     msg/Sensors.msg
│   ├── driftmodel/         vehicle sensor node (C++, pigpio, ADS1115), launch/
│   └── sensor_publisher/   fixed/rotating camera and ISM330DHCX IMU publishers, launch/
└── laptop/
    ├── driftmodel_msg/     msg/{Sensors,CtrlVal,PoseFlag}.msg, srv/Flag.srv
    └── driftmodel/         preprocess, model, usb_receiver, driftmodel_env,
                            train_agent, dagger, pose_flag, sync_sub; launch/, demo.rviz
~~~

## System architecture

The Foxy system is distributed across three devices. The Raspberry Pi 4 acquires vehicle, camera, and IMU data and publishes ROS 2 topics. The laptop runs the unified DAgger data-collection workflow: `dagger_data_collection` records both compressed camera streams, IMU and vehicle telemetry, while `rc_interface` receives STM32 steering/throttle telemetry over USB and records expert labels. `dagger_learning` starts and stops both recorders as one session. Offline model training utilities remain in `driftmodel`. The STM32 controller handles the low-level analog signal interface.

![ROS 2 Foxy system architecture](assets/system-architecture.svg)

### Hardware setup

![RC drift car hardware setup](images/structure.jpg)

The diagram shows two separate sensor paths on the Raspberry Pi:

- **Vehicle sensor path (driftmodel):** the existing vehicle sensor node publishes the data used by the laptop-side ROS 2 software. The Raspberry Pi and laptop exchange ROS 2 messages over the network.
- **Camera / IMU path (`sensor_publisher`):** the fixed camera, steering-linked rotating camera, and ISM330DHCX publish compressed camera images and raw IMU measurements. The laptop-side `dagger_data_collection` subscribes directly to `/camera/fixed/image_raw/compressed`, `/camera/rotating/image_raw/compressed`, `/imu/data_raw`, and `/sensors`, then records each stream asynchronously.

The laptop `rc_interface` package communicates with the STM32F401CCU6 over USB CDC and records its telemetry directly; it does not publish a redundant `/ctrl_val` ROS topic. The STM32 reads steering and throttle signals from the RC transmitter through ADC and outputs analog steering and throttle commands through two MCP4725 DACs. GPIO inputs select manual transmitter control or laptop-command mode. The STM32 is the radio-interface controller; it is not a ROS 2 node.

The STM32 firmware is carried over from the Noetic setup. The ROS 2 port primarily updates the Raspberry Pi and laptop software. The STM32 project includes its CubeMX configuration, application source, HAL/CMSIS drivers, USB CDC middleware, and the MCP4725 driver. IDE workspace metadata and compiled Debug output are excluded.

Differences from the Noetic layout:

- `msg/` and `srv/` are at the package root and the names are CamelCase (required by ROS 2).
- The laptop-side USB module is Python (`usb_receiver.py`) instead of C++, so there is no `include/` on the laptop.
- Launch files are Python (`launch/*.py`). `demo.rviz` is a minimal rviz2 config (grid and odometry).
- A separate `sensor_publisher` package under `RPi4/` publishes two grayscale camera image topics and raw accelerometer/gyroscope measurements from the ISM330DHCX. Camera V4L2 buffer timestamps and IMU GPIO data-ready event timestamps are converted to the Raspberry Pi ROS clock before publication.
- The two camera capture threads are independent and are not hardware-trigger synchronized. A common ROS clock makes timestamp comparison possible, but does not by itself prove that the physical exposure and IMU sampling instants are aligned. The camera-to-IMU offset is still under evaluation.
- The recorded data and trained models were not carried over.

## Sensor acquisition and timestamp validation
## ROS 2 QoS policy

The Raspberry Pi publishers use QoS profiles suited to each stream:

| Topics | Publisher reliability | Policy | Reason |
|---|---|---|---|
| `/camera/fixed/image_raw` and `/camera/rotating/image_raw` (including their compressed transports) | Best Effort | Sensor-data profile, Keep Last | Prefer fresh frames over retransmitting stale images. |
| `/imu/data_raw` | Best Effort | Sensor-data profile | Suited to high-rate sensor measurements where recent samples are more useful than delayed retransmissions. |
| `/sensors` | Reliable | Default publisher QoS, depth 10 | Retain reliable delivery for the vehicle telemetry stream. |

The laptop `dagger_data_collection` subscriptions use `rclcpp::SensorDataQoS()`. A Best Effort subscription is compatible with either Best Effort or Reliable publishers. A Reliable subscription cannot connect to a Best Effort publisher, so tools subscribing to the camera or IMU topics should use a compatible sensor-data/Best Effort profile. QoS compatibility does not guarantee that a stream is loss-free; verify rates and gaps under the actual network and runtime load.


The Raspberry Pi 4 `sensor_publisher` package combines the two V4L2 camera publishers and the ISM330DHCX IMU publisher.

- **Cameras:** two independent USB camera streams are captured through V4L2, decoded as grayscale `mono8`, and published at a configured maximum rate. The V4L2 buffer timestamp is converted to the node's ROS clock before publication. In the tested 640 x 480 MJPG mode, both cameras accepted 120 FPS while the ROS publisher was limited to 30 FPS; invalid/unmappable camera timestamps are dropped rather than replaced with read-time stamps.
- **IMU:** the ISM330DHCX is configured for 208 Hz accelerometer and gyroscope output (the measured stamp rate is about 221 Hz, see below). Its gyro data-ready signal is routed to INT1; the Raspberry Pi detects the GPIO 23 rising edge through libgpiod, reads the sensor over I2C, converts the kernel event timestamp to ROS time, and publishes `sensor_msgs/Imu` on `/imu/data_raw`.
- **Clock handling:** the camera and IMU timestamp paths convert kernel timestamps to the same Raspberry Pi ROS clock when the kernel clock source can be identified. For camera frames, an invalid or implausibly old V4L2 timestamp causes the frame to be dropped with a warning; the camera publisher does not substitute the read time. A common ROS clock enables timestamp comparison but does not establish physical sensor synchronization.
- **Scope:** this timestamp strategy enables offline comparison of message timestamps. It does not establish hardware synchronization between the two cameras, nor does it prove the physical camera exposure midpoint is aligned with the IMU sampling instant.

### Camera capture mode and USB bandwidth

The two OV9281 camera devices tested on the Raspberry Pi 4 reported MJPG 1280 x 720 at 120/60/30/25 FPS, MJPG 640 x 480 at 120 FPS, and YUYV 640 x 480 at 30 FPS. In the current 640 x 480 MJPG configuration, both drivers accepted 120 FPS although 30 FPS was requested; `max_fps=30` limits the ROS image publication rate to approximately 30 FPS by dropping extra captured frames before JPEG decoding.

YUYV 640 x 480 at 30 FPS requires approximately 18.4 MB/s per camera (36.9 MB/s for two cameras, about 295 Mbps before USB overhead). Because USB camera streams can share an upstream bus, the current MJPG configuration is retained rather than switching both cameras to YUYV without sustained bandwidth testing. MJPEG transfer bandwidth is content- and compression-dependent.

### Time synchronization between the Raspberry Pi and the laptop

Pi stamps can only be compared with laptop times when both clocks agree. The Pi follows the laptop over the Wi-Fi hotspot (laptop `10.42.0.1`). Following a distant internet server over this link left the Pi clock swinging by about +-200 ms.

Laptop (`ntpd`, `/etc/ntp.conf`):

```text
restrict 10.42.0.0 mask 255.255.255.0 nomodify notrap
# optional, when the laptop has no upstream source: serve its own clock
server 127.127.1.0
fudge 127.127.1.0 stratum 10
```

Raspberry Pi (`/etc/chrony/chrony.conf`, with the default `pool` lines commented out):

```text
server 10.42.0.1 iburst minpoll 3 maxpoll 5
makestep 0.1 3
```

Check before recording: `chronyc sources -v` on the Pi must show the laptop as the selected source (`^*`) with `Reach 377`, and `chronyc tracking` shows the current offset. On the laptop, `ntpq -p` should show a system peer; without one `ntpd` may stop serving usable time, which the local-clock fallback above avoids.

### Timestamp capture: `sensor_timestamps.csv`

The timing analysis uses a 245.6-second capture recorded on the laptop while the Pi followed the laptop clock. Each row has `topic`, `header_timestamp_ns` (the Pi stamp) and `receive_monotonic_ns` (the laptop's monotonic clock at receipt). The file holds 54,255 IMU rows and 7,368 rows for each compressed image transport topic: `/camera/fixed/image_raw/compressed` and `/camera/rotating/image_raw/compressed`. The monotonic receive time is not on the epoch clock of the stamps, so the file gives intervals, drift and relative arrival times, not an absolute delay or clock offset (use `chronyc tracking` for that).

| Stream | Rows | Mean stamp interval | Median stamp interval | Observed rate |
|---|---:|---:|---:|---:|
| Fixed camera | 7,368 | 33.334 ms | 32.018 ms | 30.00 Hz |
| Rotating camera | 7,368 | 33.333 ms | 32.023 ms | 30.00 Hz |
| IMU | 54,255 | 4.527 ms | 4.522 ms | 220.91 Hz |

- **Clock drift:** the lower envelope of (receive time - stamp) in 10-second windows has a slope of -1.2 ppm for the IMU, -2.1 ppm for the fixed camera and -1.1 ppm for the rotating camera. The envelope stays within +-1.4 ms over the capture and shows no steps.
- **Stamp regularity:** IMU stamp intervals have a standard deviation of 0.19 ms, while their receipt intervals have 1.8 ms, so the stamps do not follow the Wi-Fi jitter. Camera stamp intervals vary between about 20 and 48 ms (standard deviation 3.5 ms) around the 33.3 ms mean. No stamp goes backwards in any stream.
- **Missing IMU samples:** estimated from gaps in the stamps, 64 of 54,319 samples (0.12 %) in 54 gap events. No gap occurs in the last 90 seconds. Neither camera stream lost frames (mean stamp interval 33.33 ms).
- **IMU rate:** the nominal output rate is 208.34 Hz, but the stamps show about 221 Hz. The `INTERNAL_FREQ_FINE` register (`0x63`, 0.15 % per step) of this sensor reads `0x29` (+41 steps, +6.15 %), and 208.34 Hz x 1.0615 is about 221 Hz. Read it with `i2cget -y 0 0x6A 0x63`. The observed rate is not a measured sampling clock, only the rate of the data-ready edges.
- **Fixed and rotating cameras:** the absolute same-index timestamp difference was calculated for all 7,368 frame pairs. The median is 9.417 ms; the 95th and 99th percentiles are 13.402 ms and 13.423 ms. There are 2,410 pairs (32.71 %) above 10 ms, and only one pair (0.014 %) above 15 ms. The maximum is 21.210 ms at 30.428 s. Only 3.72 % of pairs are within 5 ms and 67.29 % within 10 ms. This is an index-paired timestamp comparison, not a measurement of physical exposure-time offset. The two capture threads are independent and not hardware-trigger synchronized. The plotted 5-second summary shows the per-bin minimum, median, and maximum; the isolated maximum is visible in the 30–35 s bin.

![Absolute timestamp difference: rotating vs fixed camera](assets/camera-timestamp-difference.png)
- **Camera and IMU stamps:** the nearest IMU sample to a frame stamp has a median distance of 1.13 ms (99th percentile 2.24 ms). This is only the IMU spacing; it says nothing about the real exposure offset.
- **Arrival at the laptop:** relative to IMU samples with the same stamp, camera frames arrive a median of 15.7 ms (fixed) and 12.2 ms (rotating) later. When a frame arrives, the IMU samples covering its stamp have not all arrived yet for 0.57 % (fixed) and 0.86 % (rotating) of the frames, so a consumer should wait for the IMU instead of assuming it is already there.

These are timestamp statistics. They do not establish physical synchronization between the cameras or between the cameras and the IMU. The `/sensors` stream is not part of this timing capture.


## Device-specific setup

This repository contains the laptop, Raspberry Pi, and STM32 controller files in one Git repository. Each device can use Git sparse checkout to populate only the directory it needs. The instructions below use a normal clone followed by sparse checkout; this avoids the partial-clone options and keeps the commands straightforward.

The commands below assume Ubuntu 20.04, ROS 2 Foxy, Python 3.8, and a fresh checkout. Run the laptop commands on the laptop and the Raspberry Pi commands on the Raspberry Pi. The laptop and Raspberry Pi are separate machines, so each one should have its own clone.

### Laptop

Clone only the laptop-side ROS 2 packages:

```bash
cd ~
git clone -b foxy https://github.com/khds97/autonomous-rc-drift.git

cd ~/autonomous-rc-drift
git sparse-checkout init --cone
git sparse-checkout set foxy/laptop
```

Create the ROS 2 workspace and link the laptop packages. The data collection and
learning pipeline needs `driftmodel_msg`, `dagger_data_collection`, `rc_interface`
and `dagger_learning`. `driftmodel` is an optional legacy ROS 2 Foxy package ported from the Noetic prototype; it is separate from the current `dagger_learning` pipeline (see
"Legacy Foxy driftmodel package"). Link it only if you need that older workflow.

```bash
mkdir -p ~/foxy_ws/src

for package in driftmodel_msg dagger_data_collection rc_interface dagger_learning; do
  ln -s ~/autonomous-rc-drift/foxy/laptop/$package ~/foxy_ws/src/$package
done

# Optional: legacy Foxy driftmodel package ported from Noetic:
# ln -s ~/autonomous-rc-drift/foxy/laptop/driftmodel ~/foxy_ws/src/driftmodel
```

Install the dependencies and build. PyTorch is not covered by rosdep. The training
and inference code was tested with PyTorch 2.15 (CPU) on a newer Python than
Ubuntu 20.04's 3.8, so report any install or `torch.load` problem on Python 3.8.

```bash
cd ~/foxy_ws
rosdep install --from-paths src --ignore-src -r -y
pip3 install torch

colcon build
source install/setup.bash
```

Check that the new message was built, then record a session (start the Raspberry Pi
sensor publishers first and power the STM32 board):

```bash
ros2 interface show driftmodel_msg/msg/PolicyInput

ros2 launch dagger_learning dagger.launch.py mode:=record \
  output_dir:=~/dagger_data serial_port:=/dev/ACMSTM32
```

Press Ctrl+C to stop; the session manager then builds the dataset. Splitting,
training, evaluation and live inference are described in the
[`dagger_learning` README](laptop/dagger_learning/README.md).

### Raspberry Pi 4

Clone only the Raspberry Pi-side ROS 2 packages:

```bash
cd ~
git clone -b foxy https://github.com/khds97/autonomous-rc-drift.git

cd ~/autonomous-rc-drift
git sparse-checkout init --cone
git sparse-checkout set foxy/RPi4
```

Create the ROS 2 workspace and link the packages:

```bash
mkdir -p ~/foxy_ws/src

ln -s ~/autonomous-rc-drift/foxy/RPi4/driftmodel_msg \
  ~/foxy_ws/src/driftmodel_msg
ln -s ~/autonomous-rc-drift/foxy/RPi4/driftmodel \
  ~/foxy_ws/src/driftmodel
```

Install pigpio, then build the packages. `driftmodel` depends on `driftmodel_msg`, which colcon builds first:

```bash
sudo apt install pigpio libpigpiod-if-dev

cd ~/foxy_ws
colcon build --packages-up-to driftmodel
source install/setup.bash
```

Start the pigpio daemon and launch the vehicle sensor node:

```bash
sudo pigpiod
ros2 launch driftmodel driftmodel.launch.py
```

The Raspberry Pi and the laptop each have a `driftmodel_msg` package. Their `Sensors.msg` files must stay identical. See the [`driftmodel`](RPi4/driftmodel/README.md) and [`driftmodel_msg`](RPi4/driftmodel_msg/README.md) READMEs for the parameters, pins and troubleshooting.

For the camera and IMU package build and run instructions, see [RPi4 README](RPi4/README.md).

### Updating an existing sparse checkout

After new commits are pushed to the `foxy` branch, update the checkout on the relevant device. The sparse-checkout selection is retained:

```bash
cd ~/autonomous-rc-drift
git pull origin foxy

cd ~/foxy_ws
colcon build
source install/setup.bash
```

The sparse-checkout selection is retained, so the laptop continues to populate `foxy/laptop` and the Raspberry Pi continues to populate `foxy/RPi4`.

### STM32 controller

The `foxy/controller/` directory contains STM32CubeIDE firmware, not a ROS 2 package. It is kept in the same repository for version control, but it is not added to the ROS 2 workspace with `colcon`. Open the STM32 project in STM32CubeIDE and build/flash it separately.

## Running the learning code

Use the `dagger_learning` package: record sessions, split them, train, evaluate, and run
live inference as described in its [README](laptop/dagger_learning/README.md). Today this is
behavior cloning on operator-labeled rows. The HG-DAgger collection and
aggregation workflow uses the STM32 control-source flag to retain only stable
RC/operator labels, tags manual takeover episodes, and re-trains from scratch on
the original demonstrations plus all supplied takeover sessions. Automatic
uncertainty-based takeover alerts are not implemented. An opt-in command bridge
(`drive:=true`, in `rc_interface`) sends the policy action to the STM32 with
clamping and stale-command fail-safes; without it predictions are
observation-only.

### Legacy Foxy driftmodel package (ported from Noetic)

This is ROS 2 Foxy code adapted from the earlier Noetic prototype. It remains in the Foxy branch for reference and for its older workflow, but it is separate from the current `dagger_learning` pipeline described above.
DAgger is started by the `pose_flag` node (it runs `dagger.py`) or directly with
`ros2 run driftmodel dagger.py`. Offline training: `ros2 run driftmodel train_agent.py <model_path> --data_dir <dir>`.
Data and models go to `~/driftmodel/data` and `~/driftmodel/dagger_models` by default.
The legacy laptop node is started with `ros2 launch driftmodel driftmodel.launch.py serial_port:=/dev/ACMSTM32 use_rviz:=true`.

Sensor node parameters: `publish_rate_hz` (60), `speed_window_s` (0.1), `motor_counts_per_rev` (6), `magnets_per_wheel` (8), `rpm_timeout_s` (0.5).

## Problems found in the Noetic prototype and what changed

I reviewed the Noetic code together with its recorded dataset (12,401 samples, 4 episodes). "Measured" means computed from the dataset, "code" means read from the source only.

### Data and learning

- **`tire_pwm` can leak steering information** (measured on the historical Noetic dataset). It is correlated with the steering action (-0.64); in a 5-fold temporal cross-validation the steering MSE was 0.069 with it and 0.167 without it, while a mean predictor scored 0.19. The current Foxy policy includes `tire_pwm` by default as a vehicle input; `train_policy.py --exclude-tire-pwm` supports an explicit ablation. Its usefulness must be re-evaluated on moving-car data before deciding whether to keep it.
- **Throttle was split into two channels** (measured). `forward` and `brake` come from one voltage split at about 1.8 V, and the inactive channel is stored as 0, which is not a real value. *Now:* one throttle value, so the action has 2 values (steer, throttle).
- **IMU acceleration was never recorded** (measured). `ax/ay/az` were filled from the angular velocity. *Now:* fixed mapping; the old dataset cannot be used and the loaders reject it.
- **State and action were misaligned** (code). The action was read after a 0.1 s sleep, so it was paired with a state about 0.2 s older. *Now:* states and actions are joined by time stamp with `ApproximateTimeSynchronizer`.
- **Almost no DAgger relabeling** (measured on the historical Noetic dataset). Only 162 of 12,401 samples (1.3%) contained the intended autonomous-state labels; the remaining data was almost entirely manual driving. **Current Foxy action semantics:** `rc_interface` records the steering/throttle values reported by the STM32. Their meaning depends on the active control source: in transmitter mode, they are the operator's stick ADC values; in laptop-control mode, they are the laptop's policy commands represented by the STM32 DAC values. This is expected behavior for the hardware's switched control path, not a firmware defect. The dataset and training pipeline must use the control-source flag to distinguish human expert actions from policy actions; laptop-mode DAC values must not be mislabeled as human demonstrations. Manual takeover samples recorded after switching back to transmitter control contain the operator's stick inputs and can serve as expert-labeled data, provided the control-source flag and transition timestamps are recorded correctly.
- **The dataset was overwritten at every start** (code), so aggregation only worked inside one run. *Now:* new samples are appended.
- **Training setup** (measured). SGD without shuffling gave a validation error about equal to the mean predictor. Adam lowered the mean error from about 0.44 to 0.31 in the same cross-validation. *Now:* Adam, shuffled batches, and the result is reported next to two baselines (training mean, and "repeat the previous action", steering MSE 0.028).
- **Scaler not saved with the model** (code). *Now:* `model_N.pth` and `model_N_scaler.pkl` are saved together, and actions are de-normalized at inference.

### Sensing

- **Wheel speed** (code, and measured for the coarse values). The counters were cleared every publish cycle (about 34 Hz) but the speed was computed only once per 100 ms, so it was probably about 3 times too low and repeated. `rpm` had only 28 distinct values and `rl_speed`/`rr_speed` only 14. *Now:* each wheel speed comes from the time between two magnet passes (8 magnets, one hall sensor per wheel, falling edges only) and is 0 after `rpm_timeout_s` without a pulse. Pins: FL 19, FR 5, RL 13, RR 6. The motor speed is a rate over a sliding window of real elapsed time.
- **No direction on the wheels** (code, measured). The callbacks only counted up. With one sensor per wheel the direction can not be measured, so wheel speeds are unsigned.
- **ADC scale** (code). The ADS1115 was configured for +-2.048 V but converted with the +-6.144 V step (current about 3 times too high), and a small negative reading turned into about 12 V. *Now:* correct scale, signed value.
- **Unsynchronized counters** (code). The pigpio callback thread and the main loop shared plain variables. *Now:* `std::atomic` for the motor counter, the wheel pulse time/period and the PWM width.
- **Wrong object in the pigpio callbacks** (code). `driver.cpp` passed the `driver` pointer as callback user data, but the callbacks cast it to `wheelSpeed*` / `pwm*`. *Now:* each callback gets its own object.

### Command interface and safety

- **Serial parser** (code). It read integers into `bool` variables with `%d` (writes outside the variable) and used only the first line of the received bytes. *Now:* the newest complete line is parsed.
- **Command limits** (code). The `else if` chain clamped only one value per call and had a typo (`throttle = 0`). *Now:* every value is clamped to 0..3.3 V.
- **No stop command between episodes** (code). While the model trains, the last command stayed active unless the firmware has a timeout. *Now:* a neutral command is sent when an episode ends or the program stops. A firmware-side timeout is still recommended.
- **`driver::init()` / `deinit()`** returned `int` without a return value. *Now:* they return status codes.

### Reproducibility

- Absolute paths such as `/home/ubuntu/ros_noetic_ws/...` were hard-coded in the DAgger script, the launcher node and the launch file. Now data and model directories are command-line options (default `~/driftmodel/`).
- Results should be reported with the baselines above and with repeatable driving tests, not only offline error.

## Preprocessing

16 of the 21 state values are standardized with `StandardScaler`, and both action values are standardized and de-normalized at inference. `pz` and the quaternion are left unscaled because their spread is small or already bounded. In a temporal cross-validation the choice for these columns changed the error by less than the seed-to-seed spread, so it is a design choice, not a measured gain. The physical meaning of the `pz` axis was not checked.

## Notes

- Wheel speeds are `60e6 / (period_us * magnets_per_wheel)`. With 8 magnets and a 0.5 s timeout, speeds below about 15 rpm read 0. A single period is not averaged, so uneven magnet spacing shows up as jitter.
- `Sensors.msg` also carries `fl_speed` / `fr_speed`, but the model still uses only `rl_speed` / `rr_speed` (21 features).
- `motor_counts_per_rev = 6` is an assumption (6 steps per electrical revolution, not multiplied by the pole pairs). Check it against the motor.
- The hall pins use the internal pull-up.
- The PWM measurement is on GPIO 21 (`TIRE`, defined in `driver.cpp`), as in the Noetic version.
- `step()` waits up to 1.0 s (`sample_timeout`) for new data, and the DAgger loop stops after 20 timeouts in a row.

## Testing

The table separates component checks, data-pipeline checks, and full vehicle integration. A successful software or dataset-pipeline test does not establish that the complete RC car is ready for autonomous driving.

| Part | Status |
|---|---|
| Raspberry Pi 4: `sensor_publisher` | Merged package built and launched on the Pi. Fixed and rotating compressed camera streams and `/imu/data_raw` were captured for timestamp analysis; rates, stamp gaps, clock drift, and relative arrival behavior are documented above. The two cameras are not hardware-trigger synchronized, and the physical camera-to-IMU offset has not been measured. |
| Vehicle sensor algorithms (`wheelSpeed.hpp`) | PC unit tests with synthetic pulses cover 600–3000 rpm, tick wrap, timeout, late pulse, four wheels at different speeds, and zero speed on stop. On-car measurement accuracy has not been verified. |
| `driver`, `pwm`, `ADS1115`, `I2Cdev` | Compiled with `-Wall -Wextra`. `driver` was linked and run against a stub pigpio. This does not verify the physical sensor hardware on the vehicle. |
| STM32 USB telemetry and `rc_interface` | USB CDC telemetry reception and direct expert-data recording on the laptop have been exercised. Transmitter/laptop command switching and complete vehicle safety behavior have not been validated end-to-end. |
| `dagger_data_collection` | C++ recorder built and exercised. It subscribes to both compressed camera topics, `/imu/data_raw`, and `/sensors`, and writes image payloads asynchronously with per-stream indexes and sensor CSV files. Sustained loss-free operation under all runtime loads has not been established. `stats.yaml` lists the largest stamp gap per stream, which shows message loss. |
| `dagger_learning` session manager | READY/START coordination of the sensor and expert recorders, shared session start, shutdown, and recorder completion handling have been exercised. Recorders now report READY only after their first data arrived (every sensor topic, a valid STM32 line). That change was tested with stand-in recorders and a stubbed ROS layer. A first bench session with the real Raspberry Pi sensors and the STM32 connected (car stationary) recorded and built a dataset of 8,326 samples that the dataset validator reported with 0 errors. |
| Dataset builder | Offline matching and generation of the dataset index have been exercised. Matching uses fixed-camera frames as anchors and applies independent timestamp tolerances to the other streams. |
| Dataset loader | Built and smoke-tested. Compressed fixed/rotating images decode through OpenCV, and IMU, vehicle telemetry, expert actions, flags, and time deltas can be loaded. |
| Dataset validator | Implemented structural checks, timestamp-match summaries, image byte-range checks, non-finite checks, per-field statistics, and categorical expert-flag counts. The latest categorical-flag output change still requires a fresh local run to confirm. Dataset semantics and suitability for training remain to be reviewed. |
| `tire_pwm_ablation.py` | Tested on synthetic sessions with and without a leak. It has not been run on a real session, so whether `tire_pwm` stays a model input is open. |
| Training pipeline (`dataset_split.py`, `train_policy.py`, `evaluate_policy.py`) | Run end to end with PyTorch on CPU on synthetic sessions: split, training with and without `tire_pwm`, evaluation against a training-mean baseline, and checkpoint inference giving the same outputs. It has not been run on real driving data; the only real session so far is almost entirely stationary, so it cannot tell whether the model learns to drive. |
| Live policy input and inference (`dagger.launch.py`, `policy_inference_node.py`) | The unified C++ node was built against a stubbed ROS layer with real JPEG data, a ThreadSanitizer run, and injected faults. The ROS 2 build, `ros2 launch` and the Python node have not been run, and end-to-end latency has not been measured. Predictions are published; by default nothing is sent to the STM32. |
| Policy command bridge (`rc_interface`, `drive:=true`) | The safety rules (`policy_command.py`) have a unit test, and the node was run against stand-in ROS and serial modules: nothing is written unless enabled, nothing while the operator drives, neutral on stale action or lost telemetry, clamping, ramp-in, neutral on shutdown, fatal stop on write failure. The ROS build, the launch file, a real serial port and the car have not been tried, and the camera-to-command latency has not been measured. |
| Legacy preprocessing, training, DAgger loop, and environment | Python tests used a fake serial port, fake environment, and stubbed ROS modules. Training was exercised on the historical Noetic dataset converted to the then-current format; this does not verify training on the current Foxy dataset. |
| Full vehicle integration and autonomous drifting | Not yet validated as an integrated system. Physical operation of the complete vehicle sensor path, STM32 command interface, laptop workflow, manual takeover, and autonomous drift behavior remains outstanding. |

## Related

- Repository overview: [`../README.md`](../README.md)
- Noetic implementation: `noetic` branch, `noetic/laptop/driftmodel/README.md`
