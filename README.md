# Autonomous RC Drift Car

A 1/10-scale autonomous RC drift car project focused on vehicle-state estimation, motion control, and learning-based autonomous drifting.

Inspired first by the drifting culture portrayed in *Initial D* and later by Stanford's autonomous drifting DeLorean, Marty, this project explores how a small RC car can learn to drift autonomously using onboard cameras and vehicle sensors.

## Project Overview

The goal of this project is to develop an RC car that can perform controlled drifting maneuvers autonomously. The system combines vehicle sensor data, ROS-based communication, and learning-based control.

The repository contains development work across different ROS environments:

- **Foxy** (this branch): ROS 2 version of the Raspberry Pi sensor packages, the STM32 controller firmware and the laptop-side learning pipeline.
- **Noetic** (`noetic` branch): ROS 1 prototype, including the imitation-learning-based drift control package.

## Problem and Approach

**The problem.** In a drift the heading of the car and its direction of travel differ; the angle between them is the slip angle. A 1/10-scale car has no GPS indoors, so this angle cannot be read from a sensor directly, and the tire and surface dynamics are hard to describe with a hand-made model. Two questions follow:

1. How can the slip angle be measured on a small car indoors?
2. How can a controller be built without a dynamics model?

**Slip angle from two cameras.** The idea comes from Stanford's autonomous drifting DeLorean ("Marty"), which compared the directions given by two RTK GPS receivers. Here a fixed camera gives the heading reference and a second camera on a servo follows the steering, so it looks along the direction the wheels point. The difference between the optical-flow directions of the two cameras is meant to give the slip angle. The rotating camera shares the gyro-corrected steering signal with the front servo through a Y-cable, so no extra control code is needed.

**State from low-cost sensors.** An ISM330DHCX IMU, per-wheel hall sensors, the motor hall signals and a current sensor feed the state vector. Motor current is included as an estimate of the motor torque.

**Learning and data aggregation.** The current Foxy pipeline starts with behavior-cloning demonstrations and supports human-guided DAgger (HG-DAgger): the policy can drive through an opt-in command bridge, and the operator can take control with the physical switch. Operator-labeled takeover episodes are identified and kept separate during train/validation/test splitting to reduce leakage between adjacent frames. The current policy uses two grayscale camera images together with IMU and vehicle telemetry; its training and deployment workflow is documented in [`dagger_learning`](foxy/laptop/dagger_learning/README.md).

**The hardware interface.** An STM32 board sits between the transmitter and the car. A multiplexer selects either the transmitter signals or the two DAC outputs driven by the laptop, so the human can take over with a switch. A second switch gives a punishment signal for the reward.

### What is implemented

| Part | Status |
|---|---|
| Camera streaming (fixed and rotating) | Built and verified on the Raspberry Pi |
| IMU raw accelerometer and gyroscope publisher | Built and run on the Raspberry Pi; startup bias calibration is not applied by `sensor_publisher` |
| Vehicle sensor node (wheel speed, motor speed, current) | Unit-tested on a PC, not run on the car |
| STM32 controller firmware (multiplexer, DACs, USB) | Source in this repository, not tested with the laptop |
| State synchronization, preprocessing, training and DAgger loop | Tested on a PC with fake inputs |
| DAgger run on the car | Not done yet |

## System Architecture

![ROS 2 Foxy system architecture](foxy/assets/system-architecture.svg)

### Hardware Setup

![Autonomous RC drift car hardware setup](foxy/images/structure.jpg)

The Raspberry Pi 4 publishes vehicle telemetry and camera/IMU data over ROS 2 DDS. On the laptop, `dagger_data_collection` records camera, IMU and vehicle telemetry, `rc_interface` records STM32 steering/throttle telemetry over USB, and `dagger_learning` manages both recorders as one session. The STM32F401CCU6 provides the USB-connected RC transmitter signal interface. Full vehicle-system integration has not yet been validated.

The Raspberry Pi and the laptop exchange the ROS 2 topics over the network (Wi-Fi).

| Topic | Message | Source | Rate |
|---|---|---|---|
| `/camera/fixed/image_raw/compressed`, `/camera/rotating/image_raw/compressed` | `sensor_msgs/CompressedImage` (grayscale JPEG, 640 x 480 source) | `sensor_publisher` via `image_transport` | 30 FPS per camera (configured) |
| `/imu/data_raw`, `/imu/data_calibrated` | `sensor_msgs/Imu` | `sensor_publisher` | 208 Hz configured, about 221 Hz measured |
| `/sensors` | `driftmodel_msg/Sensors` (motor rpm, four wheel speeds, `tire_pwm`, current) | `driftmodel` | 60 Hz (configured) |

### ROS 2 QoS policy

The Raspberry Pi publishers use QoS profiles according to the data stream. Both camera topics use the ROS 2 sensor-data profile (**Best Effort**, Keep Last), prioritizing fresh frames over retransmission of stale images. `/imu/data_raw` also uses the sensor-data profile (**Best Effort**). `/sensors` uses the default depth-10 publisher QoS (**Reliable**). The laptop `dagger_data_collection` subscriptions use `SensorDataQoS`; these Best Effort subscriptions are compatible with both Best Effort and Reliable publishers. A Reliable subscription would not be compatible with a Best Effort camera or IMU publisher.

The current laptop workflow uses `dagger_learning` to coordinate one recording session: the C++ `dagger_data_collection` node records both compressed camera streams, `/imu/data_raw`, and `/sensors`, while `rc_interface` records STM32 steering/throttle telemetry and control-source flags over USB. The dataset builder aligns these streams offline; no `/ctrl_val` ROS topic is published.

## Verification

Verification is reported by development stage. Component and data-pipeline checks do not imply that the complete vehicle has been validated.

| Part | Condition | Success criterion | Result |
|---|---|---|---|
| Fixed and rotating camera publishers | Both cameras connected to the Raspberry Pi 4, 640 x 480 MJPG | Both compressed image topics publish at the configured rate | Both streams published at 30.00 Hz in a 246 s timestamp capture. No camera frame gaps were identified in that capture. Physical exposure synchronization between cameras has not been established. |
| Rotating camera mechanism | Steering operated from the transmitter | Rotating camera follows the front-wheel steering direction | Camera rotation was observed. Camera angle and tracking accuracy have not been measured; see [`sensor_publisher`](foxy/RPi4/sensor_publisher/README.md). |
| ISM330DHCX IMU publisher | IMU connected to the Raspberry Pi 4 | Raw accelerometer and gyroscope messages publish with data-ready timestamps | `/imu/data_raw` publishing was verified on the Pi. Startup bias calibration is not applied by this publisher. Physical camera-to-IMU synchronization has not been established. |
| Vehicle sensor algorithms | Synthetic motor and wheel pulses, including timeout and tick-wrap cases | Calculated speeds follow the supplied pulse timing | PC unit tests cover 600–3000 rpm, tick wrap, timeout, late pulse, four wheels at different speeds, and zero speed on stop. On-car sensor accuracy has not been verified. |
| STM32 firmware and USB interface | STM32 controller connected to the laptop | USB telemetry is received and recorded correctly; transmitter and laptop command paths operate safely | USB CDC reception and expert telemetry recording through `rc_interface` have been exercised. Full transmitter/laptop command switching and vehicle-level safety behavior have not been validated as an integrated system. |
| ROS 2 data collection | Laptop subscribes to both compressed camera topics, `/imu/data_raw`, and `/sensors` | All streams are received and written without blocking sensor callbacks | The C++ asynchronous recorder has been built and exercised. Per-stream binary image storage, CSV recording, and recorder statistics are implemented. This is a software-path check, not a guarantee of loss-free operation under every runtime load. |
| Session orchestration | Sensor recorder and STM32 USB recorder run as one session | Both recorders become ready before the shared start signal and shut down cleanly | READY/START coordination and session shutdown have been exercised through `dagger_learning`. |
| Dataset builder and loader | Completed recording session | Sensor records can be matched to fixed-camera anchors and loaded as training samples | Offline dataset construction and loader smoke tests have been run, including compressed-image decoding and loading of IMU, vehicle, and expert-action fields. No particular recording is treated here as a representative training dataset. |
| Dataset validation | Dataset generated by the builder | Structural integrity, timestamp matching, and field-level statistics are reported | Validation tooling checks sample matching, stream tolerances, image byte ranges, non-finite values, per-field distributions, and categorical expert flags. Dataset quality and label suitability still require review before training. |
| Behavior-cloning model, offline | Historical Noetic dataset (12,401 samples), 5-fold temporal cross-validation | Improve on simple baselines | Historical result: steering MSE 0.167 without `tire_pwm`, 0.19 for the mean predictor, and 0.028 for repeating the previous action. The model did not beat the previous-action baseline. This is not a result from the current Foxy dataset. |
| Full vehicle integration and autonomous drifting | Raspberry Pi, laptop, STM32, sensors, and RC car operating together | Reliable manual takeover, command path, and repeatable autonomous drift tests | Not yet validated as an integrated vehicle system. |

### Problems found along the way

The Noetic prototype was reviewed together with its recorded data. The main findings and what changed in this port are listed in [`foxy/README.md`](foxy/README.md#problems-found-in-the-noetic-prototype-and-what-changed). Examples:

- `tire_pwm` correlates with the steering label (-0.64) and can leak steering information. The current Foxy policy includes it by default as a vehicle input, so the pipeline provides an explicit `--exclude-tire-pwm` ablation. Its use should be decided from moving-car data, not the historical Noetic result alone.
- The wheel speed was computed from counters that were cleared every cycle, so it was too low and repeated. It is now computed from the time between magnet passes.
- Almost no DAgger labels came from the policy's own states (162 of 12,401 samples).

### Interpreting action labels by control source

The STM32 reports the values selected by the hardware's switched control path. In transmitter mode, it reports the operator's stick ADC values; in laptop-control mode, it reports the laptop's policy commands represented by the STM32 DAC values. This is expected behavior for the current hardware, not a firmware defect. The dataset pipeline must use the control-source flag to distinguish human expert actions from policy actions: transmitter-mode values can be used as human expert labels, while laptop-mode DAC values must not be mislabeled as human demonstrations. Takeover samples collected after switching back to transmitter control can provide expert labels, provided the control-source flag and transition timestamps are recorded correctly.

## Repository Structure

```text
.
└── foxy/
    ├── controller/  # STM32 transmitter interface firmware
    ├── RPi4/        # vehicle sensors, cameras, IMU and ROS messages
    └── laptop/      # learning pipeline, DAgger loop and ROS messages
```

The ROS 1 Noetic implementation is in the `noetic` branch (`noetic/`).

## Project Documentation

- Foxy version, device-specific setup, package details, testing status and known changes: [`foxy/README.md`](foxy/README.md)
- Raspberry Pi 4 packages, including camera and IMU setup: [`foxy/RPi4/README.md`](foxy/RPi4/README.md)
- Laptop packages and setup: [`foxy/laptop/README.md`](foxy/laptop/README.md)
- Noetic drift-control learning pipeline (state/action representation, ROS environment, neural-network model, DAgger workflow): `noetic/laptop/driftmodel/README.md` in the `noetic` branch

## Project Status

The merged Raspberry Pi `sensor_publisher` has been built and run, and the fixed camera, rotating camera, and IMU streams have been captured together for timestamp analysis. The laptop-side C++ recorder, STM32 telemetry recorder, session orchestration, dataset builder, and synthetic-data training/inference paths have been exercised to varying degrees. However, the full vehicle sensor path, physical command switching, real-serial policy output, and autonomous drifting have not been validated end to end. See [`foxy/README.md`](foxy/README.md#testing) for the component-by-component evidence and limitations.

See [Foxy Testing](foxy/README.md#testing) for component-level test details.
