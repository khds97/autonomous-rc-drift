# rc_interface

Owns the STM32 USB serial connection on the laptop and records expert-control labels.
It does not publish a `/ctrl_val` topic.

The node reuses the existing STM32 line protocol and records every complete valid
line read from the serial buffer. The steering and throttle values are the measured
controller voltages in volts; mode and punishment flags are stored with each sample.

Output:
```
<session_dir>/
└── expert_data/
    ├── ctrl_val.csv
    └── stats.yaml
```

CSV columns:
`receive_ns,seq,stm_ms,steer_voltage,mode_flag,throttle_voltage,punishment_flag`

Run this package through the unified launch workflow, not as a standalone recorder:

```bash
ros2 launch dagger_learning dagger.launch.py mode:=record \
  output_dir:=~/ros2_ws/dagger_data serial_port:=/dev/ACMSTM32
```

The session manager waits for valid sensor and STM32 data, coordinates a shared
start marker, and stops both recorders together. See the [dagger_learning README](../dagger_learning/README.md) for inference, training, evaluation, and HG-DAgger.

## Policy command output (optional)

The node is the only owner of the STM32 serial port, so it also sends the
policy action to the board. This is off by default; nothing is ever written to
the port unless `enable_policy_output:=true` is set (the launch file does that
for `drive:=true`).

| Parameter | Default | Meaning |
| --- | --- | --- |
| `record` | `true` | `false` reads telemetry only and needs no `session_dir` (live driving without a session) |
| `enable_policy_output` | `false` | forward `policy_topic` to the STM32 |
| `policy_topic` | `/dagger/policy_action` | `driftmodel_msg/msg/PolicyAction` with source header, `steer_voltage`, and `throttle_voltage` |
| `command_rate_hz` | `50.0` | send rate; at least 10 so the 200 ms firmware timeout is never reached |
| `max_action_age_s` | `0.15` | an older action is replaced by neutral |
| `max_telemetry_age_s` | `0.5` | without newer STM32 telemetry the bridge sends neutral |
| `steer_min_v`, `steer_max_v`, `throttle_min_v`, `throttle_max_v` | launch-configured | calibrated voltage window; all four bounds must be explicitly supplied before `drive:=true` |
| `max_steer_step_v`, `max_throttle_step_v` | `0.0` | largest change per command, `0.0` = off |

The rules are implemented in `src/policy_command.py` without any ROS or serial
code. The bridge rejects policy actions while the STM32 reports operator mode,
clears cached actions on takeover, and sends neutral until a fresh post-switch
policy frame arrives. It also sends neutral for stale actions or telemetry,
clamps values to the calibrated window, rejects malformed actions, and sends
neutral on shutdown. The firmware independently applies laptop commands only
while the physical selector is on the laptop/DAC path and falls back to neutral
if commands stop. Settings are checked before the port is opened. Do not use
the full DAC range as a substitute for measured vehicle-safe limits.

Hardware-free test: `ros2 run rc_interface policy_command_smoke_test.py`. The
node itself was exercised with stand-in ROS and serial modules only.
