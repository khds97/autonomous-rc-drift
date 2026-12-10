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

Run this node as part of the unified session manager, not separately:
`ros2 run dagger_learning session_manager.py`

## Policy command output (optional)

The node is the only owner of the STM32 serial port, so it also sends the
policy action to the board. This is off by default; nothing is ever written to
the port unless `enable_policy_output:=true` is set (the launch file does that
for `drive:=true`).

| Parameter | Default | Meaning |
| --- | --- | --- |
| `record` | `true` | `false` reads telemetry only and needs no `session_dir` (live driving without a session) |
| `enable_policy_output` | `false` | forward `policy_topic` to the STM32 |
| `policy_topic` | `/dagger/policy_action` | `std_msgs/Float32MultiArray`, `[steer_volts, throttle_volts]` |
| `command_rate_hz` | `50.0` | send rate; at least 10 so the 200 ms firmware timeout is never reached |
| `max_action_age_s` | `0.15` | an older action is replaced by neutral |
| `max_telemetry_age_s` | `0.5` | without newer STM32 telemetry the bridge sends neutral |
| `steer_min_v`, `steer_max_v`, `throttle_min_v`, `throttle_max_v` | `0.0`, `3.3` | allowed voltage window, inside the DAC range |
| `max_steer_step_v`, `max_throttle_step_v` | `0.0` | largest change per command, `0.0` = off |

The rules are implemented in `src/policy_command.py` without any ROS or serial
code. The bridge sends nothing while the STM32 reports operator mode, sends
neutral when the action or the telemetry is too old, clamps values to the
window, rejects malformed actions, and sends neutral when the node stops. The
firmware additionally applies laptop commands only while the physical switch
selects the laptop. Settings are checked before the port is opened.

Hardware-free test: `ros2 run rc_interface policy_command_smoke_test.py`. The
node itself was exercised with stand-in ROS and serial modules only.
