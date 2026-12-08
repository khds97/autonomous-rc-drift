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
