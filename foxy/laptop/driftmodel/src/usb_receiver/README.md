# Legacy USB recorder

The previous `record.py` node periodically published `/ctrl_val`. It is no
longer installed or started by the laptop launch file.

Unified DAgger collection uses `rc_interface`, which owns the STM32 serial
connection and records each newly received valid line directly to
`expert_data/ctrl_val.csv`. It does not republish values on a ROS topic.
