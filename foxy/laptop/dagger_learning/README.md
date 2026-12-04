# dagger_learning

The session manager starts the sensor recorder and STM32 expert recorder with the
same `session_id`, `session_dir`, and `start_time_ns`. It owns the session-level
`metadata.yaml` and forwards shutdown to both processes so their writer queues can
drain and files can close before the session is marked complete.

Run from a sourced ROS 2 Foxy laptop workspace:

```bash
ros2 run dagger_learning session_manager.py
```

Optional arguments:

```bash
ros2 run dagger_learning session_manager.py --output-dir ~/dagger_data --serial-port /dev/ACMSTM32
```

Press Ctrl+C to stop the session. A session is marked `completed` only when both
recorders exit cleanly; otherwise its metadata is marked `failed`.
