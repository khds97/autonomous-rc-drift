"""Schema constants shared by the Driving VLM data tools."""

import csv
import os

FORMAT_VERSION = 1
CAMERAS = ("fixed", "rotating")
IMU_FIELDS = ("accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z")
VEHICLE_FIELDS = (
    "rpm", "tire_pwm", "fl_speed", "fr_speed", "rl_speed", "rr_speed", "current"
)
EXPERT_FIELDS = ("steer_voltage", "throttle_voltage")
ALIGNMENT_FIELDS = {
    "rotating": ("rotating_delta_ns", 50_000_000),
    "imu": ("imu_delta_ns", 10_000_000),
    "sensors": ("sensors_delta_ns", 20_000_000),
    "expert": ("expert_delta_ns", 15_000_000),
}
REQUIRED_SAMPLE_FIELDS = (
    "sample_index", "anchor_receive_ns",
    "fixed_offset", "fixed_length", "rotating_offset", "rotating_length",
    "expert_label_valid", "mode_flag",
) + IMU_FIELDS + VEHICLE_FIELDS + EXPERT_FIELDS + tuple(
    value[0] for value in ALIGNMENT_FIELDS.values()
)
FAILURE_TYPES = (
    "normal", "understeer", "oversteer", "spin",
    "collision", "track_departure", "unknown",
)


def session_paths(session_dir):
    root = os.path.abspath(os.path.expanduser(session_dir))
    return {
        "root": root,
        "samples": os.path.join(root, "dataset", "samples.csv"),
        "fixed_data": os.path.join(root, "sensor_data", "fixed_camera", "data.bin"),
        "rotating_data": os.path.join(root, "sensor_data", "rotating_camera", "data.bin"),
    }


def read_samples(session_dir):
    paths = session_paths(session_dir)
    with open(paths["samples"], "r", newline="") as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or []
        missing = [name for name in REQUIRED_SAMPLE_FIELDS if name not in fields]
        if missing:
            raise ValueError("samples.csv is missing required columns: {}".format(", ".join(missing)))
        rows = list(reader)
    return paths, rows
