"""Inspect a completed DAgger session without modifying it."""

import argparse
import json
import os
import statistics

from .schema import CAMERAS, read_samples


def summarize(rows, paths):
    if not rows:
        raise ValueError("No samples found in dataset/samples.csv")
    report = {
        "format_version": 1,
        "session_dir": paths["root"],
        "sample_count": len(rows),
        "camera_data_bytes": {},
        "expert_label_valid_count": 0,
        "mode_flag_counts": {},
        "intervention_ids": {},
        "timestamp_range_ns": {},
        "alignment_abs_ms": {},
        "numeric_fields": {},
    }
    for camera in CAMERAS:
        key = camera + "_data"
        report["camera_data_bytes"][camera] = os.path.getsize(paths[key])
    for row in rows:
        if int(row["expert_label_valid"]) == 1:
            report["expert_label_valid_count"] += 1
        for field in ("mode_flag", "intervention_id"):
            if field in row:
                value = str(row[field])
                report_key = "mode_flag_counts" if field == "mode_flag" else "intervention_ids"
                report[report_key][value] = report[report_key].get(value, 0) + 1
    anchors = [int(row["anchor_receive_ns"]) for row in rows]
    report["timestamp_range_ns"] = {"first": min(anchors), "last": max(anchors)}
    for name, (field, _tolerance) in {
        "rotating": ("rotating_delta_ns", 50_000_000),
        "imu": ("imu_delta_ns", 10_000_000),
        "sensors": ("sensors_delta_ns", 20_000_000),
        "expert": ("expert_delta_ns", 15_000_000),
    }.items():
        values = [abs(int(row[field])) / 1e6 for row in rows]
        report["alignment_abs_ms"][name] = {
            "mean": statistics.fmean(values) if hasattr(statistics, "fmean") else statistics.mean(values),
            "p95": sorted(values)[min(len(values) - 1, int(0.95 * len(values)))],
            "max": max(values),
        }
    for field in ("accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z",
                  "rpm", "tire_pwm", "fl_speed", "fr_speed", "rl_speed", "rr_speed",
                  "current", "steer_voltage", "throttle_voltage"):
        values = [float(row[field]) for row in rows]
        finite = [value for value in values if value == value and abs(value) != float("inf")]
        report["numeric_fields"][field] = {
            "finite_count": len(finite),
            "nonfinite_count": len(values) - len(finite),
            "min": min(finite) if finite else None,
            "max": max(finite) if finite else None,
        }
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True)
    parser.add_argument("--output")
    args = parser.parse_args()
    paths, rows = read_samples(args.session_dir)
    report = summarize(rows, paths)
    rendered = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, "w") as stream:
            stream.write(rendered + "\n")
    print(rendered)


if __name__ == "__main__":
    main()
