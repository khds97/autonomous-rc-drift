"""Generate clearly synthetic RC-drift sessions and exercise the VLM data pipeline.

Synthetic labels and images are software fixtures only. They are not real driving
observations and must never be mixed into a research/training dataset.
"""
import argparse
import csv
import json
import os

from .events import make_events
from .inventory import summarize
from .manifest import combine_manifests
from .schema import REQUIRED_SAMPLE_FIELDS, read_samples
from .split import make_split, write_jsonl_splits
from .sync import validate
from .build_dataset import export_events


SYNTHETIC_FAILURES = ("understeer", "oversteer", "spin")


def _jpeg_bytes(camera, index, session_index, width=160, height=120):
    try:
        from PIL import Image, ImageDraw
        import io
    except ImportError as exc:
        raise RuntimeError("Install image dependencies: pip install -e '.[images]'") from exc

    image = Image.new("L", (width, height), 24 if camera == "fixed" else 34)
    draw = ImageDraw.Draw(image)
    # Track boundaries and a simple top-down RC-car marker. These graphics are
    # deliberately schematic and are not intended to resemble real camera data.
    draw.line((8, 8, 8, height - 8), fill=170, width=3)
    draw.line((width - 8, 8, width - 8, height - 8), fill=170, width=3)
    draw.line((8, height // 2, width - 8, height // 2), fill=65, width=1)
    x = width // 2 + ((index * 3 + session_index * 11) % 41) - 20
    y = height // 2 + (8 if camera == "rotating" else 0)
    draw.polygon([(x, y - 12), (x - 7, y + 9), (x + 7, y + 9)], fill=235)
    draw.ellipse((x - 3, y - 3, x + 3, y + 3), fill=20)
    draw.text((4, 3), "SYNTH {} {}".format(session_index, camera[:1]), fill=255)
    buffer = io.BytesIO()
    image.save(buffer, format="JPEG", quality=85)
    return buffer.getvalue()


def create_session(output_root, session_index, sample_count=90, sample_rate_hz=30):
    """Create one synthetic session using the existing DAgger binary/CSV layout."""
    if sample_count < sample_rate_hz * 2 + 2:
        raise ValueError("sample_count must cover at least a little more than 2 seconds")
    session_id = "synthetic_session_{:02d}".format(session_index)
    session_dir = os.path.join(output_root, session_id)
    fixed_dir = os.path.join(session_dir, "sensor_data", "fixed_camera")
    rotating_dir = os.path.join(session_dir, "sensor_data", "rotating_camera")
    dataset_dir = os.path.join(session_dir, "dataset")
    os.makedirs(fixed_dir, exist_ok=True)
    os.makedirs(rotating_dir, exist_ok=True)
    os.makedirs(dataset_dir, exist_ok=True)

    fields = list(REQUIRED_SAMPLE_FIELDS) + ["intervention_id"]
    rows = []
    camera_streams = {
        "fixed": open(os.path.join(fixed_dir, "data.bin"), "wb"),
        "rotating": open(os.path.join(rotating_dir, "data.bin"), "wb"),
    }
    try:
        for index in range(sample_count):
            row = {field: "0" for field in fields}
            row.update({
                "sample_index": str(index),
                "anchor_receive_ns": str(1_000_000_000 + int(index * 1e9 / sample_rate_hz)),
                "expert_label_valid": "1" if index % 5 != 0 else "0",
                "mode_flag": "0" if index % 5 != 0 else "1",
                "intervention_id": "1" if index % 5 != 0 else "0",
                "accel_x": "{:.5f}".format(0.03 * ((index % 7) - 3)),
                "accel_y": "{:.5f}".format(0.02 * ((index % 5) - 2)),
                "accel_z": "9.81000",
                "gyro_x": "0.00100",
                "gyro_y": "0.00200",
                "gyro_z": "{:.5f}".format(0.01 * ((index % 9) - 4)),
                "rpm": str(8000 + (index % 20) * 35),
                "tire_pwm": str(1200 + (index % 15) * 4),
                "fl_speed": "{:.3f}".format(1.1 + (index % 8) * 0.03),
                "fr_speed": "{:.3f}".format(1.2 + (index % 7) * 0.03),
                "rl_speed": "{:.3f}".format(1.0 + (index % 6) * 0.03),
                "rr_speed": "{:.3f}".format(1.1 + (index % 9) * 0.02),
                "current": "{:.3f}".format(1.5 + (index % 6) * 0.1),
                "steer_voltage": "{:.4f}".format(1.51 + 0.05 * ((index % 9) - 4)),
                "throttle_voltage": "{:.4f}".format(1.82 + 0.03 * (index % 5)),
                "rotating_delta_ns": "1000000",
                "imu_delta_ns": "500000",
                "sensors_delta_ns": "800000",
                "expert_delta_ns": "700000",
            })
            for camera in ("fixed", "rotating"):
                payload = _jpeg_bytes(camera, index, session_index)
                stream = camera_streams[camera]
                row[camera + "_offset"] = str(stream.tell())
                row[camera + "_length"] = str(len(payload))
                stream.write(payload)
            rows.append(row)
    finally:
        for stream in camera_streams.values():
            stream.close()

    with open(os.path.join(dataset_dir, "samples.csv"), "w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    return session_dir


def run_pipeline(output_dir, sessions=3, sample_count=90, sample_rate_hz=30):
    """Create synthetic sessions, validate them, export VQA and write splits."""
    if sessions < 3:
        raise ValueError("At least three sessions are required for train/validation/test splits")
    output_dir = os.path.abspath(os.path.expanduser(output_dir))
    os.makedirs(output_dir, exist_ok=True)
    session_dirs = []
    dataset_dirs = []
    session_reports = []

    for index in range(sessions):
        session_dir = create_session(output_dir, index, sample_count, sample_rate_hz)
        session_dirs.append(session_dir)
        paths, rows = read_samples(session_dir)
        inventory = summarize(rows, paths)
        sync_report = validate(paths, rows)
        if sync_report["status"] != "passed":
            raise RuntimeError("Synthetic session failed sync validation: {}".format(session_dir))
        session_reports.append({
            "session_id": os.path.basename(session_dir),
            "sample_count": inventory["sample_count"],
            "sync_status": sync_report["status"],
        })

        annotation_dir = os.path.join(output_dir, "annotations")
        os.makedirs(annotation_dir, exist_ok=True)
        events = make_events(rows, window_seconds=2.0, stride_seconds=1.0)
        # Only the synthetic demo runner assigns fixture labels. Real event
        # proposals remain needs_review until a human annotator reviews them.
        if not events:
            raise RuntimeError("No event windows generated for {}".format(session_dir))
        failure = SYNTHETIC_FAILURES[index % len(SYNTHETIC_FAILURES)]
        events[0].update({
            "session_id": os.path.basename(session_dir),
            "review_status": "reviewed",
            "failure_type": failure,
            "observation": [{
                "source": "synthetic_fixture",
                "description": "Schematic synthetic image and generated sensor values; not a real observation.",
            }],
            "evidence": ["synthetic_fixture: schematic image and generated sensor values"],
            "cause_hypotheses": [],
            "confidence": "medium",
            "explanation": (
                "Synthetic demonstration annotation for {}. This is a software "
                "pipeline fixture, not an observed RC-car failure.".format(failure)
            ),
        })
        for event in events[1:]:
            event["session_id"] = os.path.basename(session_dir)
        annotation_path = os.path.join(annotation_dir, os.path.basename(session_dir) + ".jsonl")
        with open(annotation_path, "w") as stream:
            for event in events:
                stream.write(json.dumps(event, ensure_ascii=False) + "\n")

        dataset_dir = os.path.join(output_dir, "exports", os.path.basename(session_dir))
        export_events(session_dir, annotation_path, dataset_dir)
        dataset_dirs.append(dataset_dir)

    combined = combine_manifests(dataset_dirs)
    manifest_path = os.path.join(output_dir, "manifest.json")
    with open(manifest_path, "w") as stream:
        json.dump(combined, stream, indent=2)
        stream.write("\n")
    split = make_split(manifest_path, seed=42)
    split_dir = os.path.join(output_dir, "splits")
    record_counts = write_jsonl_splits(split, split_dir)
    split["record_counts"] = record_counts
    split_path = os.path.join(output_dir, "splits.json")
    with open(split_path, "w") as stream:
        json.dump(split, stream, indent=2)
        stream.write("\n")

    report = {
        "synthetic_only": True,
        "warning": "Do not mix synthetic fixtures with real driving observations or report them as real results.",
        "sessions": session_reports,
        "session_count": len(session_reports),
        "vqa_record_count": combined["record_count"],
        "split_record_counts": record_counts,
        "outputs": {
            "manifest": manifest_path,
            "splits": split_path,
            "split_jsonl_dir": split_dir,
        },
    }
    report_path = os.path.join(output_dir, "synthetic_pipeline_report.json")
    with open(report_path, "w") as stream:
        json.dump(report, stream, indent=2)
        stream.write("\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--sessions", type=int, default=3)
    parser.add_argument("--samples", type=int, default=90)
    parser.add_argument("--sample-rate", type=int, default=30)
    args = parser.parse_args()
    report = run_pipeline(args.output_dir, args.sessions, args.samples, args.sample_rate)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
