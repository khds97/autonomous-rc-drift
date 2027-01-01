"""Export reviewed temporal events as image-grounded VQA JSONL records."""

import argparse
import json
import math
import os

from .annotation import validate_annotation
from .schema import FAILURE_TYPES, IMU_FIELDS, VEHICLE_FIELDS, EXPERT_FIELDS, read_samples


def decode_jpeg(payload, output_path):
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise RuntimeError("Install optional image dependencies: pip install -e '.[images]'") from exc
    image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError("Could not decode camera JPEG payload")
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
    elif image.shape[2] == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    else:
        raise ValueError("Unsupported decoded image shape: {}".format(image.shape))
    from PIL import Image
    Image.fromarray(image).save(output_path, format="JPEG", quality=95)


def read_payload(data_path, offset, length):
    if offset < 0 or length <= 0:
        raise ValueError("Invalid image byte range")
    with open(data_path, "rb") as stream:
        stream.seek(offset)
        payload = stream.read(length)
    if len(payload) != length:
        raise IOError("Incomplete camera payload: expected {}, received {}".format(
            length, len(payload)))
    return payload


def _number(row, field):
    try:
        value = float(row[field])
    except (KeyError, TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _evenly_spaced(rows, max_frames):
    if max_frames < 2:
        raise ValueError("max_frames must be at least 2")
    if len(rows) <= max_frames:
        return rows
    last = len(rows) - 1
    indices = []
    for position in range(max_frames):
        index = int(round(position * last / float(max_frames - 1)))
        if not indices or index != indices[-1]:
            indices.append(index)
    return [rows[index] for index in indices]


def sensor_summary(rows):
    fields = IMU_FIELDS + VEHICLE_FIELDS + EXPERT_FIELDS
    summary = {}
    for field in fields:
        values = [_number(row, field) for row in rows]
        finite = [value for value in values if value is not None]
        if finite:
            summary[field] = {
                "min": min(finite),
                "max": max(finite),
                "mean": sum(finite) / len(finite),
            }
    summary["control_source_counts"] = {
        "operator_transmitter_mode_0": sum(int(row["mode_flag"]) == 0 for row in rows),
        "laptop_dac_mode_1": sum(int(row["mode_flag"]) == 1 for row in rows),
    }
    summary["valid_human_expert_label_samples"] = sum(
        int(row.get("expert_label_valid", 0)) == 1 for row in rows
    )
    return summary


def sensor_sequence(rows):
    """Keep per-sample temporal values and never merge operator/policy controls."""
    result = []
    for row in rows:
        mode = int(row["mode_flag"])
        result.append({
            "sample_index": int(row["sample_index"]),
            "anchor_receive_ns": int(row["anchor_receive_ns"]),
            "alignment_delta_ns": {
                "rotating": int(row["rotating_delta_ns"]),
                "imu": int(row["imu_delta_ns"]),
                "sensors": int(row["sensors_delta_ns"]),
                "expert": int(row["expert_delta_ns"]),
            },
            "imu": {field: _number(row, field) for field in IMU_FIELDS},
            "vehicle": {field: _number(row, field) for field in VEHICLE_FIELDS},
            "control": {
                "source": "operator_transmitter" if mode == 0 else "laptop_dac",
                "mode_flag": mode,
                "expert_label_valid": int(row.get("expert_label_valid", 0)) == 1,
                "steer_voltage": _number(row, "steer_voltage"),
                "throttle_voltage": _number(row, "throttle_voltage"),
            },
        })
    return result


def _event_rows(event, rows, by_index, line_number):
    if event.get("sample_indices"):
        try:
            indices = [int(value) for value in event["sample_indices"]]
        except (TypeError, ValueError):
            raise ValueError("Invalid sample_indices at annotation line {}".format(line_number))
        if not indices or len(indices) != len(set(indices)):
            raise ValueError("Empty or duplicate sample_indices at annotation line {}".format(line_number))
        missing = [index for index in indices if index not in by_index]
        if missing:
            raise ValueError("Unknown sample index at annotation line {}".format(line_number))
        selected = [by_index[index] for index in indices]
    else:
        start = int(event["start_sample_index"])
        end = int(event["end_sample_index"])
        if start > end or start not in by_index or end not in by_index:
            raise ValueError("Invalid sample range at annotation line {}".format(line_number))
        selected = [row for row in rows if start <= int(row["sample_index"]) <= end]
    selected.sort(key=lambda row: int(row["anchor_receive_ns"]))
    if len(selected) < 2:
        raise ValueError("Event must contain at least two samples at annotation line {}".format(line_number))
    return selected


def export_events(session_dir, annotations_path, output_dir, max_frames=8):
    paths, rows = read_samples(session_dir)
    by_index = {int(row["sample_index"]): row for row in rows}
    if len(by_index) != len(rows):
        raise ValueError("Duplicate sample_index values in samples.csv")
    os.makedirs(output_dir, exist_ok=True)
    image_dir = os.path.join(output_dir, "images")
    os.makedirs(image_dir, exist_ok=True)
    records = []

    with open(annotations_path, "r") as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            event = json.loads(line)
            errors = validate_annotation(event)
            if errors:
                raise ValueError("Invalid annotation at line {}: {}".format(
                    line_number, "; ".join(errors)))
            if event.get("review_status") != "reviewed":
                continue
            failure_type = event.get("failure_type", "unknown")
            if failure_type not in FAILURE_TYPES or failure_type == "unknown":
                continue
            if not event.get("explanation", "").strip():
                continue

            window_rows = _event_rows(event, rows, by_index, line_number)
            frame_rows = _evenly_spaced(window_rows, max_frames)
            frames = []
            images = []
            event_id = event["event_id"]

            for row_number, row in enumerate(frame_rows):
                for camera in ("fixed", "rotating"):
                    filename = "{}_{:02d}_{}.jpg".format(event_id, row_number, camera)
                    relative = os.path.join("images", filename)
                    payload = read_payload(
                        paths[camera + "_data"], int(row[camera + "_offset"]),
                        int(row[camera + "_length"]))
                    decode_jpeg(payload, os.path.join(output_dir, relative))
                    frames.append({
                        "camera": camera,
                        "image": relative,
                        "sample_index": int(row["sample_index"]),
                        "anchor_receive_ns": int(row["anchor_receive_ns"]),
                        "alignment_delta_ns": (
                            0 if camera == "fixed" else int(row["rotating_delta_ns"])
                        ),
                    })
                    images.append(relative)

            records.append({
                "format_version": 2,
                "event_id": event_id,
                "session_id": os.path.basename(os.path.abspath(session_dir)),
                "time_reference": "anchor_receive_ns; alignment deltas are stored separately",
                "event_window": {
                    "start_receive_ns": int(window_rows[0]["anchor_receive_ns"]),
                    "end_receive_ns": int(window_rows[-1]["anchor_receive_ns"]),
                    "sample_count": len(window_rows),
                },
                "frames": frames,
                "images": images,
                "sensor_sequence": sensor_sequence(window_rows),
                "sensor_state_summary": sensor_summary(window_rows),
                "question": (
                    "Describe the driving outcome. Separate directly observed visual "
                    "and sensor evidence from the inferred failure type and possible causes."
                ),
                "answer": {
                    "failure_type": failure_type,
                    "observation": event.get("observation", []),
                    "evidence": event.get("evidence", []),
                    "cause_hypotheses": event.get("cause_hypotheses", []),
                    "explanation": event["explanation"].strip(),
                },
            })

    output_path = os.path.abspath(os.path.join(output_dir, "vqa.jsonl"))
    with open(output_path, "w") as stream:
        for record in records:
            stream.write(json.dumps(record, ensure_ascii=False) + chr(10))
    session_id = os.path.basename(os.path.abspath(session_dir))
    manifest = {
        "format_version": 2,
        "sessions": [session_id] if records else [],
        "datasets": ([{
            "session_id": session_id,
            "records_file": output_path,
            "record_count": len(records),
        }] if records else []),
    }
    with open(os.path.join(output_dir, "manifest.json"), "w") as stream:
        json.dump(manifest, stream, indent=2)
        stream.write(chr(10))
    print("Exported {} reviewed VQA records to {}".format(len(records), output_path))
    return output_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True)
    parser.add_argument("--annotations", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--max-frames", type=int, default=8)
    args = parser.parse_args()
    export_events(args.session_dir, args.annotations, args.output_dir, args.max_frames)


if __name__ == "__main__":
    main()
