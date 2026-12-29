"""Export reviewed events as image-grounded VQA JSONL records."""

import argparse
import json
import os

from .schema import FAILURE_TYPES, read_samples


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


def sensor_summary(rows):
    fields = ("accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z",
              "rpm", "tire_pwm", "fl_speed", "fr_speed", "rl_speed", "rr_speed",
              "current", "steer_voltage", "throttle_voltage")
    summary = {}
    for field in fields:
        values = [float(row[field]) for row in rows]
        finite = [value for value in values if value == value and abs(value) != float("inf")]
        if finite:
            summary[field] = {
                "min": min(finite), "max": max(finite),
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


def export_events(session_dir, annotations_path, output_dir):
    paths, rows = read_samples(session_dir)
    by_index = {int(row["sample_index"]): row for row in rows}
    os.makedirs(output_dir, exist_ok=True)
    image_dir = os.path.join(output_dir, "images")
    os.makedirs(image_dir, exist_ok=True)
    records = []
    with open(annotations_path, "r") as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            event = json.loads(line)
            if event.get("review_status") != "reviewed":
                continue
            failure_type = event.get("failure_type", "unknown")
            if failure_type not in FAILURE_TYPES or failure_type == "unknown":
                continue
            if not event.get("explanation", "").strip():
                continue
            start = int(event["start_sample_index"])
            end = int(event["end_sample_index"])
            if start > end or start not in by_index or end not in by_index:
                raise ValueError("Invalid sample range at annotation line {}".format(line_number))
            selected = [by_index[start], by_index[end]]
            images = []
            for row_number, row in enumerate(selected):
                for camera in ("fixed", "rotating"):
                    filename = "{}_{}_{}.jpg".format(event["event_id"], row_number, camera)
                    relative = os.path.join("images", filename)
                    payload = read_payload(
                        paths[camera + "_data"], int(row[camera + "_offset"]),
                        int(row[camera + "_length"]))
                    decode_jpeg(payload, os.path.join(output_dir, relative))
                    images.append(relative)
            window_rows = [row for row in rows if start <= int(row["sample_index"]) <= end]
            records.append({
                "format_version": 1,
                "event_id": event["event_id"],
                "session_id": os.path.basename(os.path.abspath(session_dir)),
                "images": images,
                "sensor_state_summary": sensor_summary(window_rows),
                "question": "Describe the driving outcome and identify the failure type using only the visual and sensor evidence.",
                "answer": {
                    "failure_type": failure_type,
                    "evidence": event.get("evidence", []),
                    "explanation": event["explanation"].strip(),
                },
            })
    output_path = os.path.abspath(os.path.join(output_dir, "vqa.jsonl"))
    with open(output_path, "w") as stream:
        for record in records:
            stream.write(json.dumps(record, ensure_ascii=False) + chr(10))
    session_id = os.path.basename(os.path.abspath(session_dir))
    manifest = {
        "format_version": 1,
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
    args = parser.parse_args()
    export_events(args.session_dir, args.annotations, args.output_dir)


if __name__ == "__main__":
    main()
