"""Validate timestamp ordering, alignment deltas, and camera byte ranges."""

import argparse
import json
import os

from .schema import ALIGNMENT_FIELDS, read_samples


def validate(paths, rows):
    errors = []
    previous = None
    data_sizes = {
        "fixed": os.path.getsize(paths["fixed_data"]),
        "rotating": os.path.getsize(paths["rotating_data"]),
    }
    max_abs = {name: 0 for name in ALIGNMENT_FIELDS}
    over_tolerance = {name: 0 for name in ALIGNMENT_FIELDS}
    for index, row in enumerate(rows):
        sample_index = int(row["sample_index"])
        if sample_index != index:
            errors.append("row {}: sample_index is {}".format(index, sample_index))
        anchor = int(row["anchor_receive_ns"])
        if previous is not None and anchor <= previous:
            errors.append("row {}: anchor_receive_ns is not strictly increasing".format(index))
        previous = anchor
        for camera in ("fixed", "rotating"):
            offset = int(row[camera + "_offset"])
            length = int(row[camera + "_length"])
            if offset < 0 or length <= 0 or offset + length > data_sizes[camera]:
                errors.append("row {}: invalid {} image byte range".format(index, camera))
        for name, (field, tolerance_ns) in ALIGNMENT_FIELDS.items():
            delta = abs(int(row[field]))
            max_abs[name] = max(max_abs[name], delta)
            if delta > tolerance_ns:
                over_tolerance[name] += 1
                errors.append("row {}: {} delta {} ns exceeds {} ns".format(
                    index, name, delta, tolerance_ns))
    return {
        "session_dir": paths["root"],
        "sample_count": len(rows),
        "camera_data_bytes": data_sizes,
        "max_abs_delta_ms": {key: value / 1e6 for key, value in max_abs.items()},
        "over_tolerance_counts": over_tolerance,
        "error_count": len(errors),
        "errors_preview": errors[:50],
        "status": "passed" if not errors else "failed",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True)
    parser.add_argument("--output")
    args = parser.parse_args()
    paths, rows = read_samples(args.session_dir)
    report = validate(paths, rows)
    rendered = json.dumps(report, indent=2)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, "w") as stream:
            stream.write(rendered + "\n")
    print(rendered)
    raise SystemExit(0 if report["status"] == "passed" else 1)


if __name__ == "__main__":
    main()
