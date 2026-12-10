#!/usr/bin/env python3
"""Test operator-label validity and takeover episode tagging without ROS or car hardware."""
import csv
import json
import os
import tempfile

from dagger_iteration import build_hg_manifest
from dataset_builder import annotate_intervention_segments, stable_operator_label


def main():
    rows = [
        {"receive_ns": "0", "mode_flag": "0"},
        {"receive_ns": "10", "mode_flag": "0"},
        {"receive_ns": "20", "mode_flag": "1"},
        {"receive_ns": "30", "mode_flag": "1"},
        {"receive_ns": "40", "mode_flag": "0"},
        {"receive_ns": "50", "mode_flag": "0"},
        {"receive_ns": "60", "mode_flag": "1"},
    ]
    annotate_intervention_segments(rows)
    times = [int(row["receive_ns"]) for row in rows]

    checks = {
        "initial_operator_demo": stable_operator_label(rows, times, 5, 10),
        "operator_to_laptop_boundary": stable_operator_label(rows, times, 15, 10),
        "laptop_control": stable_operator_label(rows, times, 25, 10),
        "laptop_to_operator_boundary": stable_operator_label(rows, times, 35, 10),
        "human_takeover_episode": stable_operator_label(rows, times, 45, 10),
        "last_unbracketed_sample": stable_operator_label(rows, times, 60, 10),
    }
    expected = {
        "initial_operator_demo": (True, 0),
        "operator_to_laptop_boundary": (False, 0),
        "laptop_control": (False, 0),
        "laptop_to_operator_boundary": (False, 0),
        "human_takeover_episode": (True, 1),
        "last_unbracketed_sample": (False, 0),
    }
    if checks != expected:
        raise RuntimeError("Unexpected HG-DAgger label behavior: {}".format(checks))
    with tempfile.TemporaryDirectory(prefix="hg_dagger_smoke_") as temporary:
        seed_dir = os.path.join(temporary, "seed")
        round_dir = os.path.join(temporary, "round_001")
        for session_dir, count, intervention_id in (
            (seed_dir, 100, 0), (round_dir, 20, 1)
        ):
            dataset_dir = os.path.join(session_dir, "dataset")
            os.makedirs(dataset_dir)
            with open(os.path.join(dataset_dir, "samples.csv"), "w", newline="") as stream:
                writer = csv.DictWriter(
                    stream,
                    fieldnames=("sample_index", "mode_flag",
                                "expert_label_valid", "intervention_id"),
                )
                writer.writeheader()
                for index in range(count):
                    writer.writerow({
                        "sample_index": index,
                        "mode_flag": 0,
                        "expert_label_valid": 1,
                        "intervention_id": intervention_id,
                    })

        manifest = build_hg_manifest([seed_dir, round_dir], gap=5, seed=42)
        round_train = next(
            item for item in manifest["splits"]["train"]
            if item["session_dir"] == round_dir
        )
        if round_train["sample_indices"] != list(range(20)):
            raise RuntimeError("Not all takeover-session labels entered training")
        if any(item["session_dir"] != seed_dir
               for split in ("validation", "test")
               for item in manifest["splits"][split]):
            raise RuntimeError("Validation/test must remain on the BC seed session")

    print(json.dumps({
        "status": "PASS",
        "checks": {name: list(value) for name, value in checks.items()},
        "intervention_ids": [row["_intervention_id"] for row in rows],
        "aggregation": manifest["counts"],
        "takeover_samples_in_train": len(round_train["sample_indices"]),
    }, indent=2))


if __name__ == "__main__":
    main()
