#!/usr/bin/env python3
"""Test operator-label validity and takeover episode tagging without ROS or car hardware."""
import json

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
    print(json.dumps({
        "status": "PASS",
        "checks": {name: list(value) for name, value in checks.items()},
        "intervention_ids": [row["_intervention_id"] for row in rows],
    }, indent=2))


if __name__ == "__main__":
    main()
