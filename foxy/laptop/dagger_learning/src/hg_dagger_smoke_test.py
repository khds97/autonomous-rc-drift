#!/usr/bin/env python3
"""Test HG-DAgger labels, no-label sessions and episode-disjoint splits without ROS/hardware."""
import csv
import json
import os
import tempfile

from dagger_iteration import (
    apply_embargo, build_hg_manifest, episode_position, split_episode_groups)
from dataset_builder import annotate_intervention_segments, stable_operator_label
from dataset_split import minimum_chronological_samples

# Every script that other tools import must at least import cleanly. A renamed
# constant in dataset_loader once broke dataset_validator without any test noticing.
import dataset_validator  # noqa: F401
import evaluate_policy  # noqa: F401
import tire_pwm_ablation  # noqa: F401
import train_policy  # noqa: F401


def write_session(session_dir, count, intervention_id=0, valid=True):
    dataset_dir = os.path.join(session_dir, "dataset")
    os.makedirs(dataset_dir)
    with open(os.path.join(dataset_dir, "samples.csv"), "w", newline="") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=("sample_index", "mode_flag", "expert_label_valid",
                        "intervention_id", "intervention_elapsed_ns"),
        )
        writer.writeheader()
        for index in range(count):
            writer.writerow({
                "sample_index": index,
                "mode_flag": 0,
                "expert_label_valid": int(valid),
                "intervention_id": intervention_id,
                "intervention_elapsed_ns": index * 100_000_000 if intervention_id else 0,
            })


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
        "initial_operator_demo": (True, 0, 0),
        "operator_to_laptop_boundary": (False, 0, 0),
        "laptop_control": (False, 0, 0),
        "laptop_to_operator_boundary": (False, 0, 0),
        "human_takeover_episode": (True, 1, 5),
        "last_unbracketed_sample": (False, 0, 0),
    }
    if checks != expected:
        raise RuntimeError("Unexpected HG-DAgger label behavior: {}".format(checks))

    with tempfile.TemporaryDirectory(prefix="hg_dagger_smoke_") as temporary:
        seed_dir = os.path.join(temporary, "seed")
        rounds = [os.path.join(temporary, "round_{:03d}".format(i)) for i in range(1, 4)]
        no_label_dir = os.path.join(temporary, "no_labels")
        write_session(seed_dir, 200)
        for round_dir in rounds:
            write_session(round_dir, 20, intervention_id=1)
        write_session(no_label_dir, 20, valid=False)

        manifest = build_hg_manifest(seed_dir, rounds + [no_label_dir], gap=5, seed=42)
        if manifest["skipped_no_label_sessions"] != [no_label_dir]:
            raise RuntimeError("No-label session was not skipped")
        # Sparse hash buckets are not rebalanced: the manifest must be honest
        # about whether every split is populated, without moving old episodes.
        missing = [name for name in ("train", "validation", "test")
                   if not manifest["takeover_episode_splits"][name]]
        if manifest["takeover_holdout"] != (not missing):
            raise RuntimeError("takeover_holdout does not reflect complete split coverage")
        if bool(missing) != bool(manifest["warnings"]):
            raise RuntimeError("Incomplete stable buckets must produce a warning")
        assigned = [
            (item["session_dir"], item["intervention_id"])
            for split in ("train", "validation", "test")
            for item in manifest["takeover_episode_splits"][split]
        ]
        if len(assigned) != len(set(assigned)):
            raise RuntimeError("A takeover episode leaked across splits")

        # With fewer than three episodes, all three disjoint buckets cannot be
        # populated. Preserve their stable hash assignments and do not claim holdout.
        few = build_hg_manifest(seed_dir, rounds[:2], gap=5, seed=42)
        if few["takeover_holdout"] or not few["warnings"]:
            raise RuntimeError("Sparse episodes must warn and report no takeover holdout")
        if not few["missing_takeover_splits"]:
            raise RuntimeError("Sparse episode manifest must name missing buckets")

        # An episode keeps its split when later rounds add more episodes.
        def episode(name, number):
            return {"session_dir": "/data/" + name, "intervention_id": number}
        first_round = [episode("session_{:03d}".format(i), j) for i in range(1, 5) for j in (1, 2, 3)]
        later_round = first_round + [
            episode("session_{:03d}".format(i), j) for i in range(5, 8) for j in (1, 2, 3)]
        before = split_episode_groups(first_round, 42)
        after = split_episode_groups(later_round, 42)
        where_after = {(e["session_dir"], e["intervention_id"]): name
                       for name, items in after.items() for e in items}
        moved = [key for name, items in before.items() for e in items
                 for key in [(e["session_dir"], e["intervention_id"])]
                 if where_after[key] != name]
        if moved:
            raise RuntimeError("Episodes changed split when more were added: {}".format(moved))
        if episode_position(first_round[0], 42) != episode_position(first_round[0], 42):
            raise RuntimeError("Episode position must be deterministic")

        # Training samples next to a held-out episode of the same session are dropped.
        train_entries = [{"session_dir": "/data/a", "sample_indices": list(range(0, 100)),
                          "label_group": "demonstration"},
                         {"session_dir": "/data/b", "sample_indices": list(range(0, 100)),
                          "label_group": "demonstration"}]
        heldout = [{"session_dir": "/data/a", "sample_indices": list(range(50, 60)),
                    "label_group": "intervention"}]
        kept, dropped = apply_embargo(train_entries, heldout, gap=5)
        kept_a = [e for e in kept if e["session_dir"] == "/data/a"][0]["sample_indices"]
        kept_b = [e for e in kept if e["session_dir"] == "/data/b"][0]["sample_indices"]
        if dropped != 20 or 45 in kept_a or 64 in kept_a or 44 not in kept_a or 65 not in kept_a:
            raise RuntimeError("Unexpected embargo result: dropped={}".format(dropped))
        if len(kept_b) != 100:
            raise RuntimeError("Embargo must only touch sessions with held-out episodes")

        short_seed = os.path.join(temporary, "short_seed")
        write_session(short_seed, 240)
        try:
            build_hg_manifest(short_seed, rounds, gap=30, seed=42)
        except ValueError as exc:
            if "has 240" not in str(exc) or "at least 404" not in str(exc):
                raise
        else:
            raise RuntimeError("A 240-row seed must fail clearly when gap=30")

    print(json.dumps({
        "status": "PASS",
        "checks": {name: list(value) for name, value in checks.items()},
        "intervention_ids": [row["_intervention_id"] for row in rows],
        "minimum_seed_samples_gap_5": minimum_chronological_samples(5),
        "split_counts": manifest["counts"],
        "intervention_counts": manifest["intervention_counts"],
        "takeover_episode_splits": manifest["takeover_episode_splits"],
        "skipped_no_label_sessions": manifest["skipped_no_label_sessions"],
        "episode_split_sizes_12_to_21": {
            "before": {name: len(items) for name, items in before.items()},
            "after": {name: len(items) for name, items in after.items()},
        },
    }, indent=2))


if __name__ == "__main__":
    main()
