#!/usr/bin/env python3
"""Create leakage-aware train/validation/test splits for built DAgger sessions.

With at least three sessions, whole sessions are assigned to splits. With one or
two sessions, each session is split chronologically with an embargo gap between
the three contiguous regions. Only stable operator-labeled rows are included. New datasets use
expert_label_valid; legacy datasets fall back to mode_flag == 0.
"""
import argparse
import csv
import json
import os
import random
import sys


SPLIT_NAMES = ("train", "validation", "test")


def read_session(session_dir):
    session_dir = os.path.abspath(os.path.expanduser(session_dir))
    path = os.path.join(session_dir, "dataset", "samples.csv")
    with open(path, "r", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("No samples in {}".format(path))
    if "mode_flag" not in rows[0] or "sample_index" not in rows[0]:
        raise ValueError("{} is missing mode_flag or sample_index".format(path))
    has_explicit_validity = "expert_label_valid" in rows[0]
    eligible = []
    intervention_samples = 0
    for row in rows:
        # New sessions require a stable operator-mode interval on both sides of
        # the camera timestamp. Older datasets retain the original mode_flag rule.
        valid = (int(row["expert_label_valid"]) == 1 if has_explicit_validity
                 else int(row["mode_flag"]) == 0)
        if valid:
            eligible.append(int(row["sample_index"]))
            if int(row.get("intervention_id", 0)) > 0:
                intervention_samples += 1
    if not eligible:
        raise ValueError("No valid operator-labeled samples in {}".format(path))
    return {
        "session_dir": session_dir,
        "all_rows": len(rows),
        "indices": eligible,
        "intervention_samples": intervention_samples,
        "operator_demonstration_samples": len(eligible) - intervention_samples,
        "label_rule": ("expert_label_valid == 1" if has_explicit_validity
                       else "legacy mode_flag == 0"),
    }


def minimum_chronological_samples(gap):
    """Smallest n that leaves non-empty 70/15/15 regions after both embargo gaps."""
    n = max(1, 2 * gap + 1)
    while True:
        train_end = int(n * 0.70)
        validation_end = int(n * 0.85)
        if (train_end - gap > 0 and
                validation_end - gap > train_end + gap and
                n > validation_end + gap):
            return n
        n += 1


def chronological_split(indices, gap):
    n = len(indices)
    train_end = int(n * 0.70)
    validation_end = int(n * 0.85)
    train = indices[:train_end - gap]
    validation = indices[train_end + gap:validation_end - gap]
    test = indices[validation_end + gap:]
    if not train or not validation or not test:
        required = minimum_chronological_samples(gap)
        raise ValueError(
            "Not enough eligible samples for chronological 70/15/15 split: "
            "have {}, need at least {} with gap={} on both sides of each boundary "
            "(train={}, validation={}, test={}). Collect more data or reduce --gap."
            .format(n, required, gap, len(train), len(validation), len(test)))
    return {"train": train, "validation": validation, "test": test}


def session_split(sessions, seed):
    shuffled = list(sessions)
    random.Random(seed).shuffle(shuffled)
    count = len(shuffled)
    train_count = max(1, int(round(count * 0.70)))
    validation_count = max(1, int(round(count * 0.15)))
    if train_count + validation_count >= count:
        train_count = count - 2
        validation_count = 1
    groups = {
        "train": shuffled[:train_count],
        "validation": shuffled[train_count:train_count + validation_count],
        "test": shuffled[train_count + validation_count:],
    }
    return {
        name: [{"session_dir": item["session_dir"], "sample_indices": item["indices"]}
               for item in groups[name]]
        for name in SPLIT_NAMES
    }


def build_manifest(session_dirs, gap, seed):
    sessions = [read_session(path) for path in session_dirs]
    if len(sessions) >= 3:
        splits = session_split(sessions, seed)
        strategy = "session_level"
    else:
        splits = {name: [] for name in SPLIT_NAMES}
        for session in sessions:
            local = chronological_split(session["indices"], gap)
            for name in SPLIT_NAMES:
                splits[name].append({
                    "session_dir": session["session_dir"],
                    "sample_indices": local[name],
                })
        strategy = "chronological_with_embargo"
    counts = {name: sum(len(item["sample_indices"]) for item in splits[name])
              for name in SPLIT_NAMES}
    if any(counts[name] == 0 for name in SPLIT_NAMES):
        raise ValueError("Every split must contain at least one sample: {}".format(counts))
    return {
        "format_version": 1,
        "strategy": strategy,
        "seed": seed,
        "embargo_samples": gap if strategy == "chronological_with_embargo" else 0,
        "label_filter": "expert_label_valid == 1; legacy sessions fall back to mode_flag == 0",
        "source_sessions": [
            {
                "session_dir": item["session_dir"],
                "rows": item["all_rows"],
                "eligible_expert_samples": len(item["indices"]),
                "operator_demonstration_samples": item["operator_demonstration_samples"],
                "intervention_samples": item["intervention_samples"],
                "label_rule": item["label_rule"],
            }
            for item in sessions
        ],
        "counts": counts,
        "splits": splits,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", action="append", required=True,
                        help="built session directory; repeat to add sessions")
    parser.add_argument("--output", help="output JSON path (default: first session/dataset/split.json)")
    parser.add_argument("--gap", type=int, default=30,
                        help="embargo samples around chronological split boundaries")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    if args.gap < 0:
        parser.error("--gap must be non-negative")
    try:
        manifest = build_manifest(args.session_dir, args.gap, args.seed)
        output = args.output or os.path.join(
            os.path.abspath(os.path.expanduser(args.session_dir[0])),
            "dataset", "split.json")
        output = os.path.abspath(os.path.expanduser(output))
        os.makedirs(os.path.dirname(output), exist_ok=True)
        temporary = output + ".tmp"
        with open(temporary, "w") as stream:
            json.dump(manifest, stream, indent=2)
            stream.write("\n")
        os.replace(temporary, output)
        print(json.dumps({"status": "created", "path": output,
                          "strategy": manifest["strategy"],
                          "counts": manifest["counts"]}, indent=2))
        return 0
    except (OSError, ValueError, KeyError, csv.Error) as exc:
        print("Split creation failed: {}".format(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
