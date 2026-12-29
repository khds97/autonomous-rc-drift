"""Create session-level splits for VLM JSONL manifests."""

import argparse
import json
import os
import random


def make_split(manifest_path, seed=42):
    with open(manifest_path, "r") as stream:
        manifest = json.load(stream)
    sessions = sorted(set(manifest.get("sessions", [])))
    if len(sessions) < 3:
        raise ValueError("At least three independent sessions are required for session-level train/validation/test splits")
    random.Random(seed).shuffle(sessions)
    n = len(sessions)
    train_n = max(1, int(round(n * 0.70)))
    val_n = max(1, int(round(n * 0.15)))
    if train_n + val_n >= n:
        train_n, val_n = n - 2, 1
    groups = {
        "train": sessions[:train_n],
        "validation": sessions[train_n:train_n + val_n],
        "test": sessions[train_n + val_n:],
    }
    return {"format_version": 1, "seed": seed, "strategy": "session_level",
            "splits": groups, "counts": {key: len(value) for key, value in groups.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    result = make_split(args.manifest, args.seed)
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
