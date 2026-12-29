"""Create session-level splits and materialize JSONL split files."""

import argparse
import json
import os
import random


def make_split(manifest_path, seed=42):
    with open(manifest_path, "r") as stream:
        manifest = json.load(stream)
    datasets = manifest.get("datasets", [])
    sessions = sorted(set(manifest.get("sessions", [])))
    if len(sessions) < 3:
        raise ValueError(
            "At least three independent sessions are required for session-level "
            "train/validation/test splits; found {}".format(len(sessions)))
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
    dataset_map = {item["session_id"]: item["records_file"] for item in datasets}
    missing = [session for session in sessions if session not in dataset_map]
    if missing:
        raise ValueError("Manifest has no records_file for sessions: {}".format(missing))
    return {
        "format_version": 1,
        "seed": seed,
        "strategy": "session_level",
        "splits": groups,
        "counts": {key: len(value) for key, value in groups.items()},
        "records_files": dataset_map,
    }


def write_jsonl_splits(result, output_dir):
    os.makedirs(output_dir, exist_ok=True)
    session_to_split = {}
    for split_name, sessions in result["splits"].items():
        for session in sessions:
            session_to_split[session] = split_name
    outputs = {name: [] for name in ("train", "validation", "test")}
    for session, records_path in result["records_files"].items():
        split_name = session_to_split[session]
        with open(records_path, "r") as stream:
            for line in stream:
                if not line.strip():
                    continue
                record = json.loads(line)
                if record.get("session_id") != session:
                    raise ValueError(
                        "Record session_id mismatch in {}".format(records_path))
                outputs[split_name].append(json.dumps(record, ensure_ascii=False))
    for split_name, lines in outputs.items():
        path = os.path.join(output_dir, split_name + ".jsonl")
        with open(path, "w") as stream:
            stream.write(chr(10).join(lines))
            if lines:
                stream.write(chr(10))
    return {name: len(lines) for name, lines in outputs.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--output", required=True, help="split metadata JSON path")
    parser.add_argument("--output-dir", help="directory for train/validation/test JSONL files; defaults to the output file directory")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    result = make_split(args.manifest, args.seed)
    output_dir = args.output_dir or os.path.dirname(os.path.abspath(args.output))
    record_counts = write_jsonl_splits(result, output_dir)
    result["record_counts"] = record_counts
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as stream:
        json.dump(result, stream, indent=2)
        stream.write(chr(10))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
