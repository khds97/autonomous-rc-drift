"""Combine per-session VQA exports into a multi-session manifest."""

import argparse
import json
import os


def combine_manifests(dataset_dirs):
    datasets = []
    seen = set()
    for dataset_dir in dataset_dirs:
        path = os.path.join(os.path.abspath(os.path.expanduser(dataset_dir)), "manifest.json")
        with open(path, "r") as stream:
            manifest = json.load(stream)
        for item in manifest.get("datasets", []):
            session_id = item["session_id"]
            if session_id in seen:
                raise ValueError("Duplicate session in manifests: {}".format(session_id))
            if not os.path.isfile(item["records_file"]):
                raise FileNotFoundError(item["records_file"])
            seen.add(session_id)
            datasets.append(item)
    if len(datasets) < 3:
        raise ValueError("Need at least three independently recorded sessions; found {}".format(
            len(datasets)))
    return {
        "format_version": 1,
        "sessions": sorted(seen),
        "datasets": datasets,
        "session_count": len(datasets),
        "record_count": sum(item["record_count"] for item in datasets),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset-dir", action="append", required=True,
                        help="per-session output directory; repeat for each session")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    result = combine_manifests(args.dataset_dir)
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as stream:
        json.dump(result, stream, indent=2)
        stream.write(chr(10))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
