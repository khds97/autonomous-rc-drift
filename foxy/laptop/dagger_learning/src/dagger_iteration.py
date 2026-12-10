#!/usr/bin/env python3
"""Aggregate expert-labeled sessions and retrain one HG-DAgger policy iteration.

Pass the original behavior-cloning demonstration session(s) together with every
completed human-takeover session. The script creates one leakage-aware split
manifest and retrains from scratch on the aggregated expert labels.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

from dataset_split import chronological_split, read_session


def atomic_json(path, value):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=".dagger_iteration_", dir=os.path.dirname(path))
    try:
        with os.fdopen(fd, "w") as stream:
            json.dump(value, stream, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    except Exception:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def build_hg_manifest(session_dirs, gap, seed):
    """Hold out validation/test from the original BC seed; train on every later round."""
    sessions = [read_session(path) for path in session_dirs]
    seed_session = sessions[0]
    seed_splits = chronological_split(seed_session["indices"], gap)

    train_entries = [{
        "session_dir": seed_session["session_dir"],
        "sample_indices": seed_splits["train"],
    }]
    # Every subsequent round is intervention/aggregation data and is included
    # completely in training. It is never silently assigned to validation/test.
    for session in sessions[1:]:
        train_entries.append({
            "session_dir": session["session_dir"],
            "sample_indices": session["indices"],
        })

    validation_entries = [{
        "session_dir": seed_session["session_dir"],
        "sample_indices": seed_splits["validation"],
    }]
    test_entries = [{
        "session_dir": seed_session["session_dir"],
        "sample_indices": seed_splits["test"],
    }]
    splits = {
        "train": train_entries,
        "validation": validation_entries,
        "test": test_entries,
    }
    counts = {
        name: sum(len(item["sample_indices"]) for item in entries)
        for name, entries in splits.items()
    }
    return {
        "format_version": 1,
        "strategy": "seed_holdout_plus_all_later_sessions_train",
        "seed": seed,
        "embargo_samples": gap,
        "label_filter": "expert_label_valid == 1; legacy sessions fall back to mode_flag == 0",
        "seed_session": seed_session["session_dir"],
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
    parser.add_argument(
        "--session-dir", action="append", required=True,
        help="completed session directory; repeat for the original BC session and each new round")
    parser.add_argument("--output-dir", required=True,
                        help="new iteration directory for manifest, checkpoint and reports")
    parser.add_argument("--gap", type=int, default=30,
                        help="chronological embargo samples on each side of split boundaries")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--learning-rate", type=float, default=1e-3)
    parser.add_argument("--patience", type=int, default=12)
    parser.add_argument(
        "--intervention-weight", type=float, default=1.0,
        help="relative loss weight for takeover-episode samples (>=1.0; default: 1.0)")
    parser.add_argument("--exclude-tire-pwm", action="store_true")
    args = parser.parse_args()

    if args.gap < 0:
        parser.error("--gap must be non-negative")
    if args.intervention_weight < 1.0:
        parser.error("--intervention-weight must be >= 1.0")

    session_dirs = [
        os.path.abspath(os.path.expanduser(path)) for path in args.session_dir
    ]
    if len(set(session_dirs)) != len(session_dirs):
        parser.error("the same --session-dir was supplied more than once")

    output_dir = os.path.abspath(os.path.expanduser(args.output_dir))
    os.makedirs(output_dir, exist_ok=True)
    manifest_path = os.path.join(output_dir, "split.json")
    model_dir = os.path.join(output_dir, "model")

    try:
        manifest = build_hg_manifest(session_dirs, args.gap, args.seed)
        atomic_json(manifest_path, manifest)

        train_script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "train_policy.py")
        command = [
            sys.executable, train_script,
            "--split-manifest", manifest_path,
            "--output-dir", model_dir,
            "--epochs", str(args.epochs),
            "--batch-size", str(args.batch_size),
            "--learning-rate", str(args.learning_rate),
            "--patience", str(args.patience),
            "--seed", str(args.seed),
            "--intervention-weight", str(args.intervention_weight),
        ]
        if args.exclude_tire_pwm:
            command.append("--exclude-tire-pwm")

        print("Aggregated expert samples: {}".format(manifest["counts"]), flush=True)
        for item in manifest["source_sessions"]:
            print(
                "Session {}: expert={} demonstration={} intervention={}".format(
                    item["session_dir"], item["eligible_expert_samples"],
                    item["operator_demonstration_samples"], item["intervention_samples"]),
                flush=True,
            )
        print("Training from scratch on the aggregated dataset...", flush=True)
        result = subprocess.run(command, check=False)

        summary = {
            "status": "completed" if result.returncode == 0 else "failed",
            "method": "human_gated_dagger",
            "training_strategy": "retrain_from_scratch_on_aggregated_expert_labels",
            "source_sessions": session_dirs,
            "split_manifest": manifest_path,
            "checkpoint": os.path.join(model_dir, "best_policy.pt"),
            "counts": manifest["counts"],
            "intervention_weight": args.intervention_weight,
            "training_exit_code": result.returncode,
        }
        atomic_json(os.path.join(output_dir, "iteration.json"), summary)
        print(json.dumps(summary, indent=2), flush=True)
        return result.returncode
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print("HG-DAgger iteration failed: {}".format(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
