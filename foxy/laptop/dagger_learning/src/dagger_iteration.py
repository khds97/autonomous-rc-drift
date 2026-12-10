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

from dataset_split import build_manifest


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
        manifest = build_manifest(session_dirs, args.gap, args.seed)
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
