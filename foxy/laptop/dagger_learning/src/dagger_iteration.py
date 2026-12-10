#!/usr/bin/env python3
"""Build an episode-disjoint HG-DAgger split and retrain on aggregated expert data."""
import argparse
import bisect
import csv
import hashlib
import json
import os
import subprocess
import sys
import tempfile

from dataset_split import chronological_split, minimum_chronological_samples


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


def read_labeled_session(session_dir):
    session_dir = os.path.abspath(os.path.expanduser(session_dir))
    path = os.path.join(session_dir, "dataset", "samples.csv")
    with open(path, "r", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        return {"session_dir": session_dir, "all_rows": 0, "indices": [],
                "demo": [], "episodes": {}, "label_rule": "empty"}
    has_valid = "expert_label_valid" in rows[0]
    indices, demo, episodes = [], [], {}
    episode_elapsed_ns = {}
    for row in rows:
        valid = int(row["expert_label_valid"]) == 1 if has_valid else int(row["mode_flag"]) == 0
        if not valid:
            continue
        index = int(row["sample_index"])
        intervention_id = int(row.get("intervention_id", 0))
        indices.append(index)
        if intervention_id > 0:
            episodes.setdefault(intervention_id, []).append(index)
            episode_elapsed_ns[intervention_id] = max(
                episode_elapsed_ns.get(intervention_id, 0),
                int(row.get("intervention_elapsed_ns", 0)))
        else:
            demo.append(index)
    return {
        "session_dir": session_dir, "all_rows": len(rows), "indices": indices,
        "demo": demo, "episodes": episodes,
        "episode_elapsed_ns": episode_elapsed_ns,
        "takeover_stats": {
            "takeover_count": len(episodes),
            "takeover_duration_seconds": sum(episode_elapsed_ns.values()) / 1e9,
            "episodes": [{
                "intervention_id": episode_id,
                "samples": len(indices),
                "duration_seconds": episode_elapsed_ns.get(episode_id, 0) / 1e9,
            } for episode_id, indices in sorted(episodes.items())],
        },
        "label_rule": "expert_label_valid == 1" if has_valid else "legacy mode_flag == 0",
    }


def episode_position(group, seed):
    """Stable position in [0, 1) for one episode.

    It depends only on the seed, the session folder name and the episode id, so an
    episode keeps its split when later rounds add more episodes.
    """
    name = "{}:{}:{}".format(
        seed, os.path.basename(group["session_dir"].rstrip("/")), group["intervention_id"])
    return int(hashlib.sha256(name.encode("utf-8")).hexdigest()[:16], 16) / float(1 << 64)


def split_episode_groups(groups, seed):
    """Assign complete (session, intervention_id) episodes to disjoint splits.

    With fewer than 3 episodes there is nothing to hold out, so every episode is
    used for training and the caller reports that no takeover holdout exists.
    """
    if len(groups) < 3:
        return {"train": list(groups), "validation": [], "test": []}
    ordered = sorted(groups, key=lambda group: episode_position(group, seed))
    result = {"train": [], "validation": [], "test": []}
    for group in ordered:
        position = episode_position(group, seed)
        name = "train" if position < 0.70 else "validation" if position < 0.85 else "test"
        result[name].append(group)
    # Every split needs at least one episode. Borrow from a split that has spare
    # episodes, taking the one closest to the boundary of the empty split.
    for empty, donors in (("validation", ("train", "test")), ("test", ("train", "validation"))):
        if result[empty]:
            continue
        for donor in donors:
            if len(result[donor]) > 1:
                result[empty].append(result[donor].pop())
                break
    return result


def apply_embargo(entries, heldout_entries, gap):
    """Drop training samples within `gap` samples of a held-out episode in the same session."""
    heldout = {}
    for item in heldout_entries:
        heldout.setdefault(item["session_dir"], []).extend(
            int(value) for value in item["sample_indices"])
    for values in heldout.values():
        values.sort()
    kept_entries, dropped = [], 0
    for entry in entries:
        values = heldout.get(entry["session_dir"])
        if not values:
            kept_entries.append(entry)
            continue
        kept = []
        for index in entry["sample_indices"]:
            position = bisect.bisect_left(values, index)
            near = ((position < len(values) and values[position] - index <= gap) or
                    (position > 0 and index - values[position - 1] <= gap))
            if near:
                dropped += 1
            else:
                kept.append(index)
        if kept:
            kept_entries.append(dict(entry, sample_indices=kept))
    return kept_entries, dropped


def build_hg_manifest(seed_session_dir, session_dirs, gap, seed):
    seed_session = read_labeled_session(seed_session_dir)
    if not seed_session["indices"]:
        raise ValueError("The explicit --seed-session has no valid expert labels.")
    if seed_session["episodes"]:
        raise ValueError(
            "The --seed-session contains intervention_id > 0 samples. "
            "Choose the original BC demonstration session as the seed.")

    required = minimum_chronological_samples(gap)
    if len(seed_session["indices"]) < required:
        raise ValueError(
            "Seed session has {} eligible samples; chronological 70/15/15 split "
            "with gap={} requires at least {} eligible samples. Collect more "
            "demonstration data or reduce --gap.".format(
                len(seed_session["indices"]), gap, required))
    seed_splits = chronological_split(seed_session["indices"], gap)

    sessions = [read_labeled_session(path) for path in session_dirs]
    skipped_no_labels = [item["session_dir"] for item in sessions if not item["indices"]]
    sessions = [item for item in sessions if item["indices"]]
    episodes = []
    demo_train_entries = []
    for session in sessions:
        if session["demo"]:
            # Non-takeover operator samples from later sessions remain useful
            # expert demonstrations, but never enter validation or test.
            demo_train_entries.append({
                "session_dir": session["session_dir"],
                "sample_indices": session["demo"],
                "label_group": "demonstration",
            })
        for intervention_id, indices in sorted(session["episodes"].items()):
            episodes.append({
                "session_dir": session["session_dir"],
                "intervention_id": intervention_id,
                "sample_indices": indices,
                "label_group": "intervention",
            })

    episode_splits = split_episode_groups(episodes, seed)
    warnings = []
    if episodes and not episode_splits["validation"]:
        warnings.append(
            "Only {} takeover episode(s) found; all are used for training and there is "
            "no held-out takeover validation or test. Checkpoint selection uses the "
            "seed demonstration validation only. Collect at least 3 takeover episodes "
            "for a takeover holdout.".format(len(episodes)))
    train_episode_entries, embargo_dropped = apply_embargo(
        demo_train_entries + episode_splits["train"],
        episode_splits["validation"] + episode_splits["test"], gap)
    splits = {
        "train": [{
            "session_dir": seed_session["session_dir"],
            "sample_indices": seed_splits["train"],
            "label_group": "demonstration",
        }] + train_episode_entries,
        "validation": [{
            "session_dir": seed_session["session_dir"],
            "sample_indices": seed_splits["validation"],
            "label_group": "demonstration",
        }] + episode_splits["validation"],
        "test": [{
            "session_dir": seed_session["session_dir"],
            "sample_indices": seed_splits["test"],
            "label_group": "demonstration",
        }] + episode_splits["test"],
    }
    counts = {name: sum(len(item["sample_indices"]) for item in entries)
              for name, entries in splits.items()}
    intervention_counts = {
        name: sum(len(item["sample_indices"]) for item in splits[name]
                  if item["label_group"] == "intervention")
        for name in ("train", "validation", "test")
    }
    return {
        "format_version": 2,
        "strategy": "seed_chronological_plus_episode_disjoint_takeovers",
        "seed": seed,
        "embargo_samples": gap,
        "label_filter": "expert_label_valid == 1; legacy sessions fall back to mode_flag == 0",
        "seed_session": seed_session["session_dir"],
        "source_sessions": [{
            "session_dir": item["session_dir"],
            "rows": item["all_rows"],
            "eligible_expert_samples": len(item["indices"]),
            "operator_demonstration_samples": len(item["demo"]),
            "intervention_samples": sum(len(v) for v in item["episodes"].values()),
            "takeover_episodes": len(item["episodes"]),
            "takeover_stats": item["takeover_stats"],
            "label_rule": item["label_rule"],
        } for item in [seed_session] + sessions],
        "skipped_no_label_sessions": skipped_no_labels,
        "takeover_episode_count": len(episodes),
        "takeover_holdout": bool(episode_splits["validation"]),
        "embargo_dropped_train_samples": embargo_dropped,
        "warnings": warnings,
        "takeover_episode_splits": {
            name: [{"session_dir": item["session_dir"],
                    "intervention_id": item["intervention_id"],
                    "samples": len(item["sample_indices"])}
                   for item in episode_splits[name]]
            for name in ("train", "validation", "test")
        },
        "counts": counts,
        "intervention_counts": intervention_counts,
        "splits": splits,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed-session", required=True,
                        help="original BC demonstration session; never inferred from argument order")
    parser.add_argument("--session-dir", action="append", default=[],
                        help="additional completed session; repeat for each HG-DAgger round")
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--gap", type=int, default=30)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--learning-rate", type=float, default=1e-3)
    parser.add_argument("--patience", type=int, default=12)
    parser.add_argument("--intervention-weight", type=float, default=1.0)
    parser.add_argument("--intervention-weight-seconds", type=float, default=3.0,
                        help="apply intervention loss weight only during the first N seconds after takeover")
    parser.add_argument("--demo-regression-tolerance", type=float, default=1.5,
                        help="reject checkpoints whose demonstration validation loss is more than "
                             "this factor above the best seen (>=1.0)")
    parser.add_argument("--final-retrain", action="store_true",
                        help="after model selection, refit on all splits for the best epoch count "
                             "and write model_final/best_policy.pt")
    parser.add_argument("--exclude-tire-pwm", action="store_true")
    args = parser.parse_args()

    if args.gap < 0 or args.intervention_weight < 1.0 or args.intervention_weight_seconds < 0:
        parser.error("--gap must be >= 0, --intervention-weight >= 1, and "
                     "--intervention-weight-seconds >= 0")
    seed_dir = os.path.abspath(os.path.expanduser(args.seed_session))
    session_dirs = [os.path.abspath(os.path.expanduser(path)) for path in args.session_dir]
    if seed_dir in session_dirs or len(set(session_dirs)) != len(session_dirs):
        parser.error("seed and additional session paths must be unique")

    output_dir = os.path.abspath(os.path.expanduser(args.output_dir))
    os.makedirs(output_dir, exist_ok=True)
    manifest_path = os.path.join(output_dir, "split.json")
    model_dir = os.path.join(output_dir, "model")
    try:
        manifest = build_hg_manifest(seed_dir, session_dirs, args.gap, args.seed)
        atomic_json(manifest_path, manifest)
        train_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "train_policy.py")
        command = [
            sys.executable, train_script, "--split-manifest", manifest_path,
            "--output-dir", model_dir, "--epochs", str(args.epochs),
            "--batch-size", str(args.batch_size), "--learning-rate", str(args.learning_rate),
            "--patience", str(args.patience), "--seed", str(args.seed),
            "--intervention-weight", str(args.intervention_weight),
            "--intervention-weight-seconds", str(args.intervention_weight_seconds),
            "--demo-regression-tolerance", str(args.demo_regression_tolerance),
        ]
        if args.exclude_tire_pwm:
            command.append("--exclude-tire-pwm")
        for path in manifest["skipped_no_label_sessions"]:
            print("WARNING: skipping session with no valid expert labels: {}".format(path),
                  file=sys.stderr, flush=True)
        for message in manifest["warnings"]:
            print("WARNING: {}".format(message), file=sys.stderr, flush=True)
        print("Split counts: {}".format(manifest["counts"]), flush=True)
        print("Takeover samples by split: {}".format(manifest["intervention_counts"]), flush=True)
        result = subprocess.run(command, check=False)
        final_checkpoint = None
        if result.returncode == 0 and args.final_retrain:
            with open(os.path.join(model_dir, "training_history.json"), "r") as stream:
                best_epoch = int(json.load(stream)["best_epoch"])
            final_dir = os.path.join(output_dir, "model_final")
            final_command = [
                sys.executable, train_script, "--split-manifest", manifest_path,
                "--output-dir", final_dir, "--train-on-all",
                "--fixed-epochs", str(best_epoch),
                "--batch-size", str(args.batch_size), "--learning-rate", str(args.learning_rate),
                "--seed", str(args.seed),
                "--intervention-weight", str(args.intervention_weight),
                "--intervention-weight-seconds", str(args.intervention_weight_seconds),
            ]
            if args.exclude_tire_pwm:
                final_command.append("--exclude-tire-pwm")
            print("Final fit on all data for {} epochs".format(best_epoch), flush=True)
            final_result = subprocess.run(final_command, check=False)
            if final_result.returncode == 0:
                final_checkpoint = os.path.join(final_dir, "best_policy.pt")
            else:
                result = final_result
        summary = {
            "status": "completed" if result.returncode == 0 else "failed",
            "method": "human_gated_dagger",
            "seed_session": seed_dir,
            "source_sessions": [seed_dir] + session_dirs,
            "skipped_no_label_sessions": manifest["skipped_no_label_sessions"],
            "split_manifest": manifest_path,
            "checkpoint": os.path.join(model_dir, "best_policy.pt"),
            "final_checkpoint": final_checkpoint,
            "takeover_holdout": manifest["takeover_holdout"],
            "embargo_dropped_train_samples": manifest["embargo_dropped_train_samples"],
            "warnings": manifest["warnings"],
            "counts": manifest["counts"],
            "intervention_counts": manifest["intervention_counts"],
            "takeover_episode_count": manifest["takeover_episode_count"],
            "takeover_episode_splits": manifest["takeover_episode_splits"],
            "takeover_stats_by_session": [
                {"session_dir": item["session_dir"], **item["takeover_stats"]}
                for item in manifest["source_sessions"]
            ],
            "intervention_weight": args.intervention_weight,
            "intervention_weight_seconds": args.intervention_weight_seconds,
            "training_exit_code": result.returncode,
        }
        atomic_json(os.path.join(output_dir, "iteration.json"), summary)
        print(json.dumps(summary, indent=2), flush=True)
        return result.returncode
    except (OSError, ValueError, KeyError, TypeError, csv.Error) as exc:
        print("HG-DAgger iteration failed: {}".format(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
