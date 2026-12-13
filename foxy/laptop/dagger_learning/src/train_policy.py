#!/usr/bin/env python3
"""Train the multimodal DAgger policy using a split.json manifest."""
import argparse
import csv
import json
import os
import random
import shutil
import sys

import numpy as np
import torch
from torch.utils.data import ConcatDataset, DataLoader, Subset

from dataset_loader import IMU_FIELDS, VEHICLE_FIELDS, EXPERT_FIELDS
from policy_model import ARCHITECTURE_VERSION, DAggerPolicy
from torch_dataset import TorchDAggerDataset


def seed_everything(seed):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


def load_manifest(path):
    with open(path, "r") as stream:
        manifest = json.load(stream)
    if manifest.get("format_version") not in (1, 2):
        raise ValueError("Unsupported split manifest format")
    for name in ("train", "validation", "test"):
        if not manifest.get("splits", {}).get(name):
            raise ValueError("Split '{}' is empty".format(name))
    return manifest


def make_split(entries, cache):
    subsets = []
    for entry in entries:
        session_dir = entry["session_dir"]
        if session_dir not in cache:
            cache[session_dir] = TorchDAggerDataset(session_dir)
        dataset = cache[session_dir]
        indices = [int(value) for value in entry["sample_indices"]]
        if not indices:
            continue
        if min(indices) < 0 or max(indices) >= len(dataset):
            raise ValueError("Split index outside dataset range: {}".format(session_dir))
        subsets.append(Subset(dataset, indices))
    if not subsets:
        return None
    return subsets[0] if len(subsets) == 1 else ConcatDataset(subsets)


def grouped_entries(entries, group):
    # Version-1 manifests predate label_group and contain only demonstration holdouts.
    return [entry for entry in entries
            if entry.get("label_group", "demonstration") == group]


def compute_normalization(train_entries):
    """Read only training CSV rows; never decode images or inspect val/test values."""
    collected = {"imu": [], "vehicle": [], "expert_action": []}
    fields = {"imu": IMU_FIELDS, "vehicle": VEHICLE_FIELDS,
              "expert_action": EXPERT_FIELDS}
    for entry in train_entries:
        session_dir = entry["session_dir"]
        wanted = set(int(value) for value in entry["sample_indices"])
        path = os.path.join(session_dir, "dataset", "samples.csv")
        found = set()
        with open(path, "r", newline="") as stream:
            for row in csv.DictReader(stream):
                index = int(row["sample_index"])
                if index not in wanted:
                    continue
                found.add(index)
                for group, names in fields.items():
                    collected[group].append([float(row[name]) for name in names])
        missing = wanted - found
        if missing:
            raise ValueError("{} split indices are missing from {}".format(len(missing), path))

    result = {}
    for name, rows in collected.items():
        array = np.asarray(rows, dtype=np.float64)
        if array.ndim != 2 or array.shape[0] == 0 or not np.isfinite(array).all():
            raise ValueError("{} training values are empty or non-finite".format(name))
        mean = array.mean(axis=0)
        std = array.std(axis=0)
        std[std < 1e-8] = 1.0
        result[name] = {"mean": mean.tolist(), "std": std.tolist()}
        if name == "expert_action":
            result[name]["min"] = array.min(axis=0).tolist()
            result[name]["max"] = array.max(axis=0).tolist()
    return result


def normalize_tensor(tensor, stats, name):
    mean = torch.tensor(stats[name]["mean"], dtype=torch.float32)
    std = torch.tensor(stats[name]["std"], dtype=torch.float32)
    return (tensor - mean) / std


def run_epoch(model, loader, optimizer, device, normalization, training,
              intervention_weight=1.0, intervention_weight_seconds=3.0):
    if loader is None:
        return None
    model.train(training)
    total_loss = 0.0
    total_samples = 0
    for batch in loader:
        fixed = batch["fixed_image"].to(device)
        rotating = batch["rotating_image"].to(device)
        imu = normalize_tensor(batch["imu"], normalization, "imu").to(device)
        vehicle = normalize_tensor(batch["vehicle"], normalization, "vehicle").to(device)
        target = normalize_tensor(batch["expert_action"], normalization, "expert_action").to(device)
        if training:
            optimizer.zero_grad()
        with torch.set_grad_enabled(training):
            prediction = model(fixed, rotating, imu, vehicle)
            per_sample_loss = torch.mean((prediction - target) ** 2, dim=1)
            if training and intervention_weight > 1.0:
                intervention_ids = batch["intervention_id"].to(device)
                elapsed = batch["intervention_elapsed_ns"].to(device)
                early_takeover = ((intervention_ids > 0) &
                                  (elapsed <= int(intervention_weight_seconds * 1e9)))
                weights = torch.where(
                    early_takeover,
                    torch.full_like(per_sample_loss, float(intervention_weight)),
                    torch.ones_like(per_sample_loss),
                )
                loss = torch.sum(per_sample_loss * weights) / torch.sum(weights)
            else:
                loss = torch.mean(per_sample_loss)
            if training:
                loss.backward()
                optimizer.step()
        count = int(fixed.size(0))
        total_loss += float(loss.item()) * count
        total_samples += count
    if total_samples == 0:
        raise RuntimeError("DataLoader produced no samples")
    return total_loss / total_samples


def make_loader(data, batch_size, shuffle):
    if data is None or len(data) == 0:
        return None
    return DataLoader(data, batch_size=batch_size, shuffle=shuffle, num_workers=0)


def combined_loss(demo_loss, intervention_loss, demo_count, intervention_count):
    values = [(demo_loss, demo_count), (intervention_loss, intervention_count)]
    values = [(loss, count) for loss, count in values if loss is not None and count > 0]
    if not values:
        raise RuntimeError("Validation split has no samples")
    return sum(loss * count for loss, count in values) / sum(count for _, count in values)


def checkpoint_payload(model, args, normalization, manifest):
    """Everything a checkpoint stores except the selection results."""
    return {
        "model_state_dict": model.state_dict(),
        "model_config": {"use_tire_pwm": not args.exclude_tire_pwm,
                         "architecture_version": ARCHITECTURE_VERSION},
        "normalization": normalization,
        "image_size": [160, 120],
        "input_schema": {
            "fixed_image": [1, 120, 160],
            "rotating_image": [1, 120, 160],
            "imu": 6, "vehicle": 7,
        },
        "output_schema": ["steer_voltage", "throttle_voltage"],
        "training_config": {
            "intervention_weight": args.intervention_weight,
            "intervention_weight_seconds": args.intervention_weight_seconds,
            "retrained_from_scratch": True,
            "final_fit_on_all_data": bool(args.train_on_all),
        },
        "source_sessions": [
            item["session_dir"] for item in manifest.get("source_sessions", [])
        ],
    }



def publish_checkpoint(source_path, destination_path):
    """Atomically update the stable inference checkpoint without touching session artifacts."""
    destination_path = os.path.abspath(os.path.expanduser(destination_path))
    destination_dir = os.path.dirname(destination_path)
    os.makedirs(destination_dir, exist_ok=True)
    temporary_path = destination_path + ".tmp.{}".format(os.getpid())
    try:
        shutil.copy2(source_path, temporary_path)
        os.replace(temporary_path, destination_path)
    finally:
        try:
            if os.path.exists(temporary_path):
                os.unlink(temporary_path)
        except OSError:
            pass
    return destination_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--split-manifest", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument(
        "--publish-checkpoint",
        default="~/ros2_ws/dagger_data/models/best_policy.pt",
        help="atomically update the stable inference checkpoint after successful training; "
             "use an empty string to disable publication")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--learning-rate", type=float, default=1e-3)
    parser.add_argument("--patience", type=int, default=12)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--exclude-tire-pwm", action="store_true",
                        help="zero vehicle input column 1 to reduce direct label leakage")
    parser.add_argument("--intervention-weight", type=float, default=1.0,
                        help="relative training loss weight for early takeover samples (>=1.0)")
    parser.add_argument("--intervention-weight-seconds", type=float, default=3.0,
                        help="apply the extra weight only during the first N seconds after takeover")
    parser.add_argument("--demo-regression-tolerance", type=float, default=1.5,
                        help="a checkpoint is eligible only if its demonstration validation loss is "
                             "within this factor of the best seen so far (>=1.0, 'inf' disables)")
    parser.add_argument("--train-on-all", action="store_true",
                        help="final fit: train on train+validation+test for exactly --fixed-epochs "
                             "epochs, with no model selection and no held-out metrics")
    parser.add_argument("--fixed-epochs", type=int, default=0,
                        help="epoch count for --train-on-all (use the best epoch of the selection run)")
    args = parser.parse_args()
    if args.demo_regression_tolerance < 1.0:
        parser.error("--demo-regression-tolerance must be >= 1.0")
    if args.train_on_all and args.fixed_epochs <= 0:
        parser.error("--train-on-all needs --fixed-epochs > 0")
    if (args.epochs <= 0 or args.batch_size <= 0 or args.patience <= 0
            or args.learning_rate <= 0 or args.intervention_weight < 1.0
            or args.intervention_weight_seconds < 0):
        parser.error("training values must be positive; intervention-weight >= 1 and "
                     "intervention-weight-seconds >= 0")

    cache = {}
    try:
        seed_everything(args.seed)
        manifest_path = os.path.abspath(os.path.expanduser(args.split_manifest))
        manifest = load_manifest(manifest_path)
        splits = manifest["splits"]
        train_entries = splits["train"]
        if args.train_on_all:
            train_entries = splits["train"] + splits["validation"] + splits["test"]
        normalization = compute_normalization(train_entries)
        train_data = make_split(train_entries, cache)
        validation_demo_entries = grouped_entries(splits["validation"], "demonstration")
        validation_intervention_entries = grouped_entries(splits["validation"], "intervention")
        test_demo_entries = grouped_entries(splits["test"], "demonstration")
        test_intervention_entries = grouped_entries(splits["test"], "intervention")
        validation_demo = make_split(validation_demo_entries, cache)
        validation_intervention = make_split(validation_intervention_entries, cache)
        test_demo = make_split(test_demo_entries, cache)
        test_intervention = make_split(test_intervention_entries, cache)
        output_dir = os.path.abspath(os.path.expanduser(args.output_dir))
        os.makedirs(output_dir, exist_ok=True)
        with open(os.path.join(output_dir, "normalization.json"), "w") as stream:
            json.dump(normalization, stream, indent=2)
            stream.write("\n")

        train_loader = make_loader(train_data, args.batch_size, True)
        validation_demo_loader = make_loader(validation_demo, args.batch_size, False)
        validation_intervention_loader = make_loader(validation_intervention, args.batch_size, False)
        device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        model = DAggerPolicy(use_tire_pwm=not args.exclude_tire_pwm).to(device)
        optimizer = torch.optim.Adam(model.parameters(), lr=args.learning_rate)
        history = []
        best_loss = float("inf")
        best_metric = "intervention_val_loss"
        best_epoch = 0
        stale_epochs = 0
        checkpoint_path = os.path.join(output_dir, "best_policy.pt")
        best_demo_loss = float("inf")

        total_epochs = args.fixed_epochs if args.train_on_all else args.epochs
        for epoch in range(1, total_epochs + 1):
            train_loss = run_epoch(
                model, train_loader, optimizer, device, normalization, True,
                args.intervention_weight, args.intervention_weight_seconds)
            if args.train_on_all:
                history.append({"epoch": epoch, "train_mse_normalized": train_loss})
                print("epoch {:03d}/{:03d} train={:.6f} (final fit on all data)".format(
                    epoch, total_epochs, train_loss), flush=True)
                continue
            demo_val_loss = run_epoch(
                model, validation_demo_loader, optimizer, device, normalization, False)
            intervention_val_loss = run_epoch(
                model, validation_intervention_loader, optimizer, device, normalization, False)
            validation_loss = combined_loss(
                demo_val_loss, intervention_val_loss,
                len(validation_demo) if validation_demo is not None else 0,
                len(validation_intervention) if validation_intervention is not None else 0)
            # HG-DAgger's target distribution drives checkpoint selection whenever
            # held-out takeover episodes exist. The BC metric remains visible.
            selection_metric = ("intervention_val_loss" if intervention_val_loss is not None
                                else "demonstration_val_loss")
            selection_loss = (intervention_val_loss if intervention_val_loss is not None
                              else demo_val_loss)
            # Do not let takeover fitting silently erase the original demonstrations:
            # an epoch whose demonstration loss regressed too far is not eligible.
            eligible = True
            if demo_val_loss is not None:
                best_demo_loss = min(best_demo_loss, demo_val_loss)
                eligible = demo_val_loss <= args.demo_regression_tolerance * best_demo_loss
            record = {
                "epoch": epoch,
                "train_mse_normalized": train_loss,
                "demonstration_val_loss": demo_val_loss,
                "intervention_val_loss": intervention_val_loss,
                "combined_val_loss": validation_loss,
                "selection_metric": selection_metric,
                "selection_loss": selection_loss,
                "eligible": eligible,
            }
            history.append(record)
            print("epoch {:03d}/{:03d} train={:.6f} demo_val={} intervention_val={} combined_val={:.6f}".format(
                epoch, args.epochs, train_loss,
                "n/a" if demo_val_loss is None else "{:.6f}".format(demo_val_loss),
                "n/a" if intervention_val_loss is None else "{:.6f}".format(intervention_val_loss),
                validation_loss), flush=True)
            if eligible and selection_loss < best_loss:
                best_loss = selection_loss
                best_metric = selection_metric
                best_epoch = epoch
                stale_epochs = 0
                payload = checkpoint_payload(model, args, normalization, manifest)
                payload.update({
                    "best_epoch": best_epoch,
                    "validation_mse_normalized": validation_loss,
                    "checkpoint_selection_metric": best_metric,
                    "checkpoint_selection_loss": best_loss,
                    "validation_components": {
                        "demonstration": demo_val_loss,
                        "intervention": intervention_val_loss,
                    },
                })
                torch.save(payload, checkpoint_path)
            else:
                stale_epochs += 1
                if stale_epochs >= args.patience:
                    print("early stopping at epoch {}".format(epoch), flush=True)
                    break

        if args.train_on_all:
            payload = checkpoint_payload(model, args, normalization, manifest)
            payload.update({
                "best_epoch": total_epochs,
                "validation_mse_normalized": None,
                "checkpoint_selection_metric": "fixed_epochs_final_fit",
                "checkpoint_selection_loss": None,
                "validation_components": None,
            })
            torch.save(payload, checkpoint_path)
            published_checkpoint = None
            if args.publish_checkpoint:
                published_checkpoint = publish_checkpoint(
                    checkpoint_path, args.publish_checkpoint)
            with open(os.path.join(output_dir, "training_history.json"), "w") as stream:
                json.dump({"history": history, "epochs": total_epochs,
                           "final_fit_on_all_data": True,
                           "note": "no held-out data; metrics come from the selection run",
                           "intervention_weight": args.intervention_weight,
                           "intervention_weight_seconds": args.intervention_weight_seconds,
                           "device": str(device)}, stream, indent=2)
                stream.write("\n")
            print(json.dumps({"status": "trained", "checkpoint": checkpoint_path,
                              "published_checkpoint": published_checkpoint,
                              "final_fit_on_all_data": True, "epochs": total_epochs,
                              "device": str(device)}, indent=2))
            return 0

        # Evaluate the selected checkpoint exactly once on the held-out test episodes.
        checkpoint = torch.load(checkpoint_path, map_location=device)
        model.load_state_dict(checkpoint["model_state_dict"])
        test_demo_loss = run_epoch(
            model, make_loader(test_demo, args.batch_size, False),
            optimizer, device, normalization, False)
        test_intervention_loss = run_epoch(
            model, make_loader(test_intervention, args.batch_size, False),
            optimizer, device, normalization, False)
        test_summary = {
            "demonstration_test_loss": test_demo_loss,
            "intervention_test_loss": test_intervention_loss,
            "combined_test_loss": combined_loss(
                test_demo_loss, test_intervention_loss,
                len(test_demo) if test_demo is not None else 0,
                len(test_intervention) if test_intervention is not None else 0),
            "test_samples": {
                "demonstration": len(test_demo) if test_demo is not None else 0,
                "intervention": len(test_intervention) if test_intervention is not None else 0,
            },
            "test_is_held_out": True,
        }
        with open(os.path.join(output_dir, "test_metrics.json"), "w") as stream:
            json.dump(test_summary, stream, indent=2)
            stream.write("\n")
        with open(os.path.join(output_dir, "training_history.json"), "w") as stream:
            json.dump({
                "history": history, "best_epoch": best_epoch,
                "best_selection_metric": best_metric,
                "best_selection_validation_loss": best_loss,
                "intervention_weight": args.intervention_weight,
                "intervention_weight_seconds": args.intervention_weight_seconds,
                "source_sessions": [
                    item["session_dir"] for item in manifest.get("source_sessions", [])
                ],
                "device": str(device), "test_metrics": test_summary,
            }, stream, indent=2)
            stream.write("\n")
        published_checkpoint = None
        if args.publish_checkpoint:
            published_checkpoint = publish_checkpoint(
                checkpoint_path, args.publish_checkpoint)
        print(json.dumps({
            "status": "trained", "checkpoint": checkpoint_path,
            "published_checkpoint": published_checkpoint,
            "best_epoch": best_epoch, "best_selection_metric": best_metric,
            "best_selection_validation_loss": best_loss,
            "validation": {
                "demonstration": history[best_epoch - 1]["demonstration_val_loss"],
                "intervention": history[best_epoch - 1]["intervention_val_loss"],
            },
            "test": test_summary, "device": str(device),
        }, indent=2))
        return 0
    except (OSError, ValueError, KeyError, RuntimeError, csv.Error) as exc:
        print("Training failed: {}".format(exc), file=sys.stderr)
        return 2
    finally:
        for dataset in cache.values():
            dataset.close()


if __name__ == "__main__":
    sys.exit(main())
