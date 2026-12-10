#!/usr/bin/env python3
"""Train the multimodal DAgger policy using a split.json manifest."""
import argparse
import csv
import json
import os
import random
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
    if manifest.get("format_version") != 1:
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
        raise ValueError("Split has no samples")
    return subsets[0] if len(subsets) == 1 else ConcatDataset(subsets)


def compute_normalization(train_entries):
    """Read only training CSV rows; never decode images or inspect val/test values."""
    collected = {"imu": [], "vehicle": [], "expert_action": []}
    fields = {
        "imu": IMU_FIELDS,
        "vehicle": VEHICLE_FIELDS,
        "expert_action": EXPERT_FIELDS,
    }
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
            raise ValueError("{} split indices are missing from {}".format(
                len(missing), path))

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
            # Range of the labels seen in training, used to flag suspicious outputs.
            result[name]["min"] = array.min(axis=0).tolist()
            result[name]["max"] = array.max(axis=0).tolist()
    return result


def normalize_tensor(tensor, stats, name):
    mean = torch.tensor(stats[name]["mean"], dtype=torch.float32)
    std = torch.tensor(stats[name]["std"], dtype=torch.float32)
    return (tensor - mean) / std


def run_epoch(model, loader, optimizer, device, normalization, training,
              intervention_weight=1.0):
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
                weights = torch.where(
                    intervention_ids > 0,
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--split-manifest", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--learning-rate", type=float, default=1e-3)
    parser.add_argument("--patience", type=int, default=12)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--exclude-tire-pwm", action="store_true",
                        help="zero vehicle input column 1 to reduce direct label leakage")
    parser.add_argument("--intervention-weight", type=float, default=1.0,
                        help="relative training loss weight for human takeover samples (>=1.0)")
    args = parser.parse_args()
    if args.epochs <= 0 or args.batch_size <= 0 or args.patience <= 0 or args.learning_rate <= 0:
        parser.error("epochs, batch-size, patience and learning-rate must be positive")
    if args.intervention_weight < 1.0:
        parser.error("intervention-weight must be >= 1.0")

    cache = {}
    try:
        seed_everything(args.seed)
        manifest_path = os.path.abspath(os.path.expanduser(args.split_manifest))
        manifest = load_manifest(manifest_path)
        normalization = compute_normalization(manifest["splits"]["train"])
        train_data = make_split(manifest["splits"]["train"], cache)
        validation_data = make_split(manifest["splits"]["validation"], cache)
        output_dir = os.path.abspath(os.path.expanduser(args.output_dir))
        os.makedirs(output_dir, exist_ok=True)
        with open(os.path.join(output_dir, "normalization.json"), "w") as stream:
            json.dump(normalization, stream, indent=2)
            stream.write("\n")

        train_loader = DataLoader(train_data, batch_size=args.batch_size,
                                  shuffle=True, num_workers=0)
        validation_loader = DataLoader(validation_data, batch_size=args.batch_size,
                                        shuffle=False, num_workers=0)
        device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        model = DAggerPolicy(use_tire_pwm=not args.exclude_tire_pwm).to(device)
        optimizer = torch.optim.Adam(model.parameters(), lr=args.learning_rate)
        history = []
        best_loss = float("inf")
        best_epoch = 0
        stale_epochs = 0
        checkpoint_path = os.path.join(output_dir, "best_policy.pt")

        for epoch in range(1, args.epochs + 1):
            train_loss = run_epoch(
                model, train_loader, optimizer, device, normalization, True,
                args.intervention_weight)
            validation_loss = run_epoch(
                model, validation_loader, optimizer, device, normalization, False)
            history.append({"epoch": epoch, "train_mse_normalized": train_loss,
                            "validation_mse_normalized": validation_loss})
            print("epoch {:03d}/{:03d} train_mse={:.6f} val_mse={:.6f}".format(
                epoch, args.epochs, train_loss, validation_loss), flush=True)
            if validation_loss < best_loss:
                best_loss = validation_loss
                best_epoch = epoch
                stale_epochs = 0
                torch.save({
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
                    "best_epoch": best_epoch,
                    "validation_mse_normalized": best_loss,
                    "training_config": {
                        "intervention_weight": args.intervention_weight,
                        "retrained_from_scratch": True,
                    },
                    "source_sessions": [
                        item["session_dir"] for item in manifest.get("source_sessions", [])
                    ],
                }, checkpoint_path)
            else:
                stale_epochs += 1
                if stale_epochs >= args.patience:
                    print("early stopping at epoch {}".format(epoch), flush=True)
                    break

        with open(os.path.join(output_dir, "training_history.json"), "w") as stream:
            json.dump({"history": history, "best_epoch": best_epoch,
                       "best_validation_mse_normalized": best_loss,
                       "intervention_weight": args.intervention_weight,
                       "source_sessions": [
                           item["session_dir"] for item in manifest.get("source_sessions", [])
                       ],
                       "device": str(device)}, stream, indent=2)
            stream.write("\n")
        print(json.dumps({"status": "trained", "checkpoint": checkpoint_path,
                          "best_epoch": best_epoch,
                          "best_validation_mse_normalized": best_loss,
                          "device": str(device)}, indent=2))
        return 0
    except (OSError, ValueError, KeyError, RuntimeError, csv.Error) as exc:
        print("Training failed: {}".format(exc), file=sys.stderr)
        return 2
    finally:
        for dataset in cache.values():
            dataset.close()


if __name__ == "__main__":
    sys.exit(main())
