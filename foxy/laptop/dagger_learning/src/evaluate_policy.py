#!/usr/bin/env python3
"""Evaluate a trained policy once on the held-out test split."""
import argparse
import csv
import json
import os
import sys

import numpy as np
import torch
from torch.utils.data import ConcatDataset, DataLoader, Subset

from policy_model import DAggerPolicy, check_architecture
from torch_dataset import TorchDAggerDataset


def build_test_dataset(entries):
    cache = {}
    subsets = []
    for entry in entries:
        path = entry["session_dir"]
        if path not in cache:
            cache[path] = TorchDAggerDataset(path)
        dataset = cache[path]
        indices = [int(value) for value in entry["sample_indices"]]
        if not indices or min(indices) < 0 or max(indices) >= len(dataset):
            raise ValueError("Invalid test indices for {}".format(path))
        subsets.append(Subset(dataset, indices))
    if not subsets:
        raise ValueError("Test split is empty")
    combined = subsets[0] if len(subsets) == 1 else ConcatDataset(subsets)
    return combined, cache


def predict(model, dataset, stats, device, batch_size):
    """Return (targets, predictions) in volts for one dataset."""
    loader = DataLoader(dataset, batch_size=batch_size, shuffle=False, num_workers=0)
    imu_mean = torch.tensor(stats["imu"]["mean"], dtype=torch.float32)
    imu_std = torch.tensor(stats["imu"]["std"], dtype=torch.float32)
    vehicle_mean = torch.tensor(stats["vehicle"]["mean"], dtype=torch.float32)
    vehicle_std = torch.tensor(stats["vehicle"]["std"], dtype=torch.float32)
    action_mean = np.asarray(stats["expert_action"]["mean"], dtype=np.float64)
    action_std = np.asarray(stats["expert_action"]["std"], dtype=np.float64)
    targets, predictions = [], []
    with torch.no_grad():
        for batch in loader:
            imu = ((batch["imu"] - imu_mean) / imu_std).to(device)
            vehicle = ((batch["vehicle"] - vehicle_mean) / vehicle_std).to(device)
            output = model(batch["fixed_image"].to(device),
                           batch["rotating_image"].to(device), imu, vehicle)
            predictions.append(output.cpu().numpy() * action_std + action_mean)
            targets.append(batch["expert_action"].numpy())
    return np.concatenate(targets, axis=0), np.concatenate(predictions, axis=0)


def compute_metrics(y_true, y_pred, stats):
    error = y_pred - y_true
    names = ("steer_voltage", "throttle_voltage")
    # Baseline: always output the training mean. A model that cannot beat it
    # has learned nothing, which matters when most rows are the neutral stick.
    baseline = np.asarray(stats["expert_action"]["mean"], dtype=np.float64)
    baseline_error = baseline[np.newaxis, :] - y_true
    metrics = {}
    for i, name in enumerate(names):
        rmse = float(np.sqrt(np.mean(error[:, i] ** 2)))
        baseline_rmse = float(np.sqrt(np.mean(baseline_error[:, i] ** 2)))
        metrics[name] = {
            "mae": float(np.mean(np.abs(error[:, i]))),
            "rmse": rmse,
            "baseline_mae": float(np.mean(np.abs(baseline_error[:, i]))),
            "baseline_rmse": baseline_rmse,
            # Below 1.0 means better than the baseline.
            "rmse_ratio_to_baseline": rmse / baseline_rmse if baseline_rmse > 0 else None,
            "target_mean": float(np.mean(y_true[:, i])),
            "prediction_mean": float(np.mean(y_pred[:, i])),
        }
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--split-manifest", required=True)
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--batch-size", type=int, default=32)
    args = parser.parse_args()
    if args.batch_size <= 0:
        parser.error("--batch-size must be positive")

    cache = {}
    try:
        with open(os.path.expanduser(args.split_manifest), "r") as stream:
            manifest = json.load(stream)
        checkpoint = torch.load(os.path.expanduser(args.checkpoint), map_location="cpu")
        check_architecture(checkpoint)
        test_entries = manifest["splits"]["test"]
        if not test_entries:
            raise ValueError("Test split is empty")
        stats = checkpoint["normalization"]
        device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        model = DAggerPolicy(
            use_tire_pwm=checkpoint.get("model_config", {}).get("use_tire_pwm", True))
        model.load_state_dict(checkpoint["model_state_dict"])
        model.to(device)
        model.eval()

        # Version-1 manifests have no label_group and hold only demonstration rows.
        group_names = []
        for entry in test_entries:
            name = entry.get("label_group", "demonstration")
            if name not in group_names:
                group_names.append(name)
        per_group = {}
        for name in group_names:
            group_entries = [entry for entry in test_entries
                             if entry.get("label_group", "demonstration") == name]
            dataset, group_cache = build_test_dataset(group_entries)
            cache.update({"{}:{}".format(name, key): value
                          for key, value in group_cache.items()})
            per_group[name] = predict(model, dataset, stats, device, args.batch_size)

        y_true = np.concatenate([per_group[name][0] for name in group_names], axis=0)
        y_pred = np.concatenate([per_group[name][1] for name in group_names], axis=0)
        labels = [name for name in group_names for _ in range(len(per_group[name][0]))]
        metrics = compute_metrics(y_true, y_pred, stats)
        group_metrics = {
            name: {"samples": int(len(per_group[name][0])),
                   "metrics": compute_metrics(per_group[name][0], per_group[name][1], stats)}
            for name in group_names
        }
        os.makedirs(os.path.abspath(os.path.expanduser(args.output_dir)), exist_ok=True)
        output_dir = os.path.abspath(os.path.expanduser(args.output_dir))
        with open(os.path.join(output_dir, "test_metrics.json"), "w") as stream:
            json.dump({"samples": int(len(y_true)), "metrics": metrics,
                       "groups": group_metrics}, stream, indent=2)
            stream.write("\n")
        with open(os.path.join(output_dir, "test_predictions.csv"), "w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["label_group", "target_steer_voltage", "pred_steer_voltage",
                             "target_throttle_voltage", "pred_throttle_voltage"])
            for label, truth, pred in zip(labels, y_true, y_pred):
                writer.writerow([label, float(truth[0]), float(pred[0]),
                                 float(truth[1]), float(pred[1])])
        print(json.dumps({"status": "evaluated", "samples": int(len(y_true)),
                          "metrics": metrics, "groups": group_metrics}, indent=2))
        return 0
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        print("Evaluation failed: {}".format(exc), file=sys.stderr)
        return 2
    finally:
        for dataset in cache.values():
            dataset.close()


if __name__ == "__main__":
    sys.exit(main())
