#!/usr/bin/env python3
"""Exercise split boundary logic using synthetic indices; no recorded data required."""
import json
from dataset_split import chronological_split


def main():
    indices = list(range(1000))
    result = chronological_split(indices, 30)
    sets = {name: set(values) for name, values in result.items()}
    if not all(sets.values()):
        raise RuntimeError("A split is empty")
    if sets["train"] & sets["validation"] or sets["train"] & sets["test"] or sets["validation"] & sets["test"]:
        raise RuntimeError("Split indices overlap")
    if max(sets["train"]) >= min(sets["validation"]):
        raise RuntimeError("Train/validation order is not chronological")
    if max(sets["validation"]) >= min(sets["test"]):
        raise RuntimeError("Validation/test order is not chronological")
    train_val_gap = min(sets["validation"]) - max(sets["train"]) - 1
    val_test_gap = min(sets["test"]) - max(sets["validation"]) - 1
    if train_val_gap < 60 or val_test_gap < 60:
        raise RuntimeError("Embargo gap was not applied on both sides")
    print(json.dumps({"status": "PASS", "counts": {
        name: len(values) for name, values in sets.items()},
        "train_validation_embargo": train_val_gap,
        "validation_test_embargo": val_test_gap}, indent=2))


if __name__ == "__main__":
    main()
