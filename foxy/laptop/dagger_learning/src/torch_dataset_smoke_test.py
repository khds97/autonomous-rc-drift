#!/usr/bin/env python3
"""Run a small end-to-end Dataset/DataLoader shape and value check."""

import argparse
import json

import torch
from torch.utils.data import DataLoader

from torch_dataset import TorchDAggerDataset


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_tensor(name, tensor, expected_shape):
    require(
        tuple(tensor.shape) == expected_shape,
        "{} shape mismatch: expected {}, got {}".format(
            name, expected_shape, tuple(tensor.shape)
        ),
    )
    require(
        tensor.dtype == torch.float32,
        "{} must be float32, got {}".format(name, tensor.dtype),
    )
    require(
        bool(torch.isfinite(tensor).all()),
        "{} contains NaN or Inf".format(name),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True)
    parser.add_argument("--batch-size", type=int, default=8)
    args = parser.parse_args()

    if args.batch_size <= 0:
        parser.error("--batch-size must be positive")

    dataset = TorchDAggerDataset(args.session_dir)
    try:
        sample_count = len(dataset)
        require(sample_count > 0, "Dataset is empty")

        loader = DataLoader(
            dataset,
            batch_size=args.batch_size,
            shuffle=False,
            num_workers=0,
        )
        batch = next(iter(loader))
        batch_size = int(batch["imu"].shape[0])

        expected_shapes = {
            "fixed_image": (batch_size, 1, 120, 160),
            "rotating_image": (batch_size, 1, 120, 160),
            "imu": (batch_size, 6),
            "vehicle": (batch_size, 7),
            "expert_action": (batch_size, 2),
        }

        for name, expected_shape in expected_shapes.items():
            check_tensor(name, batch[name], expected_shape)

        for name in ("fixed_image", "rotating_image"):
            image = batch[name]
            require(
                float(image.min()) >= 0.0 and float(image.max()) <= 1.0,
                "{} values are outside [0, 1]".format(name),
            )

        sensor_vector = torch.cat(
            (batch["imu"], batch["vehicle"]),
            dim=1,
        )
        check_tensor(
            "sensor_vector",
            sensor_vector,
            (batch_size, 13),
        )

        result = {
            "status": "PASS",
            "dataset_samples": sample_count,
            "batch_size": batch_size,
            "tensor_shapes": {
                name: list(batch[name].shape)
                for name in expected_shapes
            },
            "sensor_vector_shape": list(sensor_vector.shape),
            "image_value_range": {
                name: [
                    float(batch[name].min()),
                    float(batch[name].max()),
                ]
                for name in ("fixed_image", "rotating_image")
            },
            "expert_action_value_range": {
                "steer_voltage": [
                    float(batch["expert_action"][:, 0].min()),
                    float(batch["expert_action"][:, 0].max()),
                ],
                "throttle_voltage": [
                    float(batch["expert_action"][:, 1].min()),
                    float(batch["expert_action"][:, 1].max()),
                ],
            },
        }
        print(json.dumps(result, indent=2))

    finally:
        dataset.close()


if __name__ == "__main__":
    main()
