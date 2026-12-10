#!/usr/bin/env python3
"""Run a real saved checkpoint on one actual sample from a built DAgger session."""
import argparse
import json
import sys

from dataset_loader import DAggerDataset
from policy_inference import DAggerPolicyRunner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--session-dir", required=True)
    parser.add_argument("--index", type=int, default=0,
                        help="zero-based row position in dataset/samples.csv")
    args = parser.parse_args()

    dataset = None
    try:
        dataset = DAggerDataset(args.session_dir, decode_images=False)
        if not len(dataset):
            raise ValueError("Session dataset is empty")
        if args.index < 0 or args.index >= len(dataset):
            raise ValueError("--index must be between 0 and {}".format(len(dataset) - 1))
        sample = dataset[args.index]
        runner = DAggerPolicyRunner(args.checkpoint, device="cpu")
        prediction = runner.predict(
            sample["fixed_image"], sample["rotating_image"],
            sample["imu"], sample["vehicle"])
        target = sample["expert_action"]
        ranges_ok = bool(prediction["within_dac_range"])
        result = {
            "status": "PASS" if ranges_ok else "FAIL",
            "sample_index": sample["sample_index"],
            "target": {
                "steer_voltage": float(target[0]),
                "throttle_voltage": float(target[1]),
            },
            "prediction": {
                "steer_voltage": prediction["steer_voltage"],
                "throttle_voltage": prediction["throttle_voltage"],
            },
            "absolute_error": {
                "steer_voltage": abs(prediction["steer_voltage"] - float(target[0])),
                "throttle_voltage": abs(prediction["throttle_voltage"] - float(target[1])),
            },
            # A prediction outside 0-3.3 V cannot be output, so it fails the test.
            "within_dac_range": ranges_ok,
            # Informational: outside the labels seen in training (None if the checkpoint has no range).
            "within_training_range": prediction["within_training_range"],
        }
        print(json.dumps(result, indent=2))
        return 0 if ranges_ok else 1
    except (OSError, ValueError, KeyError, RuntimeError, TypeError) as exc:
        print("Checkpoint inference test failed: {}".format(exc), file=sys.stderr)
        return 2
    finally:
        if dataset is not None:
            dataset.close()


if __name__ == "__main__":
    sys.exit(main())
