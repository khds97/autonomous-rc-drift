#!/usr/bin/env python3
"""Validate every sample in a completed DAgger dataset."""

import argparse
import json
import os
import sys

import numpy as np

from dataset_loader import DAggerDataset


def summarize(values):
    values = np.asarray(values, dtype=np.float64)
    if values.size == 0:
        return None
    return {
        'min': float(np.min(values)),
        'p50': float(np.percentile(values, 50)),
        'p95': float(np.percentile(values, 95)),
        'p99': float(np.percentile(values, 99)),
        'max': float(np.max(values)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir', required=True)
    args = parser.parse_args()

    dataset = DAggerDataset(args.session_dir, decode_images=True)
    if len(dataset) == 0:
        print('ERROR: dataset is empty', file=sys.stderr)
        return 2

    errors = []
    image_shapes = {'fixed': set(), 'rotating': set()}
    time_deltas = {'rotating': [], 'imu': [], 'sensors': [], 'expert': []}
    expert_values = {'steer_voltage': [], 'throttle_voltage': []}
    imu_values = []
    vehicle_values = []
    previous_anchor = None

    try:
        for i in range(len(dataset)):
            try:
                sample = dataset[i]
                if sample['sample_index'] != i:
                    errors.append('row {}: sample_index is {}'.format(
                        i, sample['sample_index']))

                anchor = sample['anchor_receive_ns']
                if previous_anchor is not None and anchor <= previous_anchor:
                    errors.append('row {}: anchor_receive_ns is not increasing'.format(i))
                previous_anchor = anchor

                for name in ('fixed', 'rotating'):
                    image = sample[name + '_image']
                    image_shapes[name].add(tuple(image.shape))
                    if image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3:
                        errors.append('row {}: invalid {} image dtype/shape'.format(i, name))

                for name in ('imu', 'vehicle', 'expert_action'):
                    values = sample[name]
                    if not np.all(np.isfinite(values)):
                        errors.append('row {}: {} contains NaN/Inf'.format(i, name))

                imu_values.extend(sample['imu'].tolist())
                vehicle_values.extend(sample['vehicle'].tolist())
                expert_values['steer_voltage'].append(float(sample['expert_action'][0]))
                expert_values['throttle_voltage'].append(float(sample['expert_action'][1]))

                for name, delta in sample['time_deltas_ns'].items():
                    time_deltas[name].append(abs(int(delta)) / 1e6)

            except Exception as exc:
                errors.append('row {}: {}'.format(i, exc))

    finally:
        dataset.close()

    report = {
        'session_dir': os.path.abspath(args.session_dir),
        'samples': len(dataset),
        'decoded_images': {
            'fixed': len(dataset) - sum('fixed_camera' in e for e in errors),
            'rotating': len(dataset) - sum('rotating_camera' in e for e in errors),
        },
        'image_shapes': {
            name: sorted(list(shapes)) for name, shapes in image_shapes.items()
        },
        'time_delta_abs_ms': {
            name: summarize(values) for name, values in time_deltas.items()
        },
        'expert_action_voltage': {
            name: summarize(values) for name, values in expert_values.items()
        },
        'imu_values': summarize(imu_values),
        'vehicle_values': summarize(vehicle_values),
        'error_count': len(errors),
        'errors_preview': errors[:20],
    }
    print(json.dumps(report, indent=2))

    expected_shape = {(480, 640, 3)}
    if (errors or image_shapes['fixed'] != expected_shape or
            image_shapes['rotating'] != expected_shape):
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
