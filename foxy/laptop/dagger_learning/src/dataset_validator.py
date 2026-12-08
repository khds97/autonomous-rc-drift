#!/usr/bin/env python3
"""Validate every sample in a completed DAgger dataset."""

import argparse
import json
import os
import sys
from collections import Counter

import numpy as np

from dataset_loader import (
    DAggerDataset,
    IMU_FIELDS,
    VEHICLE_FIELDS,
    EXPERT_FIELDS,
    EXPERT_FLAG_FIELDS,
)


def summarize(values):
    """Return distribution statistics for finite numeric values only."""
    values = np.asarray(values, dtype=np.float64).reshape(-1)
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return None
    return {
        'count': int(finite.size),
        'min': float(np.min(finite)),
        'max': float(np.max(finite)),
        'mean': float(np.mean(finite)),
        'std': float(np.std(finite)),
        'p50': float(np.percentile(finite, 50)),
        'p95': float(np.percentile(finite, 95)),
        'p99': float(np.percentile(finite, 99)),
    }


def field_report(values_by_field, nonfinite_counts):
    report = {}
    for field, values in values_by_field.items():
        stats = summarize(values)
        count = len(values)
        zero_count = sum(value == 0.0 for value in values if np.isfinite(value))
        report[field] = {
            'statistics': stats,
            'nonfinite_count': int(nonfinite_counts[field]),
            'zero_count': int(zero_count),
            'zero_ratio': (
                float(zero_count / count) if count else None
            ),
        }
    return report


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

    imu_values = {field: [] for field in IMU_FIELDS}
    vehicle_values = {field: [] for field in VEHICLE_FIELDS}
    expert_values = {field: [] for field in EXPERT_FIELDS}
    nonfinite_counts = {
        group: {field: 0 for field in fields}
        for group, fields in (
            ('imu', IMU_FIELDS),
            ('vehicle', VEHICLE_FIELDS),
            ('expert_action', EXPERT_FIELDS),
        )
    }
    # Sequence and STM32 timestamps are identifiers, not categorical flags.
    expert_flag_fields = ('mode_flag', 'punishment_flag')
    expert_flag_counts = {field: Counter() for field in expert_flag_fields}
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

                for group, fields, key in (
                    ('imu', IMU_FIELDS, 'imu'),
                    ('vehicle', VEHICLE_FIELDS, 'vehicle'),
                    ('expert_action', EXPERT_FIELDS, 'expert_action'),
                ):
                    values = sample[key]
                    if not np.all(np.isfinite(values)):
                        errors.append('row {}: {} contains NaN/Inf'.format(i, key))
                    for field, value in zip(fields, values):
                        value = float(value)
                        if not np.isfinite(value):
                            nonfinite_counts[group][field] += 1
                        if group == 'imu':
                            imu_values[field].append(value)
                        elif group == 'vehicle':
                            vehicle_values[field].append(value)
                        else:
                            expert_values[field].append(value)

                for field in expert_flag_fields:
                    expert_flag_counts[field][str(sample['expert_flags'][field])] += 1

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
        'imu_field_stats': field_report(imu_values, nonfinite_counts['imu']),
        'vehicle_field_stats': field_report(
            vehicle_values, nonfinite_counts['vehicle']),
        'expert_action_field_stats': field_report(
            expert_values, nonfinite_counts['expert_action']),
        'expert_flag_counts': {
            field: dict(counts) for field, counts in expert_flag_counts.items()
        },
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
