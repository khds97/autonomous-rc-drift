#!/usr/bin/env python3
"""Build an aligned training table from one completed raw DAgger session."""

import argparse
import bisect
import csv
import json
import os
import tempfile


STREAMS = {
    'rotating': ('sensor_data/rotating_camera/index.csv', 50_000_000),
    'imu': ('sensor_data/imu.csv', 10_000_000),
    'sensors': ('sensor_data/sensors.csv', 20_000_000),
    'expert': ('expert_data/ctrl_val.csv', 15_000_000),
}


def read_csv(path):
    with open(path, 'r', newline='') as stream:
        return list(csv.DictReader(stream))


def timestamp(row):
    return int(row['receive_ns'])


def nearest(rows, times, target):
    if not rows:
        return None, None
    pos = bisect.bisect_left(times, target)
    candidates = []
    if pos < len(rows):
        candidates.append(pos)
    if pos:
        candidates.append(pos - 1)
    index = min(candidates, key=lambda i: (abs(times[i] - target), i))
    return index, times[index] - target


def annotate_intervention_segments(rows):
    """Assign an ID to each operator interval entered from laptop control."""
    active_id = 0
    next_id = 0
    active_start_ns = None
    previous_mode = None
    for row in rows:
        mode = int(row['mode_flag'])
        current_ns = timestamp(row)
        if previous_mode == 1 and mode == 0:
            next_id += 1
            active_id = next_id
            active_start_ns = current_ns
        elif mode == 1:
            active_id = 0
            active_start_ns = None
        row['_intervention_id'] = active_id
        row['_intervention_start_ns'] = active_start_ns
        previous_mode = mode


def stable_operator_label(rows, times, target_ns, tolerance_ns):
    """Return whether an anchor is bracketed by two operator-mode telemetry rows."""
    position = bisect.bisect_left(times, target_ns)
    if position <= 0 or position >= len(rows):
        return False, 0, 0
    before_time = times[position - 1]
    after_time = times[position]
    if target_ns - before_time > tolerance_ns or after_time - target_ns > tolerance_ns:
        return False, 0, 0
    before = rows[position - 1]
    after = rows[position]
    if int(before['mode_flag']) != 0 or int(after['mode_flag']) != 0:
        return False, 0, 0
    # The interval is continuously operator-controlled. The right-side row's
    # intervention ID identifies the current manual takeover episode, if any.
    intervention_id = int(after.get('_intervention_id', 0))
    start_ns = after.get('_intervention_start_ns')
    elapsed_ns = max(0, target_ns - int(start_ns)) if start_ns is not None else 0
    return True, intervention_id, elapsed_ns


def atomic_csv(path, header, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix='.samples_', dir=os.path.dirname(path))
    try:
        with os.fdopen(fd, 'w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=header)
            writer.writeheader()
            writer.writerows(rows)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    except Exception:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def build(args):
    root = os.path.abspath(args.session_dir)
    fixed_path = os.path.join(root, 'sensor_data/fixed_camera/index.csv')
    fixed = read_csv(fixed_path)
    stream_rows = {
        'rotating': read_csv(os.path.join(root, STREAMS['rotating'][0])),
        'imu': read_csv(os.path.join(root, STREAMS['imu'][0])),
        'sensors': read_csv(os.path.join(root, STREAMS['sensors'][0])),
        'expert': read_csv(os.path.join(root, STREAMS['expert'][0])),
    }
    tolerances = {
        'rotating': args.rotating_tolerance_ms * 1_000_000,
        'imu': args.imu_tolerance_ms * 1_000_000,
        'sensors': args.sensors_tolerance_ms * 1_000_000,
        'expert': args.expert_tolerance_ms * 1_000_000,
    }
    times = {}
    for name, rows in stream_rows.items():
        for source_index, row in enumerate(rows):
            row['_source_row_index'] = source_index
        rows.sort(key=timestamp)
        times[name] = [timestamp(row) for row in rows]

    annotate_intervention_segments(stream_rows['expert'])

    data_sizes = {}
    for camera in ('fixed', 'rotating'):
        data_path = os.path.join(root, 'sensor_data', camera + '_camera/data.bin')
        data_sizes[camera] = os.path.getsize(data_path)

    header = [
        'sample_index', 'anchor_receive_ns',
        'fixed_frame_index', 'fixed_stamp_ns', 'fixed_receive_ns',
        'fixed_offset', 'fixed_length',
        'rotating_row_index', 'rotating_frame_index', 'rotating_stamp_ns',
        'rotating_receive_ns', 'rotating_offset', 'rotating_length',
        'rotating_delta_ns',
        'imu_row_index', 'imu_stamp_ns', 'imu_receive_ns', 'imu_delta_ns',
        'accel_x', 'accel_y', 'accel_z', 'gyro_x', 'gyro_y', 'gyro_z',
        'sensors_row_index', 'sensors_stamp_ns', 'sensors_receive_ns',
        'sensors_delta_ns', 'rpm', 'tire_pwm', 'fl_speed', 'fr_speed',
        'rl_speed', 'rr_speed', 'current',
        'expert_row_index', 'expert_receive_ns', 'expert_delta_ns',
        'seq', 'stm_ms', 'steer_voltage', 'mode_flag', 'throttle_voltage',
        'punishment_flag', 'expert_label_valid', 'intervention_id',
        'intervention_elapsed_ns',
    ]
    samples = []
    rejected = {name: 0 for name in STREAMS}
    invalid_camera_ranges = 0

    for fixed_row in fixed:
        anchor = timestamp(fixed_row)
        fixed_offset = int(fixed_row['offset'])
        fixed_length = int(fixed_row['length'])
        if fixed_length <= 0 or fixed_offset < 0 or fixed_offset + fixed_length > data_sizes['fixed']:
            invalid_camera_ranges += 1
            continue

        matches = {}
        valid = True
        for name in STREAMS:
            row_index, delta = nearest(stream_rows[name], times[name], anchor)
            if row_index is None or abs(delta) > tolerances[name]:
                rejected[name] += 1
                valid = False
            else:
                matches[name] = (row_index, stream_rows[name][row_index], delta)
        if not valid:
            continue

        rotating_index, rotating, rotating_delta = matches['rotating']
        rotating_offset = int(rotating['offset'])
        rotating_length = int(rotating['length'])
        if (rotating_length <= 0 or rotating_offset < 0 or
                rotating_offset + rotating_length > data_sizes['rotating']):
            invalid_camera_ranges += 1
            continue

        imu_index, imu, imu_delta = matches['imu']
        sensors_index, sensors, sensors_delta = matches['sensors']
        expert_index, expert, expert_delta = matches['expert']
        label_valid, intervention_id, intervention_elapsed_ns = stable_operator_label(
            stream_rows['expert'], times['expert'], anchor, tolerances['expert'])
        sample = {
            'sample_index': len(samples),
            'anchor_receive_ns': anchor,
            'fixed_frame_index': fixed_row['frame_index'],
            'fixed_stamp_ns': fixed_row['stamp_ns'],
            'fixed_receive_ns': fixed_row['receive_ns'],
            'fixed_offset': fixed_offset,
            'fixed_length': fixed_length,
            'rotating_row_index': rotating['_source_row_index'],
            'rotating_frame_index': rotating['frame_index'],
            'rotating_stamp_ns': rotating['stamp_ns'],
            'rotating_receive_ns': rotating['receive_ns'],
            'rotating_offset': rotating_offset,
            'rotating_length': rotating_length,
            'rotating_delta_ns': rotating_delta,
            'imu_row_index': imu['_source_row_index'],
            'imu_stamp_ns': imu['stamp_ns'],
            'imu_receive_ns': imu['receive_ns'],
            'imu_delta_ns': imu_delta,
            'sensors_row_index': sensors['_source_row_index'],
            'sensors_stamp_ns': sensors['stamp_ns'],
            'sensors_receive_ns': sensors['receive_ns'],
            'sensors_delta_ns': sensors_delta,
            'expert_row_index': expert['_source_row_index'],
            'expert_receive_ns': expert['receive_ns'],
            'expert_delta_ns': expert_delta,
            'expert_label_valid': int(label_valid),
            'intervention_id': intervention_id if label_valid else 0,
            'intervention_elapsed_ns': intervention_elapsed_ns if label_valid else 0,
        }
        for key in ('accel_x', 'accel_y', 'accel_z', 'gyro_x', 'gyro_y', 'gyro_z'):
            sample[key] = imu[key]
        for key in ('rpm', 'tire_pwm', 'fl_speed', 'fr_speed', 'rl_speed', 'rr_speed', 'current'):
            sample[key] = sensors[key]
        for key in ('seq', 'stm_ms', 'steer_voltage', 'mode_flag',
                    'throttle_voltage', 'punishment_flag'):
            sample[key] = expert[key]
        samples.append(sample)

    output_dir = os.path.join(root, 'dataset')
    samples_path = os.path.join(output_dir, 'samples.csv')
    atomic_csv(samples_path, header, samples)

    validation = {
        'status': (
            'completed' if any(int(row['expert_label_valid']) for row in samples)
            else 'completed_no_labels' if samples else 'failed'),
        'alignment_clock': 'receive_ns',
        'anchor_stream': 'fixed_camera',
        'matching': 'nearest_neighbor_independent_per_stream',
        'tolerances_ms': {
            name: getattr(args, name + '_tolerance_ms')
            for name in STREAMS
        },
        'input_rows': {
            'fixed_camera': len(fixed),
            'rotating_camera': len(stream_rows['rotating']),
            'imu': len(stream_rows['imu']),
            'sensors': len(stream_rows['sensors']),
            'expert': len(stream_rows['expert']),
        },
        'accepted_samples': len(samples),
        'expert_label_samples': sum(int(row['expert_label_valid']) for row in samples),
        'intervention_samples': sum(
            int(row['expert_label_valid']) and int(row['intervention_id']) > 0
            for row in samples),
        'operator_demonstration_samples': sum(
            int(row['expert_label_valid']) and int(row['intervention_id']) == 0
            for row in samples),
        'rejected_fixed_frames': len(fixed) - len(samples),
        'rejected_by_stream_tolerance': rejected,
        'invalid_camera_byte_ranges': invalid_camera_ranges,
        'camera_data_bytes': data_sizes,
        'samples_csv': 'dataset/samples.csv',
    }
    os.makedirs(output_dir, exist_ok=True)
    validation_path = os.path.join(output_dir, 'validation.yaml')
    temporary = validation_path + '.tmp'
    with open(temporary, 'w') as stream:
        json.dump(validation, stream, indent=2)
        stream.write('\n')
    os.replace(temporary, validation_path)
    print('Dataset: {} samples -> {}'.format(len(samples), samples_path), flush=True)
    if not samples:
        print('ERROR: no aligned camera-anchored samples were built; session data is incomplete.',
              flush=True)
        return 1
    if validation['expert_label_samples'] == 0:
        print('WARNING: no stable operator-labeled samples; session is valid but not trainable.',
              flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir', required=True)
    parser.add_argument('--rotating-tolerance-ms', type=float, default=50.0)
    parser.add_argument('--imu-tolerance-ms', type=float, default=10.0)
    parser.add_argument('--sensors-tolerance-ms', type=float, default=20.0)
    parser.add_argument('--expert-tolerance-ms', type=float, default=15.0)
    args = parser.parse_args()
    for name in STREAMS:
        value = getattr(args, name + '_tolerance_ms')
        if value < 0:
            parser.error('--{}-tolerance-ms must be non-negative'.format(name))
    try:
        return build(args)
    except (OSError, KeyError, ValueError, csv.Error) as exc:
        print('Dataset build failed: {}'.format(exc), flush=True)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
