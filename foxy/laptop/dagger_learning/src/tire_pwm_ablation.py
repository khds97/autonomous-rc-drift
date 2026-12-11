#!/usr/bin/env python3
"""Check how much `tire_pwm` tells about the operator's steering.

`tire_pwm` is the gyro-corrected steering signal. It contains the operator's steering input,
so a model that sees it may copy the label instead of learning from the images. This script
measures that on the non-image part of one or more built DAgger sessions (dataset/samples.csv):

1. Lag correlation between `tire_pwm` and the steering label. A peak at a negative lag means
   `tire_pwm` follows the steering of a few samples earlier.
2. Blocked temporal cross-validation of a small gradient-boosting model that predicts the
   steering and throttle labels from IMU and vehicle sensors, with and without `tire_pwm`.

Only stable expert-labeled operator samples are used. New datasets require expert_label_valid = 1. In laptop mode the voltages are the
DAC read-back of the model's own commands, which are not expert labels.

The camera images are not used, so this answers the question only for the numeric inputs.
The rotating camera turns with the steering servo and may carry the same information.
"""

import argparse
import csv
import json
import os
import sys

import numpy as np

IMU_FIELDS = ('accel_x', 'accel_y', 'accel_z', 'gyro_x', 'gyro_y', 'gyro_z')
VEHICLE_FIELDS = ('rpm', 'fl_speed', 'fr_speed', 'rl_speed', 'rr_speed', 'current')
TARGETS = ('steer_voltage', 'throttle_voltage')
MIN_ROWS = 300


def load_operator_segments(session_dirs):
    """Return a list of contiguous operator-driven segments, each a dict of numpy arrays."""
    columns = (('anchor_receive_ns', 'mode_flag', 'tire_pwm') + IMU_FIELDS
               + VEHICLE_FIELDS + TARGETS)
    segments = []
    skipped_laptop_rows = 0
    for session_dir in session_dirs:
        path = os.path.join(os.path.expanduser(session_dir), 'dataset', 'samples.csv')
        with open(path, newline='') as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            continue
        missing = [name for name in columns if name not in rows[0]]
        if missing:
            raise ValueError('{} has no column {}'.format(path, ', '.join(missing)))

        values = {name: np.asarray([float(row[name]) for row in rows], dtype=np.float64)
                  for name in columns}
        order = np.argsort(values['anchor_receive_ns'], kind='stable')
        values = {name: array[order] for name, array in values.items()}

        operator = values['mode_flag'] == 0
        if 'expert_label_valid' in rows[0]:
            stable = np.asarray(
                [int(row['expert_label_valid']) == 1 for row in rows], dtype=bool)
            stable = stable[order]
            operator &= stable
        skipped_laptop_rows += int(np.sum(~operator))
        values = {name: array[operator] for name, array in values.items()}
        if len(values['anchor_receive_ns']) == 0:
            continue

        # A new segment starts where samples are far apart, for example after an autonomous run.
        times = values['anchor_receive_ns']
        steps = np.diff(times)
        limit = max(3.0 * float(np.median(steps)), 2e8) if len(steps) else 0.0
        cuts = np.flatnonzero(steps > limit) + 1
        for chunk in np.split(np.arange(len(times)), cuts):
            segments.append({name: array[chunk] for name, array in values.items()})
    return segments, skipped_laptop_rows


def lag_correlation(segments, max_lag):
    """Pearson correlation of tire_pwm[i] with steer_voltage[i + lag], pooled over segments."""
    result = {}
    for lag in range(-max_lag, max_lag + 1):
        xs, ys = [], []
        for seg in segments:
            pwm, steer = seg['tire_pwm'], seg['steer_voltage']
            n = len(pwm)
            if n <= abs(lag):
                continue
            if lag >= 0:
                xs.append(pwm[:n - lag])
                ys.append(steer[lag:])
            else:
                xs.append(pwm[-lag:])
                ys.append(steer[:n + lag])
        if not xs:
            continue
        x, y = np.concatenate(xs), np.concatenate(ys)
        if len(x) < 30 or np.std(x) == 0.0 or np.std(y) == 0.0:
            continue
        result[lag] = float(np.corrcoef(x, y)[0, 1])
    return result


def blocked_folds(n, folds, gap):
    """Contiguous test blocks. Samples within `gap` of a block are dropped from training."""
    edges = np.linspace(0, n, folds + 1).astype(int)
    for k in range(folds):
        start, stop = edges[k], edges[k + 1]
        train = np.concatenate([np.arange(0, max(0, start - gap)),
                                np.arange(min(n, stop + gap), n)])
        yield train, np.arange(start, stop)


def cross_validate(features_by_name, target, folds, gap):
    from sklearn.ensemble import HistGradientBoostingRegressor

    n = len(target)
    scores = {name: [] for name in features_by_name}
    scores['mean_baseline'] = []
    for train, test in blocked_folds(n, folds, gap):
        if len(train) < 50:
            continue
        scores['mean_baseline'].append(
            float(np.mean((target[test] - np.mean(target[train])) ** 2)))
        for name, features in features_by_name.items():
            model = HistGradientBoostingRegressor(max_iter=150, random_state=0)
            model.fit(features[train], target[train])
            scores[name].append(float(np.mean((model.predict(features[test]) - target[test]) ** 2)))
    return {name: float(np.mean(values)) for name, values in scores.items() if values}


def analyze(session_dirs, folds, gap, max_lag):
    segments, skipped = load_operator_segments(session_dirs)
    rows = sum(len(seg['tire_pwm']) for seg in segments)
    report = {'operator_rows': rows, 'laptop_mode_rows_skipped': skipped,
              'segments': len(segments)}
    if rows < MIN_ROWS:
        report['error'] = 'only {} operator rows, need at least {}'.format(rows, MIN_ROWS)
        return report

    report['lag_correlation'] = lag_correlation(segments, max_lag)
    lags = report['lag_correlation']
    if lags:
        best = max(lags, key=lambda lag: abs(lags[lag]))
        report['lag_zero_corr'] = lags.get(0)
        report['best_lag_samples'] = best
        report['best_lag_corr'] = lags[best]

    stacked = {name: np.concatenate([seg[name] for seg in segments])
               for name in ('tire_pwm',) + IMU_FIELDS + VEHICLE_FIELDS + TARGETS}
    base = np.column_stack([stacked[name] for name in IMU_FIELDS + VEHICLE_FIELDS])
    with_pwm = np.column_stack([base, stacked['tire_pwm']])
    features = {'without_tire_pwm': base, 'with_tire_pwm': with_pwm,
                'tire_pwm_only': stacked['tire_pwm'].reshape(-1, 1)}

    report['mse'] = {}
    report['relative_change_with_pwm'] = {}
    for target_name in TARGETS:
        mse = cross_validate(features, stacked[target_name], folds, gap)
        report['mse'][target_name] = mse
        if 'with_tire_pwm' in mse and 'without_tire_pwm' in mse and mse['without_tire_pwm'] > 0:
            report['relative_change_with_pwm'][target_name] = (
                (mse['with_tire_pwm'] - mse['without_tire_pwm']) / mse['without_tire_pwm'])
    return report


def verdict(report):
    change = report.get('relative_change_with_pwm', {}).get('steer_voltage')
    if change is None:
        return 'not enough data for a verdict'
    if change <= -0.20:
        return ('tire_pwm lowers the steering error by {:.0f} percent: it carries a large part of '
                'the label. Train the policy without it (use_tire_pwm=False) and compare.'
                .format(-100.0 * change))
    if change <= -0.05:
        return ('tire_pwm lowers the steering error by {:.0f} percent: a moderate leak. '
                'Compare a policy trained with and without it.'.format(-100.0 * change))
    return ('no clear gain from tire_pwm in the numeric inputs ({:+.0f} percent). '
            'The rotating camera can still show the steering angle.'.format(100.0 * change))


def print_report(report):
    print('operator rows: {}  segments: {}  laptop-mode rows skipped: {}'.format(
        report['operator_rows'], report['segments'], report['laptop_mode_rows_skipped']))
    if 'error' in report:
        print('ERROR: ' + report['error'])
        return
    if 'best_lag_samples' in report:
        print('corr(tire_pwm, steer) at lag 0: {:+.2f}'.format(report['lag_zero_corr']))
        print('strongest at lag {:+d} samples: {:+.2f} (a negative lag means tire_pwm follows '
              'earlier steering)'.format(report['best_lag_samples'], report['best_lag_corr']))
    print('\ncross-validated MSE (V^2), lower is better:')
    print('{:<18}{:>14}{:>14}{:>14}{:>16}'.format(
        'target', 'mean only', 'no tire_pwm', 'with', 'tire_pwm only'))
    for name, mse in report['mse'].items():
        print('{:<18}{:>14.4f}{:>14.4f}{:>14.4f}{:>16.4f}'.format(
            name, mse.get('mean_baseline', float('nan')), mse.get('without_tire_pwm', float('nan')),
            mse.get('with_tire_pwm', float('nan')), mse.get('tire_pwm_only', float('nan'))))
    print('\n' + verdict(report))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--session-dir', action='append', required=True,
                        help='built session folder (has dataset/samples.csv); repeat for several')
    parser.add_argument('--folds', type=int, default=5, help='temporal blocks (default %(default)s)')
    parser.add_argument('--gap', type=int, default=30,
                        help='samples dropped from training around each test block (default %(default)s)')
    parser.add_argument('--max-lag', type=int, default=8,
                        help='largest lag in samples for the correlation scan (default %(default)s)')
    parser.add_argument('--output', help='also write the report as JSON')
    args = parser.parse_args()

    try:
        report = analyze(args.session_dir, args.folds, args.gap, args.max_lag)
    except (OSError, ValueError) as exc:
        print('tire_pwm analysis failed: {}'.format(exc), file=sys.stderr)
        return 2
    except ImportError:
        print('scikit-learn is required: pip install scikit-learn', file=sys.stderr)
        return 2

    print_report(report)
    if args.output:
        with open(args.output, 'w') as out:
            json.dump(report, out, indent=2)
            out.write('\n')
    return 1 if 'error' in report else 0


if __name__ == '__main__':
    sys.exit(main())
