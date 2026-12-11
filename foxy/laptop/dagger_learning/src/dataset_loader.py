#!/usr/bin/env python3
"""Load aligned DAgger samples and decode their camera images."""

import argparse
import csv
import os

import cv2
import numpy as np


IMU_FIELDS = (
    'accel_x', 'accel_y', 'accel_z',
    'gyro_x', 'gyro_y', 'gyro_z',
)
VEHICLE_FIELDS = (
    'rpm', 'tire_pwm',
    'fl_speed', 'fr_speed', 'rl_speed', 'rr_speed',
    'current',
)
EXPERT_FIELDS = (
    'steer_voltage', 'throttle_voltage',
)
EXPERT_REQUIRED_FLAG_FIELDS = (
    'seq', 'stm_ms', 'mode_flag', 'punishment_flag',
)
EXPERT_OPTIONAL_FLAG_FIELDS = (
    'intervention_id', 'intervention_elapsed_ns',
)


class DAggerDataset:
    """Random-access dataset backed by samples.csv and camera data.bin files.

    Images are returned as native-resolution OpenCV BGR uint8 arrays.
    Numeric sensor vectors are returned as float32 arrays. Expert controls
    are kept separate from discrete/status fields.
    """

    def __init__(self, session_dir, decode_images=True):
        self.session_dir = os.path.abspath(os.path.expanduser(session_dir))
        self.decode_images = bool(decode_images)

        samples_path = os.path.join(self.session_dir, 'dataset', 'samples.csv')
        with open(samples_path, 'r', newline='') as stream:
            self.samples = list(csv.DictReader(stream))

        self.fixed_path = os.path.join(
            self.session_dir, 'sensor_data', 'fixed_camera', 'data.bin')
        self.rotating_path = os.path.join(
            self.session_dir, 'sensor_data', 'rotating_camera', 'data.bin')

        for path in (self.fixed_path, self.rotating_path):
            if not os.path.isfile(path):
                raise FileNotFoundError(path)

        self._fixed_fd = None
        self._rotating_fd = None

    def __len__(self):
        return len(self.samples)

    def _read_image_bytes(self, row, prefix, fd):
        offset = int(row[prefix + '_offset'])
        length = int(row[prefix + '_length'])
        if offset < 0 or length <= 0:
            raise ValueError(
                '{} image has invalid byte range: offset={}, length={}'.format(
                    prefix, offset, length))

        payload = os.pread(fd, length, offset)
        if len(payload) != length:
            raise IOError(
                '{} image read was incomplete: expected {}, got {}'.format(
                    prefix, length, len(payload)))
        return payload

    @staticmethod
    def _decode(payload, stream_name):
        encoded = np.frombuffer(payload, dtype=np.uint8)
        image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError('{} image could not be decoded'.format(stream_name))
        return image

    @staticmethod
    def _float_vector(row, fields):
        return np.asarray([float(row[key]) for key in fields], dtype=np.float32)

    def __getitem__(self, index):
        row = self.samples[index]

        if self._fixed_fd is None:
            self._fixed_fd = os.open(self.fixed_path, os.O_RDONLY)
        if self._rotating_fd is None:
            self._rotating_fd = os.open(self.rotating_path, os.O_RDONLY)

        fixed_bytes = self._read_image_bytes(row, 'fixed', self._fixed_fd)
        rotating_bytes = self._read_image_bytes(row, 'rotating', self._rotating_fd)

        if self.decode_images:
            fixed_image = self._decode(fixed_bytes, 'fixed_camera')
            rotating_image = self._decode(rotating_bytes, 'rotating_camera')
        else:
            fixed_image = fixed_bytes
            rotating_image = rotating_bytes

        return {
            'sample_index': int(row['sample_index']),
            'anchor_receive_ns': int(row['anchor_receive_ns']),
            'fixed_image': fixed_image,
            'rotating_image': rotating_image,
            'imu': self._float_vector(row, IMU_FIELDS),
            'vehicle': self._float_vector(row, VEHICLE_FIELDS),
            'expert_action': self._float_vector(row, EXPERT_FIELDS),
            'expert_flags': {
                **{key: int(row[key]) for key in EXPERT_REQUIRED_FLAG_FIELDS},
                **{key: int(row.get(key, 0)) for key in EXPERT_OPTIONAL_FLAG_FIELDS},
            },
            'time_deltas_ns': {
                'rotating': int(row['rotating_delta_ns']),
                'imu': int(row['imu_delta_ns']),
                'sensors': int(row['sensors_delta_ns']),
                'expert': int(row['expert_delta_ns']),
            },
        }

    def close(self):
        for attr in ('_fixed_fd', '_rotating_fd'):
            fd = getattr(self, attr)
            if fd is not None:
                os.close(fd)
                setattr(self, attr, None)

    def __getstate__(self):
        state = self.__dict__.copy()
        state['_fixed_fd'] = None
        state['_rotating_fd'] = None
        return state

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir', required=True)
    parser.add_argument('--index', type=int, default=0,
                        help='sample index to decode for the smoke test')
    args = parser.parse_args()

    dataset = DAggerDataset(args.session_dir)
    if not len(dataset):
        raise RuntimeError('Dataset contains no samples')
    if args.index < 0 or args.index >= len(dataset):
        parser.error('--index must be between 0 and {}'.format(len(dataset) - 1))

    sample = dataset[args.index]
    print('Dataset samples: {}'.format(len(dataset)))
    print('Sample index: {}'.format(sample['sample_index']))
    print('Fixed image shape: {}'.format(sample['fixed_image'].shape))
    print('Rotating image shape: {}'.format(sample['rotating_image'].shape))
    print('IMU shape: {}'.format(sample['imu'].shape))
    print('Vehicle shape: {}'.format(sample['vehicle'].shape))
    print('Expert action: {}'.format(sample['expert_action'].tolist()))
    print('Time deltas (ms): {}'.format({
        key: round(value / 1e6, 3)
        for key, value in sample['time_deltas_ns'].items()
    }))
    dataset.close()


if __name__ == '__main__':
    main()
