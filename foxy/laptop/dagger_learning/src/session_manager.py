#!/usr/bin/env python3
"""Start and stop all DAgger recorders as one shared session."""

import argparse
from datetime import datetime
import json
import os
import signal
import subprocess
import time


def yaml_string(value):
    return json.dumps(str(value))


def write_metadata(path, values):
    temporary = path + '.tmp'
    with open(temporary, 'w') as out:
        out.write('session_id: {}\n'.format(yaml_string(values['session_id'])))
        out.write('session_dir: {}\n'.format(yaml_string(values['session_dir'])))
        out.write('status: {}\n'.format(values['status']))
        out.write('start_time: {}\n'.format(yaml_string(values['start_time'])))
        out.write('start_time_ns: {}\n'.format(values['start_time_ns']))
        if values.get('recording_start_ns'):
            out.write('recording_start_ns: {}\n'.format(values['recording_start_ns']))
        if values.get('end_time'):
            out.write('end_time: {}\n'.format(yaml_string(values['end_time'])))
            out.write('end_time_ns: {}\n'.format(values['end_time_ns']))
        out.write('serial_port: {}\n'.format(yaml_string(values['serial_port'])))
        out.write('policy_output: {}\n'.format(
            'true' if values.get('policy_output') else 'false'))
        out.write('dataset_status: {}\n'.format(values.get('dataset_status', 'not_built')))
        out.write('recorders:\n')
        for name in ('sensor', 'expert'):
            code = values.get(name + '_exit_code')
            out.write('  {}:\n'.format(name))
            out.write('    exit_code: {}\n'.format('null' if code is None else code))
            out.write('    writer_status: {}\n'.format(
                values.get(name + '_writer_status', 'unknown')))
        out.write('topics:\n')
        for topic in (
            '/camera/fixed/image_raw/compressed',
            '/camera/rotating/image_raw/compressed',
            '/imu/data_raw',
            '/sensors'):
            out.write('  - {}\n'.format(yaml_string(topic)))
    os.replace(temporary, path)


def signal_process(process, sig):
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, sig)
    except ProcessLookupError:
        pass


def stop_processes(processes):
    for process in processes.values():
        signal_process(process, signal.SIGINT)

    for process in processes.values():
        if process.poll() is None:
            try:
                process.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                signal_process(process, signal.SIGTERM)
                try:
                    process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    signal_process(process, signal.SIGKILL)
                    process.wait()


def read_writer_status(path):
    try:
        with open(path, 'r') as source:
            for line in source:
                if line.startswith('status:'):
                    return line.split(':', 1)[1].strip()
    except OSError:
        return 'missing'
    return 'missing'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mode', choices=('record', 'both'), default='record',
        help='record sensor/expert data, optionally publishing live policy inputs')
    parser.add_argument('--output-dir', default='dagger_data')
    parser.add_argument('--serial-port', default='/dev/ACMSTM32')
    parser.add_argument(
        '--drive', action='store_true',
        help='send policy actions to the STM32 while it reports laptop mode '
             '(needs --mode both)')
    parser.add_argument(
        '--bridge-param', action='append', default=[], metavar='NAME:=VALUE',
        help='extra rc_interface parameter for the command bridge, e.g. throttle_max_v:=2.0; '
             'repeat for several')
    parser.add_argument(
        '--ready-timeout', type=float, default=30.0,
        help='seconds to wait until both recorders receive their first data (default %(default)s)')
    args = parser.parse_args()
    if args.drive and args.mode != 'both':
        parser.error('--drive needs --mode both, because the policy must be running')
    for item in args.bridge_param:
        if ':=' not in item or item.startswith(':='):
            parser.error('--bridge-param must look like NAME:=VALUE, got ' + item)

    start_ns = time.time_ns()
    start_iso = datetime.fromtimestamp(start_ns / 1e9).astimezone().isoformat()
    session_id = datetime.fromtimestamp(start_ns / 1e9).strftime(
        'session_%Y%m%d_%H%M%S_%f')
    session_dir = os.path.abspath(os.path.join(os.path.expanduser(args.output_dir), session_id))
    os.makedirs(session_dir, exist_ok=False)

    metadata = {
        'session_id': session_id,
        'session_dir': session_dir,
        'status': 'starting',
        'start_time': start_iso,
        'start_time_ns': start_ns,
        'serial_port': args.serial_port,
        'policy_output': bool(args.drive),
        'sensor_exit_code': None,
        'expert_exit_code': None,
        'sensor_writer_status': 'unknown',
        'expert_writer_status': 'unknown',
        'dataset_status': 'not_built',
    }
    metadata_path = os.path.join(session_dir, 'metadata.yaml')
    write_metadata(metadata_path, metadata)

    common = [
        '--ros-args',
        '-p', 'session_dir:=' + session_dir,
        '-p', 'session_id:=' + session_id,
        '-p', 'start_time_ns:=' + str(start_ns),
    ]
    commands = {
        'sensor': [
            'ros2', 'run', 'dagger_data_collection',
            'dagger_data_collection_node'] + common + [
                '-p', 'enable_recording:=true',
                '-p', 'enable_inference:={}'.format(
                    'true' if args.mode == 'both' else 'false'),
            ],
        'expert': [
            'ros2', 'run', 'rc_interface', 'interface_node.py',
            '--ros-args',
            '-p', 'session_dir:=' + session_dir,
            '-p', 'session_id:=' + session_id,
            '-p', 'start_time_ns:=' + str(start_ns),
            '-p', 'serial_port:=' + args.serial_port,
            '-p', 'enable_policy_output:={}'.format('true' if args.drive else 'false'),
        ] + [part for item in args.bridge_param for part in ('-p', item)],
    }

    processes = {}
    failed = False
    user_stopped = False
    recording_started = False
    try:
        for name, command in commands.items():
            processes[name] = subprocess.Popen(command, start_new_session=True)

        # A recorder writes its READY marker once its output files exist and its first data
        # has arrived (sensor topics for the sensor recorder, a valid STM32 line for the
        # expert recorder). Neither recorder stores anything before START.
        ready_paths = {
            'sensor': os.path.join(session_dir, 'sensor_data', 'READY'),
            'expert': os.path.join(session_dir, 'expert_data', 'READY'),
        }
        startup_deadline = time.monotonic() + args.ready_timeout
        while True:
            waiting = [name for name, path in ready_paths.items()
                       if not os.path.isfile(path)]
            if not waiting:
                break
            exited = [(name, proc.returncode) for name, proc in processes.items()
                      if proc.poll() is not None]
            if exited:
                raise RuntimeError('Recorder exited before READY: {}'.format(exited))
            if time.monotonic() >= startup_deadline:
                raise RuntimeError(
                    'Timed out waiting for READY from: {} (no data yet; are the Raspberry Pi '
                    'nodes and the STM32 board running?)'.format(', '.join(waiting)))
            time.sleep(0.05)

        # The START marker holds the laptop time (ns) at which recording was allowed.
        recording_start_ns = time.time_ns()
        start_marker = os.path.join(session_dir, 'START')
        with open(start_marker, 'x') as marker:
            marker.write('{}\n'.format(recording_start_ns))
            marker.flush()
            os.fsync(marker.fileno())

        recording_started = True
        metadata['recording_start_ns'] = recording_start_ns
        metadata['status'] = 'recording'
        write_metadata(metadata_path, metadata)

        while True:
            exited = [(name, proc.returncode) for name, proc in processes.items()
                      if proc.poll() is not None]
            if exited:
                failed = True
                print('Recorder exited unexpectedly: {}'.format(exited), flush=True)
                break
            time.sleep(0.2)
    except KeyboardInterrupt:
        user_stopped = True
    except Exception as exc:
        failed = True
        print('Could not start DAgger recorders: {}'.format(exc), flush=True)
    finally:
        stop_processes(processes)
        for name, process in processes.items():
            metadata[name + '_exit_code'] = process.returncode

        # Each recorder writes its own final status only after its queues are drained
        # and files are closed. Do not mark the shared session complete before both exist.
        writer_status_paths = {
            'sensor': os.path.join(session_dir, 'sensor_data', 'stats.yaml'),
            'expert': os.path.join(session_dir, 'expert_data', 'stats.yaml'),
        }
        # stop_processes() has waited for every recorder to exit, so a stats.yaml that does
        # not exist now will never be written. Only a recorder that exited cleanly gets a
        # short grace period, in case the file is not visible yet.
        graceful_codes = (0, -signal.SIGINT, 128 + signal.SIGINT)
        grace_deadline = time.monotonic() + 2.0
        for name, path in writer_status_paths.items():
            status = read_writer_status(path)
            while (status == 'missing'
                   and metadata[name + '_exit_code'] in graceful_codes
                   and time.monotonic() < grace_deadline):
                time.sleep(0.05)
                status = read_writer_status(path)
            metadata[name + '_writer_status'] = status

        metadata['end_time_ns'] = time.time_ns()
        metadata['end_time'] = datetime.fromtimestamp(
            metadata['end_time_ns'] / 1e9).astimezone().isoformat()

        all_started = len(processes) == 2
        all_graceful = all_started and all(
            metadata[name + '_exit_code'] in graceful_codes
            for name in ('sensor', 'expert'))
        both_writers_ok = all(
            metadata[name + '_writer_status'] == 'completed'
            for name in ('sensor', 'expert'))
        # A session stopped before START has no data, so there is nothing to build.
        recorders_completed = (
            user_stopped and recording_started and not failed
            and all_graceful and both_writers_ok)
        if recorders_completed:
            try:
                result = subprocess.run([
                    'ros2', 'run', 'dagger_learning', 'dataset_builder.py',
                    '--session-dir', session_dir,
                ], check=False)
                if result.returncode == 0:
                    validation_path = os.path.join(session_dir, 'dataset', 'validation.yaml')
                    try:
                        with open(validation_path, 'r') as stream:
                            validation = json.load(stream)
                        metadata['dataset_status'] = validation.get('status', 'completed')
                    except (OSError, ValueError):
                        metadata['dataset_status'] = 'completed'
                else:
                    metadata['dataset_status'] = 'failed'
            except KeyboardInterrupt:
                # A second Ctrl+C during the build must still leave a final metadata file.
                metadata['dataset_status'] = 'failed'
                print('Dataset build interrupted', flush=True)
        else:
            metadata['dataset_status'] = 'not_built'

        metadata['status'] = (
            metadata['dataset_status']
            if recorders_completed and metadata['dataset_status'] in
            ('completed', 'completed_no_labels')
            else 'failed')
        write_metadata(metadata_path, metadata)

    print('Session {}: {}'.format(session_id, metadata['status']), flush=True)
    print('Saved to {}'.format(session_dir), flush=True)
    return 0 if metadata['status'] in ('completed', 'completed_no_labels') else 1


if __name__ == '__main__':
    raise SystemExit(main())
