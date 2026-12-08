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
        if values.get('end_time'):
            out.write('end_time: {}\n'.format(yaml_string(values['end_time'])))
            out.write('end_time_ns: {}\n'.format(values['end_time_ns']))
        out.write('serial_port: {}\n'.format(yaml_string(values['serial_port'])))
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
    parser.add_argument('--output-dir', default='dagger_data')
    parser.add_argument('--serial-port', default='/dev/ACMSTM32')
    args = parser.parse_args()

    start_ns = time.time_ns()
    start_iso = datetime.fromtimestamp(start_ns / 1e9).astimezone().isoformat()
    session_id = datetime.fromtimestamp(start_ns / 1e9).strftime(
        'session_%Y%m%d_%H%M%S_%f')
    session_dir = os.path.abspath(os.path.join(args.output_dir, session_id))
    os.makedirs(session_dir, exist_ok=False)

    metadata = {
        'session_id': session_id,
        'session_dir': session_dir,
        'status': 'starting',
        'start_time': start_iso,
        'start_time_ns': start_ns,
        'serial_port': args.serial_port,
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
            'dagger_data_collection_node'] + common,
        'expert': [
            'ros2', 'run', 'rc_interface', 'interface_node.py',
            '--ros-args',
            '-p', 'session_dir:=' + session_dir,
            '-p', 'session_id:=' + session_id,
            '-p', 'start_time_ns:=' + str(start_ns),
            '-p', 'serial_port:=' + args.serial_port,
        ],
    }

    processes = {}
    failed = False
    user_stopped = False
    try:
        for name, command in commands.items():
            processes[name] = subprocess.Popen(command, start_new_session=True)

        # Wait until both recorders have initialized before allowing either to record.
        ready_paths = (
            os.path.join(session_dir, 'sensor_data', 'READY'),
            os.path.join(session_dir, 'expert_data', 'READY'),
        )
        startup_deadline = time.monotonic() + 30.0
        while not all(os.path.isfile(path) for path in ready_paths):
            exited = [(name, proc.returncode) for name, proc in processes.items()
                      if proc.poll() is not None]
            if exited:
                raise RuntimeError('Recorder exited before READY: {}'.format(exited))
            if time.monotonic() >= startup_deadline:
                raise RuntimeError('Timed out waiting for recorder READY markers')
            time.sleep(0.05)

        start_marker = os.path.join(session_dir, 'START')
        with open(start_marker, 'x') as marker:
            marker.write('{}\\n'.format(time.time_ns()))
            marker.flush()
            os.fsync(marker.fileno())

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
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            statuses = {name: read_writer_status(path)
                        for name, path in writer_status_paths.items()}
            if all(status != 'missing' for status in statuses.values()):
                break
            time.sleep(0.1)
        for name, path in writer_status_paths.items():
            metadata[name + '_writer_status'] = read_writer_status(path)

        metadata['end_time_ns'] = time.time_ns()
        metadata['end_time'] = datetime.fromtimestamp(
            metadata['end_time_ns'] / 1e9).astimezone().isoformat()

        graceful_codes = (0, -signal.SIGINT, 128 + signal.SIGINT)
        all_started = len(processes) == 2
        all_graceful = all_started and all(
            metadata[name + '_exit_code'] in graceful_codes
            for name in ('sensor', 'expert'))
        both_writers_ok = all(
            metadata[name + '_writer_status'] == 'completed'
            for name in ('sensor', 'expert'))
        recorders_completed = (
            user_stopped and not failed and all_graceful and both_writers_ok)
        if recorders_completed:
            result = subprocess.run([
                'ros2', 'run', 'dagger_learning', 'dataset_builder.py',
                '--session-dir', session_dir,
            ], check=False)
            metadata['dataset_status'] = (
                'completed' if result.returncode == 0 else 'failed')
        else:
            metadata['dataset_status'] = 'not_built'

        metadata['status'] = (
            'completed' if recorders_completed and metadata['dataset_status'] == 'completed'
            else 'failed')
        write_metadata(metadata_path, metadata)

    print('Session {}: {}'.format(session_id, metadata['status']), flush=True)
    print('Saved to {}'.format(session_dir), flush=True)
    return 0 if metadata['status'] == 'completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
