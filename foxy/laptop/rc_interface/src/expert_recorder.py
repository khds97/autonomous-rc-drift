"""Asynchronous CSV writer for STM32 telemetry and expert-control labels."""
import csv
import json
import os
import queue
import threading


class ExpertRecorder:
    def __init__(self, session_dir, capacity=4096, flush_batch=64):
        self._directory = os.path.join(session_dir, 'expert_data')
        os.makedirs(self._directory, exist_ok=True)
        self._path = os.path.join(self._directory, 'ctrl_val.csv')
        self._stream = open(self._path, 'x', newline='')
        self._writer = csv.writer(self._stream)
        self._writer.writerow([
            'receive_ns', 'seq', 'stm_ms', 'steer_voltage',
            'mode_flag', 'throttle_voltage', 'punishment_flag',
        ])
        self._stream.flush()
        self._queue = queue.Queue(maxsize=capacity)
        self._flush_batch = max(1, int(flush_batch))
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._run, name='expert-csv-writer')
        self._count = 0
        self._dropped = 0
        self._error = ''
        self._thread.start()

    def record(self, receive_ns, seq, stm_ms, steer, mode_flag, throttle, punishment_flag):
        if self._stop_event.is_set() or self._error:
            return False
        row = (
            int(receive_ns), int(seq), int(stm_ms), float(steer),
            int(mode_flag), float(throttle), int(punishment_flag),
        )
        try:
            self._queue.put_nowait(row)
            return True
        except queue.Full:
            self._dropped += 1
            return False

    def _run(self):
        pending_flush = 0
        try:
            while not self._stop_event.is_set() or not self._queue.empty():
                try:
                    row = self._queue.get(timeout=0.1)
                except queue.Empty:
                    if pending_flush:
                        self._stream.flush()
                        pending_flush = 0
                    continue
                self._writer.writerow(row)
                self._count += 1
                pending_flush += 1
                self._queue.task_done()
                if pending_flush >= self._flush_batch:
                    self._stream.flush()
                    pending_flush = 0
            self._stream.flush()
        except Exception as exc:
            self._error = str(exc)

    def stop(self):
        self._stop_event.set()
        self._thread.join()
        try:
            self._stream.flush()
            self._stream.close()
        except Exception as exc:
            if not self._error:
                self._error = str(exc)
        self._write_stats()

    def _write_stats(self):
        with open(os.path.join(self._directory, 'stats.yaml'), 'w') as out:
            out.write('status: {}\\n'.format('failed' if self._error else 'completed'))
            out.write('recorded: {}\\n'.format(self._count))
            out.write('queue_dropped: {}\\n'.format(self._dropped))
            out.write('queue_remaining: {}\\n'.format(self._queue.qsize()))
            out.write('writer_error: {}\\n'.format(json.dumps(self._error)))

    @property
    def error(self):
        return self._error
