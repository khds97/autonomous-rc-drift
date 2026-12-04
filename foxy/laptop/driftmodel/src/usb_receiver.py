"""Serial link to the STM32 board.

Receiving: tab-separated steering, mode, throttle and punishment values.
Sending: steering and throttle voltage commands, one value per line.
"""
import threading
import time
import serial
from utils import clamp, STEER_NEUTRAL, THROTTLE_NEUTRAL

MAX_PENDING_BYTES = 4096

def parse_line(line):
    parts = line.strip().split()
    if len(parts) != 4:
        return None
    try:
        return float(parts[0]), int(parts[1]) != 0, float(parts[2]), int(parts[3]) != 0
    except ValueError:
        return None

class LineBuffer:
    def __init__(self):
        self._pending = b''

    def feed_all(self, data):
        self._pending += data
        chunks = self._pending.split(b'\n')
        self._pending = chunks[-1]
        if len(self._pending) > MAX_PENDING_BYTES:
            self._pending = b''
        records = []
        for raw in chunks[:-1]:
            parsed = parse_line(raw.decode('ascii', errors='ignore'))
            if parsed is not None:
                records.append(parsed)
        return records

    def feed(self, data):
        records = self.feed_all(data)
        return records[-1] if records else None

class USBReceiver:
    def __init__(self, port='/dev/ACMSTM32', baudrate=115200, timeout=0.05):
        self.steer = STEER_NEUTRAL
        self.throttle = THROTTLE_NEUTRAL
        self.mode_flag = False
        self.punishment_flag = False
        self.has_data = False
        self.last_rx_time = None
        self._buffer = LineBuffer()
        self._write_lock = threading.Lock()
        self._serial = serial.Serial(port=port, baudrate=baudrate, timeout=timeout,
                                     write_timeout=1.0)

    def receive_all_data(self):
        waiting = self._serial.in_waiting
        if waiting <= 0:
            return []
        records = self._buffer.feed_all(self._serial.read(waiting))
        if records:
            self.steer, self.mode_flag, self.throttle, self.punishment_flag = records[-1]
            self.has_data = True
            self.last_rx_time = time.monotonic()
        return records

    def receive_data(self):
        return bool(self.receive_all_data())

    def transmit_data(self, steer, throttle):
        payload = '{:.6f}\n{:.6f}\n'.format(clamp(steer), clamp(throttle)).encode('ascii')
        with self._write_lock:
            self._serial.write(payload)

    def send_neutral(self):
        self.transmit_data(STEER_NEUTRAL, THROTTLE_NEUTRAL)

    def close(self):
        try:
            self._serial.close()
        except Exception:
            pass
