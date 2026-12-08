"""Serial link to the STM32 board.

RX: seq, STM32 milliseconds, steering voltage, mode, throttle voltage, punishment.
TX: steering voltage and throttle voltage as two consecutive lines.
"""
import math
import threading
import time

import serial

# Keep the USB protocol module self-contained: rc_interface installs this file
# without importing driftmodel's private helper modules.
STEER_VOLT_MIN = 0.0
STEER_VOLT_MAX = 3.3
THROTTLE_VOLT_MIN = 0.0
THROTTLE_VOLT_MAX = 3.3
STEER_NEUTRAL = 1.51
THROTTLE_NEUTRAL = 1.82


def clamp(value, low, high):
    return max(low, min(high, float(value)))

MAX_PENDING_BYTES = 4096


def parse_line(line):
    """Parse one complete six-field STM32 telemetry line."""
    parts = line.strip().split()
    if len(parts) != 6:
        return None
    try:
        seq = int(parts[0], 10)
        stm_ms = int(parts[1], 10)
        steer = float(parts[2])
        mode = int(parts[3], 10)
        throttle = float(parts[4])
        punishment = int(parts[5], 10)
    except (ValueError, OverflowError):
        return None

    if not (0 <= seq <= 0xFFFFFFFF and 0 <= stm_ms <= 0xFFFFFFFF):
        return None
    if mode not in (0, 1) or punishment not in (0, 1):
        return None
    if not (math.isfinite(steer) and math.isfinite(throttle)):
        return None
    if not (STEER_VOLT_MIN <= steer <= STEER_VOLT_MAX):
        return None
    if not (THROTTLE_VOLT_MIN <= throttle <= THROTTLE_VOLT_MAX):
        return None
    return seq, stm_ms, steer, mode, throttle, punishment


class LineBuffer:
    """Accumulate arbitrary USB chunks into complete newline-delimited records."""

    def __init__(self):
        self._pending = b''
        self.invalid_lines = 0
        self.oversized_lines = 0

    def feed_all(self, data):
        self._pending += data
        if len(self._pending) > MAX_PENDING_BYTES and b'\n' not in self._pending:
            self._pending = b''
            self.oversized_lines += 1
            return []

        chunks = self._pending.split(b'\n')
        self._pending = chunks[-1]
        if len(self._pending) > MAX_PENDING_BYTES:
            self._pending = b''
            self.oversized_lines += 1

        records = []
        for raw in chunks[:-1]:
            if raw.endswith(b'\r'):
                raw = raw[:-1]
            try:
                line = raw.decode('ascii')
            except UnicodeDecodeError:
                self.invalid_lines += 1
                continue
            parsed = parse_line(line)
            if parsed is None:
                self.invalid_lines += 1
            else:
                records.append(parsed)
        return records

    def feed(self, data):
        records = self.feed_all(data)
        return records[-1] if records else None


class USBReceiver:
    """Single-owner STM32 USB CDC interface for telemetry RX and command TX."""

    def __init__(self, port='/dev/ACMSTM32', baudrate=115200, timeout=0.05):
        self.seq = None
        self.stm_ms = None
        self.steer = STEER_NEUTRAL
        self.throttle = THROTTLE_NEUTRAL
        self.mode_flag = 0
        self.punishment_flag = 0
        self.has_data = False
        self.last_rx_time = None
        self.last_rx_monotonic_ns = None
        self._buffer = LineBuffer()
        self._write_lock = threading.Lock()
        self._serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            timeout=timeout,
            write_timeout=1.0,
        )

    def receive_all_data(self):
        """Return every complete valid telemetry record currently buffered."""
        waiting = self._serial.in_waiting
        if waiting <= 0:
            return []
        records = self._buffer.feed_all(self._serial.read(waiting))
        if records:
            seq, stm_ms, steer, mode, throttle, punishment = records[-1]
            self.seq = seq
            self.stm_ms = stm_ms
            self.steer = steer
            self.mode_flag = mode
            self.throttle = throttle
            self.punishment_flag = punishment
            self.has_data = True
            self.last_rx_time = time.time()
            self.last_rx_monotonic_ns = time.monotonic_ns()
        return records

    def receive_data(self):
        return bool(self.receive_all_data())

    def transmit_data(self, steer, throttle):
        """Clamp each DAC channel independently and send the two-line command."""
        steer = clamp(steer, STEER_VOLT_MIN, STEER_VOLT_MAX)
        throttle = clamp(throttle, THROTTLE_VOLT_MIN, THROTTLE_VOLT_MAX)
        payload = '{:.6f}\n{:.6f}\n'.format(steer, throttle).encode('ascii')
        with self._write_lock:
            written = self._serial.write(payload)
            if written != len(payload):
                raise IOError('Incomplete STM32 command write')

    def send_neutral(self):
        self.transmit_data(STEER_NEUTRAL, THROTTLE_NEUTRAL)

    def close(self):
        try:
            if self._serial.is_open:
                self._serial.close()
        except Exception:
            pass
