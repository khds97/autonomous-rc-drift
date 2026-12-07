"""Serial link to the STM32 board.

RX (STM32 -> laptop):
    seq\tstm_ms\tsteer_voltage\tmode\tthrottle_voltage\tpunishment\n

TX (laptop -> STM32):
    steer_voltage\n
    throttle_voltage\n

The STM32 accepts either two consecutive single-value lines or one
space-separated pair. This implementation uses the two-line format.
"""
import math
import threading
import time

import serial

from utils import (
    clamp,
    STEER_NEUTRAL,
    THROTTLE_NEUTRAL,
    VOLT_MIN,
    VOLT_MAX,
)

MAX_PENDING_BYTES = 4096


def parse_line(line):
    """Parse one complete six-field STM32 telemetry line.

    Returns:
        (seq, stm_ms, steer, mode, throttle, punishment), or None.
    """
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
    if not (VOLT_MIN <= steer <= VOLT_MAX and
            VOLT_MIN <= throttle <= VOLT_MAX):
        return None

    return seq, stm_ms, steer, mode, throttle, punishment


class LineBuffer:
    """Accumulate arbitrary USB chunks and emit complete newline-delimited records."""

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
        """Return all complete valid telemetry records currently available."""
        waiting = self._serial.in_waiting
        if waiting <= 0:
            return []

        data = self._serial.read(waiting)
        records = self._buffer.feed_all(data)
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
        """Backward-compatible boolean receive API."""
        return bool(self.receive_all_data())

    def transmit_data(self, steer, throttle):
        """Send a complete steering/throttle pair using the STM32 two-line protocol."""
        steer = clamp(steer)
        throttle = clamp(throttle)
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
