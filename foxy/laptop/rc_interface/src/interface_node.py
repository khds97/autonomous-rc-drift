#!/usr/bin/env python3
"""Own the STM32 serial port: record expert telemetry and optionally send policy commands.

Recording (default) writes every valid telemetry sample to the session. With
record:=false the node only reads telemetry, which live driving without a session
needs. With enable_policy_output:=true it also forwards the policy action to the
STM32 through PolicyCommandGate; see policy_command.py for the safety rules.
"""
import os
import time

import rclpy
from rclpy.node import Node
from driftmodel_msg.msg import PolicyAction

from expert_recorder import ExpertRecorder
from policy_command import PolicyCommandGate
from usb_receiver import (
    STEER_NEUTRAL, THROTTLE_NEUTRAL, USBReceiver)

# The firmware returns to neutral if no command arrives for 200 ms, so commands
# have to be repeated well inside that time.
MIN_COMMAND_RATE_HZ = 10.0


class InterfaceNode(Node):
    def __init__(self):
        super().__init__('rc_interface')
        self.declare_parameter('serial_port', '/dev/ACMSTM32')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('session_dir', '')
        self.declare_parameter('session_id', 'session_test')
        # record:=false is telemetry only; it needs no session directory.
        self.declare_parameter('record', True)
        # Sending policy actions to the car is off unless it is asked for explicitly.
        self.declare_parameter('enable_policy_output', False)
        self.declare_parameter('policy_topic', '/dagger/policy_action')
        self.declare_parameter('command_rate_hz', 50.0)
        self.declare_parameter('max_action_age_s', 0.15)
        self.declare_parameter('max_input_age_s', 0.2)
        self.declare_parameter('max_telemetry_age_s', 0.5)
        self.declare_parameter('steer_min_v', 0.0)
        self.declare_parameter('steer_max_v', 3.3)
        self.declare_parameter('throttle_min_v', 0.0)
        self.declare_parameter('throttle_max_v', 3.3)
        # 0.0 means no rate limit. Otherwise the largest change per command.
        self.declare_parameter('max_steer_step_v', 0.0)
        self.declare_parameter('max_throttle_step_v', 0.0)

        port = self.get_parameter('serial_port').value
        session_dir = self.get_parameter('session_dir').value
        self._record = bool(self.get_parameter('record').value)
        if self._record and not session_dir:
            raise RuntimeError('session_dir parameter is required when record is true')

        # Validate the command settings before the port is opened.
        self.gate = None
        if bool(self.get_parameter('enable_policy_output').value):
            self.gate = self._make_gate()

        self.usb = USBReceiver(
            port=port,
            baudrate=int(self.get_parameter('baudrate').value),
        )
        self.recorder = None
        if self._record:
            try:
                self.recorder = ExpertRecorder(session_dir)
            except Exception:
                self.usb.close()
                raise

        self._session_dir = session_dir
        self._stopped = False
        self._ready_written = not self._record
        self._ready_time = 0.0
        self._recording_started = False
        self._last_decision = None
        self._laptop_mode = None
        self._resume_source_stamp_ns = None
        self._last_decision_log = 0.0
        self._last_summary = time.monotonic()
        # Start the warning timer now, so a warning only appears after a real delay.
        self._last_warning = time.monotonic()
        self.timer = self.create_timer(0.001, self._poll_serial)
        self.command_timer = None
        if self.gate is not None:
            topic = self.get_parameter('policy_topic').value
            self.create_subscription(PolicyAction, topic, self._on_policy_action, 1)
            self.command_timer = self.create_timer(
                1.0 / float(self.get_parameter('command_rate_hz').value),
                self._send_command)
            self.get_logger().warn(
                'Policy output is ENABLED: actions from %s are sent to the car '
                'whenever the STM32 reports laptop mode.' % topic)
        if self._record:
            self.get_logger().info('STM32 recorder waiting for the first valid telemetry line')
        else:
            self.get_logger().info('STM32 telemetry only (record:=false)')

    def _make_gate(self):
        def number(name):
            return float(self.get_parameter(name).value)
        rate = number('command_rate_hz')
        if rate < MIN_COMMAND_RATE_HZ:
            raise RuntimeError(
                'command_rate_hz must be at least %.0f so the firmware 200 ms '
                'command timeout is never reached' % MIN_COMMAND_RATE_HZ)
        return PolicyCommandGate(
            neutral=(STEER_NEUTRAL, THROTTLE_NEUTRAL),
            steer_window=(number('steer_min_v'), number('steer_max_v')),
            throttle_window=(number('throttle_min_v'), number('throttle_max_v')),
            max_action_age_s=number('max_action_age_s'),
            max_input_age_s=number('max_input_age_s'),
            max_telemetry_age_s=number('max_telemetry_age_s'),
            max_steer_step_v=number('max_steer_step_v'),
            max_throttle_step_v=number('max_throttle_step_v'))

    def _on_policy_action(self, msg):
        source_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        source_age_s = (self.get_clock().now().nanoseconds - source_ns) / 1e9
        if self._laptop_mode is not True:
            self.gate.counters['rejected'] += 1
            return
        if (self._resume_source_stamp_ns is not None and
                source_ns <= self._resume_source_stamp_ns):
            self.gate.counters['rejected_stale_input'] += 1
            return
        accepted = self.gate.submit(
            [msg.steer_voltage, msg.throttle_voltage],
            time.monotonic(), input_age_s=source_age_s)
        if not accepted:
            self._warn_throttled(
                5.0, 'Rejected policy action: malformed values or source camera frame too old')

    def _send_command(self):
        if not self.usb.has_data:
            return
        age_s = (time.monotonic_ns() - self.usb.last_rx_monotonic_ns) / 1e9
        decision, steer, throttle = self.gate.next_command(
            self.usb.mode_flag == 1, age_s, time.monotonic())
        self._log_decision(decision)
        if steer is None:
            return
        try:
            self.usb.transmit_data(steer, throttle)
        except Exception as exc:
            # The firmware falls back to neutral within 200 ms without commands.
            self.get_logger().fatal('STM32 command write failed: %s' % exc)
            self.timer.cancel()
            self.command_timer.cancel()
            rclpy.shutdown()

    def _log_decision(self, decision):
        now = time.monotonic()
        if decision != self._last_decision and now - self._last_decision_log >= 1.0:
            level = (self.get_logger().info if decision in ('policy', 'idle')
                     else self.get_logger().warn)
            level('Command bridge: %s' % decision)
            self._last_decision_log = now
        self._last_decision = decision
        if now - self._last_summary >= 10.0:
            self._last_summary = now
            self.get_logger().info('Command bridge counters: %s' % self.gate.counters)

    def _warn_throttled(self, period_s, message):
        now = time.monotonic()
        if now - self._last_warning >= period_s:
            self._last_warning = now
            self.get_logger().warn(message)

    def _write_ready(self):
        # READY tells the session manager that the board is sending valid data, so
        # recording can begin as soon as the shared START signal arrives.
        ready_path = os.path.join(self._session_dir, 'expert_data', 'READY')
        with open(ready_path, 'x') as ready:
            ready.write('ready\n')
        self._ready_written = True
        self._ready_time = time.monotonic()
        self.get_logger().info('STM32 recorder ready; waiting for shared START signal')

    def _poll_serial(self):
        if self._record and self._ready_written and not self._recording_started:
            if os.path.isfile(os.path.join(self._session_dir, 'START')):
                self._recording_started = True
                self.get_logger().info('Shared START signal received; STM32 recording started')
            elif time.monotonic() - self._ready_time > 10.0:
                # Normally START follows READY within milliseconds. This only happens
                # when the node was started by hand instead of through session_manager.py.
                self._warn_throttled(
                    10.0, 'Still waiting for the START signal; '
                    'start recording with session_manager.py')

        try:
            records = self.usb.receive_all_data()
        except Exception as exc:
            self.get_logger().fatal('STM32 serial receive failed: %s' % exc)
            self.timer.cancel()
            rclpy.shutdown()
            return

        laptop_mode = (self.usb.mode_flag == 1)
        if laptop_mode != self._laptop_mode:
            previous_mode = self._laptop_mode
            self._laptop_mode = laptop_mode
            self.gate.set_laptop_driving(laptop_mode)
            if laptop_mode:
                self._resume_source_stamp_ns = self.get_clock().now().nanoseconds
                self.get_logger().warn(
                    'STM32 returned to laptop mode; waiting for a policy frame '
                    'generated after the mode switch')
            else:
                self._resume_source_stamp_ns = None
                self.get_logger().warn(
                    'STM32 operator takeover detected; cached policy action discarded')
        if not self._record:
            if not self.usb.has_data:
                self._warn_throttled(
                    5.0, 'No valid STM32 telemetry line yet '
                    '(is the board powered and running the current firmware?)')
            return

        if not self._ready_written:
            if records:
                self._write_ready()
            else:
                self._warn_throttled(
                    5.0, 'Not ready, no valid STM32 telemetry line yet '
                    '(is the board powered and running the current firmware?)')
            return

        if not self._recording_started:
            return

        for seq, stm_ms, steer, mode_flag, throttle, punishment_flag in records:
            # Timestamp each parsed STM32 record separately. A single serial read
            # may contain several telemetry lines; sharing one receive_ns would
            # make bisect-based label bracketing ambiguous at mode transitions.
            self.recorder.record(
                time.time_ns(), seq, stm_ms, steer,
                mode_flag, throttle, punishment_flag,
            )

    def destroy_node(self):
        if not self._stopped:
            self._stopped = True
            self.timer.cancel()
            if self.command_timer is not None:
                self.command_timer.cancel()
            if self.gate is not None:
                # Leave the car in neutral. Harmless when the operator is driving.
                try:
                    self.usb.send_neutral()
                except Exception:
                    pass
            self.usb.close()
            if self.recorder is not None:
                self.recorder.stop()
                if self.recorder.error:
                    self.get_logger().error(
                        'Expert recorder failed: %s' % self.recorder.error
                    )
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = InterfaceNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
