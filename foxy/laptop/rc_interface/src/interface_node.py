#!/usr/bin/env python3
"""Receive STM32 telemetry and asynchronously record each valid sample."""
import os
import time

import rclpy
from rclpy.node import Node

from expert_recorder import ExpertRecorder
from usb_receiver import USBReceiver


class InterfaceNode(Node):
    def __init__(self):
        super().__init__('rc_interface')
        self.declare_parameter('serial_port', '/dev/ACMSTM32')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('session_dir', '')
        self.declare_parameter('session_id', 'session_test')

        port = self.get_parameter('serial_port').value
        session_dir = self.get_parameter('session_dir').value
        if not session_dir:
            raise RuntimeError('session_dir parameter is required')

        self.usb = USBReceiver(
            port=port,
            baudrate=int(self.get_parameter('baudrate').value),
        )
        try:
            self.recorder = ExpertRecorder(session_dir)
        except Exception:
            self.usb.close()
            raise

        self._stopped = False
        self._recording_started = False
        self.timer = self.create_timer(0.001, self._poll_serial)
        ready_path = os.path.join(session_dir, 'expert_data', 'READY')
        with open(ready_path, 'x') as ready:
            ready.write('ready\\n')
        self.get_logger().info(
            'STM32 recorder ready; waiting for shared START signal'
        )

    def _poll_serial(self):
        if not self._recording_started:
            session_dir = self.get_parameter('session_dir').value
            if os.path.isfile(os.path.join(session_dir, 'START')):
                self._recording_started = True
                self.get_logger().info('Shared START signal received; STM32 recording started')

        try:
            records = self.usb.receive_all_data()
        except Exception as exc:
            self.get_logger().fatal('STM32 serial receive failed: %s' % exc)
            self.timer.cancel()
            rclpy.shutdown()
            return

        if not self._recording_started:
            return

        receive_ns = time.time_ns()
        for seq, stm_ms, steer, mode_flag, throttle, punishment_flag in records:
            self.recorder.record(
                receive_ns, seq, stm_ms, steer,
                mode_flag, throttle, punishment_flag,
            )

    def destroy_node(self):
        if not self._stopped:
            self._stopped = True
            self.timer.cancel()
            self.usb.close()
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
