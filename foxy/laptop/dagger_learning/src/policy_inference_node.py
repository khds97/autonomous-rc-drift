#!/usr/bin/env python3
"""ROS 2 live policy inference; publishes predictions only, never actuator commands."""
import math
import threading
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu
from std_msgs.msg import Float32MultiArray, String

from driftmodel_msg.msg import Sensors
from policy_inference import DAggerPolicyRunner


class PolicyInferenceNode(Node):
    """Synchronize laptop-receive-time sensor samples around each fixed frame."""

    def __init__(self):
        super(PolicyInferenceNode, self).__init__("dagger_policy_inference")
        self.declare_parameter("checkpoint", "")
        self.declare_parameter("fixed_topic", "/camera/fixed/image_raw/compressed")
        self.declare_parameter("rotating_topic", "/camera/rotating/image_raw/compressed")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("sensors_topic", "/sensors")
        self.declare_parameter("rotating_tolerance_ms", 50.0)
        self.declare_parameter("imu_tolerance_ms", 10.0)
        self.declare_parameter("sensors_tolerance_ms", 20.0)
        self.declare_parameter("buffer_size", 128)

        checkpoint = str(self.get_parameter("checkpoint").value)
        if not checkpoint:
            raise RuntimeError("Set the required 'checkpoint' parameter")
        self.runner = DAggerPolicyRunner(checkpoint, device="cpu")

        size = int(self.get_parameter("buffer_size").value)
        if size < 2:
            raise ValueError("buffer_size must be at least 2")
        self._lock = threading.Lock()
        self._rotating = deque(maxlen=size)
        self._imu = deque(maxlen=size * 2)
        self._sensors = deque(maxlen=size)
        self._pending_fixed = deque()
        self._buffer_size = size
        self._tolerances_ns = {
            "rotating": int(float(self.get_parameter("rotating_tolerance_ms").value) * 1e6),
            "imu": int(float(self.get_parameter("imu_tolerance_ms").value) * 1e6),
            "sensors": int(float(self.get_parameter("sensors_tolerance_ms").value) * 1e6),
        }
        if any(value <= 0 for value in self._tolerances_ns.values()):
            raise ValueError("All synchronization tolerances must be positive")
        self._sync_wait_ns = max(self._tolerances_ns.values())

        self.action_pub = self.create_publisher(
            Float32MultiArray, "/dagger/policy_action", 10)
        self.status_pub = self.create_publisher(
            String, "/dagger/policy_status", 10)

        self.create_subscription(
            CompressedImage, str(self.get_parameter("rotating_topic").value),
            self._on_rotating, qos_profile_sensor_data)
        self.create_subscription(
            Imu, str(self.get_parameter("imu_topic").value),
            self._on_imu, qos_profile_sensor_data)
        self.create_subscription(
            Sensors, str(self.get_parameter("sensors_topic").value),
            self._on_sensors, qos_profile_sensor_data)
        self.create_subscription(
            CompressedImage, str(self.get_parameter("fixed_topic").value),
            self._on_fixed, qos_profile_sensor_data)
        # Wait one rotating-camera tolerance window so samples arriving just after
        # a fixed frame can participate in nearest-receive-time matching.
        self._pending_timer = self.create_timer(0.005, self._process_pending)

        self.get_logger().info(
            "Policy loaded. Publishing predictions to /dagger/policy_action; "
            "no STM32 or actuator commands are sent.")

    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    @staticmethod
    def _nearest(buffer, anchor_ns, tolerance_ns):
        if not buffer:
            return None
        candidate = min(buffer, key=lambda item: abs(item[0] - anchor_ns))
        if abs(candidate[0] - anchor_ns) > tolerance_ns:
            return None
        return candidate[1]

    def _publish_status(self, message):
        status = String()
        status.data = message
        self.status_pub.publish(status)

    def _on_rotating(self, msg):
        with self._lock:
            self._rotating.append((self._now_ns(), bytes(msg.data)))

    def _on_imu(self, msg):
        values = np.asarray([
            msg.linear_acceleration.x, msg.linear_acceleration.y,
            msg.linear_acceleration.z, msg.angular_velocity.x,
            msg.angular_velocity.y, msg.angular_velocity.z,
        ], dtype=np.float32)
        if not np.isfinite(values).all():
            return
        with self._lock:
            self._imu.append((self._now_ns(), values))

    def _on_sensors(self, msg):
        values = np.asarray([
            msg.rpm, msg.tire_pwm, msg.fl_speed, msg.fr_speed,
            msg.rl_speed, msg.rr_speed, msg.current,
        ], dtype=np.float32)
        if not np.isfinite(values).all():
            return
        with self._lock:
            self._sensors.append((self._now_ns(), values))

    def _on_fixed(self, msg):
        with self._lock:
            if len(self._pending_fixed) >= self._buffer_size:
                self._pending_fixed.popleft()
                self._publish_status("dropped oldest fixed frame: inference queue full")
            self._pending_fixed.append((self._now_ns(), bytes(msg.data)))

    def _process_pending(self):
        now_ns = self._now_ns()
        while True:
            with self._lock:
                if not self._pending_fixed:
                    return
                anchor_ns, fixed_bytes = self._pending_fixed[0]
                if now_ns - anchor_ns < self._sync_wait_ns:
                    return
                self._pending_fixed.popleft()
                rotating = self._nearest(
                    self._rotating, anchor_ns, self._tolerances_ns["rotating"])
                imu = self._nearest(
                    self._imu, anchor_ns, self._tolerances_ns["imu"])
                sensors = self._nearest(
                    self._sensors, anchor_ns, self._tolerances_ns["sensors"])

            missing = [
                name for name, value in (
                    ("rotating_camera", rotating), ("imu", imu), ("sensors", sensors))
                if value is None
            ]
            if missing:
                self._publish_status(
                    "dropped fixed frame: no synchronized " + ", ".join(missing))
                continue

            try:
                action = self.runner.predict(fixed_bytes, rotating, imu, sensors)
                steer = float(action["steer_voltage"])
                throttle = float(action["throttle_voltage"])
                if not (math.isfinite(steer) and math.isfinite(throttle)):
                    raise ValueError("non-finite policy output")
                output = Float32MultiArray()
                output.data = [steer, throttle]
                self.action_pub.publish(output)
                self._publish_status("ok")
            except Exception as exc:
                self._publish_status("inference error: {}".format(exc))
                self.get_logger().error("Policy inference failed: {}".format(exc))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PolicyInferenceNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
