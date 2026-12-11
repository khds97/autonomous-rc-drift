#!/usr/bin/env python3
"""PyTorch inference from one compact, C++-synchronized policy input message."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from driftmodel_msg.msg import PolicyAction, PolicyInput
from policy_inference import DAC_MAX_VOLTS, DAC_MIN_VOLTS, DAggerPolicyRunner


class PolicyInferenceNode(Node):
    """Run one prediction per synchronized input prepared by the C++ bridge."""

    def __init__(self):
        super(PolicyInferenceNode, self).__init__("dagger_policy_inference")
        self.declare_parameter("checkpoint", "")
        checkpoint = str(self.get_parameter("checkpoint").value)
        if not checkpoint:
            raise RuntimeError("Set the required 'checkpoint' parameter")

        self.runner = DAggerPolicyRunner(checkpoint, device="cpu")
        self._out_of_range = False
        self.action_pub = self.create_publisher(
            PolicyAction, "/dagger/policy_action", 10)
        self.status_pub = self.create_publisher(
            String, "/dagger/policy_status", 10)

        self.input_sub = self.create_subscription(
            PolicyInput, "/dagger/policy_input",
            self._on_policy_input, 1)

        self.get_logger().info(
            "Policy loaded. Subscribing only to C++ bridge output "
            "/dagger/policy_input; publishing predictions. This node never touches "
            "the serial port; rc_interface sends them to the car when drive is on.")

    def _publish_status(self, message):
        status = String()
        status.data = message
        self.status_pub.publish(status)

    def _on_policy_input(self, msg):
        try:
            fixed = np.asarray(msg.fixed_image, dtype=np.uint8).reshape(120, 160)
            rotating = np.asarray(msg.rotating_image, dtype=np.uint8).reshape(120, 160)
            imu = np.asarray(msg.imu, dtype=np.float32)
            vehicle = np.asarray(msg.vehicle, dtype=np.float32)

            action = self.runner.predict(fixed, rotating, imu, vehicle)
            steer = float(action["steer_voltage"])
            throttle = float(action["throttle_voltage"])
            if not (math.isfinite(steer) and math.isfinite(throttle)):
                raise ValueError("non-finite policy output")

            if not action["within_dac_range"]:
                # A value outside the DAC range can never be output. Report it and
                # do not publish the action. The command bridge then sees no new
                # action and falls back to neutral once the last one is too old.
                self._publish_status(
                    "out_of_range: steer={:.3f} throttle={:.3f} (DAC range {}-{} V), "
                    "action withheld".format(
                        steer, throttle, DAC_MIN_VOLTS, DAC_MAX_VOLTS))
                if not self._out_of_range:
                    self.get_logger().warning(
                        "Policy output left the DAC range; withholding actions")
                self._out_of_range = True
                return
            if self._out_of_range:
                self.get_logger().info("Policy output is back in range")
            self._out_of_range = False

            output = PolicyAction()
            # Preserve the original fixed-camera timestamp through inference so
            # the command bridge can reject actions from old observations.
            output.header = msg.header
            output.steer_voltage = steer
            output.throttle_voltage = throttle
            self.action_pub.publish(output)
            if action["within_training_range"] is False:
                self._publish_status("ok_outside_training_range")
            else:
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
