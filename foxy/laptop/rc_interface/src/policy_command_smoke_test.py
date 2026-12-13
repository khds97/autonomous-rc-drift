#!/usr/bin/env python3
"""Hardware-free test of the policy command gate and its serial output."""
import json
import sys
import threading
import types

from policy_command import (
    IDLE, NEUTRAL_NO_ACTION, NEUTRAL_NO_TELEMETRY, NEUTRAL_STALE_ACTION, POLICY,
    PolicyCommandGate)

NEUTRAL = (1.51, 1.82)


def make_gate(**overrides):
    settings = dict(neutral=NEUTRAL, max_action_age_s=0.15, max_telemetry_age_s=0.5)
    settings.update(overrides)
    return PolicyCommandGate(**settings)


def expect(condition, message):
    if not condition:
        raise RuntimeError(message)


def main():
    # Manual mode rejects actions and sends nothing; switching to laptop mode
    # starts with an empty cache and therefore sends neutral until a new action.
    gate = make_gate()
    gate.set_laptop_driving(False)
    expect(not gate.submit([1.2, 1.9], 0.0),
           "manual mode must reject policy actions")
    decision, steer, throttle = gate.next_command(False, 0.01, 0.01)
    expect(decision == IDLE and steer is None and throttle is None,
           "operator mode must send nothing")
    gate.set_laptop_driving(True)
    decision, steer, throttle = gate.next_command(True, 0.01, 0.02)
    expect(decision == NEUTRAL_NO_ACTION and (steer, throttle) == NEUTRAL,
           "laptop resume must wait for a new action")
    expect(gate.submit([1.2, 1.9], 0.03), "valid laptop action rejected")
    decision, steer, throttle = gate.next_command(True, 0.01, 0.04)
    expect(decision == POLICY and (steer, throttle) == (1.2, 1.9),
           "fresh laptop action not sent")

    # Actions from stale camera frames are rejected before they can replace
    # a fresh command, even if the bridge received them just now.
    gate = make_gate(max_input_age_s=0.2)
    expect(not gate.submit([1.2, 1.9], 0.01, input_age_s=0.25),
           "stale source frame accepted")
    expect(gate.counters["rejected_stale_input"] == 1,
           "stale source rejection counter wrong")
    expect(gate.submit([1.2, 1.9], 0.02, input_age_s=0.1),
           "fresh source frame rejected")

    # An old action turns into neutral, and a new one recovers.
    decision, steer, throttle = gate.next_command(True, 0.01, 0.40)
    expect(decision == NEUTRAL_STALE_ACTION and (steer, throttle) == NEUTRAL,
           "stale action must give neutral")
    gate.submit([1.3, 1.85], 0.45)
    decision, steer, throttle = gate.next_command(True, 0.01, 0.46)
    expect(decision == POLICY and (steer, throttle) == (1.3, 1.85), "no recovery after stale")

    # No action yet: neutral.
    decision, steer, throttle = make_gate().next_command(True, 0.01, 1.0)
    expect(decision == NEUTRAL_NO_ACTION and (steer, throttle) == NEUTRAL,
           "no action must give neutral")

    # Lost or missing telemetry: neutral, whatever the last mode was.
    gate = make_gate()
    gate.submit([1.2, 1.9], 0.0)
    for age in (None, 0.51, 5.0):
        decision, steer, throttle = gate.next_command(True, age, 0.01)
        expect(decision == NEUTRAL_NO_TELEMETRY and (steer, throttle) == NEUTRAL,
               "stale telemetry must give neutral")

    # Malformed actions are rejected and never become the stored action.
    gate = make_gate()
    for bad in ([], [1.0], [1.0, 2.0, 3.0], [float("nan"), 1.0], [1.0, float("inf")],
                ["a", "b"], None, 5):
        expect(not gate.submit(bad, 0.0), "malformed action accepted: {!r}".format(bad))
    expect(gate.counters["rejected"] == 8 and gate.counters["accepted"] == 0,
           "rejection counters wrong")
    decision, _, _ = gate.next_command(True, 0.01, 0.01)
    expect(decision == NEUTRAL_NO_ACTION, "a rejected action must not be used")

    # Out-of-window values are clamped into the configured window.
    gate = make_gate(steer_window=(1.0, 2.0), throttle_window=(1.7, 2.0))
    gate.submit([5.0, -3.0], 0.0)
    decision, steer, throttle = gate.next_command(True, 0.01, 0.01)
    expect(decision == POLICY and (steer, throttle) == (2.0, 1.7), "clamping failed")
    expect(gate.counters["clamped"] == 1, "clamp counter wrong")

    # Invalid settings are refused instead of silently accepted.
    for bad_settings in (dict(throttle_window=(2.0, 1.0)), dict(steer_window=(0.0, 3.4)),
                         dict(steer_window=(-0.1, 3.3)), dict(max_action_age_s=0.0),
                         dict(max_input_age_s=0.0), dict(max_steer_step_v=-0.1),
                         dict(neutral=(0.5, 1.82), steer_window=(1.0, 2.0))):
        try:
            make_gate(**bad_settings)
        except ValueError:
            continue
        raise RuntimeError("invalid settings accepted: {}".format(bad_settings))

    # Rate limit starts at neutral on the first-ever policy command.
    gate = make_gate(max_steer_step_v=0.1, max_throttle_step_v=0.05)
    gate.submit([2.0, 2.2], 0.0)
    ramp = []
    for tick in range(1, 6):
        decision, steer, throttle = gate.next_command(True, 0.01, 0.01 * tick)
        ramp.append((round(steer, 3), round(throttle, 3)))
    expect(ramp[0] == (1.61, 1.87), "first step must start from neutral: {}".format(ramp))
    expect(ramp[-1] == (2.0, 2.07), "ramp did not converge as expected: {}".format(ramp))

    # Manual takeover clears cached policy state and resets the ramp reference.
    gate.set_laptop_driving(False)
    expect(not gate.submit([2.0, 2.2], 0.07),
           "policy action must be rejected during manual takeover")
    gate.next_command(False, 0.01, 0.07)
    gate.set_laptop_driving(True)
    decision, steer, throttle = gate.next_command(True, 0.01, 0.08)
    expect(decision == NEUTRAL_NO_ACTION and (steer, throttle) == NEUTRAL,
           "manual-to-laptop transition must clear cached action")
    gate.submit([2.0, 2.2], 0.09)
    decision, steer, throttle = gate.next_command(True, 0.01, 0.10)
    expect((round(steer, 3), round(throttle, 3)) == (1.61, 1.87),
           "policy return must ramp from neutral after takeover")

    # A neutral command (stale action) resets the ramp reference to neutral.
    gate.next_command(True, 0.01, 1.0)
    gate.submit([2.0, 2.2], 1.0)
    decision, steer, throttle = gate.next_command(True, 0.01, 1.01)
    expect((round(steer, 3), round(throttle, 3)) == (1.61, 1.87),
           "ramp must restart after a neutral command")

    # Serial framing: whatever the gate returns, USBReceiver clamps again.
    # The framing code does not need a real port, so a missing pyserial is replaced
    # by an empty module and a fake serial object is used.
    try:
        import serial  # noqa: F401
    except ImportError:
        sys.modules["serial"] = types.ModuleType("serial")
    import usb_receiver

    class FakeSerial:
        def __init__(self):
            self.written = []

        def write(self, payload):
            self.written.append(payload)
            return len(payload)

    receiver = usb_receiver.USBReceiver.__new__(usb_receiver.USBReceiver)
    receiver._serial = FakeSerial()
    receiver._write_lock = threading.Lock()
    receiver.transmit_data(9.0, -1.0)
    receiver.send_neutral()
    expect(receiver._serial.written == [b"3.300000\n0.000000\n", b"1.510000\n1.820000\n"],
           "serial output wrong: {}".format(receiver._serial.written))

    print(json.dumps({"status": "PASS", "ramp": ramp}, indent=2))


if __name__ == "__main__":
    main()
