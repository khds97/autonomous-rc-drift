"""Safety gate between the policy output and the STM32 command line.

The gate holds no ROS or serial code, so it can be tested without hardware.
It decides, once per send tick, whether to send nothing, the policy action, or
the neutral command, and it never lets an unchecked value reach the serial port.

Rules, in order:
  1. The operator drives (STM32 mode 0): reject policy actions, discard any
     cached action, and send nothing. On return to laptop mode, wait for a new
     policy action. The STM32 selects the operator input during takeover.
  2. No fresh STM32 telemetry: the laptop cannot tell who drives, send neutral.
  3. No action yet, or the newest action is older than max_action_age_s: neutral.
  4. Otherwise send the newest action, clamped to the configured voltage window
     and optionally rate limited from the last command actually transmitted.
"""
import math

DAC_MIN_VOLTS = 0.0
DAC_MAX_VOLTS = 3.3

IDLE = 'idle'
POLICY = 'policy'
NEUTRAL_NO_TELEMETRY = 'neutral_no_telemetry'
NEUTRAL_NO_ACTION = 'neutral_no_action'
NEUTRAL_STALE_ACTION = 'neutral_stale_action'


def _check_window(name, low, high):
    if not (DAC_MIN_VOLTS <= low < high <= DAC_MAX_VOLTS):
        raise ValueError(
            '{} window [{}, {}] must lie inside the DAC range [{}, {}] and be non-empty'.format(
                name, low, high, DAC_MIN_VOLTS, DAC_MAX_VOLTS))


class PolicyCommandGate:
    def __init__(self, neutral, steer_window=(DAC_MIN_VOLTS, DAC_MAX_VOLTS),
                 throttle_window=(DAC_MIN_VOLTS, DAC_MAX_VOLTS),
                 max_action_age_s=0.15, max_input_age_s=0.2,
                 max_telemetry_age_s=0.5,
                 max_steer_step_v=0.0, max_throttle_step_v=0.0):
        """neutral is (steer_volts, throttle_volts). A step of 0 turns rate limiting off."""
        _check_window('steer', *steer_window)
        _check_window('throttle', *throttle_window)
        limits = (max_action_age_s, max_input_age_s, max_telemetry_age_s,
                  max_steer_step_v, max_throttle_step_v)
        if not all(math.isfinite(value) for value in limits):
            raise ValueError('age and step limits must be finite')
        if max_action_age_s <= 0 or max_input_age_s <= 0 or max_telemetry_age_s <= 0:
            raise ValueError('action, input and telemetry age limits must be positive')
        if max_steer_step_v < 0 or max_throttle_step_v < 0:
            raise ValueError('step limits must not be negative')
        self.neutral = (float(neutral[0]), float(neutral[1]))
        self.steer_window = (float(steer_window[0]), float(steer_window[1]))
        self.throttle_window = (float(throttle_window[0]), float(throttle_window[1]))
        if not all(math.isfinite(value) for value in self.neutral):
            raise ValueError('neutral voltages must be finite')
        if not (self.steer_window[0] <= self.neutral[0] <= self.steer_window[1]):
            raise ValueError('steering neutral must lie inside the calibrated steering window')
        if not (self.throttle_window[0] <= self.neutral[1] <= self.throttle_window[1]):
            raise ValueError('throttle neutral must lie inside the calibrated throttle window')
        self.max_action_age_s = float(max_action_age_s)
        self.max_input_age_s = float(max_input_age_s)
        self.max_telemetry_age_s = float(max_telemetry_age_s)
        self.max_steer_step_v = float(max_steer_step_v)
        self.max_throttle_step_v = float(max_throttle_step_v)

        self._action = None
        self._action_time = None
        self._laptop_driving = False
        self._last_output = self.neutral
        self.counters = {
            'accepted': 0, 'rejected': 0, 'rejected_stale_input': 0, 'clamped': 0,
            'sent_policy': 0, 'sent_neutral': 0, 'idle_ticks': 0,
        }

    @staticmethod
    def _clamp(value, low, high):
        return max(low, min(high, value))

    def set_laptop_driving(self, enabled):
        """Track the STM32 selector and invalidate commands across takeovers."""
        enabled = bool(enabled)
        if enabled == self._laptop_driving:
            return False
        self._laptop_driving = enabled
        self._action = None
        self._action_time = None
        self._last_output = self.neutral
        return True

    def submit(self, data, now_s, input_age_s=None):
        """Store an action only in laptop mode and only for a recent observation."""
        if not self._laptop_driving:
            self.counters['rejected'] += 1
            return False
        if input_age_s is not None:
            if not math.isfinite(input_age_s) or input_age_s < -0.05 or input_age_s > self.max_input_age_s:
                self.counters['rejected_stale_input'] += 1
                return False
        try:
            values = [float(value) for value in data]
        except (TypeError, ValueError):
            values = None
        if values is None or len(values) != 2 or not all(math.isfinite(v) for v in values):
            self.counters['rejected'] += 1
            return False
        steer = self._clamp(values[0], *self.steer_window)
        throttle = self._clamp(values[1], *self.throttle_window)
        if steer != values[0] or throttle != values[1]:
            self.counters['clamped'] += 1
        self._action = (steer, throttle)
        self._action_time = now_s
        self.counters['accepted'] += 1
        return True

    def _limit_step(self, target, previous, step):
        if step <= 0:
            return target
        return self._clamp(target, previous - step, previous + step)

    def next_command(self, laptop_driving, telemetry_age_s, now_s):
        """Return (decision, steer_volts, throttle_volts); volts are None when idle."""
        if telemetry_age_s is None or telemetry_age_s > self.max_telemetry_age_s:
            self._last_output = self.neutral
            self.counters['sent_neutral'] += 1
            return (NEUTRAL_NO_TELEMETRY,) + self.neutral
        if bool(laptop_driving) != self._laptop_driving:
            self.set_laptop_driving(laptop_driving)
        if not laptop_driving:
            self.counters['idle_ticks'] += 1
            return IDLE, None, None
        if self._action is None:
            self._last_output = self.neutral
            self.counters['sent_neutral'] += 1
            return (NEUTRAL_NO_ACTION,) + self.neutral
        if now_s - self._action_time > self.max_action_age_s:
            self._last_output = self.neutral
            self.counters['sent_neutral'] += 1
            return (NEUTRAL_STALE_ACTION,) + self.neutral
        steer = self._limit_step(self._action[0], self._last_output[0], self.max_steer_step_v)
        throttle = self._limit_step(
            self._action[1], self._last_output[1], self.max_throttle_step_v)
        self._last_output = (steer, throttle)
        self.counters['sent_policy'] += 1
        return POLICY, steer, throttle
