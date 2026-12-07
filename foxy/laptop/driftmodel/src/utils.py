"""Constants and helpers shared by laptop-side control code."""

# Independent DAC limits for each STM32 output channel.
STEER_VOLT_MIN = 0.0
STEER_VOLT_MAX = 3.3
THROTTLE_VOLT_MIN = 0.0
THROTTLE_VOLT_MAX = 3.3

# Must match the neutral values configured in STM32 main.c.
STEER_NEUTRAL = 1.81
THROTTLE_NEUTRAL = 1.52


def clamp(value, low, high):
    """Clamp one channel to its own voltage range."""
    return max(low, min(high, float(value)))
