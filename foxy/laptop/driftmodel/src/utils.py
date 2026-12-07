"""Constants and helpers shared by laptop-side control code."""

# Independent DAC limits for the two STM32 output channels.
STEER_VOLT_MIN = 0.0
STEER_VOLT_MAX = 3.3
THROTTLE_VOLT_MIN = 0.0
THROTTLE_VOLT_MAX = 3.3

# Backward-compatible generic voltage bounds.
VOLT_MIN = 0.0
VOLT_MAX = 3.3

# Neutral values configured in STM32 main.c.
STEER_NEUTRAL = 1.81
THROTTLE_NEUTRAL = 1.52


def clamp(value, low=VOLT_MIN, high=VOLT_MAX):
    """Limit a value to [low, high]."""
    return max(low, min(high, float(value)))
