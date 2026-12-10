#!/usr/bin/env python3
"""Load a trained checkpoint and predict from two grayscale frames and sensor arrays."""
import os

import cv2
import numpy as np
import torch

from policy_model import DAggerPolicy, check_architecture

# Output range of the MCP4725 DACs that drive the transmitter inputs.
DAC_MIN_VOLTS = 0.0
DAC_MAX_VOLTS = 3.3
# Allowed overshoot beyond the label range seen in training, as a fraction of that range.
TRAINING_RANGE_MARGIN = 0.10


class DAggerPolicyRunner(object):
    """Framework-independent inference wrapper; ROS subscriptions are intentionally external."""

    def __init__(self, checkpoint_path, device=None):
        checkpoint_path = os.path.abspath(os.path.expanduser(checkpoint_path))
        self.device = torch.device(
            device if device else ("cuda" if torch.cuda.is_available() else "cpu"))
        checkpoint = torch.load(checkpoint_path, map_location=self.device)
        check_architecture(checkpoint)
        self.normalization = checkpoint["normalization"]
        self.image_width, self.image_height = checkpoint.get("image_size", [160, 120])
        config = checkpoint.get("model_config", {})
        self.model = DAggerPolicy(use_tire_pwm=config.get("use_tire_pwm", True))
        self.model.load_state_dict(checkpoint["model_state_dict"])
        self.model.to(self.device)
        self.model.eval()

    def _image_tensor(self, image):
        if isinstance(image, bytes):
            image = cv2.imdecode(
                np.frombuffer(image, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        elif isinstance(image, np.ndarray):
            if image.ndim == 3:
                image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        else:
            raise TypeError("Image input must be JPEG bytes or a NumPy array")
        if image is None or image.ndim != 2:
            raise ValueError("Camera input must decode to a grayscale image")
        if image.shape[1] != self.image_width or image.shape[0] != self.image_height:
            image = cv2.resize(
                image, (self.image_width, self.image_height),
                interpolation=cv2.INTER_AREA)
        image = np.ascontiguousarray(image.astype(np.float32) / 255.0)
        return torch.from_numpy(image).unsqueeze(0).unsqueeze(0)

    def predict(self, fixed_image, rotating_image, imu, vehicle):
        imu = np.asarray(imu, dtype=np.float32).reshape(-1)
        vehicle = np.asarray(vehicle, dtype=np.float32).reshape(-1)
        if imu.shape != (6,) or vehicle.shape != (7,):
            raise ValueError("Expected IMU (6,) and vehicle (7,) inputs")
        if not np.isfinite(imu).all() or not np.isfinite(vehicle).all():
            raise ValueError("Sensor inputs contain NaN or Inf")

        fixed = self._image_tensor(fixed_image).to(self.device)
        rotating = self._image_tensor(rotating_image).to(self.device)
        imu_tensor = torch.from_numpy(imu).unsqueeze(0)
        vehicle_tensor = torch.from_numpy(vehicle).unsqueeze(0)
        for name, tensor in (("imu", imu_tensor), ("vehicle", vehicle_tensor)):
            mean = torch.tensor(self.normalization[name]["mean"], dtype=torch.float32)
            std = torch.tensor(self.normalization[name]["std"], dtype=torch.float32)
            if name == "imu":
                imu_tensor = ((tensor - mean) / std).to(self.device)
            else:
                vehicle_tensor = ((tensor - mean) / std).to(self.device)

        with torch.no_grad():
            normalized = self.model(
                fixed, rotating, imu_tensor, vehicle_tensor).cpu().numpy()[0]
        action_stats = self.normalization["expert_action"]
        action = normalized * np.asarray(action_stats["std"], dtype=np.float32)
        action += np.asarray(action_stats["mean"], dtype=np.float32)
        if not np.isfinite(action).all():
            raise RuntimeError("Policy produced NaN or Inf")
        steer, throttle = float(action[0]), float(action[1])
        return {
            "steer_voltage": steer,
            "throttle_voltage": throttle,
            # Outside the DAC range the value cannot be output at all.
            "within_dac_range": all(
                DAC_MIN_VOLTS <= value <= DAC_MAX_VOLTS for value in (steer, throttle)),
            # Outside the labels seen in training the model is extrapolating (None if unknown).
            "within_training_range": self._within_training_range((steer, throttle)),
        }

    def _within_training_range(self, values):
        stats = self.normalization["expert_action"]
        if "min" not in stats or "max" not in stats:
            return None
        for value, low, high in zip(values, stats["min"], stats["max"]):
            margin = (high - low) * TRAINING_RANGE_MARGIN
            if value < low - margin or value > high + margin:
                return False
        return True
