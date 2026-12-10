#!/usr/bin/env python3
"""Two-camera grayscale + IMU + vehicle multimodal DAgger policy."""
import torch
import torch.nn as nn


# Bump this when the layer shapes change, so an old checkpoint gives a clear
# message instead of a state_dict size mismatch.
ARCHITECTURE_VERSION = 2


def check_architecture(checkpoint):
    """Raise ValueError if the checkpoint was trained with a different model layout."""
    version = checkpoint.get("model_config", {}).get("architecture_version", 1)
    if version != ARCHITECTURE_VERSION:
        raise ValueError(
            "Checkpoint uses model architecture v{} but this code expects v{}; "
            "train a new checkpoint with the current code".format(
                version, ARCHITECTURE_VERSION))


class ImageEncoder(nn.Module):
    """Small CNN that keeps a coarse spatial layout of the image.

    The last feature map is pooled to a 3x4 grid instead of one value per
    channel. Steering depends on where things are in the frame, and a global
    average would throw that position away.
    """

    POOL_ROWS = 3
    POOL_COLS = 4

    def __init__(self, output_dim=64):
        super(ImageEncoder, self).__init__()
        self.features = nn.Sequential(
            nn.Conv2d(1, 16, kernel_size=5, stride=2, padding=2),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(kernel_size=2, stride=2),
            nn.Conv2d(16, 32, kernel_size=3, stride=2, padding=1),
            nn.ReLU(inplace=True),
            nn.Conv2d(32, 64, kernel_size=3, stride=2, padding=1),
            nn.ReLU(inplace=True),
            nn.AdaptiveAvgPool2d((self.POOL_ROWS, self.POOL_COLS)),
        )
        self.projection = nn.Sequential(
            nn.Linear(64 * self.POOL_ROWS * self.POOL_COLS, output_dim),
            nn.ReLU(inplace=True),
        )

    def forward(self, image):
        features = self.features(image)
        return self.projection(features.view(features.size(0), -1))


class DAggerPolicy(nn.Module):
    """Predict normalized [steer_voltage, throttle_voltage] from five inputs."""

    def __init__(self, use_tire_pwm=True):
        super(DAggerPolicy, self).__init__()
        self.use_tire_pwm = bool(use_tire_pwm)
        self.fixed_encoder = ImageEncoder(64)
        self.rotating_encoder = ImageEncoder(64)
        self.sensor_encoder = nn.Sequential(
            nn.Linear(13, 64),
            nn.ReLU(inplace=True),
            nn.Linear(64, 64),
            nn.ReLU(inplace=True),
        )
        self.fusion = nn.Sequential(
            nn.Linear(64 + 64 + 64, 128),
            nn.ReLU(inplace=True),
            nn.Dropout(p=0.15),
            nn.Linear(128, 64),
            nn.ReLU(inplace=True),
            nn.Linear(64, 2),
        )

    def forward(self, fixed_image, rotating_image, imu, vehicle):
        if fixed_image.dim() != 4 or rotating_image.dim() != 4:
            raise ValueError("Camera inputs must have shape (B, 1, H, W)")
        if imu.dim() != 2 or imu.size(1) != 6:
            raise ValueError("IMU input must have shape (B, 6)")
        if vehicle.dim() != 2 or vehicle.size(1) != 7:
            raise ValueError("Vehicle input must have shape (B, 7)")
        if fixed_image.size(0) != rotating_image.size(0) or fixed_image.size(0) != imu.size(0) or fixed_image.size(0) != vehicle.size(0):
            raise ValueError("All policy inputs must have the same batch size")
        if not self.use_tire_pwm:
            vehicle = vehicle.clone()
            vehicle[:, 1] = 0.0
        fixed_features = self.fixed_encoder(fixed_image)
        rotating_features = self.rotating_encoder(rotating_image)
        sensor_features = self.sensor_encoder(torch.cat((imu, vehicle), dim=1))
        return self.fusion(torch.cat(
            (fixed_features, rotating_features, sensor_features), dim=1))
