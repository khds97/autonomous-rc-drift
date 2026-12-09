"""Feature encoders for the camera-based DAgger policy."""

import torch
from torch import nn


class CameraEncoder(nn.Module):
    """Encode one RGB camera image into a compact feature vector.

    Input images must be float tensors shaped (B, 3, H, W), scaled to [0, 1].
    Each camera gets its own encoder instance; weights are not shared.
    """

    def __init__(self, output_dim=128):
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv2d(3, 16, kernel_size=5, stride=2, padding=2, bias=False),
            nn.BatchNorm2d(16),
            nn.ReLU(inplace=True),

            nn.Conv2d(16, 32, kernel_size=3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),

            nn.Conv2d(32, 64, kernel_size=3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(64),
            nn.ReLU(inplace=True),

            nn.Conv2d(64, 128, kernel_size=3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),

            nn.AdaptiveAvgPool2d((1, 1)),
            nn.Flatten(),
        )
        self.projection = nn.Sequential(
            nn.Linear(128, output_dim),
            nn.ReLU(inplace=True),
        )

    def forward(self, image):
        if image.ndim != 4 or image.shape[1] != 3:
            raise ValueError(
                "Camera input must have shape (B, 3, H, W); "
                "received {}".format(tuple(image.shape))
            )
        return self.projection(self.features(image))


class SensorEncoder(nn.Module):
    """Encode concatenated IMU (6) and vehicle telemetry (7) values.

    masked_vehicle_inputs lists vehicle columns that are set to zero before the
    network sees them, so a signal can be left out without changing the data layout.
    """

    def __init__(self, imu_dim=6, vehicle_dim=7, output_dim=64, masked_vehicle_inputs=()):
        super().__init__()
        self.imu_dim = int(imu_dim)
        self.vehicle_dim = int(vehicle_dim)
        input_dim = self.imu_dim + self.vehicle_dim

        vehicle_mask = torch.ones(self.vehicle_dim)
        for index in masked_vehicle_inputs:
            vehicle_mask[index] = 0.0
        self.register_buffer("vehicle_mask", vehicle_mask)

        self.network = nn.Sequential(
            nn.Linear(input_dim, 64),
            nn.ReLU(inplace=True),
            nn.Linear(64, output_dim),
            nn.ReLU(inplace=True),
        )

    def forward(self, imu, vehicle):
        if imu.ndim != 2 or imu.shape[1] != self.imu_dim:
            raise ValueError(
                "IMU input must have shape (B, {}); received {}".format(
                    self.imu_dim, tuple(imu.shape)
                )
            )
        if vehicle.ndim != 2 or vehicle.shape[1] != self.vehicle_dim:
            raise ValueError(
                "Vehicle input must have shape (B, {}); received {}".format(
                    self.vehicle_dim, tuple(vehicle.shape)
                )
            )
        if imu.shape[0] != vehicle.shape[0]:
            raise ValueError("IMU and vehicle batch sizes must match")

        sensor_values = torch.cat((imu, vehicle * self.vehicle_mask), dim=1)
        return self.network(sensor_values)
