"""Dual-camera, sensor-fusion policy for continuous RC control."""

import torch
from torch import nn

from .encoders import CameraEncoder, SensorEncoder

# Position of tire_pwm in the vehicle vector (rpm, tire_pwm, fl_speed, ...).
TIRE_PWM_INDEX = 1


class DAggerPolicy(nn.Module):
    """Predict continuous steering and throttle expert targets.

    Inputs:
      fixed_image:    float tensor (B, 3, H, W), values scaled to [0, 1]
      rotating_image: float tensor (B, 3, H, W), values scaled to [0, 1]
      imu:            float tensor (B, 6)
      vehicle:        float tensor (B, 7), ordered as
                      rpm, tire_pwm, fl_speed, fr_speed, rl_speed,
                      rr_speed, current

    The two camera encoders are independent. tire_pwm is retained as a
    vehicle input because it is the final steering-servo PWM shared with
    the rotating-camera servo. The rotating image provides visual context;
    PWM is not treated as a direct measurement of camera angle.

    tire_pwm contains the operator's steering input, so it can leak the label
    into the input. use_tire_pwm=False hides it from the network (the input
    column stays in place, it is only zeroed) for an ablation run. The
    dagger_learning tool tire_pwm_ablation.py measures the effect on the
    numeric inputs.

    Returns:
      float tensor (B, 2), ordered as steer_voltage, throttle_voltage.
      Outputs are unbounded regression values; target scaling and any
      actuator safety limits belong in the training/inference pipeline.
    """

    def __init__(
        self,
        camera_feature_dim=128,
        sensor_feature_dim=64,
        fusion_hidden_dim=256,
        use_tire_pwm=True,
    ):
        super().__init__()

        self.fixed_encoder = CameraEncoder(camera_feature_dim)
        self.rotating_encoder = CameraEncoder(camera_feature_dim)
        self.sensor_encoder = SensorEncoder(
            imu_dim=6,
            vehicle_dim=7,
            output_dim=sensor_feature_dim,
            masked_vehicle_inputs=() if use_tire_pwm else (TIRE_PWM_INDEX,),
        )

        fused_dim = camera_feature_dim * 2 + sensor_feature_dim
        self.policy_head = nn.Sequential(
            nn.Linear(fused_dim, fusion_hidden_dim),
            nn.ReLU(inplace=True),
            nn.Linear(fusion_hidden_dim, 128),
            nn.ReLU(inplace=True),
            nn.Linear(128, 2),
        )

    def forward(self, fixed_image, rotating_image, imu, vehicle):
        batch_sizes = (
            fixed_image.shape[0],
            rotating_image.shape[0],
            imu.shape[0],
            vehicle.shape[0],
        )
        if len(set(batch_sizes)) != 1:
            raise ValueError(
                "All policy inputs must have the same batch size; "
                "received {}".format(batch_sizes)
            )

        fixed_features = self.fixed_encoder(fixed_image)
        rotating_features = self.rotating_encoder(rotating_image)
        sensor_features = self.sensor_encoder(imu, vehicle)

        fused_features = torch.cat(
            (fixed_features, rotating_features, sensor_features), dim=1
        )
        return self.policy_head(fused_features)
