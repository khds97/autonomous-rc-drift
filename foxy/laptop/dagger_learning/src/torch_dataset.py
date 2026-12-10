import cv2
import numpy as np
import torch
from torch.utils.data import Dataset

from dataset_loader import DAggerDataset


class TorchDAggerDataset(Dataset):
    """PyTorch view of the aligned DAgger dataset.

    Images are decoded as grayscale and returned as float32 tensors in
    (C, H, W) order, normalized to [0, 1].

    Sensor inputs:
        imu:     (6,)  [accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z]
        vehicle: (7,)  [rpm, tire_pwm, fl_speed, fr_speed, rl_speed,
                        rr_speed, current]

    Target:
        expert_action: (2,) [steer_voltage, throttle_voltage]
    """

    def __init__(self, session_dir, image_size=(160, 120)):
        super(TorchDAggerDataset, self).__init__()

        self.image_width = int(image_size[0])
        self.image_height = int(image_size[1])
        if self.image_width <= 0 or self.image_height <= 0:
            raise ValueError("image_size values must be positive")

        self.dataset = DAggerDataset(
            session_dir=session_dir,
            decode_images=False,
        )

    def __len__(self):
        return len(self.dataset)

    def _decode_grayscale(self, image_bytes):
        encoded = np.frombuffer(image_bytes, dtype=np.uint8)
        image = cv2.imdecode(encoded, cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise RuntimeError("Failed to decode camera JPEG")

        image = cv2.resize(
            image,
            (self.image_width, self.image_height),
            interpolation=cv2.INTER_AREA,
        )
        image = image.astype(np.float32) / 255.0
        image = np.expand_dims(image, axis=0)
        return torch.from_numpy(np.ascontiguousarray(image))

    def __getitem__(self, index):
        sample = self.dataset[index]

        return {
            "fixed_image": self._decode_grayscale(sample["fixed_image"]),
            "rotating_image": self._decode_grayscale(sample["rotating_image"]),
            "imu": torch.tensor(sample["imu"], dtype=torch.float32),
            "vehicle": torch.tensor(sample["vehicle"], dtype=torch.float32),
            "expert_action": torch.tensor(
                sample["expert_action"],
                dtype=torch.float32,
            ),
            "intervention_id": torch.tensor(
                sample["expert_flags"].get("intervention_id", 0),
                dtype=torch.int64,
            ),
            "intervention_elapsed_ns": torch.tensor(
                sample["expert_flags"].get("intervention_elapsed_ns", 0),
                dtype=torch.int64,
            ),
        }

    def close(self):
        dataset = getattr(self, "dataset", None)
        if dataset is not None:
            dataset.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
