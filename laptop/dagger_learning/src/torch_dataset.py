import cv2
import numpy as np
import torch
from torch.utils.data import Dataset

from dataset_loader import DAggerDataset


class TorchDAggerDataset(Dataset):
    """
    PyTorch Dataset for multimodal DAgger data.

    Inputs:
        fixed_image:    (1, 120, 160), float32, [0, 1]
        rotating_image: (1, 120, 160), float32, [0, 1]
        imu:            (6,), float32
        vehicle:        (7,), float32

    Target:
        expert_action:  (2,), float32
                        [steer_voltage, throttle_voltage]
    """

    def __init__(self, session_dir, image_size=(160, 120)):
        super(TorchDAggerDataset, self).__init__()

        self.image_width = image_size[0]
        self.image_height = image_size[1]

        # Keep the existing storage loader unchanged. Decode JPEGs here
        # so grayscale images remain single-channel tensors.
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
            raise RuntimeError("Failed to decode JPEG image.")

        image = cv2.resize(
            image,
            (self.image_width, self.image_height),
            interpolation=cv2.INTER_AREA,
        )

        # (H, W) -> (1, H, W), then normalize uint8 [0, 255] to float32 [0, 1].
        image = np.expand_dims(image, axis=0)
        image = image.astype(np.float32) / 255.0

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
        }

    def close(self):
        self.dataset.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
