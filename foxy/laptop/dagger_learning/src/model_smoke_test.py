#!/usr/bin/env python3
"""Check policy tensor contracts and a complete forward/backward pass without session data."""
import json
import torch

from policy_model import DAggerPolicy


def main():
    torch.manual_seed(0)
    batch_size = 2
    model = DAggerPolicy()
    inputs = (
        torch.rand(batch_size, 1, 120, 160),
        torch.rand(batch_size, 1, 120, 160),
        torch.rand(batch_size, 6),
        torch.rand(batch_size, 7),
    )
    output = model(*inputs)
    if tuple(output.shape) != (batch_size, 2):
        raise RuntimeError("Unexpected output shape: {}".format(tuple(output.shape)))
    if not bool(torch.isfinite(output).all()):
        raise RuntimeError("Model output contains NaN or Inf")
    loss = output.pow(2).mean()
    loss.backward()
    gradients = [parameter.grad for parameter in model.parameters()
                 if parameter.requires_grad]
    if not gradients or any(grad is None for grad in gradients):
        raise RuntimeError("A trainable parameter did not receive a gradient")
    no_pwm = DAggerPolicy(use_tire_pwm=False)
    no_pwm_output = no_pwm(*inputs)
    if tuple(no_pwm_output.shape) != (batch_size, 2):
        raise RuntimeError("tire_pwm ablation model output shape mismatch")
    print(json.dumps({
        "status": "PASS",
        "input_shapes": [[batch_size, 1, 120, 160],
                         [batch_size, 1, 120, 160],
                         [batch_size, 6], [batch_size, 7]],
        "output_shape": list(output.shape),
        "backward": "PASS",
        "tire_pwm_ablation": "PASS",
    }, indent=2))


if __name__ == "__main__":
    main()
