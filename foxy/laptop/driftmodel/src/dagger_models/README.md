> **Superseded.** The current training pipeline lives in `laptop/dagger_learning` (`policy_model.py`, `train_policy.py`) and writes `best_policy.pt` plus `normalization.json` instead. This folder belongs to the legacy loop.

Models created by training. The default location is `~/driftmodel/dagger_models`.

Each `model_N.pth` is saved together with `model_N_scaler.pkl` (the preprocessing it was trained with). Keep both files together.
