# Driving VLM: RC Drift Failure Analysis

Research workspace for building an event-based vision-language dataset from the existing ROS 2 Foxy DAgger recordings. This package is intentionally separate from the live recorder and the existing driving policy.

## Scope and safety

- Does not subscribe to ROS topics or control the RC car.
- Reads completed session folders produced by `dagger_learning`.
- Preserves the original `dataset/samples.csv` and camera `data.bin` files; extracted images and annotations are written to a separate output directory.
- Does **not** infer ground-truth failure labels from steering, IMU, or wheel values. Event proposals are unlabeled until a human reviews them.
- CPU mode supports inventory, timestamp checks, image extraction, JSONL generation, split creation, and evaluation. CLIP inference is optional and may require downloading model weights. Fine-tuning a multi-billion-parameter VLM is outside the practical scope of the laptop CPU.

## Existing DAgger schema

The adapter follows `foxy/laptop/dagger_learning/src/dataset_builder.py` and `dataset_loader.py`:

- Fixed camera anchors: `anchor_receive_ns`
- Image payloads: `sensor_data/fixed_camera/data.bin` and `sensor_data/rotating_camera/data.bin`, indexed by offset/length columns in `samples.csv`
- IMU: `accel_x/y/z`, `gyro_x/y/z`
- Vehicle: `rpm`, `tire_pwm`, `fl_speed`, `fr_speed`, `rl_speed`, `rr_speed`, `current`
- Expert control: `steer_voltage`, `throttle_voltage`, `mode_flag`, `expert_label_valid`, `intervention_id`
- Alignment deltas: `rotating_delta_ns`, `imu_delta_ns`, `sensors_delta_ns`, `expert_delta_ns`

The existing loader decodes JPEGs to OpenCV BGR arrays. This project decodes the original JPEG payload and converts it to RGB only when exporting images for VLM input; grayscale JPEGs remain visually grayscale.

## Quick start (CPU)

From this directory:

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
pip install -e ".[dev]"
```

Inventory completed sessions:

```bash
python -m driving_vlm.inventory --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS --output reports/inventory.json
```

Check sample alignment:

```bash
python -m driving_vlm.sync --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS --output reports/sync.json
```

Create **unlabeled** review candidates (2-second windows, sampled at 1-second stride):

```bash
python -m driving_vlm.events --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS --output annotations/events.jsonl
```

After a human has reviewed and edited the event annotations, export VQA records:

```bash
python -m driving_vlm.build_dataset --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS \
  --annotations annotations/events.jsonl --output-dir datasets/session_001
```

Create session-level train/validation/test splits:

```bash
python -m driving_vlm.split --manifest datasets/manifest.json \
  --output datasets/splits.json --seed 42
```

## Annotation policy

Each event annotation must contain:
- `event_id`
- `start_sample_index` and `end_sample_index` (inclusive)
- `review_status`: `reviewed` or `needs_review`
- `failure_type`: one of `normal`, `understeer`, `oversteer`, `spin`, `collision`, `track_departure`, or `unknown`
- `evidence`: concise observations grounded in visible frames or measured signals
- `explanation`: a short human-written explanation; may be empty for `needs_review`

Only reviewed records with a non-`unknown` label and a non-empty explanation are exported as supervised VQA examples. Never treat a heuristic candidate as a verified failure.

## CPU CLIP baseline

`driving_vlm.clip_baseline` provides optional zero-shot image/text similarity inference with a Hugging Face CLIP checkpoint. It is an image-only baseline, not a failure-cause detector. Use a small CLIP checkpoint and a small number of images on CPU; do not expect real-time performance.

## Tests

```bash
pytest
```
