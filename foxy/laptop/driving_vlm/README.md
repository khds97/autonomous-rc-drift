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
- STM32 voltage telemetry follows the selected source: `mode_flag=0` is transmitter/operator input, while `mode_flag=1` is laptop/DAC output. Only `expert_label_valid=1` is treated as a valid human expert label.
- Alignment deltas: `rotating_delta_ns`, `imu_delta_ns`, `sensors_delta_ns`, `expert_delta_ns`

The existing loader decodes JPEGs to OpenCV BGR arrays. This project decodes the original JPEG payload and converts it to RGB only when exporting images for VLM input; grayscale JPEGs remain visually grayscale.

## Quick start (CPU)

From this directory:

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
pip install -e ".[dev,images]"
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

## Human annotation review interface

The local Streamlit app displays fixed/rotating camera frames and selected sensor
signals for each event. It lets a reviewer enter observations, evidence, a
failure type, possible causes, confidence, and an explanation. The app validates
the annotation through `annotation.py` and writes reviewed records to a
separate JSONL file; it does not modify the original event candidates or session.

Install the optional UI dependencies:

```bash
pip install -e ".[review]"
```

Launch from this project directory:

```bash
streamlit run src/driving_vlm/review_app.py
```

Enter the completed session directory and the generated `events.jsonl` path
in the app. Set the output path to `annotations/reviewed_annotations.jsonl`.
Review one event at a time and save. Only reviewed annotations with a known
failure type, at least one observation, at least one evidence item, and a
non-empty explanation can be exported as VQA records.

After a human has reviewed and edited the event annotations, export VQA records:

```bash
python -m driving_vlm.build_dataset --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS \
  --annotations annotations/events.jsonl --output-dir datasets/session_001
```

For multiple sessions, first combine their per-session manifests:

```bash
python -m driving_vlm.manifest \
  --dataset-dir datasets/session_001 \
  --dataset-dir datasets/session_002 \
  --dataset-dir datasets/session_003 \
  --output datasets/manifest.json
```

Create session-level train/validation/test JSONL files. All events from one
recording session stay in the same split:

```bash
python -m driving_vlm.split --manifest datasets/manifest.json \
  --output datasets/splits.json --output-dir datasets/splits --seed 42
```

The exported VQA records are model-neutral JSONL. A model-specific chat-template
adapter and LoRA trainer should be added only after the target VLM and GPU
environment are confirmed; CPU preparation does not attempt multi-billion-
parameter fine-tuning.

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


## Synthetic end-to-end pipeline (no real recordings required)

Before collecting real RC-car data, generate clearly synthetic sessions and run
the complete preparation pipeline:

\`\`\`bash
python -m driving_vlm.synthetic --output-dir ./synthetic_demo --sessions 3 --samples 90
\`\`\`

This creates three DAgger-layout fixture sessions with schematic grayscale JPEGs,
generated sensor values, and timestamp alignment fields. It then runs inventory
and synchronization checks, creates review windows, exports one explicitly
synthetic reviewed VQA example per session, combines manifests, and writes
session-level train/validation/test JSONL files.

**Important:** synthetic images, sensor values, and labels exist only to test
software integration. They are not real RC-car observations, must not be used
to claim model performance, and must not be mixed into real training/evaluation
datasets. Real event candidates remain unlabeled until reviewed by a human.

The report is written to
\`synthetic_demo/synthetic_pipeline_report.json\`. This verifies data plumbing;
it does not validate VLM accuracy or real-world driving behavior.

## Model prediction storage and evaluation

Model outputs are stored separately from human-reviewed ground truth. The
prediction schema and JSONL helpers are implemented in `prediction.py` and
`prediction_store.py`. A prediction is identified by the pair
`(event_id, model)`; duplicate pairs in one prediction file are rejected.

A model adapter can create a record with `make_prediction()`, then persist it:

```python
from driving_vlm.prediction import make_prediction
from driving_vlm.prediction_store import write_predictions

prediction = make_prediction(
    event_id="session_001_event_003",
    model="your-vlm-name",
    failure_type="understeer",
    observations=[{
        "source": "fixed_camera",
        "description": "차량이 코너 바깥쪽으로 밀려나는 것으로 보임",
    }],
    cause_hypotheses=[{
        "cause": "코너 진입 속도가 높았을 가능성",
    }],
    confidence="medium",
    raw_output="원본 모델 응답",
    model_version="model-version",
    prompt_version="driving-vqa-v1",
)
write_predictions("predictions/predictions.jsonl", [prediction], append=True)
```

Evaluate one model against reviewed annotations:

```bash
python -m driving_vlm.evaluate \
  --annotations annotations/reviewed_annotations.jsonl \
  --predictions predictions/predictions.jsonl \
  --model your-vlm-name \
  --output reports/evaluation.json
```

The evaluator joins records by `event_id`, excludes annotations that are not
reviewed or whose ground-truth label is `unknown`, and reports prediction
coverage separately from accuracy. A model prediction of `unknown` counts as
incorrect in overall accuracy and as an abstention for coverage; accuracy on
non-unknown predictions is also reported. Install `.[evaluation]` for
macro-F1, confusion matrix, and per-class metrics.

Observation descriptions and cause hypotheses are not automatically scored by
string equality. Their semantic correctness requires a separate human review
protocol. Model-reported confidence is not a calibrated probability.
