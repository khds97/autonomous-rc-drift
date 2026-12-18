# dagger_learning

This package coordinates DAgger data collection, builds aligned samples, trains a
two-camera multimodal policy, evaluates it on held-out data, and runs inference
from either a recorded sample or the unified C++ sensor input node.

## 1. Unified live input and recording

One C++ node subscribes to the four raw sensor topics exactly once. It can
write the asynchronous sensor recording, prepare synchronized policy inputs,
or do both. The Python process is limited to PyTorch inference. Select the
mode through one launch file:

```bash
# Record sensor + STM32 expert data, then build the dataset on shutdown.
ros2 launch dagger_learning dagger.launch.py mode:=record \
  output_dir:=~/ros2_ws/dagger_data serial_port:=/dev/ACMSTM32

# Live policy inference only (requires a trained checkpoint).
ros2 launch dagger_learning dagger.launch.py mode:=infer \
  checkpoint:=~/ros2_ws/dagger_data/models/drift_policy/best_policy.pt

# Record + live inference from the same C++ sensor subscriptions.
ros2 launch dagger_learning dagger.launch.py mode:=both \
  checkpoint:=~/ros2_ws/dagger_data/models/drift_policy/best_policy.pt

# Driving is fail-closed: provide all four measured/calibrated DAC bounds.
# Do not copy guessed voltage limits; see section 5b before enabling drive.
ros2 launch dagger_learning dagger.launch.py mode:=both drive:=true \
  checkpoint:=~/ros2_ws/dagger_data/models/drift_policy/best_policy.pt \
  steer_min_v:=<calibrated_min> steer_max_v:=<calibrated_max> \
  throttle_min_v:=<calibrated_min> throttle_max_v:=<calibrated_max>
```

For `record` and `both`, the launch starts `session_manager.py`, which
coordinates the C++ sensor writer and STM32 expert recorder with a shared
START marker. Ctrl+C stops both recorders, drains the asynchronous queues,
and builds the dataset. For `infer`, the launch starts the same C++ sensor
node without a writer or session manager. In `both`, the C++ node performs
recording and policy-input preparation from the same callbacks; it does not
subscribe to the raw topics twice.

The launch stops with an error message if `mode` is not `record`, `infer` or
`both`, if `checkpoint` is missing for `infer` and `both`, if `drive` is not
`true` or `false`, or if `drive:=true` is combined with `mode:=record`. The session manager
is given up to 300 s to shut down, because it has to drain the recorders and
build the dataset after Ctrl+C.

### Start synchronization

Recording starts only when both recorders are ready. The C++ node writes
`sensor_data/READY` once every sensor topic has delivered a message, and the
STM32 recorder writes its own `READY` after the first valid line. Then
`session_manager.py` writes a shared `START` file, stores `recording_start_ns`
in `metadata.yaml`, and each recorder discards anything older. If a recorder
does not become ready within `ready_timeout` (default 30 s), the session fails
and the message names the recorder that did not report. After a session,
`stats.yaml` lists `max_gap_ms` per stream; a large value means messages were
lost between the Raspberry Pi and the laptop.

Start the Raspberry Pi sensor publishers before launching. Power the STM32
board for `record` and `both`. The `checkpoint` argument is required for
`infer` and `both`. By default (`drive:=false`) predictions are published for
observation only and nothing is written to the STM32. `drive:=true` turns on
the guarded command bridge described in section 5b.

## 2. Dataset generation and alignment

The builder uses laptop-side `receive_ns` as the common alignment clock and
uses each fixed-camera frame as one candidate sample. It independently selects
the nearest rotating-camera, IMU, vehicle-sensor, and STM32 expert record.
Records outside the configured tolerance are not used; raw files are retained.

Default nearest-record tolerances:

| Stream | Tolerance |
| --- | ---: |
| Rotating camera | 50 ms |
| IMU | 10 ms |
| Vehicle sensors | 20 ms |
| STM32 expert control | 15 ms |

The session manager runs the builder automatically. To rebuild a dataset:

```bash
ros2 run dagger_learning dataset_builder.py --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

## 3. Create train / validation / test splits

Use one or more completed session directories. With three or more sessions,
whole sessions are assigned to separate splits. With one or two sessions,
chronological splits use an embargo gap to reduce adjacent-frame leakage.
Only stable operator-driven samples are included as expert labels. New datasets
use `expert_label_valid == 1`; legacy datasets fall back to `mode_flag == 0`.

```bash
ros2 run dagger_learning dataset_split.py \
  --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

Repeat `--session-dir` for additional sessions. The default manifest is
written to the first session's `dataset/split.json`. For a single session,
the default embargo is 30 samples on each side of both split boundaries.

## 4. Train the policy

```bash
ros2 run dagger_learning train_policy.py \
  --split-manifest ~/dagger_data/session_YYYYMMDD_HHMMSS/dataset/split.json \
  --output-dir ~/dagger_data/models/drift_policy
```

Optional settings include `--epochs`, `--batch-size`, `--learning-rate`,
`--patience`, `--seed`, and `--exclude-tire-pwm`. The default model uses
both grayscale cameras, six IMU values, and seven vehicle values (including
gyro-corrected `tire_pwm`). Use `--exclude-tire-pwm` to ablate that direct
vehicle input; it does not remove steering information visible in the
steering-linked rotating camera.

Training writes `best_policy.pt`, `normalization.json`, and
`training_history.json` in the session/iteration output directory. After a
successful training run, it also atomically updates the stable deployment
checkpoint at `~/ros2_ws/dagger_data/models/best_policy.pt` (override this with
`--publish-checkpoint`; pass an empty value to disable publication). The stable
copy is replaced only after training and evaluation complete, so inference
never reads a partially copied checkpoint. The model predicts
`[steer_voltage, throttle_voltage]` in volts.

A checkpoint stores the model architecture version. A checkpoint trained with
an older layout is rejected with a message asking for a new training run.

PyTorch is not installed by the ROS dependencies; install it with pip on the
laptop. The image encoder keeps a coarse 3x4 spatial grid of its last feature
map, so the model can tell where things are in the frame.

### Check `tire_pwm` before choosing the input

`tire_pwm` is the gyro-corrected steering PWM and moves with the operator's
steering, so it can leak the label. `tire_pwm_ablation.py` measures this on
operator rows of a built session (lag correlation and a blocked
cross-validation with and without the column):

```bash
ros2 run dagger_learning tire_pwm_ablation.py \
  --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

It needs at least 300 stable expert-labeled operator rows and is only meaningful
on a session where the car actually moved. Then compare two full trainings, with and without
`--exclude-tire-pwm`, on the same split.

## 5. HG-DAgger human takeover, dataset aggregation and retraining

The STM32 reports the selected control source in `mode_flag` and records
voltage values from that selected path. The meaning of the recorded values
therefore depends on the mode:

| `mode_flag` | Selected control source | Values reported by STM32 | Dataset meaning |
| --- | --- | --- | --- |
| `0` | RC transmitter | Operator stick ADC values | Human actions; eligible for expert labels when the sample passes the stable-mode checks |
| `1` | Laptop | Laptop policy commands read back from the DAC path | Policy actions; never human expert labels |

This is the expected behavior of the current switched hardware, not a firmware
fault. The firmware does not need to report stick ADC values while laptop mode
is active: the operator's stick is not the selected control path then. The
expert recorder stores the reported mode and voltage values with every 100 Hz
control sample, and the dataset builder uses the mode transitions to decide
whether a camera sample has a valid human label.

The dataset builder marks a camera sample as `expert_label_valid=1` only when
the expert telemetry immediately before and after that camera timestamp is
operator mode. Samples around a control-source transition are excluded from
training to avoid assigning an action from the wrong controller. It also
assigns an `intervention_id` to each operator interval entered from laptop
mode. The initial operator demonstration has ID 0; human takeover episodes
have IDs greater than 0. `punishment_flag` remains the short STM32 takeover
pulse and is not used as the episode boundary.

The external physical selector routes either the transmitter ADC signals or
the laptop DAC signals to the vehicle control input. Move that selector together
with the STM32 PA1 mode switch: operator/ADC is `mode_flag=0`, and laptop/DAC is
`mode_flag=1`. PA1 is the only STM32 mode input. The firmware's laptop-command
watchdog still forces both DAC outputs to neutral when no valid recent command
is available.
Keep the original BC demonstration session and pass it together with every
completed takeover session when retraining. The script aggregates samples by
reference; it does not duplicate the image data.

Collecting takeover data from the policy's own mistakes needs the policy to
drive the car. That path is the command bridge in section 5b. Without
`drive:=true` nothing is sent to the STM32, and a `mode:=both` session records
only what the operator and the physical switch do.

```bash
# Round of HG-DAgger collection: the policy drives while the STM32 is in laptop
# mode, the operator takes the car back with the physical switch.
# throttle_max_v:=1.95 is only an example of a narrow window; choose your own.
ros2 launch dagger_learning dagger.launch.py mode:=both drive:=true \
  checkpoint:=~/dagger_data/models/drift_policy/best_policy.pt \
  output_dir:=~/dagger_data serial_port:=/dev/ACMSTM32 throttle_max_v:=1.95

# Stop with Ctrl+C. The session manager builds dataset/samples.csv automatically.
# mode:=record keeps recording operator-only sessions; it never drives.

# Aggregate the original BC demonstration and all completed HG-DAgger sessions,
# then retrain a fresh policy from scratch.
ros2 run dagger_learning dagger_iteration.py \
  --seed-session ~/dagger_data/session_BC_SEED \
  --session-dir ~/dagger_data/session_HG_ROUND_001 \
  --session-dir ~/dagger_data/session_HG_ROUND_002 \
  --session-dir ~/dagger_data/session_HG_ROUND_003 \
  --output-dir ~/dagger_data/iterations/iteration_001 \
  --final-retrain
```

The output contains `split.json`, `model/best_policy.pt`,
`model/training_history.json`, `model/test_metrics.json`, and
`iteration.json`. With `--final-retrain`, the final all-data checkpoint
`model_final/best_policy.pt` is also published to the stable deployment path
`~/ros2_ws/dagger_data/models/best_policy.pt` after the final fit succeeds. The original BC session is explicitly selected with
`--seed-session` and split chronologically into train/validation/test with an
embargo gap. Later sessions with no valid expert labels are skipped with a
warning; they do not fail the iteration. Their session metadata is marked
`completed_no_labels`, not failed.

Takeover samples are grouped by the complete `(session, intervention_id)`
episode. Episodes, never individual frames, are assigned disjointly to
train/validation/test. This avoids leakage between adjacent frames from one
takeover.

* The split of an episode depends only on `--seed`, the session folder name and
  the episode id. Assignments are never rebalanced when later rounds add data,
  so an old episode cannot migrate between train/validation/test and contaminate
  longitudinal evaluation.
* Hash buckets are not guaranteed to all contain an episode, even with three or
  more takeovers. If any bucket is empty, the command prints a warning, records
  the missing bucket names, and sets `takeover_holdout: false`. It does not
  move old episodes to manufacture a holdout; checkpoint selection falls back
  to the seed demonstration validation until all three buckets are populated.
* Training samples of the same session that lie within `--gap` samples of a
  held-out episode are dropped (`embargo_dropped_train_samples`).
The seed's demonstration validation loss and the takeover validation loss are
recorded separately. When takeover validation episodes exist, early stopping
selects the checkpoint using `intervention_val_loss`. An epoch is eligible only
if its demonstration validation loss is at most `--demo-regression-tolerance`
(default 1.5) times the best demonstration loss seen so far, so fitting the
takeovers cannot silently erase the original demonstrations
(`eligible` in `training_history.json`). After training, the selected checkpoint is
evaluated once on the held-out test episodes and both demonstration and
intervention test losses are written to `test_metrics.json`.

`iteration.json` also records takeover count, labeled sample count and
estimated duration per source session. Duration is derived from the maximum
camera-sample elapsed time in each takeover episode. Older sessions without
`expert_label_valid` remain supported through the legacy `mode_flag == 0`
filter.

By default, takeover and original demonstration samples have equal loss
weight. Set `--intervention-weight 1.5 --intervention-weight-seconds 3` to
give only the first three seconds after each takeover 1.5 times the training
loss weight; later manual driving in the same episode receives normal weight.
Validation and test metrics remain unweighted. Each iteration
re-trains from scratch on the full aggregated dataset to avoid forgetting the
original BC demonstrations; always include the original BC session in the
command.

With few takeover episodes the held-out train/validation/test episodes are most
of the takeover data. `--final-retrain` therefore fits a second model on all
splits for exactly the best epoch count of the selection run and writes it to
`model_final/best_policy.pt` (`final_checkpoint` in `iteration.json`). It has no
held-out metrics of its own; the numbers of the selection run in `model/` are
the ones to read, and `model_final` is the one to deploy.

This implements the human-operated gating and aggregation/retraining loop.
Automatic uncertainty-based takeover alerts are not included; the human still
decides when to switch control.

### 5b. Policy command bridge (`drive:=true`)

`rc_interface` owns the STM32 serial port, so it also forwards the policy action
`/dagger/policy_action` to the board. It is off unless `drive:=true` is given.
The board still decides who drives: laptop commands are applied only while the
PA1 switch reports laptop mode (the external physical selector must be on the
matching DAC path), and the firmware falls back to neutral after 200 ms without
a command. The bridge adds these
rules on the laptop (all in `rc_interface/src/policy_command.py`):

| Situation | What is sent |
| --- | --- |
| STM32 reports operator mode | reject policy actions, discard cached action, send nothing |
| No STM32 telemetry for 0.5 s, or none yet | neutral (nothing before the first line) |
| Laptop mode, no action yet or newest action older than 0.15 s | neutral |
| Laptop mode, fresh action | the action, clamped to the configured window |
| Malformed action (not two finite numbers) | rejected, never sent |
| Node stops | neutral |
| Serial write fails | node shuts down; the firmware times out to neutral |

The newest fresh action is repeated at 50 Hz so the firmware watchdog stays
fed. During operator mode the bridge rejects incoming policy actions and clears
its cached action. When laptop mode returns, it sends neutral until it receives
a policy frame generated after the mode transition; any configured rate limit
restarts from neutral. If no fresh action arrives, the bridge continues sending
neutral; the STM32's existing 200 ms watchdog remains the independent firmware
fallback when serial commands stop.

Driving is refused unless all four bounds are explicitly supplied:
`steer_min_v`, `steer_max_v`, `throttle_min_v`, and `throttle_max_v`.
They must be measured/calibrated for the actual transmitter/vehicle and satisfy
`0 <= min < max <= 3.3 V`. The defaults are invalid sentinels, not a usable
full-range configuration. Do not infer limits from the nominal neutral values
or copy example values from another vehicle. Optional
`max_steer_step_v` and `max_throttle_step_v` limit voltage change per 50 Hz
command (0 = disabled); choose them only after measuring the vehicle response.
Sessions started with `drive:=true` have `policy_output: true` in
`metadata.yaml`.

Each policy action carries the original fixed-camera header through inference.
The bridge rejects an action when its source frame is more than
`max_input_age_s` old (default 0.2 s), and independently rejects an action
that has been sitting in the bridge longer than `max_action_age_s` (default
0.15 s). This uses the camera/laptop system clocks, so Raspberry Pi and laptop
clock synchronization must be active. The source-age limit is configurable with the `max_input_age_s` launch
argument; actual camera-to-command latency distribution still needs to be
measured on the laptop. The bridge has been tested only with
stand-in ROS and serial layers; it has not moved the car and has not been built
with ROS.

Run the hardware-independent labeling test:

```bash
ros2 run dagger_learning hg_dagger_smoke_test.py
```

## 6. Evaluate on the held-out test split

```bash
ros2 run dagger_learning evaluate_policy.py \
  --split-manifest ~/dagger_data/session_YYYYMMDD_HHMMSS/dataset/split.json \
  --checkpoint ~/dagger_data/models/drift_policy/best_policy.pt \
  --output-dir ~/dagger_data/models/drift_policy/test
```

This writes `test_metrics.json` and `test_predictions.csv`. The test split
is not used for training or normalization. For HG-DAgger manifests the metrics
are also reported per label group (`groups.demonstration`, `groups.intervention`),
and `test_predictions.csv` has a `label_group` column.

Each output also reports a baseline that always predicts the training mean
(`baseline_rmse`, `baseline_mae`) and `rmse_ratio_to_baseline`. A ratio near
or above 1.0 means the model is no better than the baseline. This matters
because most recorded rows can be the neutral stick position.

## 7. Test a real checkpoint on one recorded sample

```bash
ros2 run dagger_learning policy_checkpoint_smoke_test.py \
  --checkpoint ~/dagger_data/models/drift_policy/best_policy.pt \
  --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS \
  --index 0
```

This verifies checkpoint loading, image decoding, normalization, and one
complete prediction using a real recorded sample. The test fails (status
`FAIL`, exit code 1) if the prediction is outside the DAC range of 0-3.3 V.
`within_training_range` is informational.

## 8. Live policy input and inference

The unified `dagger_data_collection_node` is the only process that subscribes
to the raw camera, IMU, and vehicle topics. When inference is enabled, it
synchronizes around each fixed-camera frame using laptop receive-time,
queues matched frames for a dedicated C++ worker thread to decode both
grayscale JPEG images and resize them to 160x120, then publishes `driftmodel_msg/msg/PolicyInput` on `/dagger/policy_input`.
The Python `policy_inference_node.py` subscribes only to that compact message
and publishes predictions.

The same C++ callbacks enqueue raw sensor records to the asynchronous writer
when recording is enabled. This is the key difference from the former
two-process design: `mode:=both` does not create a second set of DDS
subscriptions to the raw sensor topics.

| Topic | Type | Data |
| --- | --- | --- |
| `/dagger/policy_input` | `driftmodel_msg/msg/PolicyInput` | 160x120 grayscale images + IMU(6) + vehicle(7) |
| `/dagger/policy_action` | `driftmodel_msg/msg/PolicyAction` | source camera header + steering/throttle voltage |
| `/dagger/policy_status` | `std_msgs/String` | `ok`, `ok_outside_training_range`, `out_of_range: ...` or an inference error |

Synchronization tolerances are rotating camera 50 ms, IMU 10 ms, and vehicle
sensors 20 ms. A fixed-camera frame is released as soon as the nearest sample
of every stream is known, which is the same choice `dataset_builder.py` makes
offline. The nearest sample is known once a sample at or after the frame has
arrived, or once the stream's tolerance has passed. The wait is therefore
bounded by the next sample of each stream (about one camera period at most)
and never exceeds 50 ms. Frames without all required inputs or with invalid
JPEG data are dropped. These receive-time tolerances are not a claim of sensor-header-time
synchronization; end-to-end timing and sustained output rate still require
measurement on the laptop.

A prediction outside the DAC range (0-3.3 V) cannot be output. In that case the
node reports `out_of_range` on the status topic and does not publish the
action. `ok_outside_training_range` means the value is more than 10% beyond
the label range seen in training, so the model is extrapolating.

**Safety boundary:** this node only publishes predictions. It does not open
the STM32 serial port, transmit commands, switch control modes, or actuate the
car. Predictions reach the car only through the separate, opt-in command bridge
(section 5b, `drive:=true`). Keep that off until offline metrics, live input
synchronization, output range and the manual override have been checked.

## 9. Development smoke tests

```bash
ros2 run dagger_learning dataset_split_smoke_test.py
ros2 run dagger_learning hg_dagger_smoke_test.py
ros2 run rc_interface policy_command_smoke_test.py
ros2 run dagger_learning model_smoke_test.py
ros2 run dagger_learning torch_dataset_smoke_test.py --session-dir ~/dagger_data/session_YYYYMMDD_HHMMSS
```

These tests do not require a live car. The checkpoint test additionally
requires a real trained checkpoint and a built session.

## Data schema

Each training sample contains:

- Fixed grayscale JPEG and steering-linked rotating grayscale JPEG.
- IMU: `[accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z]`.
- Vehicle: `[rpm, tire_pwm, fl_speed, fr_speed, rl_speed, rr_speed, current]`.
- Expert target: `[steer_voltage, throttle_voltage]`.

Images remain in the original `sensor_data/*/data.bin` files. The aligned
`dataset/samples.csv` table stores byte offsets and lengths, so image payloads
are not duplicated. Original sensor and expert recordings are retained.
