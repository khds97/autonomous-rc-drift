"""Schema validation for model-generated driving event predictions.

Predictions are kept separate from human-reviewed ground-truth annotations.
A model confidence value is self-reported and must not be treated as a
calibrated probability.
"""

from copy import deepcopy

from .annotation import CONFIDENCE_LEVELS
from .schema import FAILURE_TYPES

PREDICTION_SOURCES = (
    "fixed_camera", "rotating_camera", "imu", "vehicle_sensors",
    "control", "multimodal", "unknown",
)
CAUSE_STATUSES = ("unconfirmed", "supported", "rejected")


def validate_prediction(prediction):
    """Return validation errors for a model prediction without changing it."""
    errors = []
    if not isinstance(prediction, dict):
        return ["prediction must be a JSON object"]

    for field in ("event_id", "model"):
        if not str(prediction.get(field, "")).strip():
            errors.append("{} is required".format(field))

    failure_type = prediction.get("failure_type", "unknown")
    if failure_type not in FAILURE_TYPES:
        errors.append("failure_type must be one of {}".format(FAILURE_TYPES))

    observations = prediction.get("observations", [])
    if not isinstance(observations, list):
        errors.append("observations must be a list")
    else:
        for index, item in enumerate(observations):
            if not isinstance(item, dict):
                errors.append("observations[{}] must be an object".format(index))
                continue
            if item.get("source") not in PREDICTION_SOURCES:
                errors.append(
                    "observations[{}].source must be one of {}".format(
                        index, PREDICTION_SOURCES)
                )
            if not str(item.get("description", "")).strip():
                errors.append(
                    "observations[{}].description is required".format(index))

    causes = prediction.get("cause_hypotheses", [])
    if not isinstance(causes, list):
        errors.append("cause_hypotheses must be a list")
    else:
        for index, item in enumerate(causes):
            if not isinstance(item, dict):
                errors.append("cause_hypotheses[{}] must be an object".format(index))
                continue
            if not str(item.get("cause", "")).strip():
                errors.append("cause_hypotheses[{}].cause is required".format(index))
            if item.get("status", "unconfirmed") not in CAUSE_STATUSES:
                errors.append(
                    "cause_hypotheses[{}].status must be one of {}".format(
                        index, CAUSE_STATUSES)
                )

    confidence = prediction.get("confidence")
    if confidence is not None and confidence not in CONFIDENCE_LEVELS:
        errors.append("confidence must be one of {}".format(CONFIDENCE_LEVELS))

    raw_output = prediction.get("raw_output")
    if raw_output is not None and not isinstance(raw_output, str):
        errors.append("raw_output must be a string when provided")

    return errors


def make_prediction(event_id, model, failure_type="unknown", observations=None,
                    cause_hypotheses=None, explanation="", confidence=None,
                    raw_output=None, model_version=None, prompt_version=None):
    """Build and validate a model prediction record.

    Cause hypotheses default to unconfirmed: a model cannot establish a
    physical cause merely by generating a plausible explanation.
    """
    prediction = {
        "event_id": event_id,
        "model": model,
        "failure_type": failure_type,
        "observations": deepcopy(observations or []),
        "cause_hypotheses": deepcopy(cause_hypotheses or []),
        "explanation": explanation,
    }
    if confidence is not None:
        prediction["confidence"] = confidence
    if raw_output is not None:
        prediction["raw_output"] = raw_output
    if model_version is not None:
        prediction["model_version"] = model_version
    if prompt_version is not None:
        prediction["prompt_version"] = prompt_version

    for item in prediction["cause_hypotheses"]:
        if isinstance(item, dict):
            item.setdefault("status", "unconfirmed")

    errors = validate_prediction(prediction)
    if errors:
        raise ValueError("Invalid model prediction: " + "; ".join(errors))
    return prediction
