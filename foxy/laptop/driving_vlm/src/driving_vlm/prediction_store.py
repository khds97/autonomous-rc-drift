"""JSONL persistence helpers for model predictions."""
import json
import os

from .prediction import validate_prediction


def load_predictions(path):
    """Load and validate predictions from a JSONL file."""
    records = []
    seen = set()
    with open(path, "r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, start=1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(
                    "Invalid JSON on line {}: {}".format(line_number, exc)
                )
            errors = validate_prediction(record)
            if errors:
                raise ValueError(
                    "Invalid prediction on line {}: {}".format(
                        line_number, "; ".join(errors))
                )
            key = (record["event_id"], record["model"])
            if key in seen:
                raise ValueError(
                    "Duplicate event/model prediction on line {}: {}".format(
                        line_number, key)
                )
            seen.add(key)
            records.append(record)
    return records


def write_predictions(path, predictions, append=False):
    """Validate and write predictions; duplicate event/model pairs are rejected."""
    predictions = list(predictions)
    existing = load_predictions(path) if append and os.path.exists(path) else []
    combined = existing + predictions
    seen = set()
    for index, record in enumerate(combined):
        errors = validate_prediction(record)
        if errors:
            raise ValueError(
                "Invalid prediction at index {}: {}".format(
                    index, "; ".join(errors))
            )
        key = (record["event_id"], record["model"])
        if key in seen:
            raise ValueError("Duplicate event/model prediction: {}".format(key))
        seen.add(key)

    parent = os.path.dirname(os.path.abspath(path))
    os.makedirs(parent, exist_ok=True)
    mode = "a" if append else "w"
    with open(path, mode, encoding="utf-8") as stream:
        for record in predictions:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
    return len(predictions)
