"""Evaluate model predictions against reviewed human ground truth."""

import argparse
import json

from .annotation import validate_annotation
from .prediction import validate_prediction
from .prediction_store import load_predictions


def evaluate(records):
    """Evaluate flat records containing ground_truth and prediction labels."""
    if not records:
        raise ValueError("No evaluation records supplied")
    labels = [record["ground_truth"] for record in records]
    predictions = [record["prediction"] for record in records]
    correct = sum(left == right for left, right in zip(labels, predictions))
    report = {
        "sample_count": len(records),
        "accuracy": correct / len(records),
        "correct_count": correct,
    }
    try:
        from sklearn.metrics import classification_report, confusion_matrix, f1_score
        class_order = sorted(set(labels) | set(predictions))
        report.update({
            "macro_f1": float(f1_score(
                labels, predictions, labels=class_order,
                average="macro", zero_division=0)),
            "classification_report": classification_report(
                labels, predictions, labels=class_order,
                output_dict=True, zero_division=0),
            "confusion_matrix": confusion_matrix(
                labels, predictions, labels=class_order).tolist(),
            "class_order": class_order,
        })
    except ImportError:
        report["note"] = (
            "Install scikit-learn for macro-F1, confusion matrix, and per-class metrics."
        )
    return report


def evaluate_annotations(annotations, predictions, model=None):
    """Join reviewed human labels to model outputs by event_id and evaluate.

    Unreviewed/unknown ground truth is excluded. Model 'unknown' predictions
    count as incorrect in overall accuracy and reduce prediction coverage.
    """
    ground_truth_by_id = {}
    for annotation in annotations:
        errors = validate_annotation(annotation)
        if errors:
            raise ValueError(
                "Invalid annotation {}: {}".format(
                    annotation.get("event_id", "<missing>"), "; ".join(errors))
            )
        if annotation.get("review_status") != "reviewed":
            continue
        if annotation.get("failure_type") == "unknown":
            continue
        event_id = annotation["event_id"]
        if event_id in ground_truth_by_id:
            raise ValueError("Duplicate ground-truth event_id: {}".format(event_id))
        ground_truth_by_id[event_id] = annotation["failure_type"]

    selected_predictions = {}
    for prediction in predictions:
        errors = validate_prediction(prediction)
        if errors:
            raise ValueError(
                "Invalid prediction {}: {}".format(
                    prediction.get("event_id", "<missing>"), "; ".join(errors))
            )
        if model is not None and prediction["model"] != model:
            continue
        event_id = prediction["event_id"]
        if event_id in selected_predictions:
            raise ValueError(
                "Multiple predictions for event {} and selected model".format(event_id)
            )
        selected_predictions[event_id] = prediction["failure_type"]

    records = [
        {"event_id": event_id, "ground_truth": label,
         "prediction": selected_predictions[event_id]}
        for event_id, label in ground_truth_by_id.items()
        if event_id in selected_predictions
    ]
    if not records:
        raise ValueError("No matching reviewed annotations and predictions")

    known_predictions = [
        record for record in records if record["prediction"] != "unknown"
    ]
    correct = sum(
        record["ground_truth"] == record["prediction"] for record in records
    )
    covered_correct = sum(
        record["ground_truth"] == record["prediction"] for record in known_predictions
    )
    report = {
        "model": model or "all (one prediction per event required)",
        "reviewed_ground_truth_count": len(ground_truth_by_id),
        "matched_event_count": len(records),
        "unmatched_ground_truth_count": len(ground_truth_by_id) - len(records),
        "prediction_coverage": len(known_predictions) / len(records),
        "accuracy_including_unknown": correct / len(records),
        "known_prediction_count": len(known_predictions),
    }
    if known_predictions:
        report["accuracy_when_model_predicts"] = (
            covered_correct / len(known_predictions)
        )
        report["classification"] = evaluate(known_predictions)
    else:
        report["accuracy_when_model_predicts"] = None
        report["classification"] = None
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--annotations", required=True,
                        help="Human-reviewed annotations JSONL")
    parser.add_argument("--predictions", required=True,
                        help="Model predictions JSONL")
    parser.add_argument("--model", default=None,
                        help="Optional exact model name to evaluate")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    with open(args.annotations, "r", encoding="utf-8") as stream:
        annotations = [json.loads(line) for line in stream if line.strip()]
    predictions = load_predictions(args.predictions)
    report = evaluate_annotations(annotations, predictions, model=args.model)

    parent = __import__("os").path.dirname(__import__("os").path.abspath(args.output))
    __import__("os").makedirs(parent, exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2)
        stream.write("\\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
