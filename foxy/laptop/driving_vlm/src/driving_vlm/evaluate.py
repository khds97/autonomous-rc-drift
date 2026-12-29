"""Evaluate failure-type predictions against reviewed human labels."""

import argparse
import json


def evaluate(records):
    labels = [record["ground_truth"] for record in records]
    predictions = [record["prediction"] for record in records]
    if not records:
        raise ValueError("No evaluation records supplied")
    try:
        from sklearn.metrics import accuracy_score, classification_report, confusion_matrix, f1_score
        return {
            "sample_count": len(records),
            "accuracy": float(accuracy_score(labels, predictions)),
            "macro_f1": float(f1_score(labels, predictions, average="macro", zero_division=0)),
            "classification_report": classification_report(
                labels, predictions, output_dict=True, zero_division=0),
            "confusion_matrix": confusion_matrix(labels, predictions, labels=sorted(set(labels))).tolist(),
            "class_order": sorted(set(labels)),
        }
    except ImportError:
        correct = sum(left == right for left, right in zip(labels, predictions))
        return {"sample_count": len(records), "accuracy": correct / len(records),
                "note": "Install scikit-learn for macro-F1 and per-class metrics."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--predictions", required=True,
                        help="JSONL records with ground_truth and prediction fields")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    with open(args.predictions, "r") as stream:
        records = [json.loads(line) for line in stream if line.strip()]
    report = evaluate(records)
    with open(args.output, "w") as stream:
        json.dump(report, stream, indent=2)
        stream.write("\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
