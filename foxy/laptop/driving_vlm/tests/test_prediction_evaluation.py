import os
import tempfile
import unittest

from driving_vlm.annotation import review_event
from driving_vlm.evaluate import evaluate_annotations
from driving_vlm.prediction import make_prediction
from driving_vlm.prediction_store import load_predictions, write_predictions


def reviewed_event(event_id, label):
    return review_event(
        {"event_id": event_id},
        failure_type=label,
        observation=[{
            "source": "human_visual",
            "description": "사람이 영상에서 확인한 관찰",
        }],
        evidence=[{
            "source": "fixed_camera",
            "description": "검토한 고정 카메라 프레임",
        }],
        explanation="사람이 영상과 센서를 확인해 검토함",
        reviewer="human",
    )


class PredictionStoreTests(unittest.TestCase):
    def test_jsonl_round_trip_and_append(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "predictions.jsonl")
            first = make_prediction("event_1", "model-a", "understeer")
            second = make_prediction("event_2", "model-a", "normal")
            self.assertEqual(write_predictions(path, [first]), 1)
            self.assertEqual(write_predictions(path, [second], append=True), 1)
            loaded = load_predictions(path)
            self.assertEqual(len(loaded), 2)
            self.assertEqual(loaded[0]["event_id"], "event_1")
            self.assertEqual(loaded[1]["failure_type"], "normal")

    def test_duplicate_event_model_pair_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "predictions.jsonl")
            prediction = make_prediction("event_1", "model-a", "normal")
            write_predictions(path, [prediction])
            with self.assertRaises(ValueError):
                write_predictions(path, [prediction], append=True)


class EvaluationTests(unittest.TestCase):
    def test_evaluation_joins_by_event_id_and_reports_unknown_coverage(self):
        annotations = [
            reviewed_event("event_1", "understeer"),
            reviewed_event("event_2", "normal"),
            {"event_id": "event_3", "review_status": "needs_review",
             "failure_type": "unknown"},
        ]
        predictions = [
            make_prediction("event_1", "model-a", "understeer"),
            make_prediction("event_2", "model-a", "unknown"),
            make_prediction("event_3", "model-a", "normal"),
        ]
        report = evaluate_annotations(annotations, predictions, model="model-a")
        self.assertEqual(report["matched_event_count"], 2)
        self.assertEqual(report["prediction_coverage"], 0.5)
        self.assertEqual(report["accuracy_including_unknown"], 0.5)
        self.assertEqual(report["accuracy_when_model_predicts"], 1.0)

    def test_unreviewed_ground_truth_is_not_used(self):
        annotations = [{
            "event_id": "event_1",
            "review_status": "needs_review",
            "failure_type": "understeer",
        }]
        predictions = [make_prediction("event_1", "model-a", "understeer")]
        with self.assertRaisesRegex(ValueError, "No matching"):
            evaluate_annotations(annotations, predictions, model="model-a")


if __name__ == "__main__":
    unittest.main()
