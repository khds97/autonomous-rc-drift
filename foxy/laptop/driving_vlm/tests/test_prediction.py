import unittest

from driving_vlm.prediction import make_prediction, validate_prediction


class PredictionTests(unittest.TestCase):
    def test_prediction_is_separate_and_valid(self):
        prediction = make_prediction(
            event_id="event_000001",
            model="example-vlm",
            failure_type="understeer",
            observations=[{
                "source": "fixed_camera",
                "description": "차량이 코너 바깥쪽으로 밀려나는 것으로 보임",
            }],
            cause_hypotheses=[{
                "cause": "진입 속도가 높았을 가능성",
            }],
            confidence="medium",
            raw_output="model raw response",
        )
        self.assertEqual(prediction["failure_type"], "understeer")
        self.assertEqual(
            prediction["cause_hypotheses"][0]["status"], "unconfirmed")
        self.assertEqual(validate_prediction(prediction), [])
        self.assertNotIn("ground_truth", prediction)

    def test_missing_model_is_invalid(self):
        errors = validate_prediction({
            "event_id": "event_000002",
            "failure_type": "normal",
        })
        self.assertTrue(any("model is required" in error for error in errors))

    def test_invalid_observation_source_is_rejected(self):
        errors = validate_prediction({
            "event_id": "event_000003",
            "model": "example-vlm",
            "observations": [{
                "source": "human_visual",
                "description": "some observation",
            }],
        })
        self.assertTrue(any("observations[0].source" in error for error in errors))

    def test_unknown_is_allowed_when_model_is_uncertain(self):
        prediction = make_prediction(
            event_id="event_000004",
            model="example-vlm",
            failure_type="unknown",
            explanation="영상만으로 주행 상태를 판단하기 어려움",
        )
        self.assertEqual(prediction["failure_type"], "unknown")

    def test_invalid_cause_item_returns_validation_error(self):
        errors = validate_prediction({
            "event_id": "event_000005",
            "model": "example-vlm",
            "cause_hypotheses": ["not an object"],
        })
        self.assertTrue(any("must be an object" in error for error in errors))


if __name__ == "__main__":
    unittest.main()
