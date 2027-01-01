import unittest

from driving_vlm.annotation import review_event, validate_annotation


class AnnotationTests(unittest.TestCase):
    def test_reviewed_annotation_requires_evidence_and_observation(self):
        event = {
            "event_id": "event_000001",
            "review_status": "needs_review",
            "failure_type": "unknown",
        }
        errors = validate_annotation(event)
        self.assertTrue(any("observation" in error for error in errors))

    def test_review_event_keeps_cause_hypothesis_unconfirmed(self):
        event = {"event_id": "event_000002", "review_status": "needs_review"}
        reviewed = review_event(
            event,
            failure_type="spin",
            observation=[{
                "source": "fixed_camera",
                "time_offset_ms": 800,
                "description": "차체 방향이 급격히 변하는 모습이 관찰됨",
            }],
            evidence=["fixed_camera frame at +800 ms"],
            cause_hypotheses=[{
                "cause": "excessive_steering",
                "status": "unconfirmed",
            }],
            explanation="차체 회전이 커진 뒤 스핀으로 이어짐",
            confidence="medium",
            reviewer="human",
        )
        self.assertEqual(reviewed["review_status"], "reviewed")
        self.assertEqual(
            reviewed["cause_hypotheses"][0]["status"], "unconfirmed")
        self.assertEqual(event["review_status"], "needs_review")

    def test_unknown_cannot_be_marked_reviewed(self):
        event = {
            "event_id": "event_000003",
            "review_status": "reviewed",
            "failure_type": "unknown",
            "observation": [{"source": "imu", "description": "gyro_z changed"}],
            "evidence": ["imu gyro_z"],
            "explanation": "Insufficient evidence",
        }
        errors = validate_annotation(event)
        self.assertTrue(any("known failure_type" in error for error in errors))


if __name__ == "__main__":
    unittest.main()
