import os
import tempfile
import unittest

from driving_vlm.events import make_events
from driving_vlm.evaluate import evaluate


class CoreTests(unittest.TestCase):
    def test_event_windows_are_unlabeled(self):
        rows = []
        for index in range(6):
            rows.append({"sample_index": str(index), "anchor_receive_ns": str(index * 1_000_000_000)})
        events = make_events(rows, window_seconds=2.0, stride_seconds=1.0)
        self.assertTrue(events)
        self.assertEqual(events[0]["review_status"], "needs_review")
        self.assertEqual(events[0]["failure_type"], "unknown")
        self.assertEqual(events[0]["start_sample_index"], 0)
        self.assertEqual(events[0]["end_sample_index"], 2)

    def test_basic_evaluation(self):
        result = evaluate([
            {"ground_truth": "spin", "prediction": "spin"},
            {"ground_truth": "normal", "prediction": "spin"},
        ])
        self.assertEqual(result["sample_count"], 2)
        self.assertEqual(result["accuracy"], 0.5)


if __name__ == "__main__":
    unittest.main()
