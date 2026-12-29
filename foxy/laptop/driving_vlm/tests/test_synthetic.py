import importlib.util
import os
import tempfile
import unittest

from driving_vlm.synthetic import run_pipeline


@unittest.skipUnless(importlib.util.find_spec("PIL"), "Pillow image dependency is not installed")
class SyntheticPipelineTests(unittest.TestCase):
    def test_full_synthetic_pipeline_creates_session_level_splits(self):
        with tempfile.TemporaryDirectory() as root:
            report = run_pipeline(
                os.path.join(root, "synthetic_demo"),
                sessions=3,
                sample_count=65,
                sample_rate_hz=30,
            )
            self.assertTrue(report["synthetic_only"])
            self.assertEqual(report["session_count"], 3)
            self.assertEqual(report["vqa_record_count"], 3)
            self.assertEqual(sum(report["split_record_counts"].values()), 3)
            self.assertTrue(os.path.isfile(report["outputs"]["manifest"]))
            self.assertTrue(os.path.isfile(report["outputs"]["splits"]))
            for name in ("train", "validation", "test"):
                self.assertTrue(os.path.isfile(os.path.join(
                    report["outputs"]["split_jsonl_dir"], name + ".jsonl")))


if __name__ == "__main__":
    unittest.main()
