import csv
import json
import os
import tempfile
import unittest

from driving_vlm.inventory import summarize
from driving_vlm.manifest import combine_manifests
from driving_vlm.schema import REQUIRED_SAMPLE_FIELDS, read_samples
from driving_vlm.split import make_split, write_jsonl_splits
from driving_vlm.sync import validate


class PipelineTests(unittest.TestCase):
    def make_session(self, root, session_name):
        session = os.path.join(root, session_name)
        os.makedirs(os.path.join(session, "dataset"))
        os.makedirs(os.path.join(session, "sensor_data", "fixed_camera"))
        os.makedirs(os.path.join(session, "sensor_data", "rotating_camera"))
        for camera in ("fixed", "rotating"):
            with open(os.path.join(session, "sensor_data", camera + "_camera", "data.bin"), "wb") as stream:
                stream.write(b"abc")
        extra = ("intervention_id",)
        fields = list(REQUIRED_SAMPLE_FIELDS) + list(extra)
        rows = []
        for index in range(3):
            row = {field: "0" for field in fields}
            row.update({
                "sample_index": str(index),
                "anchor_receive_ns": str(1_000_000_000 * (index + 1)),
                "fixed_offset": str(index),
                "fixed_length": "1",
                "rotating_offset": str(index),
                "rotating_length": "1",
                "expert_label_valid": "1",
                "mode_flag": "0",
                "intervention_id": "0",
            })
            rows.append(row)
        with open(os.path.join(session, "dataset", "samples.csv"), "w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        return session

    def test_inventory_and_sync_accept_valid_session(self):
        with tempfile.TemporaryDirectory() as root:
            session = self.make_session(root, "session_a")
            paths, rows = read_samples(session)
            report = summarize(rows, paths)
            self.assertEqual(report["sample_count"], 3)
            self.assertEqual(report["expert_label_valid_count"], 3)
            result = validate(paths, rows)
            self.assertEqual(result["status"], "passed")
            self.assertEqual(result["error_count"], 0)

    def test_sync_rejects_alignment_outside_tolerance(self):
        with tempfile.TemporaryDirectory() as root:
            session = self.make_session(root, "session_a")
            paths, rows = read_samples(session)
            rows[1]["imu_delta_ns"] = "11000000"
            result = validate(paths, rows)
            self.assertEqual(result["status"], "failed")
            self.assertGreater(result["over_tolerance_counts"]["imu"], 0)

    def test_session_manifest_and_split_materialization(self):
        with tempfile.TemporaryDirectory() as root:
            dataset_dirs = []
            for index in range(3):
                dataset_dir = os.path.join(root, "dataset_{}".format(index))
                os.makedirs(dataset_dir)
                session_id = "session_{}".format(index)
                records_path = os.path.join(dataset_dir, "vqa.jsonl")
                with open(records_path, "w") as stream:
                    stream.write(json.dumps({"session_id": session_id, "event_id": "event_0"}) + chr(10))
                manifest = {
                    "sessions": [session_id],
                    "datasets": [{
                        "session_id": session_id,
                        "records_file": records_path,
                        "record_count": 1,
                    }],
                }
                with open(os.path.join(dataset_dir, "manifest.json"), "w") as stream:
                    json.dump(manifest, stream)
                dataset_dirs.append(dataset_dir)
            combined_path = os.path.join(root, "manifest.json")
            combined = combine_manifests(dataset_dirs)
            with open(combined_path, "w") as stream:
                json.dump(combined, stream)
            split = make_split(combined_path, seed=7)
            counts = write_jsonl_splits(split, os.path.join(root, "splits"))
            self.assertEqual(sum(counts.values()), 3)
            self.assertTrue(all(counts[name] == 1 for name in ("train", "validation", "test")))


if __name__ == "__main__":
    unittest.main()
