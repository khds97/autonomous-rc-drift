"""Generate unlabeled, human-reviewable event windows from aligned samples.

This tool deliberately does not classify failures. It creates overlapping temporal
windows so an annotator can inspect the video and sensor evidence and assign labels.
"""

import argparse
import json
import os

from .schema import read_samples


def make_events(rows, window_seconds=2.0, stride_seconds=1.0):
    if window_seconds <= 0 or stride_seconds <= 0:
        raise ValueError("window and stride must be positive")
    if not rows:
        return []
    times = [int(row["anchor_receive_ns"]) for row in rows]
    start_ns = times[0]
    end_ns = times[-1]
    window_ns = int(window_seconds * 1e9)
    stride_ns = int(stride_seconds * 1e9)
    events = []
    cursor = start_ns
    event_number = 0
    left = 0
    while cursor + window_ns <= end_ns:
        right_time = cursor + window_ns
        while left < len(times) and times[left] < cursor:
            left += 1
        right = left
        while right + 1 < len(times) and times[right + 1] <= right_time:
            right += 1
        if right > left:
            events.append({
                "event_id": "event_{:06d}".format(event_number),
                "session_id": os.path.basename(os.path.dirname(os.path.dirname(
                    os.path.abspath(rows[0].get("_session_dir", "."))))),
                "start_sample_index": int(rows[left]["sample_index"]),
                "end_sample_index": int(rows[right]["sample_index"]),
                "start_receive_ns": times[left],
                "end_receive_ns": times[right],
                "review_status": "needs_review",
                "failure_type": "unknown",
                "evidence": [],
                "explanation": "",
            })
            event_number += 1
        cursor += stride_ns
    return events


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--window-seconds", type=float, default=2.0)
    parser.add_argument("--stride-seconds", type=float, default=1.0)
    args = parser.parse_args()
    _paths, rows = read_samples(args.session_dir)
    events = make_events(rows, args.window_seconds, args.stride_seconds)
    session_id = os.path.basename(os.path.abspath(args.session_dir))
    for event in events:
        event["session_id"] = session_id
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as stream:
        for event in events:
            stream.write(json.dumps(event) + "\n")
    print("Wrote {} unlabeled review windows to {}".format(len(events), args.output))


if __name__ == "__main__":
    main()
