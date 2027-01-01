"""Local Streamlit interface for reviewing driving event annotations.

Run with:
    streamlit run -m driving_vlm.review_app
"""
import argparse
import json
import os
from pathlib import Path

import streamlit as st

from .annotation import review_event
from .build_dataset import read_payload
from .schema import read_samples


def _load_jsonl(path):
    with open(path, "r", encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def _write_jsonl(path, events):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as stream:
        for event in events:
            stream.write(json.dumps(event, ensure_ascii=False) + "\n")


def _decode_frame(payload):
    try:
        import cv2
        import numpy as np
        from PIL import Image
    except ImportError as exc:
        raise RuntimeError("Install review dependencies: pip install -e '.[review]'") from exc
    image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError("Could not decode camera JPEG")
    if image.ndim == 2:
        return Image.fromarray(image)
    if image.ndim == 3 and image.shape[2] == 3:
        return Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
    raise ValueError("Unsupported camera image shape: {}".format(image.shape))


def _parse_lines(value, source):
    """Parse one human-authored description per line into explicit evidence items."""
    return [
        {"source": source, "description": line.strip()}
        for line in value.splitlines() if line.strip()
    ]


def _event_rows(event, by_index):
    indices = event.get("sample_indices") or range(
        int(event["start_sample_index"]), int(event["end_sample_index"]) + 1
    )
    rows = [by_index[int(index)] for index in indices if int(index) in by_index]
    return sorted(rows, key=lambda row: int(row["anchor_receive_ns"]))


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--session-dir", default="")
    parser.add_argument("--events", default="")
    parser.add_argument("--output", default="reviewed_annotations.jsonl")
    args, _ = parser.parse_known_args()

    st.set_page_config(page_title="Driving VLM Annotation Review", layout="wide")
    st.title("Driving VLM · Annotation Review")
    st.caption("주행 이벤트를 확인하고 사람이 최종 라벨을 검토·저장합니다.")

    session_dir = st.text_input("세션 디렉터리", value=args.session_dir)
    events_path = st.text_input("이벤트 JSONL", value=args.events)
    output_path = st.text_input("검토 결과 저장 경로", value=args.output)
    if not session_dir or not events_path:
        st.info("세션 디렉터리와 events.jsonl 경로를 입력하세요.")
        st.stop()

    try:
        paths, rows = read_samples(session_dir)
        events = _load_jsonl(events_path)
    except Exception as exc:
        st.error("입력 파일을 읽지 못했습니다: {}".format(exc))
        st.stop()

    if not events:
        st.warning("검토할 이벤트가 없습니다.")
        st.stop()

    by_index = {int(row["sample_index"]): row for row in rows}
    reviewed_by_id = {}
    if os.path.exists(output_path):
        try:
            reviewed_by_id = {
                item["event_id"]: item for item in _load_jsonl(output_path)
                if item.get("review_status") == "reviewed"
            }
        except Exception as exc:
            st.warning("기존 검토 파일을 읽지 못했습니다: {}".format(exc))

    event_ids = [event["event_id"] for event in events]
    selected_id = st.selectbox("검토할 이벤트", event_ids)
    source_event = next(event for event in events if event["event_id"] == selected_id)
    event = reviewed_by_id.get(selected_id, source_event)
    window_rows = _event_rows(source_event, by_index)
    st.write(
        "세션:", source_event.get("session_id", os.path.basename(session_dir)),
        " · 샘플 수:", len(window_rows),
        " · 상태:", event.get("review_status", "needs_review")
    )

    st.subheader("1. 카메라 관측")
    if not window_rows:
        st.warning("이벤트에 연결된 센서 샘플이 없습니다.")
    else:
        frame_positions = sorted(set(
            round(i * (len(window_rows) - 1) / min(3, len(window_rows) - 1))
            for i in range(min(4, len(window_rows)))
        )) if len(window_rows) > 1 else [0]
        for position in frame_positions:
            row = window_rows[position]
            columns = st.columns(2)
            for column, camera in zip(columns, ("fixed", "rotating")):
                try:
                    payload = read_payload(
                        paths[camera + "_data"],
                        int(row[camera + "_offset"]),
                        int(row[camera + "_length"]),
                    )
                    column.image(
                        _decode_frame(payload),
                        caption="{} · sample {} · t={}".format(
                            camera, row["sample_index"], row["anchor_receive_ns"]
                        ),
                        use_container_width=True,
                    )
                except Exception as exc:
                    column.warning("{} 프레임 표시 실패: {}".format(camera, exc))

    st.subheader("2. 센서 변화")
    numeric_fields = [
        "gyro_x", "gyro_y", "gyro_z", "rpm", "tire_pwm",
        "fl_speed", "fr_speed", "rl_speed", "rr_speed", "current",
        "steer_voltage", "throttle_voltage",
    ]
    selected_fields = st.multiselect(
        "그래프에 표시할 항목", numeric_fields,
        default=["gyro_z", "rpm", "tire_pwm"],
    )
    if selected_fields and window_rows:
        import pandas as pd
        chart = []
        for row in window_rows:
            item = {"time_s": (
                int(row["anchor_receive_ns"]) - int(window_rows[0]["anchor_receive_ns"])
            ) / 1e9}
            for field in selected_fields:
                try:
                    item[field] = float(row[field])
                except (KeyError, TypeError, ValueError):
                    item[field] = None
            chart.append(item)
        st.line_chart(pd.DataFrame(chart).set_index("time_s"))

    st.subheader("3. 사람의 판단")
    failure_types = [
        "normal", "understeer", "oversteer", "spin",
        "collision", "track_departure", "unknown",
    ]
    current_type = event.get("failure_type", "unknown")
    failure_type = st.selectbox(
        "주행 상태", failure_types,
        index=failure_types.index(current_type) if current_type in failure_types else 0,
    )
    st.caption(
        "normal은 의도한 드리프트를 포함해 주행이 통제 가능한 상태인 경우입니다. "
        "판단이 불충분하면 unknown을 선택하고 검토 완료로 확정하지 마세요."
    )

    observation_text = st.text_area(
        "직접 관찰한 사실 (한 줄에 하나씩)",
        value="\n".join(
            item.get("description", "") for item in event.get("observation", [])
            if isinstance(item, dict)
        ),
        help="예: fixed_camera: 차체가 코너 바깥쪽을 향함. 해석이나 원인 추측은 쓰지 않습니다.",
    )
    evidence_source = st.selectbox(
        "근거 출처", ["fixed_camera", "rotating_camera", "imu", "vehicle_sensors", "control"]
    )
    evidence_text = st.text_area(
        "판단 근거 (한 줄에 하나씩)",
        value="\n".join(
            item.get("description", "") for item in event.get("evidence", [])
            if isinstance(item, dict)
        ),
    )
    cause_text = st.text_area(
        "가능한 원인 가설 (한 줄에 하나씩, 확정 사실 아님)",
        value="\n".join(
            item.get("cause", "") for item in event.get("cause_hypotheses", [])
            if isinstance(item, dict)
        ),
    )
    cause_status = st.selectbox(
        "원인 가설의 현재 상태", ["unconfirmed", "supported", "rejected"]
    )
    confidence = st.selectbox("판단 신뢰도", ["low", "medium", "high"], index=1)
    explanation = st.text_area(
        "종합 설명",
        value=event.get("explanation", ""),
        help="관찰 사실과 센서 근거를 연결해 주행 상태를 설명하세요.",
    )

    if st.button("검토 결과 저장", type="primary"):
        observations = _parse_lines(observation_text, "human_review")
        evidence = _parse_lines(evidence_text, evidence_source)
        causes = [
            {"cause": line.strip(), "status": cause_status}
            for line in cause_text.splitlines() if line.strip()
        ]
        try:
            reviewed = review_event(
                source_event,
                failure_type=failure_type,
                observation=observations,
                evidence=evidence,
                cause_hypotheses=causes,
                explanation=explanation,
                confidence=confidence,
            )
            reviewed_by_id[selected_id] = reviewed
            ordered = [
                reviewed_by_id[item["event_id"]]
                for item in events if item["event_id"] in reviewed_by_id
            ]
            _write_jsonl(output_path, ordered)
            st.success("검토 결과 저장 완료: {}".format(output_path))
        except ValueError as exc:
            st.error("저장할 수 없습니다: {}".format(exc))


if __name__ == "__main__":
    main()
