import csv
import json

import pytest

from robot_studio.acquisition import (
    Frame, decode_status, export, frame_row, plan_capture, pdo_maps, pull_frames, quality_for,
    sdo_record,
)
from robot_studio.communication.protocol import ProtocolError


def upload(cs, index, data, timestamp=2**32 + 50, status="EXPEDITED", width=2):
    payload = bytes((cs,)) + index.to_bytes(2, "little") + b"\0" + data
    return ["AQ_SDO", "0", str(timestamp), "1413", "8", payload.hex(), str(width), status]


def fixture_objects():
    def value(number, width):
        return {"value_unsigned": number, "returned_size": width}
    return {
        (0x1802, 1): value(0x385, 4),
        (0x1802, 5): value(100, 2),
        (0x1A02, 0): value(2, 1),
        (0x1A02, 1): value(0x60640020, 4),
        (0x1A02, 2): value(0x606C0020, 4),
    }


def test_sdo_width_result_and_independent_candidate_scale():
    index = 0x606C
    reply = sdo_record(upload(0x4B, index, b"\x9c\xff\xa5\x00"), 5, index, 0)
    assert reply["returned_size"] == 2 and reply["value_unsigned"] == 65436
    assert reply["candidate_bits"] == {"manual": 16, "eds": 32}
    assert reply["data_hex"].endswith("9cffa500")
    assert reply["timestamp_us"] > 2**32
    record = sdo_record(upload(0x80, index, b"\0\0\x02\x06", status="ABORT", width=-1), 5, index, 0)
    assert record["abort_code"] == 0x06020000 and record["value_unsigned"] is None
    assert record["availability"] == "object_absent"
    mismatch = upload(0x47, index, b"\0" * 4)
    with pytest.raises(ProtocolError):
        sdo_record(mismatch, 5, index, 0)
    segmented = sdo_record(upload(0x41, 0x100A, b"\x12\0\0\0", status="SEGMENTED", width=-1),
                           5, 0x100A, 0)
    assert segmented["returned_size"] is None and segmented["value_unsigned"] is None


def test_exact_mapping_shape_and_signed_width():
    records = fixture_objects()
    mapping = pdo_maps(records)[0x385]
    start = 2**32 - 2
    raw = b"\xff" * 4 + (-725).to_bytes(4, "little", signed=True)
    row = frame_row(Frame(0, start + 10, 0x385, raw), 5, start, mapping)
    assert row["position_raw"] == -1
    assert row["velocity_raw"] == -725 and row["velocity_candidate"] == -72.5
    assert row["velocity_time_us"] == start + 10 and row["velocity_age_us"] == 0
    invalid = frame_row(Frame(1, start + 50, 0x385, raw[:6]), 5, start, mapping)
    assert not invalid["mapping_valid"] and "velocity_raw" not in invalid
    assert 0x385 not in pdo_maps({**records, (0x1800, 1): records[0x1802, 1]})
    assert 0x385 not in pdo_maps({**records, (0x1802, 1): {"returned_size": 4, "value_unsigned": 0x20000385}})


def test_slot_gaps_are_not_samples_and_profiles_fit_budgets():
    start = 10_000
    entries = [(0x606C, 0, 2)]
    rows = [
        frame_row(Frame(0, start + 4, 0x385, b"\x00\x00"), 5, start, entries),
        frame_row(Frame(1, start + 90, 0x385, b"\x00\x00"), 5, start, entries),
        frame_row(Frame(2, start + 200_005, 0x385, b"\x64\x00"), 5, start, entries),
    ]
    quality = quality_for(rows, start, start + 400_000, 10)
    velocity = quality["signals"]["velocity"]
    assert velocity["achieved_hz"] == 7.5 and velocity["missing_requested_slots"] == 2
    assert velocity["interarrival_us"] == [86, 199_915]
    assert quality["signals"]["position"]["max_receiver_age_at_arrival_us"] is None
    assert plan_capture(10, 400, fixture_objects())["planned_can_frames_per_second"] == 50
    assert plan_capture(500, 100, fixture_objects())["planned_can_frames_per_second"] == 2010
    with pytest.raises(ValueError, match="capture budget"):
        plan_capture(500, 400, fixture_objects())
    with pytest.raises(ValueError, match="duration"):
        plan_capture(10, 100, fixture_objects())
    assert plan_capture(10, 200, fixture_objects(), (3, 20))["planned_can_frames_per_second"] == 90


def test_partial_pull_and_export(tmp_path):
    start = 2**32 + 10
    status = decode_status(["AQ_STATUS", str(start), str(start + 100_000), "2", "1", "BUFFER_FULL",
                            str(0x1802), "100", "50", "50", "VERIFIED"])
    frames, events = [], []

    def pull(verb, seq):
        assert verb == "AQ_FRAME"
        return ["AQ_FRAME", "0", str(start), "901", "8", "9cffffff38ffffff", "-1", "RX"]

    with pytest.raises(ProtocolError):
        pull_frames(pull, status, frames, events)
    assert len(frames) == 1
    export(tmp_path, 5, fixture_objects(), frames, [], events,
           {"before": {"ack": "235"}, "after": {"ack": "238", "tec": "12"}}, {**status, "rate_hz": 10})
    assert {f.name for f in tmp_path.iterdir()} == {
        "dataset.csv", "acquisition_quality.json", "motor_metadata.json",
        "commands.csv", "events.csv", "raw_traffic.jsonl"}
    with (tmp_path / "dataset.csv").open(newline="") as file:
        row, = csv.DictReader(file)
    assert row["mcu_timestamp_us"] == str(start) and row["transport_missing_expected_frames"] == "1"
    assert row["position_raw"] == "-100" and row["velocity_raw"] == "-200"
    assert row["current_valid"] == "0" and row["current_raw"] == ""
    assert row["terminal_rec"] == "" and row["controller_ack_delta"] == "3"
    quality = json.loads((tmp_path / "acquisition_quality.json").read_text())
    assert quality["timer_test"]["restoration"] == "VERIFIED"
    assert quality["mcu_capture_dropped_minimum"] == 1
    assert quality["host_buffer_overflows"] is None
