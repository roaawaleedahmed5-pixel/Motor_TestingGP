"""Read-only CANopen capability survey and stationary acquisition qualification."""
from __future__ import annotations

import argparse
import base64
import binascii
import struct
import zlib
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass
import json
from pathlib import Path
from statistics import fmean, pstdev
import sys
import time

from .modules.acquisition import matlab_export
from .communication.connection import Connection
from .communication.protocol import DeviceError, ProtocolError, _response_parts

RATES = (10, 50, 100, 200, 500)
HYBRID_RATES = (10, 50, 100)
HYBRID_OBJECTS = (0x6078, 0x6079, 0x2613)
HYBRID_NAMES = ("position", "velocity", "current", "voltage", "pwm")
CAPACITY = 256
STREAM_MAX_MS = 60_000
ALIGN_SPACING_US = 2500
ALIGN_PERIOD_MARGIN_US = 2000
ALIGN_MAX_SKEW_US = 3 * ALIGN_SPACING_US
STREAM_MAX_FPS = 440
STREAM_BATCH = 7
STREAM_MAX_WIRE_BYTES = 154
STREAM_MAX_FRAMES = 60_000
UART_BAUD = 115200
PULL_BYTES = 160  # conservative request/reply allowance, including delimiters
PULL_INTERVAL = PULL_BYTES * 10 / (UART_BAUD * 0.5)

# name, signed candidate, recognized wire widths, scale divisor, candidate unit
SIGNALS = {
    0x6064: ("position", True, (4,), 1, "counts"),
    0x606C: ("velocity", True, (2, 4), 10, "rpm"),
    0x6078: ("current", True, (2,), 2000, "A"),
    0x6079: ("voltage", False, (2,), 327, "V"),
    0x2612: ("temperature", True, (2,), 1, "degC"),
    0x2613: ("pwm", True, (2,), None, None),
    0x6041: ("statusword", False, (2,), None, None),
    0x260E: ("alarm", False, (2,), None, None),
}
# AVATAR manual v1.6 and MOTOR_SN2 EDS candidate bit lengths.
CANDIDATE_BITS = {
    0x6064: {"manual": 32, "eds": 32},
    0x606C: {"manual": 16, "eds": 32},
    0x6078: {"manual": 16, "eds": 16},
    0x6079: {"manual": 16},
    0x2612: {"manual": 16},
    0x2613: {"manual": 16},
    0x6041: {"manual": 16, "eds": 16},
    0x260E: {"manual": 16},
}
TPDO_COMMUNICATION = range(0x1800, 0x1804)
PDO_MAPPING = range(0x1A00, 0x1A04)
# Record layouts are sparse. Array entries are contiguous and bounded by subindex 0.
RECORD_SUBINDICES = {
    **dict.fromkeys(TPDO_COMMUNICATION, (1, 2, 3, 5)),
    0x1018: (1, 2, 3, 4),
    0x60F9: (1, 2),
    0x60FB: (1, 2),
}
ARRAY_LIMITS = {0x1016: 8, **dict.fromkeys(PDO_MAPPING, 64)}
OBJECT_GROUPS = (
    ("essential_feedback", tuple((i, 0) for i in (0x6064, 0x606C, 0x6078, 0x6079))),
    ("acquisition_configuration", (
        *((i, 0) for i in (*TPDO_COMMUNICATION, *PDO_MAPPING)),
        *((i, 0) for i in (0x6040, 0x6041, 0x2613, 0x260E, 0x2612, 0x6081, 0x6083, 0x1017)),
        (0x1016, 0),
    )),
    ("optional_configuration", ((0x60F9, 1), (0x60F9, 2), (0x60FB, 1), (0x60FB, 2))),
    ("optional_metadata", (
        *((i, 0) for i in (0x1000, 0x260A, 0x260B, 0x1018)),
        *((i, 0) for i in (0x1008, 0x1009, 0x100A)),
    )),
)


@dataclass(frozen=True)
class Frame:
    sequence: int
    timestamp_us: int
    can_id: int
    data: bytes

    def record(self):
        return {"sequence": self.sequence, "timestamp_us": self.timestamp_us,
                "can_id": self.can_id, "dlc": len(self.data), "data_hex": self.data.hex()}


def decode_stream_batch(line, token, first, origin, duration_ms, previous_us=None):
    """Decode exactly one bounded frame batch. Never accept stale or gapped data."""
    if not line.startswith("AQB,") or not 4 < len(line) <= STREAM_MAX_WIRE_BYTES - 2:
        raise ProtocolError("Invalid stream line")
    try:
        packet = base64.b64decode(line[4:], validate=True)
    except (ValueError, binascii.Error) as exc:
        raise ProtocolError("Invalid stream encoding") from exc
    if len(packet) < 26 or (len(packet) - 12) % 14 or len(packet) > 12 + 14 * STREAM_BATCH:
        raise ProtocolError("Invalid stream batch size")
    identity, sequence = struct.unpack_from("<II", packet)
    if identity != token or sequence != first:
        raise ProtocolError("Stream token or sequence mismatch")
    if zlib.crc32(packet[:-4]) != struct.unpack_from("<I", packet, len(packet)-4)[0]:
        raise ProtocolError("Stream CRC mismatch")
    count = (len(packet)-12)//14
    if first + count > STREAM_MAX_FRAMES:
        raise ProtocolError("Stream frame limit exceeded")
    result = []
    for i in range(count):
        offset, tag, data = struct.unpack_from("<IH8s", packet, 8+14*i)
        dlc, can_id = tag >> 11, tag & 0x7ff
        timestamp = origin + offset
        if (dlc > 8 or any(data[dlc:]) or offset >= duration_ms * 1000
                or (previous_us is not None and timestamp < previous_us)):
            raise ProtocolError("Invalid stream timestamp or frame")
        result.append(Frame(first+i, timestamp, can_id, data[:dlc]))
        previous_us = timestamp
    return result


def parse_frame(parts, expected_kind, sequence=None):
    if len(parts) != 8 or parts[0] != expected_kind:
        raise ProtocolError("Invalid acquisition response")
    seq, timestamp, can_id, dlc = map(int, parts[1:5])
    try:
        data = bytes.fromhex(parts[5])
        size = int(parts[6])
    except ValueError as exc:
        raise ProtocolError("Invalid acquisition payload") from exc
    if (not 0 <= seq < CAPACITY or (sequence is not None and seq != sequence)
            or not 0 <= timestamp < 2**63 or not 0 <= can_id < 0x800
            or len(data) != dlc or dlc > 8 or len(parts[5]) != 2 * dlc):
        raise ProtocolError("Invalid acquisition frame")
    return Frame(seq, timestamp, can_id, data), size, parts[7]


def sdo_record(parts, node, index, sub):
    frame, size, status = parse_frame(parts, "AQ_SDO", 0)
    data = frame.data
    if len(data) != 8 or frame.can_id != 0x580 + node or data[1:4] != (
            index.to_bytes(2, "little") + bytes((sub,))):
        raise ProtocolError("SDO response does not match the requested object")
    expected_cs = {
        "ABORT": 0x80, "UNKNOWN_SIZE": 0x42,
        "EXPEDITED": (0x43 | ((4 - size) << 2)) if 1 <= size <= 4 else -1,
    }
    if status == "SEGMENTED":
        valid = size == -1 and data[0] in (0x40, 0x41)
    else:
        valid = data[0] == expected_cs.get(status) and (status == "EXPEDITED" or size == -1)
    if not valid:
        raise ProtocolError("Invalid SDO command specifier or size")
    return {
        **frame.record(), "index": index, "subindex": sub, "source": "SDO", "status": status,
        "returned_size": size if size >= 0 else None,
        "value_unsigned": int.from_bytes(data[4:4 + size], "little") if size > 0 else None,
        "abort_code": int.from_bytes(data[4:8], "little") if status == "ABORT" else None,
        "availability": {
            "ABORT": "object_absent" if data[4:8] in (b"\x00\x00\x02\x06", b"\x11\x00\x09\x06")
            else "upload_rejected",
            "EXPEDITED": "returned", "UNKNOWN_SIZE": "size_unreported",
            "SEGMENTED": "initial_response_only",
        }[status],
        "candidate_bits": CANDIDATE_BITS.get(index) if sub == 0 else None,
        "text": (data[4:4 + size].decode("ascii", errors="replace").rstrip("\0")
                 if size > 0 and index in (0x1008, 0x1009, 0x100A) else None),
    }


def sdo_diagnostic(line, record):
    """Attach only messages for the outstanding AQ_READ request."""
    fields = line.split(",")
    if len(fields) < 4 or fields[1:3] != ["3", record.get("request_id")]:
        return
    if fields[0] == "AQ_SDO_CAN" and fields[3] in ("before", "after"):
        record["can_" + fields[3]] = dict(
            field.split("=", 1) for field in fields[4:] if "=" in field)
    if fields[0] == "AQ_SDO_TRACE":
        if len(fields) != 12:
            raise ProtocolError("Invalid SDO diagnostic")
        index, sub, request_us, response_us, late_us, timeout, abort, client_abort = map(int, fields[3:11])
        if ((index, sub) != (record["index"], record["subindex"]) or timeout not in (0, 1)
                or not all(0 <= t < 2**63 for t in (request_us, response_us, late_us))
                or not -1 <= abort <= 0xFFFFFFFF or not 0 <= client_abort <= 0xFFFFFFFF):
            raise ProtocolError("Invalid SDO diagnostic correlation or value")
        record.update(
            mcu_request_us=request_us or None, mcu_response_us=response_us or None,
            late_response_us=late_us or None, timed_out=bool(timeout),
            abort_code=abort if abort >= 0 else None, client_abort_code=client_abort or None,
            firmware_result=fields[11],
        )


def survey(read_request, node, records):
    def read(category, index, sub):
        record = {
            "index": index, "subindex": sub, "category": category, "source": "SDO",
            "result": "attempted", "availability": "unknown", "returned_size": None,
            "value_unsigned": None, "abort_code": None, "client_abort_code": None,
            "host_request_monotonic_s": None, "mcu_request_us": None, "mcu_response_us": None,
            "late_response_us": None, "timed_out": None, "can_before": None, "can_after": None,
        }
        records[index, sub] = record
        try:
            parts = read_request(index, sub, record)
            if parts in (["AQ_TIMEOUT", "RECOVERED"], ["AQ_TIMEOUT", "RETIRED"]):
                if category not in ("optional_configuration", "optional_metadata"):
                    raise ProtocolError("Unexpected timeout recovery for a required SDO read")
                recovered = parts[1] == "RECOVERED"
                if record.get("firmware_result") != ("TIMED_OUT" if recovered else "RETIRED"):
                    raise ProtocolError("Missing correlated optional timeout diagnostic")
                record["result"] = "timed_out" if recovered else "previous_timeout"
                return record
            returned = sdo_record(parts, node, index, sub)
            record.update(returned)
            record["mcu_response_us"] = returned["timestamp_us"]
            record["timed_out"] = False
            record["result"] = {
                "object_absent": "unsupported",
                "initial_response_only": "segmented_not_decoded",
            }.get(returned["availability"], returned["availability"])
            return record
        except (OSError, ValueError, KeyboardInterrupt) as exc:
            record["error"] = str(exc) or type(exc).__name__
            if isinstance(exc, DeviceError) and str(exc) == "SDO_TIMEOUT":
                record.update(result="timed_out", timed_out=True)
            elif isinstance(exc, TimeoutError):
                record["result"] = "host_timeout"
            else:
                record["result"] = "failed"
            raise

    for category, objects in OBJECT_GROUPS:
        for index, sub in objects:
            record = read(category, index, sub)
            highest = record["value_unsigned"] if record["returned_size"] == 1 else None
            if highest is None:
                continue
            supported = RECORD_SUBINDICES.get(index, ())
            if index in ARRAY_LIMITS:
                supported = range(1, min(highest, ARRAY_LIMITS[index]) + 1)
            for entry in supported:
                if entry <= highest:
                    child_category = (
                        "optional_configuration" if index in TPDO_COMMUNICATION and entry in (3, 5)
                        else category)
                    read(child_category, index, entry)


def read_value(records, idx, sub, width):
    record = records.get((idx, sub), {})
    return record.get("value_unsigned") if record.get("returned_size") == width else None


def pdo_maps(records):
    """A COB-ID is usable only with explicit standard-ID and mapping readback."""
    result, candidates = {}, Counter()
    for slot in range(4):
        cob = read_value(records, 0x1800 + slot, 1, 4)
        if cob is None or cob & 0xBFFFF800 or not 0 < (cob & 0x7FF) < 0x800:
            continue
        can_id = cob & 0x7FF
        candidates[can_id] += 1
        count = read_value(records, 0x1A00 + slot, 0, 1)
        entries = []
        for sub in range(1, count + 1) if count and count <= 8 else ():
            word = read_value(records, 0x1A00 + slot, sub, 4)
            if word is None or word & 255 not in (8, 16, 24, 32, 40, 48, 56, 64):
                entries.clear()
                break
            entries.append((word >> 16, (word >> 8) & 255, (word & 255) // 8))
        if not entries or sum(width for _, _, width in entries) > 8:
            continue
        result[can_id] = entries
    return {can_id: entries for can_id, entries in result.items() if candidates[can_id] == 1}


def plan_capture(rate, duration_ms, records, timer=None, *, hybrid=False, stream=False, aligned=False):
    if aligned and (not stream or rate not in HYBRID_RATES or
                    duration_ms + 2000 // rate > STREAM_MAX_MS):
        raise ValueError("Aligned capture requires streaming and room for two extra periods")
    # Keep two nominal slots and fit all anticipated frames plus margin in MCU RAM.
    # Unknown active timers are assessed conservatively at the requested rate.
    if stream and (not hybrid or rate not in HYBRID_RATES or tuple(timer or ()) != (3, 1000 // rate)):
        raise ValueError("Streaming requires hybrid and explicit TPDO3 period matching the rate")
    if rate not in RATES or not 2000 // rate <= duration_ms <= (STREAM_MAX_MS if stream else 2000):
        raise ValueError("Capture duration must cover two slots and stay within the selected mode limit")
    if hybrid and (rate not in HYBRID_RATES or duration_ms % (1000 // rate)):
        raise ValueError("Hybrid requires 10, 50 or 100 Hz and whole sampling periods")
    if hybrid:
        if not any(all(any(i == target and sub == 0 and width in SIGNALS[target][2]
                           for i, sub, width in entries)
                       for target in (0x6064, 0x606C))
                   for entries in pdo_maps(records).values()):
            raise ValueError("Hybrid requires a verified PDO mapping for position and velocity")
        if stream:
            cob = read_value(records, 0x1802, 1, 4)
            entries = pdo_maps(records).get((cob or 0) & 0x7ff, ())
            if not all(any(i == target and sub == 0 and width in SIGNALS[target][2]
                           for i, sub, width in entries)
                       for target in (0x6064, 0x606C)):
                raise ValueError("Streaming requires position and velocity in TPDO3")
        if aligned and list(entries) != [(0x6064, 0, 4), (0x606C, 0, 4)]:
            raise ValueError("Aligned capture requires the verified 8-byte TPDO3 position/velocity mapping")
        if any(read_value(records, index, 0, 2) is None for index in HYBRID_OBJECTS):
            raise ValueError("Hybrid requires verified two-byte current, voltage and PWM reads")
    planned_fps = 10  # margin for heartbeat and other traffic
    for slot in range(4):
        cob = read_value(records, 0x1800 + slot, 1, 4)
        if cob is not None and cob & 0x80000000:
            continue
        interval_ms = (timer[1] if timer and slot == timer[0] - 1
                       else read_value(records, 0x1800 + slot, 5, 2))
        if stream:
            # Strict reported periodic profile; zero timers are event-driven
            # and can produce unexpected traffic. Runtime overflow is fail-closed.
            if (cob is None or read_value(records, 0x1800 + slot, 2, 1) != 255
                    or interval_ms is None):
                raise ValueError("Streaming requires known asynchronous PDO timers")
            if interval_ms:
                planned_fps += (1000 + interval_ms - 1) // interval_ms
        else:
            planned_fps += max(rate, (1000 + interval_ms - 1) // interval_ms) if interval_ms else rate
    # Only RX occupies acquisition RAM. Bus accounting includes all SDO requests.
    sdo_fps = len(HYBRID_OBJECTS) * rate if hybrid else 0
    planned_fps += sdo_fps
    if (planned_fps > STREAM_MAX_FPS if stream else
            planned_fps > 2200 or (planned_fps * duration_ms + 999) // 1000 + 8 > CAPACITY):
        raise ValueError("Requested window exceeds the bounded CAN capture budget")
    stream_wire_bytes = ((planned_fps + STREAM_BATCH - 1) // STREAM_BATCH * STREAM_MAX_WIRE_BYTES + 320)
    if stream and stream_wire_bytes * 10 > 0.9 * UART_BAUD:
        raise ValueError("Streaming exceeds the UART wire budget")
    return {
        "rate_hz": rate, "duration_ms": duration_ms, "planned_can_frames_per_second": planned_fps,
        "planned_can_bit_fraction_upper": (planned_fps + sdo_fps) * 135 / 1_000_000,
        **({"hybrid": True, "planned_sdo_requests_per_second": sdo_fps,
            "planned_total_can_frames_per_second": planned_fps + sdo_fps} if hybrid else {}),
        **({"stream": True, "stream_batch_frames": STREAM_BATCH,
            "stream_planned_wire_bytes_per_second": stream_wire_bytes,
            "stream_uart_wire_fraction_estimate": stream_wire_bytes * 10 / UART_BAUD,
            "stream_event_traffic_not_in_periodic_budget": True,
            "stream_ring_capacity": CAPACITY} if stream else {}),
        **({"aligned": True, "alignment_method": "TPDO3 receive anchored",
            "aligned_sdo_spacing_us": ALIGN_SPACING_US,
            "aligned_max_receive_skew_us": ALIGN_MAX_SKEW_US,
            "capture_window_limit_ms": duration_ms + 2000 // rate} if aligned else {}),
        "uart_baud": UART_BAUD, "uart_bytes_per_pull_budget": PULL_BYTES,
        "uart_max_pull_hz": 1 / PULL_INTERVAL,
        "uart_wire_fraction_budget": 0.5,
        "uart_max_full_buffer_drain_s": CAPACITY * PULL_INTERVAL,
    }


def add_signal(row, index, data):
    name, signed, widths, divisor, _ = SIGNALS[index]
    row[name + "_raw_bits"] = int.from_bytes(data, "little")
    row[name + "_width_bytes"] = len(data)
    if len(data) not in widths:
        return
    raw = int.from_bytes(data, "little", signed=signed)
    row.update({name + "_raw": raw, name + "_valid": 1,
                name + "_time_us": row["mcu_timestamp_us"], name + "_age_us": 0})
    if divisor:
        row[name + "_candidate"] = raw / divisor if divisor != 1 else raw
        row[name + "_conversion_status"] = "DOCUMENTED_CANDIDATE"


def frame_row(frame, node, start_us, entries, *, hybrid=False):
    row = {"sample_index": frame.sequence, "mcu_timestamp_us": frame.timestamp_us,
           "elapsed_s": (frame.timestamp_us - start_us) / 1_000_000,
           "node_id": node, "can_id": frame.can_id, "dlc": len(frame.data),
           "source": "PDO" if entries else "CAN"}
    if hybrid and frame.can_id == 0x580 + node and len(frame.data) == 8:
        # Firmware accepted only an exact, timely response to the outstanding
        # request. Decode only the fixed two-byte hybrid upload allowlist.
        index = int.from_bytes(frame.data[1:3], "little")
        if index in HYBRID_OBJECTS and frame.data[3] == 0:
            row["source"] = "SDO"
            row["sdo_index"] = index
            if frame.data[0] == 0x4B:
                add_signal(row, index, frame.data[4:6])
            elif frame.data[0] == 0x80:
                row["sdo_abort_code"] = int.from_bytes(frame.data[4:8], "little")
        return row
    if entries:
        row["mapping_valid"] = int(sum(width for _, _, width in entries) == len(frame.data))
        if row["mapping_valid"]:
            counts = Counter((index, sub) for index, sub, _ in entries)
            offset = 0
            for index, sub, width in entries:
                if sub == 0 and index in SIGNALS and counts[index, sub] == 1:
                    add_signal(row, index, frame.data[offset:offset + width])
                offset += width
    return row


def hybrid_slots(rows, start_us, rate, duration_ms, node):
    """One row per requested period, no interpolation or carry-forward.
    Preserve independent receive times and prefer paired position/velocity PDOs.
    The raw event dataset remains authoritative for timing/jitter.
    """
    period_us = 1_000_000 // rate
    slots = [
        {"slot_index": i, "node_id": node, "nominal_time_us": start_us + i * period_us,
         "elapsed_s": i / rate}
        for i in range(duration_ms * rate // 1000)
    ]
    for r in rows:
        slot = (r["mcu_timestamp_us"] - start_us) // period_us
        if not 0 <= slot < len(slots):
            continue
        target = slots[slot]
        if r["source"] == "SDO":
            names = ("current", "voltage", "pwm")
        elif r["source"] == "PDO" and r.get("position_valid") and r.get("velocity_valid"):
            names = ("position", "velocity")
        else:
            continue
        for name in names:
            if not r.get(name + "_valid"):
                continue
            for suffix in ("raw", "raw_bits", "width_bytes", "candidate",
                           "conversion_status", "time_us", "valid"):
                key = name + "_" + suffix
                if key in r:
                    target[key] = r[key]
            target[name + "_source"] = r["source"]
    for slot in slots:
        for name in HYBRID_NAMES:
            slot.setdefault(name + "_valid", 0)
        times = [slot[name + "_time_us"] for name in HYBRID_NAMES if slot[name + "_valid"]]
        slot["all_signals_valid"] = int(len(times) == len(HYBRID_NAMES))
        slot["receive_skew_us"] = max(times) - min(times) if len(times) > 1 else None
    return slots


def aligned_slots(rows, start_us, rate, duration_ms, node):
    """Associate each ordered SDO triplet with its actual TPDO3 receive event.
    Keep partial groups, never reuse an observation or interpolate a missing value.
    Reject extra anchors, duplicates, out-of-order responses and phase violations.
    """
    period = 1_000_000 // rate
    count = duration_ms * rate // 1000
    slots = [{"slot_index": i, "node_id": node,
              "nominal_time_us": start_us + i * period, "elapsed_s": None,
              "anchor_time_us": None, "group_sequence_valid": 0}
             for i in range(count)]
    errors = []
    index = -1
    next_signal = 0
    anchor = None

    def copy_signal(target, row, name):
        for suffix in ("raw", "raw_bits", "width_bytes", "candidate",
                       "conversion_status", "time_us", "valid"):
            key = name + "_" + suffix
            if key in row:
                target[key] = row[key]
        target[name + "_source"] = row["source"]

    for row in rows:
        t = row["mcu_timestamp_us"]
        if row["can_id"] == 0x380 + node:
            index += 1
            if index >= count:
                errors.append("EXTRA_PDO")
                break
            slot = slots[index]
            if anchor is not None and next_signal != 3:
                errors.append("INCOMPLETE_GROUP")
            cadence_ok = ((0 <= t-start_us < 2*period) if anchor is None else
                          period-ALIGN_PERIOD_MARGIN_US <= t-anchor <= period+ALIGN_PERIOD_MARGIN_US)
            anchor, next_signal = t, 0
            slot.update(anchor_time_us=t, elapsed_s=(t-start_us)/1_000_000)
            if (cadence_ok and row.get("position_valid") and row.get("velocity_valid")
                    and row.get("dlc") == 8 and row["source"] == "PDO"):
                slot["group_sequence_valid"] = 1
                for name in ("position", "velocity"):
                    copy_signal(slot, row, name)
            else:
                errors.append("PDO_SEQUENCE_OR_MAPPING")
        elif row["source"] == "SDO":
            if not 0 <= index < count:
                errors.append("SDO_WITHOUT_ANCHOR")
                continue
            slot = slots[index]
            if (next_signal >= 3 or row.get("sdo_index") != HYBRID_OBJECTS[next_signal]
                    or not row.get(HYBRID_NAMES[2+next_signal] + "_valid")
                    or not next_signal*ALIGN_SPACING_US <= t-anchor < (next_signal+1)*ALIGN_SPACING_US):
                slot["group_sequence_valid"] = 0
                errors.append("SDO_SEQUENCE_OR_PHASE")
                continue
            copy_signal(slot, row, HYBRID_NAMES[2+next_signal])
            next_signal += 1
    for slot in slots:
        for name in HYBRID_NAMES:
            slot.setdefault(name + "_valid", 0)
        times = [slot[name + "_time_us"] for name in HYBRID_NAMES if slot[name + "_valid"]]
        slot["all_signals_valid"] = int(len(times) == 5 and slot["group_sequence_valid"])
        slot["receive_skew_us"] = max(times)-min(times) if len(times)>1 else None
    return slots, errors


def capture_slots(rows, start_us, quality, node):
    if quality.get("aligned"):
        return aligned_slots(rows, start_us, quality["rate_hz"], quality["duration_ms"], node)
    return hybrid_slots(rows, start_us, quality["rate_hz"], quality["duration_ms"], node), []


def quality_for(rows, start_us, end_us, rate):
    duration = end_us - start_us
    if duration <= 0:
        return {}
    slots = (duration * rate + 999_999) // 1_000_000
    result = {}
    for name, *_ in SIGNALS.values():
        times = [r[name + "_time_us"] for r in rows if r.get(name + "_valid")]
        intervals = [b - a for a, b in zip(times, times[1:])]
        filled = {(t - start_us) * rate // 1_000_000 for t in times}
        result[name] = {
            "requested_hz": rate, "sample_count": sum(name + "_raw_bits" in r for r in rows),
            "valid_count": len(times), "achieved_hz": len(times) * 1_000_000 / duration,
            "missing_requested_slots": slots - len(filled),
            "interarrival_us": intervals, "jitter_stddev_us": pstdev(intervals) if intervals else None,
            "mean_interval_us": fmean(intervals) if intervals else None,
            "max_receiver_age_at_arrival_us": 0 if times else None,
            "internal_sensor_age_us": None,
        }
    by_slot = defaultdict(dict)
    for row in rows:
        for name, *_ in SIGNALS.values():
            if row.get(name + "_valid"):
                t = row[name + "_time_us"]
                by_slot[(t - start_us) * rate // 1_000_000][name] = t
    skews = [max(slot.values()) - min(slot.values()) for slot in by_slot.values() if len(slot) > 1]
    return {"signals": result, "observed_slots_with_cross_signal_skew": len(skews),
            "max_last_arrival_skew_per_slot_us": max(skews, default=None)}


def decode_status(parts, *, stream=False):
    if len(parts) != 11 or parts[0] != "AQ_STATUS":
        raise ProtocolError("Invalid capture status")
    started, ended, count, dropped = map(int, parts[1:5])
    if not (0 <= started <= ended < 2**63 and 0 <= count <= (STREAM_MAX_FRAMES if stream else CAPACITY) and 0 <= dropped <= 1):
        raise ProtocolError("Invalid capture bounds")
    index, before, requested, readback = map(int, parts[6:10])
    if index not in (0, 0x1800, 0x1802) or not 0 <= readback <= 65535:
        raise ProtocolError("Invalid event timer status")
    if (started and not ended) or (count and not started):
        raise ProtocolError("Incomplete terminal timestamps")
    return {"started_us": started or None, "ended_us": ended or None, "mcu_frame_count": count,
            "mcu_capture_dropped_minimum": dropped, "terminal_reason": parts[5],
            "timer_test": {"index": index, "subindex": 5, "before_ms": before,
                           "requested_ms": requested,
                           "readback_ms": readback if readback != 65535 else None,
                           "restoration": parts[10]} if index else None}


PREPARATION_RULES = ("equal", "disabled_statusword", "idle_velocity", "maximum", "read", "write")
PREPARATION_CAPACITY = 16


def preparation_record(parts, sequence):
    if len(parts) != 20 or parts[0] != "AQ_PREP":
        raise ProtocolError("Invalid acquisition preparation record")
    seq, index, sub, rule = map(int, parts[1:5])
    width, mask, expected, alternate, actual, sent, received, timed_out, abort, client_abort, size, can_id = (
        map(int, parts[6:18]))
    raw = bytes.fromhex(parts[18])
    if (seq != sequence or not 0 <= index <= 0xFFFF or not 0 <= sub <= 0xFF
            or not 0 <= rule < len(PREPARATION_RULES) or width not in (0, 1, 2, 4)
            or size not in (-1, 1, 2, 3, 4) or len(raw) not in (0, 8)
            or not all(0 <= t < 2**63 for t in (sent, received)) or timed_out not in (0, 1)
            or not 0 <= can_id < 0x800):
        raise ProtocolError("Invalid acquisition preparation fields")
    name = PREPARATION_RULES[rule]
    comparison = {"rule": name, "width_bytes": width or None, "mask": mask or None}
    if name in ("equal", "disabled_statusword"):
        comparison["values"] = [expected, alternate] if name == "disabled_statusword" else [expected]
    elif name == "idle_velocity":
        comparison.update(widths_bytes=[2, 4], signed_values=[-1, 0, 1])
    elif name == "maximum":
        comparison["maximum"] = expected
    actual = actual if actual >= 0 else None
    record = {
        "sequence": seq, "index": index, "subindex": sub, "check": parts[5],
        "operation": "download" if name == "write" else "upload",
        "write_value": expected if name == "write" else None,
        "comparison": comparison, "actual": actual,
        "mcu_request_us": sent or None, "mcu_response_us": received or None,
        "returned_size": size if size >= 0 else None, "response_can_id": can_id or None,
        "response_hex": raw.hex() if raw else None,
        "timed_out": bool(timed_out), "sdo_reply_timeout_us": 250_000,
        "abort_code": abort if abort >= 0 else None, "client_abort_code": client_abort or None,
        "result": parts[19],
    }
    if index == 0x6040:
        record.update(requested_controlword=record["write_value"], expected_controlword=expected,
                      controlword_readback=actual)
    if index == 0x6041:
        record["raw_statusword"] = actual
        if actual is not None:
            # AVATAR M-series manual v1.6 p. 15. These are reported flags;
            # only the firmware's full-word comparison qualifies disable.
            record["statusword_state"] = {
                "qualified_disabled_word": (
                actual in comparison["values"]
                if isinstance(comparison.get("values"), (list, tuple, set))
                else None
            ),
                "ready_to_start": bool(actual & 0x01), "started": bool(actual & 0x02),
                "operation_allowed": bool(actual & 0x04), "servo_alarm": bool(actual & 0x08),
                "voltage_output": bool(actual & 0x10), "quick_stop_allowed": bool(actual & 0x20),
                "target_reached": bool(actual & 0x400),
            }
    return record


def pull_frames(request, status, frames, events):
    deadline = 0.0
    for seq in range(status["mcu_frame_count"]):
        delay = deadline - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        deadline = time.monotonic() + PULL_INTERVAL
        frame, size, kind = parse_frame(request("AQ_FRAME", seq), "AQ_FRAME", seq)
        if (kind != "RX" or size != -1 or not status["started_us"] <= frame.timestamp_us
                < status["ended_us"] or (frames and frame.timestamp_us < frames[-1].timestamp_us)):
            events.append(("invalid_frame", str(seq)))
            raise ProtocolError("Invalid capture timestamp or frame type")
        frames.append(frame)


def write_csv(path, fields, rows):
    with path.open("w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def export(output, node, objects, frames, commands, events, diagnostics, quality):
    start_us, end_us = quality.get("started_us"), quality.get("ended_us")
    rows = []
    discovery_responses = [record for record in objects.values() if "data_hex" in record]
    if start_us is not None:
        maps = pdo_maps(objects)
        rows = [frame_row(frame, node, start_us, maps.get(frame.can_id),
                          hybrid=quality.get("hybrid", False)) for frame in frames]
        duration = end_us - start_us if end_us is not None else 0
        if duration > 0:
            quality.update(quality_for(rows, start_us, end_us, quality["rate_hz"]))
            shapes = Counter((frame.can_id, len(frame.data)) for frame in frames)
            quality["received_frame_shapes"] = [
                {"can_id": can_id, "dlc": dlc, "count": count}
                for (can_id, dlc), count in sorted(shapes.items())]
            # Standard CAN data frame with intermission and pessimistic stuffing.
            quality["observed_can_occupancy_upper_estimate"] = sum(
                47 + 8 * len(f.data) + (33 + 8 * len(f.data)) // 4 for f in frames) / duration
    else:
        ordered = sorted(discovery_responses, key=lambda record: record["timestamp_us"])
        if ordered:
            origin = ordered[0]["timestamp_us"]
            for seq, record in enumerate(ordered):
                index, sub = record["index"], record["subindex"]
                frame = Frame(seq, record["timestamp_us"], record["can_id"],
                              bytes.fromhex(record["data_hex"]))
                row = frame_row(frame, node, origin, None)
                row["source"] = "SDO"
                size = record["returned_size"]
                if index in SIGNALS and sub == 0 and size:
                    add_signal(row, index, frame.data[4:4 + size])
                rows.append(row)

    expected = quality.get("mcu_frame_count")
    terminal = diagnostics.get("after", {})
    before = diagnostics.get("before", {})
    counter_names = ("ack", "bit1", "bit0", "stuff", "form", "crc", "tx_ok", "tx_att")
    diagnostics["delta"] = {
        key: int(terminal[key]) - int(before[key])
        if key in terminal and key in before and int(terminal[key]) >= int(before[key]) else None
        for key in counter_names
    }
    gap = expected - len(frames) if expected is not None else None
    quality.update({"capture_window_received_frames": len(frames),
                    "discovery_sdo_responses": len(discovery_responses),
                    "transport_missing_expected_frames": gap,
                    "motor_heartbeat_stale": quality.get("terminal_reason") == "HEARTBEAT_STALE"
                    if quality.get("terminal_reason") is not None else None,
                    "controller_heartbeat_deadline_misses": None, "host_buffer_overflows": None,
                    "backend_rx_overrun": int(terminal["rx_overrun"]) if "rx_overrun" in terminal else None,
                    "controller_diagnostics": diagnostics,
                    "timestamps": "MCU backend CAN receive observation, not drive sensor acquisition"})
    for row in rows:
        row.update({"transport_missing_expected_frames": gap,
                    "mcu_capture_dropped_minimum": quality.get("mcu_capture_dropped_minimum"),
                    "terminal_tec": terminal.get("tec"), "terminal_rec": terminal.get("rec"),
                    "controller_ack_delta": diagnostics["delta"]["ack"]})
        for name, *_ in SIGNALS.values():
            row.setdefault(name + "_valid", 0)
    signal_fields = [name + "_" + key for name, *_ in SIGNALS.values()
                     for key in ("raw", "raw_bits", "width_bytes", "candidate",
                                 "conversion_status", "time_us", "age_us", "valid")]
    if quality.get("hybrid"):
        slots, alignment_errors = capture_slots(rows, start_us, quality, node) if start_us is not None else ([], [])
        if quality.get("aligned"):
            quality["aligned_sequence_errors"] = alignment_errors
            skews = sorted(row["receive_skew_us"] for row in slots if row["all_signals_valid"])
            quality["aligned_complete_group_skew_us"] = {
                "median": (skews[(len(skews)-1)//2]+skews[len(skews)//2])/2 if skews else None,
                "p95": skews[(95*len(skews)+99)//100-1] if skews else None,
                "max": skews[-1] if skews else None}
        # Full requested window includes slots never reached after a fault.
        # Raw row counts and actual observed duration still live in quality.signals.
        quality["hybrid_requested_slots"] = quality["duration_ms"] * quality["rate_hz"] // 1000
        quality["hybrid_valid_slots"] = {name: sum(row[name + "_valid"] for row in slots)
                                         for name in HYBRID_NAMES}
        quality["hybrid_missing_slots"] = {
            name: quality["hybrid_requested_slots"] - valid
            for name, valid in quality["hybrid_valid_slots"].items()}
        quality["hybrid_complete_slots"] = sum(row["all_signals_valid"] for row in slots)
        quality["hybrid_complete_data"] = bool(slots and not alignment_errors and all(row["all_signals_valid"] for row in slots)
                                                and quality.get("terminal_reason") == "COMPLETE"
                                                and gap == 0 and quality.get("mcu_capture_dropped_minimum") == 0
                                                and (not quality.get("stream") or
                                                     (quality.get("stream_integrity_verified") is True and
                                                      (quality.get("timer_test") or {}).get("restoration") == "VERIFIED")))
        quality["hybrid_signal_quality"] = quality_for(
            [{**row, "mcu_timestamp_us": row["nominal_time_us"]} for row in slots],
            start_us, start_us + quality["duration_ms"] * 1000, quality["rate_hz"]
        ).get("signals", {}) if slots else {}
        quality["hybrid_max_slot_skew_us"] = max((row["receive_skew_us"] for row in slots
                                                  if row["receive_skew_us"] is not None), default=None)
        if quality.get("aligned"):
            # Report missing groups by anchor association, not by nominal bins.
            for name in HYBRID_NAMES:
                stats = quality["hybrid_signal_quality"].get(name, {})
                if stats:
                    stats["missing_requested_slots"] = quality["hybrid_missing_slots"][name]
                    intervals = stats["interarrival_us"]
                    stats["achieved_hz"] = 1_000_000/fmean(intervals) if intervals and fmean(intervals)>0 else None
        slot_fields = [name + "_" + key for name in HYBRID_NAMES
                       for key in ("raw", "raw_bits", "width_bytes", "candidate",
                                   "conversion_status", "time_us", "source", "valid")]
        write_csv(output / "hybrid_samples.csv",
                  ["slot_index", "node_id", "nominal_time_us", "elapsed_s",
                   *(["anchor_time_us", "group_sequence_valid"] if quality.get("aligned") else []),
                   *slot_fields, "all_signals_valid", "receive_skew_us"], slots)
    write_csv(output / "dataset.csv", [
        "sample_index", "node_id", "mcu_timestamp_us", "elapsed_s", "can_id", "dlc", "source",
        "mapping_valid", *(["sdo_index", "sdo_abort_code"] if quality.get("hybrid") else []),
        *signal_fields, "terminal_tec", "terminal_rec", "controller_ack_delta",
        "mcu_capture_dropped_minimum", "transport_missing_expected_frames"], rows)
    write_csv(output / "commands.csv", ["host_monotonic_s", "command"], commands)
    write_csv(output / "events.csv", ["event", "detail"],
              (dict(event=event, detail=detail) for event, detail in events))
    metadata = {
        "node_id": node, "objects": list(objects.values()), "decoded_mappings": pdo_maps(objects),
        "candidate_specifications": ["AVATAR M series CANopen manual v1.6", "MOTOR_SN2 EDS"],
        "signals": {name: {"candidate_unit": unit, "candidate_divisor": divisor,
                           "conversion_verified": False}
                    for name, signed, widths, divisor, unit in SIGNALS.values()},
        "encoder_reference_frame": None, "mechanical_gearing_verified": False,
        "current_semantics": None, "pwm_scale_verified": False,
    }
    for name, value in (("motor_metadata", metadata), ("acquisition_quality", quality)):
        (output / (name + ".json")).write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")
    with (output / "raw_traffic.jsonl").open("w", encoding="utf-8", newline="\n") as out:
        for record in objects.values():
            print(json.dumps(record), file=out)
        for frame in frames:
            print(json.dumps({"source": "CAN_RX", **frame.record()}), file=out)
    if quality.get("hybrid") and start_us is not None:
        # Derived convenience table; its failure must not hide the recorded evidence.
        try:
            matlab_export.write(output)
        except (OSError, ValueError, KeyError) as exc:
            print(f"MATLAB table not written: {exc}", file=sys.stderr)


def run(port, node, output, *, capture=False, rate=10, duration_ms=400, timer=None,
        prepare_disable=False, torque_inhibited=False, hybrid=False, stream=False, aligned=False):
    if aligned and (not stream or rate not in HYBRID_RATES):
        raise ValueError("Aligned acquisition requires streaming at 10, 50 or 100 Hz")
    if stream and not hybrid:
        raise ValueError("Streaming requires hybrid mode")
    if hybrid and (not capture or not torque_inhibited):
        raise ValueError("Hybrid requires capture and independent torque inhibition")
    if prepare_disable and (not capture or not torque_inhibited):
        raise ValueError("Guarded disable requires capture and independent torque inhibition")
    output.mkdir(parents=True, exist_ok=False)
    objects, frames, commands, events, diagnostics, quality = {}, [], [], [], {}, {}
    active_diagnostic = None
    active_sdo = None
    active_preparation = None
    disable_trace = None
    disable_request_id = None
    pending_disable_step = None
    status_request_id = None
    preparation_offer = None
    capture_started = False
    stream_token = None
    stream_origin = None
    stream_journal = None
    stream_flush = 0.0
    stream_diagnostics = []

    def log(line):
        nonlocal status_request_id, preparation_offer, disable_request_id, pending_disable_step
        nonlocal stream_token, stream_flush
        if stream and line.startswith("AQB,"):
            if stream_origin is None or stream_journal is None:
                raise ProtocolError("Unexpected stream data before start")
            batch = decode_stream_batch(line, stream_token, len(frames), stream_origin,
                                        duration_ms + (2000 // rate if aligned else 0),
                                        frames[-1].timestamp_us if frames else None)
            for frame in batch:
                stream_journal.write(json.dumps(frame.record())+"\n")
            frames.extend(batch)
            if time.monotonic() >= stream_flush:
                stream_journal.flush()
                stream_flush = time.monotonic()+0.25
            return
        if line.startswith("> "):
            sent = time.monotonic()
            if line.startswith(("> AQ_STREAM,", "> AQ_ALIGN,")):
                stream_token = int(line.split(",")[1])
            commands.append(dict(host_monotonic_s=sent, command=line[2:]))
            if active_sdo is not None and line.startswith("> AQ_READ,"):
                active_sdo.update(request_id=line.split(",")[1], host_request_monotonic_s=sent)
            if active_preparation is not None and line.startswith("> AQ_PREP,"):
                active_preparation["request_id"] = line.split(",")[1]
            if line.startswith("> AQ_DISABLE,"):
                disable_request_id = line.split(",")[1]
            if line.startswith("> AQ_STATUS,"):
                status_request_id = line.split(",")[1]
                preparation_offer = None
        elif active_sdo is not None and line.startswith(("AQ_SDO_CAN,", "AQ_SDO_TRACE,")):
            sdo_diagnostic(line, active_sdo)
        elif line.startswith("AQ_PREP_INFO,"):
            parts = line.split(",")
            if parts[1:3] == ["3", status_request_id]:
                if len(parts) != 5:
                    raise ProtocolError("Invalid preparation summary")
                count, dropped = map(int, parts[3:])
                if not 0 <= count <= PREPARATION_CAPACITY or dropped < 0:
                    raise ProtocolError("Invalid preparation count")
                preparation_offer = count, dropped
        elif line.startswith("AQ_PREP_CAN,"):
            parts = line.split(",")
            if len(parts) >= 5 and parts[1] == "3" and parts[3] in ("before", "after"):
                phase = "can_" + parts[3]
                snapshot = dict(field.split("=", 1) for field in parts[4:] if "=" in field)
                if active_preparation is not None and parts[2] == active_preparation.get("request_id"):
                    active_preparation[phase] = snapshot
                elif disable_trace is not None and parts[2] == disable_request_id:
                    pending_disable_step[phase] = snapshot
        elif disable_trace is not None and line.startswith("AQ_DISABLE_STEP,"):
            parts = line.split(",")
            if parts[1:3] == ["3", disable_request_id]:
                sequence = len(disable_trace["transactions"])
                pending_disable_step.update(preparation_record(parts[3:], sequence))
                disable_trace["transactions"].append(pending_disable_step)
                pending_disable_step = {}
        if active_diagnostic and line.startswith("TIVA_CAN_STATUS,"):
            diagnostics[active_diagnostic] = dict(
                field.split("=", 1) for field in line.split(",")[1:] if "=" in field)
        if line.startswith(("STUDIO_LINK_FAULT,", "STUDIO_BOOT,")):
            events.append(("link", line))

    connection = Connection(log)

    def wait_response():
        while (result := connection.poll()) is None:
            time.sleep(0.001)
        return result.value

    def request(verb, *args, timeout=5):
        connection.request(
            lambda ident: ",".join(map(str, (verb, ident, *args))),
            lambda line, ident: _response_parts(line, ident)[3:], timeout)
        return wait_response()

    def read_request(index, sub, record):
        nonlocal active_sdo
        active_sdo = record
        try:
            return request("AQ_READ", index, sub)
        finally:
            active_sdo = None

    def retrieve_preparation():
        nonlocal active_preparation
        if preparation_offer is None:
            return
        count, dropped = preparation_offer
        records = []
        quality["preparation"] = {"recorded_transactions": count, "dropped": dropped,
                                  "transactions": records}
        for sequence in range(count):
            active_preparation = {"sequence": sequence, "can_before": None, "can_after": None}
            records.append(active_preparation)
            try:
                active_preparation.update(preparation_record(request("AQ_PREP", sequence), sequence))
            finally:
                active_preparation = None

    def expect_ok(verb, *args, timeout=5):
        if request(verb, *args, timeout=timeout) != ["AQ_OK"]:
            raise ProtocolError("Unexpected qualification response")

    def drain_stream(timeout):
        deadline = time.monotonic()+timeout
        next_ping = 0.0
        next_report = time.monotonic()+1
        while time.monotonic() < deadline:
            connection.poll()
            tick = time.monotonic()
            if tick >= next_ping:
                parts = request("AQ_STREAM_PING", stream_token, timeout=2)
                if len(parts) != 11 or parts[0] != "AQ_STREAM_STATE":
                    raise ProtocolError("Invalid stream state")
                running, sent, count, peak, ack, tec, rec, tx_ok, fault, overrun = map(int, parts[1:])
                if (running not in (0,1) or not 0 <= len(frames) <= sent <= count <= STREAM_MAX_FRAMES
                        or not count-sent <= peak <= CAPACITY or min(ack, tx_ok) < 0
                        or not 0 <= tec <= 255 or not 0 <= rec <= 127
                        or fault not in (0,1) or overrun not in (0,1)):
                    raise ProtocolError("Invalid stream counters")
                stream_diagnostics.append(dict(host_monotonic_s=tick, active=running, enqueued=sent,
                    captured=count, peak_ring_frames=peak, ack=ack, tec=tec, rec=rec,
                    tx_ok=tx_ok, fault=fault, rx_overrun=overrun))
                if not running and sent == count and len(frames) == count:
                    return
                next_ping = tick+0.25
            if tick >= next_report:
                print(f"Streaming: {len(frames)} CAN frames received", flush=True)
                next_report = tick+1
            time.sleep(0.001)
        raise ProtocolError("Stream did not drain before deadline")

    try:
        connection.connect(port)
        wait_response()
        if "AQ1" not in connection.capabilities:
            raise ProtocolError("Connected firmware did not advertise AQ1")
        if hybrid:
            # Fail before any guarded disable or timer writes on old firmware.
            expect_ok("AQ_HYBRID_INFO")
        if stream:
            expect_ok("AQ_STREAM_INFO")
        if aligned:
            expect_ok("AQ_ALIGN_INFO")
        if not capture:
            discovered = request("BUS_SCAN", timeout=10)
            if len(discovered) < 2 or discovered[0] != "NODES":
                raise ProtocolError("Invalid bus discovery response")

            count = int(discovered[1])
            if len(discovered) != 2 + 2 * count:
                raise ProtocolError("Incomplete bus discovery response")

            nodes = tuple(int(n) for n in discovered[2::2])
            if node not in nodes:
                raise ProtocolError(f"Node {node} not detected")

            if request("SELECT_NODE", node) != ["SELECTED", str(node)]:
                raise ProtocolError("Node selection failed")

        expect_ok("AQ_OPEN", node)
        survey(read_request, node, objects)
        if capture:
            quality.update(plan_capture(rate, duration_ms, objects, timer, hybrid=hybrid, stream=stream, aligned=aligned))
            quality["requested_timer_test"] = list(timer) if timer else None
            if prepare_disable:
                disable_trace = {"transactions": []}
                pending_disable_step = {}
                quality["guarded_disable"] = disable_trace
                try:
                    expect_ok("AQ_DISABLE", int(torque_inhibited), 1, timeout=45)
                except (OSError, ValueError, KeyboardInterrupt) as exc:
                    reason = str(exc) or type(exc).__name__
                    disable_trace["result"] = quality["terminal_reason"] = reason
                    raise
                else:
                    disable_trace["result"] = "VERIFIED"
                finally:
                    if pending_disable_step:
                        disable_trace["partial_transaction"] = pending_disable_step
            active_diagnostic = "before"
            expect_ok("AQ_DIAG")
            try:
                if stream:
                    stream_journal = (output / "stream_frames.jsonl").open("x", encoding="utf-8", newline="\n")
                    parts = request("AQ_ALIGN" if aligned else "AQ_STREAM", rate, duration_ms, quality["planned_can_frames_per_second"],
                                    1, *timer)
                    if len(parts) != 2 or parts[0] != "AQ_STREAM_READY":
                        raise ProtocolError("Invalid stream start")
                    stream_origin = int(parts[1])
                    if not 0 < stream_origin < 2**63 - STREAM_MAX_MS*1000:
                        raise ProtocolError("Invalid stream origin")
                    quality["started_us"] = stream_origin
                    quality["terminal_reason"] = "STREAM_TERMINAL_UNVERIFIED"
                else:
                    expect_ok("AQ_HYBRID" if hybrid else "AQ_START", rate, duration_ms, quality["planned_can_frames_per_second"],
                              1, *(timer or ()))
            except DeviceError as exc:
                reason = str(exc)
                quality["terminal_reason"] = reason
                try:
                    status = decode_status(request("AQ_STATUS"), stream=stream)
                    quality.update(status)
                    if status["terminal_reason"] != reason:
                        quality["reported_status_reason"] = status["terminal_reason"]
                        quality["terminal_reason"] = reason
                    retrieve_preparation()
                except (OSError, ValueError) as diagnostic_error:
                    events.append(("preparation_diagnostics_partial", str(diagnostic_error)))
                raise
            capture_started = True
            if stream:
                drain_stream(duration_ms/1000+5)
            else:
                time.sleep(duration_ms / 1000 + 0.02)
            deadline = time.monotonic() + 2
            while True:
                parts = request("AQ_STATUS")
                if len(parts) != 11 or parts[0] != "AQ_STATUS" or parts[5] != "CAPTURING":
                    quality.update(decode_status(parts, stream=stream))
                    break
                if time.monotonic() > deadline:
                    raise ProtocolError("Capture did not reach a terminal state")
                time.sleep(0.02)
            events.append(("capture_terminal", quality["terminal_reason"]))
            active_diagnostic = "after"
            expect_ok("AQ_DIAG")
            if stream:
                if quality["started_us"] != stream_origin or any(
                        not stream_origin <= f.timestamp_us < quality["ended_us"] for f in frames):
                    raise ProtocolError("Stream timestamps do not match terminal status")
                if quality["timer_test"] is None or quality["timer_test"]["restoration"] != "VERIFIED":
                    raise ProtocolError("Stream timer restoration unverified")
                quality["stream_integrity_verified"] = (
                    quality["mcu_frame_count"] == len(frames) and
                    quality["mcu_capture_dropped_minimum"] == 0)
            else:
                pull_frames(request, quality, frames, events)
            retrieve_preparation()
            if quality["terminal_reason"] != "COMPLETE":
                raise ProtocolError(quality["terminal_reason"])
        expect_ok("AQ_CLOSE")
        if hybrid:
            maps = pdo_maps(objects)
            rows = [frame_row(f, node, quality["started_us"], maps.get(f.can_id), hybrid=True)
                    for f in frames]
            slots, alignment_errors = capture_slots(rows, quality["started_us"], quality, node)
            if (alignment_errors or not slots or not all(r["all_signals_valid"] for r in slots)
                    or quality["mcu_frame_count"] != len(frames)
                    or quality["mcu_capture_dropped_minimum"]):
                raise ProtocolError("HYBRID_INCOMPLETE_DATA")
        return 0
    except KeyboardInterrupt:
        events.append(("partial", "operator interrupted qualification"))
        if capture_started and connection.connected and not connection.pending:
            try:
                expect_ok("AQ_CLOSE")
                if stream:
                    drain_stream(5)
                quality.update(decode_status(request("AQ_STATUS"), stream=stream))
                if "preparation" not in quality:
                    retrieve_preparation()
                if not stream and quality["started_us"] is not None and not frames:
                    active_diagnostic = "after"
                    expect_ok("AQ_DIAG")
                    pull_frames(request, quality, frames, events)
            except (OSError, ValueError, KeyboardInterrupt) as exc:
                events.append(("stop_or_retrieval_interrupted", str(exc) or type(exc).__name__))
        return 1
    except (OSError, ValueError) as exc:
        events.append(("partial", str(exc) or type(exc).__name__))
        print(f"Qualification ended early: {exc or type(exc).__name__}", file=sys.stderr)
        return 1
    finally:
        try:
            connection.close()
        finally:
            if stream_journal is not None:
                stream_journal.close()
            if stream:
                write_csv(output / "stream_diagnostics.csv", [
                    "host_monotonic_s", "active", "enqueued", "captured", "peak_ring_frames",
                    "ack", "tec", "rec", "tx_ok", "fault", "rx_overrun"], stream_diagnostics)
                quality["stream_peak_ring_frames"] = max(
                    (r["peak_ring_frames"] for r in stream_diagnostics), default=None)
                quality.setdefault("stream_integrity_verified", False)
            export(output, node, objects, frames, commands, events, diagnostics, quality)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--node", type=int, default=5, choices=range(1, 127), metavar="1..126")
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    parser.add_argument("--capture", action="store_true", help="Record a stationary PDO window")
    parser.add_argument("--hybrid", action="store_true",
                        help="Add MCU-paced current, voltage and PWM reads to stationary PDO capture")
    parser.add_argument("--stream", action="store_true", help="Finite stationary hybrid streaming (up to 60 s)")
    parser.add_argument("--aligned", action="store_true", help="PDO-anchored stationary streaming (experimental)")
    parser.add_argument("--torque-inhibited", action="store_true",
                        help="Confirm independent physical torque inhibition")
    parser.add_argument("--prepare-disable", action="store_true",
                        help="Authorize one guarded disable if the drive qualifies for cold entry")
    parser.add_argument("--rate", type=int, choices=RATES, default=10)
    parser.add_argument("--duration-ms", type=int, default=400)
    parser.add_argument("--test-timer", nargs=2, type=int, metavar=("TPDO", "MS"),
                        help="Explicitly authorize one temporary timer change on TPDO 1 or 3")
    args = parser.parse_args(argv)
    if args.aligned and not args.stream:
        parser.error("--aligned requires --stream")
    if args.stream and (not args.hybrid or tuple(args.test_timer or ()) != (3, 1000 // args.rate)):
        parser.error("--stream requires --hybrid and --test-timer 3 with matching period")
    if args.hybrid and (not args.capture or args.rate not in HYBRID_RATES):
        parser.error("--hybrid requires --capture and rate 10, 50 or 100")
    if args.capture and not args.torque_inhibited:
        parser.error("--capture requires independent inhibition confirmed with --torque-inhibited")
    if args.prepare_disable and (not args.capture or not args.torque_inhibited):
        parser.error("--prepare-disable requires --capture and --torque-inhibited")
    if args.test_timer and (not args.capture or args.test_timer[0] not in (1, 3)
                            or not 1 <= args.test_timer[1] <= 1000):
        parser.error("--test-timer requires --capture and TPDO 1 or 3 with 1..1000 ms")
    try:
        return run(args.port, args.node, args.output, capture=args.capture,
                   rate=args.rate, duration_ms=args.duration_ms, timer=args.test_timer,
                   prepare_disable=args.prepare_disable, torque_inhibited=args.torque_inhibited,
                   hybrid=args.hybrid, stream=args.stream, aligned=args.aligned)
    except OSError as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
