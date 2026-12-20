"""Offline activity import and deterministic demonstration runs."""
from dataclasses import asdict
from datetime import datetime, timezone
from math import exp, pi, sin, cos
from pathlib import Path
import re

from ...communication.protocol import MotorSettings, ProtocolError, parse_detection, parse_initialized, parse_mode_state
from .storage import Recorder, history
from .telemetry import Sample, STATES, diagnostic, firmware_sample, shutdown_sample, signed, status_sample

MAX_ACTIVITY_BYTES = 16 * 1024 * 1024
DEMONSTRATIONS = (
    ("Position step response", 1, False, False),
    ("Velocity step response", 3, False, False),
    ("Interpolated trajectory", 7, False, False),
    ("Trajectory with shutdown fault", 7, True, False),
    ("Telemetry gaps and CAN errors", 7, True, True),
)


def _save(root, configuration, created_at, result, populate):
    recorder = Recorder(root, configuration, [("time_ms", "planned_reference")],
                        origin_ns=0, created_at=created_at)
    try:
        populate(recorder)
    except Exception:
        recorder.finish({"state": "interrupted", "reason": "Offline processing error", "authoritative": False})
        recorder.done.wait()
        raise
    recorder.finish(result)
    recorder.done.wait()
    if recorder.error:
        raise OSError(recorder.error)
    return recorder.path


def demonstrations(root):
    paths = []
    existing = {manifest["name"]: path for path, manifest in history(root)
                if manifest.get("provenance") == "synthetic" and manifest.get("capture_state") == "complete"}
    for index, (name, mode, fault, gaps) in enumerate(DEMONSTRATIONS):
        if name in existing:
            paths.append(existing[name])
            continue
        stamp = datetime(2000, 1, 1, 12, index, tzinfo=timezone.utc)
        epoch = int(stamp.timestamp()) * 10**9
        duration = 9.6 if mode == 7 else 6
        result = {"state": "fault" if fault else "completed",
                  "reason": "SIMULATED_SHUTDOWN_VELOCITY" if fault else "SIMULATED_COMPLETE",
                  "authoritative": False, "total": 4800 if mode == 7 else 1,
                  "capture_complete": True}
        config = {"name": name, "node": None, "mode": mode, "type": "Demonstration",
                  "provenance": "synthetic", "duration_s": duration,
                  "notes": "Generated measurements and events for software demonstration.",
                  "sampling_note": "Nominal synthetic output spacing is 100 ms."}

        def populate(recorder):
            def event(name, t, **fields):
                recorder.offer("event", {"type": name, "host_monotonic_ns": int(t * 1e9),
                                         "host_wall_ns": epoch + int(t * 1e9), "fields": fields}, wait=True)

            event("DEMO_START", 0, state="running")
            event("SYNTHETIC_STEP" if mode != 7 else "SYNTHETIC_STREAM", 1, progress="active")
            event("TIVA_CAN_STATUS", 0.1, ack="0", tec="0", rec="0", ready="1", fault="0")
            for k in range(round(duration * 10) + 1):
                if gaps and (31 <= k <= 39 or 64 <= k <= 68):
                    continue
                t = k / 10
                elapsed = max(0, t - 1)
                if mode == 1:
                    ref_p, ref_v = (1000 if t >= 1 else 0), None
                    pos = round(1000 * (1 - exp(-3 * elapsed)))
                    vel = round(55 * (exp(-3 * elapsed) - exp(-14 * elapsed)))
                elif mode == 3:
                    ref_p, ref_v = None, 50 if t >= 1 else 0
                    vel = round(50 * (1 - exp(-4 * elapsed)))
                    pos = round(200 * (elapsed - 0.25 * (1 - exp(-4 * elapsed))))
                else:
                    angle = 2*pi*t/duration
                    ref_p, ref_v = round(1200 * sin(angle)), round(25 * cos(angle))
                    pos = round(1190 * sin(angle - 0.06))
                    vel = round(24 * cos(angle - 0.06))
                nano, micro = k * 100_000_000, k * 100_000
                recorder.offer("sample", Sample(
                    recorder.run_id, None, mode, "SYNTHETIC", "running", nano, epoch + nano,
                    firmware_sequence=k, firmware_time_us=micro, position_time_us=micro,
                    velocity_time_us=micro, voltage_time_us=micro, actual_position=pos,
                    actual_velocity=vel, reference_position=ref_p, reference_velocity=ref_v,
                    voltage_raw=7950 - abs(vel), current_raw=30 + abs(vel // 2), statusword=0x437,
                    step=round(result["total"] * t / duration), validity="synthetic"), wait=True)
            if gaps:
                event("TIVA_CAN_STATUS", 4, ack="7", tec="16", rec="3", ready="1", fault="0")
                event("SIMULATED_TELEMETRY_GAP", 6.4, missing="14")
            if mode == 7:
                event("MODE7_STREAM", duration, cycles="4800", rpdo="4800", sync="4800",
                      release_max_us="74", pending="0")
                event("MODE7_FINAL_HOLD", duration, pos="0", vel="0", disable_verified="1")
                for k in range(6):
                    t = round((duration + k * 0.1) * 1e9)
                    recorder.offer("sample", Sample(
                        recorder.run_id, None, mode, "SYNTHETIC_SHUTDOWN", "after_verified_disable",
                        t, epoch + t, since_verified_disable_us=k * 100_000, actual_position=k if fault else 0,
                        actual_velocity=(0, -3, 2, 0, 0, 0)[k] if fault else 0,
                        statusword=0x414, current_raw=max(0, 8 - 2*k), validity="synthetic"), wait=True)
            event("DEMO_END", duration + (0.5 if mode == 7 else 0), **result)

        paths.append(_save(root, config, stamp.isoformat(), result, populate))
    return paths


def _activity_rows(text):
    rows = []
    for line in text.splitlines():
        if not line or line.startswith("#"):
            continue
        stamp, separator, payload = line.partition("  ")
        if not separator:
            continue
        try:
            occurred = datetime.fromisoformat(stamp)
            if occurred.tzinfo is None:
                continue
        except ValueError:
            continue
        elapsed = occurred - datetime(1970, 1, 1, tzinfo=timezone.utc)
        nanos = ((elapsed.days * 86_400 + elapsed.seconds) * 1_000_000 + elapsed.microseconds) * 1000
        rows.append((stamp, nanos, payload))
    if not rows:
        raise ValueError("Choose a Robot Studio Raw traffic export with timezone-aware timestamps.")
    return rows


def _mode_state(payload):
    fields = payload.split(",", 4)
    if len(fields) < 5 or fields[:2] != ["STUDIO", "3"] or fields[3] != "MODE_STATE":
        return None
    try:
        return parse_mode_state(payload, int(fields[2]))
    except (ProtocolError, ValueError):
        return None


def _motor_contexts(rows):
    """Recover session identity from correlated, successful readbacks."""
    node, initialization, request = None, None, None
    for _, _, payload in rows:
        if payload.startswith(("> HELLO,", "STUDIO_BOOT,", "rst:", "> APPLY_NODE,", "> SAVE_NODE,")):
            node, initialization, request = None, None, None
        fields = payload.split(",")
        command = fields[0]
        if command.startswith("> "):
            request = fields
            if command == "> DETECT":
                node, initialization = None, None
            elif command == "> MOTOR_INIT":
                initialization = None
                if len(fields) > 2 and str(node) != fields[2]:
                    node = None
        elif len(fields) >= 4 and fields[:2] == ["STUDIO", "3"] and request and len(request) >= 2 and (
                fields[2] == request[1]):
            try:
                identifier = int(fields[2])
                if request[0] == "> DETECT":
                    detection = parse_detection(payload, identifier)
                    if detection.phase in (0, 3):
                        node = detection.node
                elif request[0] == "> MOTOR_INIT" and len(request) >= 8:
                    values = tuple(map(int, request[3:8]))
                    supply = int(request[9]) if len(request) > 9 else 36
                    reply = parse_initialized(payload, identifier, int(request[2]), MotorSettings(*values, supply))
                    node, initialization = reply.node, asdict(reply)
            except (ProtocolError, ValueError):
                pass
            request = None
        yield node, initialization


def _observation(payload, run_id, mode, offset, wall):
    if not payload.startswith("STUDIO_TEL,1,"):
        return None
    packed = payload[13:]
    try:
        candidate = int(packed[16:18], 16)
        if 1 <= candidate <= 126:
            return firmware_sample(run_id, candidate, mode, int(packed[:8], 16), payload, offset, wall)
    except ValueError:
        pass
    return None


def import_activity(path, root):
    """Import single-run or multi-run Raw traffic exports as offline evidence."""
    with Path(path).open("rb") as stream:
        raw = stream.read(MAX_ACTIVITY_BYTES + 1)
    if len(raw) > MAX_ACTIVITY_BYTES:
        raise ValueError("Activity exports must be 16 MiB or smaller.")
    decoded = raw.decode("utf-8-sig")
    evictions = re.search(r"^# Captured activity lines; older lines evicted: (\d+)", decoded)
    evicted = int(evictions.group(1)) if evictions else None
    rows = _activity_rows(decoded)
    contexts = list(_motor_contexts(rows))
    starts = [i for i, row in enumerate(rows) if row[2].startswith("> MODE_START,")]
    bounds = [0]
    for prior, start in zip(starts, starts[1:]):
        prep = next((i for i in range(start-1, prior, -1) if rows[i][2].startswith("> MODE_PREPARE,")), start)
        bounds.append(prep)
    bounds.append(len(rows))
    paths = []
    for first, last in zip(bounds, bounds[1:]):
        chunk = rows[first:last]
        states = [(i, state) for i, (_, _, payload) in enumerate(chunk)
                  if (state := _mode_state(payload)) and state.mode]
        if not states:
            continue
        started = next((i for i, row in enumerate(chunk) if row[2].startswith("> MODE_START,")), 0)
        running = next(((i, state) for i, state in states if i >= started and state.state == 3), None)
        mode = running[1].mode if running else states[-1][1].mode
        first_status = running[0] if running else next(i for i, state in states if state.mode == mode)
        terminal = next((state for i, state in states if i >= first_status and state.mode == mode and
                         state.state in (5, 6, 7)), None)
        node, init = contexts[first + first_status]
        candidates = {sample.node for _, wall, payload in chunk
                      if (sample := _observation(payload, "", mode, 0, wall)) is not None}
        candidates.update(n for n, _ in contexts[first+first_status:last] if n is not None)
        if node is not None:
            candidates.add(node)
        node = next(iter(candidates)) if len(candidates) == 1 else None
        if init and init["node"] != node:
            init = None
        stamps = [row[1] for row in chunk]
        origin = stamps[0]
        config = {"name": f"{Path(path).stem} · {len(paths) + 1}", "node": node,
                  "mode": mode, "type": "Imported activity", "provenance": "historical activity",
                  "source_filename": Path(path).name, "initialization": init,
                  "sampling_note": "Wall-clock capture timing. Legacy snapshots have unknown freshness and sample loss."
                                   + (f" Export reports {evicted} evicted lines." if evicted is not None else ""),
                  "export_evicted_lines": evicted,
                  "capture_duration_s": (max(stamps) - min(stamps)) / 1e9}
        result = {"state": STATES[terminal.state] if terminal else "unknown",
                  "reason": terminal.reason if terminal else "No terminal MODE_STATE in supplied export",
                  "authoritative": False, "capture_complete": bool(terminal) and not evicted}
        if terminal:
            result.update(total=terminal.total, step=terminal.step, reported_by="MODE_STATE")
            if terminal.state == 6:
                result.update(fault_position=signed(terminal.position, 32), fault_velocity=signed(terminal.velocity, 16))
        elif mode == 7:
            stream = next((payload.split(",")[1] for _, _, payload in reversed(chunk)
                           if payload.startswith("MODE7_STREAM,MODE7_")), None)
            if stream:
                result.update(state="fault", reason=stream, reported_by="MODE7_STREAM",
                              total=running[1].total if running else None)

        def populate(recorder):
            for i, (stamp, wall, payload) in enumerate(chunk):
                offset = wall - origin
                recorder.offer("raw", {"original_timestamp": stamp, "host_wall_ns": wall,
                                       "host_monotonic_ns": offset, "line": payload}, wait=True)
                state = _mode_state(payload)
                entry = diagnostic(payload, offset, wall)
                sample = None
                if i == started and payload.startswith("> MODE_START,"):
                    kind = "HISTORICAL_START_REQUEST"
                elif payload.startswith(("> HELLO,", "STUDIO_BOOT,", "rst:", "> CAN_RECOVER,")):
                    kind = "CONTROLLER_SESSION_START"
                else:
                    kind = None
                if kind:
                    entry = {"type": kind, "host_monotonic_ns": offset, "host_wall_ns": wall, "fields": {}}
                if state and state.mode == mode:
                    sample = status_sample(recorder.run_id, node, mode, state, offset, wall)
                    entry = {"type": "MODE_STATE", "host_monotonic_ns": offset, "host_wall_ns": wall,
                             "fields": {"state": STATES[state.state], "reason": state.reason,
                                        "step": state.step, "total": state.total}}
                elif entry:
                    sample = shutdown_sample(recorder.run_id, node, mode, entry)
                else:
                    sample = _observation(payload, recorder.run_id, mode, offset, wall)
                if entry:
                    entry["original_timestamp"] = stamp
                    recorder.offer("event", entry, wait=True)
                if sample:
                    recorder.offer("sample", sample, wait=True)

        target = _save(root, config, chunk[0][0], result, populate)
        if len(bounds) == 2:
            (target / "source_activity_log.txt").write_bytes(raw)
        else:
            content = "".join(f"{stamp}  {payload}\n" for stamp, _, payload in chunk)
            (target / "source_activity_log.txt").write_text(content, encoding="utf-8")
        paths.append(target)
    if not paths:
        raise ValueError("The export has no supported protocol v3 MODE_STATE observations.")
    return paths
