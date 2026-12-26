from collections import deque
from dataclasses import replace
from pathlib import Path
from time import monotonic_ns, time_ns

import pytest

from robot_studio.communication import connection, protocol
from robot_studio.modules.experiments.analysis import Pair, sampling, step_response, tracking
from robot_studio.modules.experiments.profiles import mode7_regression_offset, preview, waypoint_csv
from robot_studio.modules.experiments.session import ExperimentSession
from robot_studio.modules.experiments.storage import Recorder, analyze, export_run, iter_samples, json_file
from robot_studio.modules.experiments.telemetry import OBSERVATION_WIDTHS, Sample, firmware_sample


def test_profile_references_rates_and_limits(tmp_path):
    specification = {"mode": 1, "unit": "counts", "initial": 10,
                     "steps": [{"duration_ms": 10, "target": 4, "reference": "previous_target"},
                               {"duration_ms": 30, "target": -2, "reference": "experiment_start"}]}
    points, summary = preview(specification)
    assert [(p.time_ms, p.value) for p in points] == [(0, 10), (0, 14), (10, 14), (10, 8), (40, 8)]
    assert summary["position_travel_counts"] == 10
    with pytest.raises(ValueError, match="travel"):
        preview({**specification, "preview_max_travel": 9})
    for invalid in (float("inf"), float("nan"), True, 2**31):
        with pytest.raises(ValueError):
            preview({**specification, "steps": [{"target": invalid, "duration_ms": 1}]})
    with pytest.raises(ValueError):
        preview({**specification, "unit": "degrees"})
    _, summary = preview({"mode": 3, "unit": "velocity_raw", "initial": 100,
                          "steps": [{"target": -100, "ramp_ms": 500, "duration_ms": 1000}]})
    assert summary["peak_reference_rate_per_s"] == 400
    table = tmp_path / "profile.csv"
    table.write_text("time_ms,position_counts\n0,-20\n2000,20\n4000,-20\n")
    spline, summary = preview(waypoint_csv(table))
    assert spline[0].value == spline[-1].value == -20
    assert summary["peak_reference_rate_per_s"] == 30
    table.write_text("time_ms,position_counts\n0,20\n2,10\n2,20\n")
    with pytest.raises(ValueError):
        waypoint_csv(table)


def test_regression_cycle_signs_and_integer_rounding():
    assert [mode7_regression_offset(i) for i in
            (0, 400, 650, 900, 1150, 1400, 1900, 2400, 2900, 3400, 3900, 4400, 4799)] == [
        0, 0, 2560, 8192, 13824, 16384, 8192, 0, -8192, -16384, -8192, 0, 0]


def observation_line(age=20, token=13, sequence=1):
    values = (token, sequence, 5, 7, 3, 100, 2**32 + 100, age, 600, age, 0xFFFFFFFF, 1000,
              0xFFFFFFFE, 0xFFFD, 0x437, 0, 0xFFFFFFFC, 2)
    return "STUDIO_TEL,1," + "".join(f"{value:0{width}x}" for value, width in zip(values, OBSERVATION_WIDTHS))


def test_observation_timestamps_signed_and_stale():
    sample = firmware_sample("run", 5, 7, 13, observation_line(), 9, 7)
    assert sample.actual_position == -2 and sample.actual_velocity == -3
    assert sample.reference_position == -4
    assert sample.position_time_us == 2**32 + 80
    assert sample.velocity_time_us == 2**32 - 500
    assert sample.voltage_raw is None and sample.firmware_dropped_total == 2
    assert firmware_sample("run", 5, 7, 13, observation_line(age=600_000), 9, 7).validity == "stale"
    with pytest.raises(ValueError, match="match"):
        firmware_sample("run", 5, 7, 14, observation_line(), 9, 7)
    with pytest.raises(ValueError, match="Malformed"):
        firmware_sample("run", 5, 7, 13, observation_line()[:-1], 9, 7)


def test_metrics_irregular_gapped_negative_and_unfinished():
    rows = [Pair(0, 10, 8, 0), Pair(0.1, 10, 8, 1), Pair(0.4, 10, 8, 3),
            Pair(0.6, 10, 8, 4)]
    result = tracking(rows, 0.3)
    assert result["rmse"] == result["mae"] == 2
    assert result["integrated_coverage_s"] == pytest.approx(0.3)
    assert result["iae"] == pytest.approx(0.6)
    assert result["ise"] == pytest.approx(1.2)
    assert sampling([0, 0.1, 0.4])["maximum_interval_s"] == pytest.approx(0.3)

    step = [Pair(k / 10, -10, position, k)
            for k, position in enumerate((0, -2, -6, -9, -10.1, -10, -10))]
    result = step_response(step, 0, 0.6, 0, -10, 0.15, 0.15, True)
    assert result["rise_s"] == pytest.approx(0.2)
    assert result["settling_s"] == pytest.approx(0.4)
    assert result["overshoot_percent"] == pytest.approx(1)
    assert step_response(step, 0, 0.6, 0, -10, 0.15, 0.15, False)["availability"] == "insufficient data"
    assert step_response(step[:2] + step[3:], 0, 0.6, 0, -10, 0.15, 0.15, True)["availability"] == "insufficient data"


def test_recorded_fault_stays_authoritative_and_export_reopens(tmp_path):
    session = ExperimentSession(tmp_path)
    token = session.begin({"node": 5, "mode": 7, "name": "Regression", "type": "fixed regression"}, "MODE_PREPARE")
    run = session.recorder
    state = protocol.ModeState(5, 7, 4800, 4800, 0, 0, 0x414, "NONE")
    session.observe("status", state, monotonic_ns(), time_ns())
    assert session.terminal is None
    session.observe("raw", "> MODE_PREPARE,1,7", monotonic_ns(), time_ns())
    session.observe("raw", observation_line(token=token, sequence=0), monotonic_ns(), time_ns())
    session.observe("raw", "MODE7_STREAM,COMPLETE,cycles=4800", monotonic_ns(), time_ns())
    session.observe("status", replace(state, state=6, reason="MODE7_EXIT_VELOCITY"), monotonic_ns(), time_ns())
    session.observe("raw", "MODE7_PASSIVE_VEL,t_observed_us=100,pos=-2,vel=-3,raw=0000fffd",
                    monotonic_ns(), time_ns())
    session.finish("interrupted", "Disconnected")
    assert run.done.wait(3) and run.error is None
    metrics = json_file(run.path / "metrics.json")
    assert metrics["firmware_result"]["state"] == "fault"
    assert metrics["trajectory_completion_percent"] == 100
    assert metrics["position_tracking"]["rmse"] == 2
    assert [r["source"] for r in iter_samples(run.path)] == ["MODE_OBSERVE1", "MODE_STATE", "MODE7_PASSIVE_VEL"]
    target = tmp_path / "export"
    target.mkdir()
    reopened = export_run(run.path, target)
    before = (reopened / "telemetry.csv").read_bytes()
    assert analyze(reopened, metrics["firmware_result"])["firmware_result"]["state"] == "fault"
    assert (reopened / "telemetry.csv").read_bytes() == before


def test_recorder_backpressure_and_interrupted_run(tmp_path, monkeypatch):
    # Delay the consumer so the host queue is deliberately full.
    from threading import Event
    original = Recorder._write
    release = Event()
    monkeypatch.setattr(Recorder, "_write", lambda recorder: (release.wait(3), original(recorder)))
    run = Recorder(tmp_path, {"node": 5, "mode": 7, "name": "Backpressure", "type": "fixed regression"},
                   [("time_ms", "position")], queue_size=1)
    sample = Sample(run.run_id, 5, 7, "MODE_STATE", "running", 1, 1)
    assert run.offer("sample", sample)
    assert not run.offer("sample", sample)
    run.finish({"state": "interrupted", "reason": "host link lost", "authoritative": False})
    release.set()
    assert run.done.wait(3) and run.error is None
    manifest = json_file(run.path / "manifest.json")
    assert manifest["capture_state"] == "incomplete" and manifest["queue_drops"]["sample"] == 1


def test_optional_handshake_and_status_are_correlated(monkeypatch):
    monkeypatch.setattr(connection, "available_ports", lambda: ["test"])
    monkeypatch.setattr(connection.secrets, "randbelow", lambda _: 100)

    class Transport:
        def __init__(self, port):
            self.rx = deque()

        def send_line(self, line):
            if line.startswith("HELLO"):
                self.rx.extend(("STUDIO_CAP,3,99,IGNORED", "STUDIO_CAP,3,101,MODE_OBSERVE1",
                                "STUDIO,3,101,READY"))
            else:
                self.rx.extend((observation_line(), "STUDIO,3,101,MODE_STATE,3,7,100,4800,0,0,55,NONE"))

        def poll_line(self):
            return self.rx.popleft() if self.rx else None

        def close(self):
            pass

    monkeypatch.setattr(connection, "SerialTransport", Transport)
    conn = connection.Connection(lambda _: None)
    conn.connect("test")
    assert conn.poll() is not None
    assert conn.capabilities == {"MODE_OBSERVE1"}
    assert protocol.mode_command(101, "STATUS") == "MODE_STATUS,101"
    assert protocol.mode_command(101, "STATUS", observation_token=13) == "MODE_STATUS,101,13"
    conn.request(lambda request_id: protocol.mode_command(request_id, "STATUS", observation_token=13),
                 protocol.parse_mode_state, 1)
    assert conn.poll().value.mode == 7
    conn._transport.rx.append("STUDIO_BOOT,3")
    with pytest.raises(protocol.ProtocolError, match="reset"):
        conn.poll()
    assert not conn.connected and not conn.capabilities

def test_storage_failure_is_reported(tmp_path):
    root_file = tmp_path / "file"
    root_file.write_text("occupied")
    run = Recorder(root_file, {"node": 1, "mode": 1, "name": "Storage failure", "type": "fixed regression"}, [])
    assert run.done.wait(3)
    assert run.error
    assert not run.offer("raw", {"line": "dropped by failed writer"})


def test_offscreen_preview_and_prepare_invalidation(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from robot_studio.modules.experiments.view import ExperimentsView
    from robot_studio.modules.mode_testing.view import ModeTestingView

    app = QApplication.instance() or QApplication([])
    mode_view = ModeTestingView()
    view = ExperimentsView(ExperimentSession(tmp_path), mode_view)
    mode_view.set_context(5, True)
    mode_view._session.initialized(mode_view.settings())
    mode_view.show_mode_state(protocol.ModeState(2, 1, 0, 10, 0, 0, 0, "NONE"))
    mode_view.mark_prepared(protocol.ModeState(2, 1, 0, 10, 0, 0, 0, "NONE"), mode_view.prepare_args())
    view.set_context(5, True, False, 2, set())
    assert mode_view.start_button.isEnabled()
    assert "Legacy status" in view.context.text()
    old_timeout = mode_view.settling_inputs["timeout_ms"].value()
    mode_view.settling_inputs["timeout_ms"].setValue(old_timeout + 100)
    mode_view.settling_inputs["timeout_ms"].setValue(old_timeout)
    assert not mode_view.start_button.isEnabled()
    view._preview()
    assert view.preview_plot.chart().series()
    view.pause.setChecked(True)
    assert view._replays == []
    view.close()
    mode_view.close()
    app.processEvents()


def test_portable_wire_and_preview_against_c(tmp_path):
    import shutil
    import subprocess

    compiler = shutil.which("gcc")
    if compiler is None:
        pytest.skip("Native GCC is required for cross-language tests")
    studio = Path(__file__).resolve().parents[1]
    motor = studio / "firmware/components/motor_service"
    wire = studio / "firmware/components/studio_protocol"
    vector = tmp_path / "vectors.c"
    vector.write_text(
        '#include "motion_profile.h"\n#include <stdio.h>\n'
        'int main(void) { MotionProfile p={16384,2000,800,1}; '
        'for (unsigned i=0;i<motion_profile_total_cycles(&p);++i) '
        'printf("%ld\\n",(long)motion_profile_offset(&p,i)); return 0; }\n'
    )
    executable = tmp_path / "check_profile.exe"
    subprocess.run([compiler, "-std=gnu99", f"-I{motor / 'include'}", str(vector),
                    str(motor / "motion_profile.c"), "-o", str(executable)], check=True)
    generated = subprocess.check_output([str(executable)], text=True)
    assert [int(line) for line in generated.splitlines()] == [
        mode7_regression_offset(cycle) for cycle in range(4800)]

    executable = tmp_path / "check_wire.exe"
    subprocess.run([compiler, "-std=gnu99", "-D__USE_MINGW_ANSI_STDIO=1",
                    f"-I{motor / 'include'}", f"-I{wire / 'include'}", f"-I{studio.parent / 'CANComm'}",
                    str(studio / "tests/test_studio_observation.c"), str(wire / "studio_protocol.c"),
                    "-o", str(executable)], check=True)
    lines = subprocess.check_output([str(executable)], text=True).splitlines()
    assert lines[1:11] == ["STUDIO_CAP,3,11,MODE_OBSERVE1", "STUDIO_CAP,3,11,MODE_OBSERVE20",
                          "STUDIO_CAP,3,11,MODE_OBSERVE_AUX1", "STUDIO_CAP,3,11,MODE3_PROFILE1",
                          "STUDIO_CAP,3,11,MODE3_SPEED166", "STUDIO_CAP,3,11,MODE3_SPEED1494",
                          "STUDIO_CAP,3,11,JOINT_LIMITS1", "STUDIO_CAP,3,11,BUS_SCAN1",
                          "STUDIO_CAP,3,11,RUN_CAN1", "STUDIO,3,11,READY"]
    assert [line for line in lines if line.startswith(("STUDIO,3,31", "STUDIO,3,32", "STUDIO,3,33", "STUDIO,3,34"))] == [
        "STUDIO,3,31,NODES,2,4,5,6,127", "STUDIO,3,32,SELECTED,4", "STUDIO,3,33,ERR,BUS_SCAN_FIRST"]
    # Every speed gets an answer: the top speed is stored, a higher one is refused by name.
    assert [line for line in lines if line.startswith(("STUDIO,3,22", "STUDIO,3,28", "STUDIO,3,29", "STUDIO,3,30"))] == [
        "STUDIO,3,22,ERR,PROFILE_SPEED_RANGE", "STUDIO,3,30,ERR,PROFILE_SPEED_RANGE",
        "STUDIO,3,28,PROFILE,1,3000", "STUDIO,3,29,PROFILE,2,6000"]


def test_connected_status_failure_seals_capture(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from robot_studio.main_window import MainWindow

    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        window.experiments.begin(
            {"node": 5, "mode": 3, "name": "Status failure", "type": "fixed regression"}, "MODE_START")
        recorder = window.experiments.recorder
        window._failed("mode_status", "MODE_STATUS failed", True)
        assert not window.experiments.capturing
        assert recorder.done.wait(3)
        manifest = json_file(recorder.path / "manifest.json")
        assert manifest["capture_state"] == "incomplete"
        assert manifest["firmware_result"]["reason"] == "MODE_STATUS failed"
    finally:
        window.close()
        app.processEvents()


def test_cached_stationary_and_terminal_frames_retain_original_time():
    def frame(state, mode, age):
        fields = (13, 2, 5, mode, state, 0, 1_000_000, age, age,
                  age, age, 0xFFFFFFFF, 100, 0, 0x0414, 8000, 0, 0)
        return "STUDIO_TEL,1," + "".join(
            f"{value:0{width}x}" for value, width in zip(fields, OBSERVATION_WIDTHS)
        )

    for state, mode, phase in ((1, 0, "initialized"), (2, 7, "prepared"),
                               (5, 7, "completed"), (6, 7, "fault"), (7, 7, "stopped")):
        row = firmware_sample("run", 5, mode, 13, frame(state, mode, 500_000), 1, 2)
        assert row.phase == phase
        assert row.position_time_us == 500_000 and row.validity == "stale"
        assert row.reference_position is None


def test_terminal_reply_survives_fragmented_diagnostic_burst(monkeypatch):
    from robot_studio.communication.serial_transport import SerialTransport

    class Bytes:
        def __init__(self):
            self.rx = bytearray()
            self.answer = True

        @property
        def in_waiting(self):
            return len(self.rx)

        def read(self, size):
            size = min(size, 39)  # exercise a split line over several polls
            result = bytes(self.rx[:size])
            del self.rx[:size]
            return result

        def write(self, data):
            command, request_id = data.decode().strip().split(",")[:2]
            if command == "HELLO":
                self.rx.extend(f"STUDIO,3,{request_id},READY\r\n".encode())
            elif self.answer:
                self.rx.extend(("MODE7_TRANSPORT_DETAIL," + "a" * 200 + "\r\n").encode() * 32)
                self.rx.extend(f"STUDIO,3,{request_id},MODE_STATE,6,7,4800,4800,75549,0,1076,MODE7_STATIONARY_VELOCITY\r\n".encode())
            return len(data)

        def close(self):
            pass

    bytes_link = Bytes()
    link = SerialTransport.__new__(SerialTransport)
    link._serial = bytes_link
    link._buffer = bytearray()
    monkeypatch.setattr(connection, "SerialTransport", lambda _: link)
    monkeypatch.setattr(connection, "available_ports", lambda: ["test"])
    now = [0]
    monkeypatch.setattr(connection.time, "monotonic", lambda: now[0])
    received = []
    conn = connection.Connection(received.append)
    conn.connect("test")
    assert conn.poll() is not None
    conn.request(lambda rid: protocol.mode_command(rid, "STATUS"), protocol.parse_mode_state, 5)
    result = None
    for _ in range(250):
        now[0] += 0.01
        if (result := conn.poll()) is not None:
            break
    assert result.value.state == 6 and result.value.reason == "MODE7_STATIONARY_VELOCITY"
    assert sum(line.startswith("MODE7_TRANSPORT_DETAIL") for line in received) == 32

    bytes_link.answer = False
    conn.request(lambda rid: protocol.mode_command(rid, "STATUS"), protocol.parse_mode_state, 5)
    now[0] += 5
    with pytest.raises(TimeoutError, match="controller response"):
        conn.poll()
    assert not conn.connected


def test_manual_profile_arithmetic_at_representative_scales(tmp_path):
    _, summary = preview({"mode": 7, "unit": "counts",
                          "steps": [{"target": 10000, "duration_ms": 2000}]})
    assert summary["position_travel_counts"] == 10000
    assert summary["peak_reference_rate_per_s"] == 7500
    assert summary["peak_segment_acceleration_counts_s2"] == 15000
    table = tmp_path / "waypoints.csv"
    table.write_text("time_ms,position_counts\n0,0\n1000,0\n2000,8192\n3000,8192\n"
                     "6000,0\n7000,-8192\n9000,-8192\n10000,0\n12000,0\n")
    config = waypoint_csv(table)
    points, summary = preview(config)
    assert (min(p.value for p in points), max(p.value for p in points)) == (-8192, 8192)
    assert (summary["duration_ms"], summary["displacement_counts"], summary["position_travel_counts"]) == (
        12000, 0, 32768)
    _, repeated = preview({**config, "repeats": 2})
    assert (repeated["duration_ms"], repeated["position_travel_counts"]) == (24000, 65536)
    with pytest.raises(ValueError, match="travel"):
        preview({**config, "repeats": 2, "preview_max_travel": 65535})
    steps = [{"target": target, "duration_ms": duration, "ramp_ms": ramp}
             for target, duration, ramp in ((40, 2000, 400), (0, 2000, 400), (-50, 2500, 500),
                                            (0, 2000, 500), (50, 2500, 500), (0, 2500, 500))]
    velocity = {"mode": 3, "unit": "velocity_raw", "steps": steps}
    _, summary = preview(velocity)
    assert (summary["duration_ms"], summary["peak_reference_rate_per_s"]) == (13500, 100)
    with pytest.raises(ValueError, match="Ramp"):
        preview({**velocity, "steps": [{**steps[0], "ramp_ms": 2001}]})
