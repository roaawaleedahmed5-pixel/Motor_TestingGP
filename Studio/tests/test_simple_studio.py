"""Simple Test page, current/PWM recording and the MATLAB CSV. No hardware."""
from datetime import datetime
from unittest.mock import patch
import csv
import math

import pytest
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from robot_studio import matlab_export
from robot_studio.communication.protocol import (
    ModeState, ProtocolError, SettlingSettings, mode_command, parse_mode_state)
from robot_studio.modules.experiments.session import ExperimentSession
from robot_studio.modules.experiments.storage import json_file
from robot_studio.modules.experiments.telemetry import (
    AUXILIARY_WIDTHS, OBSERVATION_WIDTHS, auxiliary_sample)

DEMANDS = (30, 0, -30, 0)
WALL_NS = 1_798_227_578_000_000_000     # laptop clock when the Tiva clock read 5 s


def hex_line(prefix, values, widths):
    return prefix + "".join(f"{value & (16**width - 1):0{width}x}" for value, width in zip(values, widths))


def velocity_run(session, *, auxiliary=True, samples=80, can=False, save=True):
    """Feed a simulated Mode 3 recording at 20 Hz, as the firmware would send it."""
    token = session.begin({"node": 4, "mode": 3, "name": "Simulated velocity test", "type": "fixed regression",
                           "native_observation_target_hz": 20}, "MODE_START", save=save)
    session.observe("raw", "> MODE_START,1", 0, 0)
    counters = "TIVA_CAN_STATUS,tx_ok={},tx_att={},ack={},bit1=0,bit0=0,stuff=0,form=0,crc=0"
    if can:
        session.observe("raw", "MODE_CAN_REPORT,PREPARED", 0, 0)
        session.observe("raw", counters.format(100, 100, 5), 0, 0)
    position = 1000
    for k in range(samples):
        stamp = 5_000_000 + k * 50_000
        step = min(k // 20, len(DEMANDS) - 1)
        demand = DEMANDS[step]
        velocity = demand * 10
        position += velocity
        host = WALL_NS + k * 50_000_000 + 3_000_000     # arrives 3 ms after the Tiva stamp
        session.observe("raw", hex_line("STUDIO_TEL,1,", (
            token, k, 4, 3, 3, step, stamp, 900, 600, 300, 0, 2000,
            position, velocity, 0x437, 7972, demand, 0), OBSERVATION_WIDTHS), host, host)
        if auxiliary:
            session.observe("raw", hex_line("STUDIO_AUX,1,", (
                token, k, 4, 3, stamp + 700, 400, 100, velocity * 2, velocity * 20), AUXILIARY_WIDTHS), host, host)
    if can:
        session.observe("raw", "MODE_CAN_REPORT,FINISHED", host, host)
        session.observe("raw", counters.format(1100, 1100, 47), host, host)
    session.observe("raw", f"STUDIO_TEL_END,token={token},attempted={samples},dropped=0", host, host)
    session.observe("status", ModeState(5, 3, 16, 16, position, 0, 0x414, "NONE"), host, host)
    recorder = session.recorder
    session.finish("completed", "NONE")
    assert recorder.done.wait(5) and not recorder.error
    return recorder.path


def test_status_request_can_ask_for_current_and_pwm():
    assert mode_command(7, "STATUS", observation_token=9, observation_rate=20,
                        observation_auxiliary=True) == "MODE_STATUS,7,9,20,1"
    assert mode_command(7, "STATUS", observation_token=9, observation_rate=20) == "MODE_STATUS,7,9,20"
    with pytest.raises(ProtocolError):
        mode_command(7, "STATUS", observation_token=9, observation_auxiliary=True)


def test_current_and_pwm_line_is_checked():
    good = hex_line("STUDIO_AUX,1,", (9, 2, 4, 3, 1_000_000, 400, 100, -6, 3277), AUXILIARY_WIDTHS)
    row = auxiliary_sample("run", 4, 3, 9, good, 0, 0).row()
    assert (row["current_raw"], row["pwm_raw"], row["firmware_sequence"]) == (-6, 3277, 2)
    assert (row["current_time_us"], row["pwm_time_us"]) == (999_600, 999_900)
    for bad in (good[:-1], good.replace("STUDIO_AUX,1,00000009", "STUDIO_AUX,1,00000008"),
                hex_line("STUDIO_AUX,1,", (9, 2, 4, 3, 1_000_000, 1_000_001, 100, 0, 0), AUXILIARY_WIDTHS)):
        with pytest.raises(ValueError):
            auxiliary_sample("run", 4, 3, 9, bad, 0, 0)
    # First firmware: values read, times unknown. The values must not be lost.
    unknown = hex_line("STUDIO_AUX,1,", (9, 2, 4, 3, 1_000_000, 0xFFFFFFFF, 0xFFFFFFFF, 8, -1239), AUXILIARY_WIDTHS)
    row = auxiliary_sample("run", 4, 3, 9, unknown, 0, 0).row()
    assert (row["current_raw"], row["pwm_raw"], row["validity"]) == (8, -1239, "fresh")
    assert row["current_time_us"] is None and row["pwm_time_us"] is None


def test_recording_writes_one_matlab_csv(tmp_path):
    path = velocity_run(ExperimentSession(tmp_path))
    with (path / matlab_export.FILE_NAME).open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert list(rows[0]) == list(matlab_export.COLUMNS) and len(rows) == 80
    first, moving = rows[0], rows[5]
    assert float(first["time_s"]) == 0 and float(rows[1]["time_s"]) == pytest.approx(0.05)
    # Date and clock time: the laptop clock matched to the Tiva's own sample time.
    stamps = [datetime.strptime(r["timestamp"], "%Y-%m-%d %H:%M:%S.%f") for r in rows]
    assert stamps[0] == datetime.fromtimestamp((WALL_NS + 3_000_000 - 900_000) / 1e9).replace(
        microsecond=round(((WALL_NS + 2_100_000) % 10**9) / 1e6) * 1000)
    assert (stamps[20] - stamps[0]).total_seconds() == pytest.approx(1.0)
    assert float(moving["velocity_rpm"]) == 30 and float(moving["command_velocity_rpm"]) == 30
    assert float(moving["current_A"]) == pytest.approx(0.3) and float(moving["voltage_V"]) == pytest.approx(7972 / 327)
    assert float(moving["pwm_percent"]) == pytest.approx(6000 / 327.68, abs=1e-5)
    assert float(rows[45]["velocity_rpm"]) == -30 and float(rows[45]["pwm_percent"]) < 0
    assert float(moving["current_time_s"]) > float(moving["velocity_time_s"]) > 0
    quality = json_file(path / "metrics.json")["dynamic_capture_quality"]
    assert quality["all_groups_received"] and quality["current_available"] and quality["current_pwm_groups"] == 80


def check_importer_rules(rows):
    """The rules of import_experiment_data.m in the team's MATLAB repository."""
    def column(name):
        return [None if row[name] in ("NaN", "") else float(row[name]) for row in rows]

    def increasing(values):
        return all(a < b for a, b in zip(values, values[1:]))

    for name in ("sample_id", "time_us", "operating_mode", "feedback_valid", "target_velocity_raw"):
        assert None not in column(name), name
    assert increasing(column("sample_id")) and increasing(column("time_us"))
    assert set(column("operating_mode")) == {3} and set(column("feedback_valid")) <= {0, 1}
    for value, stamp in (("actual_position_raw", "position_rx_time_us"),
                         ("actual_velocity_raw", "velocity_rx_time_us"),
                         ("actual_current_raw", "current_rx_time_us"),
                         ("system_voltage_raw", "voltage_rx_time_us"),
                         ("pwm_output_raw", "pwm_rx_time_us")):
        assert [v is None for v in column(value)] == [t is None for t in column(stamp)], value
        assert increasing([t for t in column(stamp) if t is not None]), stamp
        assert all(v is None or v == int(v) for v in column(value))
    assert increasing([t for t in column("tx_time_us") if t is not None])


def test_mode3_csv_fits_the_parameter_estimation_importer(tmp_path):
    path = velocity_run(ExperimentSession(tmp_path))
    with (path / matlab_export.FILE_NAME).open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    check_importer_rules(rows)
    moving = rows[5]
    assert (moving["target_velocity_raw"], moving["actual_velocity_raw"]) == ("30", "300")
    assert (moving["actual_current_raw"], moving["pwm_output_raw"], moving["feedback_valid"]) == ("600", "6000", "1")


def native(sequence, stamp, phase="running", speed=None, sent=None, **values):
    row = dict.fromkeys(("position_time_us", "velocity_time_us", "voltage_time_us", "reference_time_us",
                         "reference_position", "reference_velocity", "target_position", "host_wall_ns"), "")
    return row | {"source": "MODE_OBSERVE1", "validity": "fresh", "mode": "3", "phase": phase, "step": "0",
                  "statusword": "1079", "firmware_sequence": str(sequence), "firmware_time_us": str(stamp + 5),
                  "position_time_us": str(stamp), "velocity_time_us": str(stamp + 1),
                  "voltage_time_us": str(stamp + 5), "actual_position": "7", "actual_velocity": "0",
                  "voltage_raw": "7959", "reference_velocity": "" if speed is None else str(speed),
                  "reference_time_us": "" if sent is None else str(sent)} | values


def test_target_is_what_the_drive_holds_and_unknown_times_stay_empty():
    rows = [native(0, 100), native(1, 200, speed=20, sent=150), native(2, 300, speed=20, sent=150),
            native(4, 400), native(5, 500, phase="stopping"),
            {"source": "MODE_OBSERVE_AUX1", "firmware_sequence": "1", "current_raw": "8", "pwm_raw": "900",
             "current_time_us": "", "pwm_time_us": "210"}]
    result = matlab_export.table(rows)
    assert [row["target_velocity_raw"] for row in result] == [0, 20, 20, 20, 0]
    assert [row["tx_time_us"] == 150 for row in result] == [False, True, False, False, False]
    # Early firmware sent current without its time: kept in amperes, not offered to the importer.
    assert result[1]["current_A"] == 0.004 and result[1]["actual_current_raw"] != result[1]["actual_current_raw"]
    assert (result[1]["pwm_output_raw"], result[1]["pwm_rx_time_us"]) == (900, 210)


def test_old_firmware_leaves_current_and_pwm_empty(tmp_path):
    path = velocity_run(ExperimentSession(tmp_path), auxiliary=False)
    with (path / matlab_export.FILE_NAME).open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 80 and {row["current_A"] for row in rows} == {"NaN"}
    assert {row["pwm_percent"] for row in rows} == {"NaN"} and rows[5]["velocity_rpm"] == "30"
    assert not json_file(path / "metrics.json")["dynamic_capture_quality"]["current_available"]


def test_standstill_capture_uses_the_same_columns(tmp_path):
    names = ("position", "velocity", "current", "voltage", "pwm")
    header = [f"{name}_{part}" for name in names for part in ("raw", "time_us", "valid")]
    values = {"position": 2665413, "velocity": -5, "current": 8, "voltage": 7972, "pwm": 0}
    with (tmp_path / "hybrid_samples.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        for k in range(3):
            row = []
            for offset, name in enumerate(names):
                row += [values[name], 1000 + k * 10_000 + offset * 300, 0 if (k, name) == (1, "pwm") else 1]
            writer.writerow(row)
    target = matlab_export.export(tmp_path)
    with target.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert list(rows[0]) == list(matlab_export.COLUMNS) and len(rows) == 3
    assert (rows[2]["time_s"], rows[0]["velocity_rpm"], rows[0]["current_A"]) == ("0.02", "-0.5", "0.004")
    assert rows[1]["pwm_percent"] == "NaN" and rows[1]["pwm_time_s"] == "NaN" and rows[0]["step"] == "NaN"
    with pytest.raises(ValueError):
        matlab_export.export(tmp_path / "missing")


def test_simple_page_guides_the_operator(tmp_path):
    app = QApplication.instance() or QApplication([])
    from robot_studio.main_window import MainWindow
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        simple = window.simple_view
        assert window.tabs.currentWidget() is simple
        tabs = [window.tabs.tabText(i) for i in range(window.tabs.count())]
        assert tabs == ["Run Test", "Results", "Standstill Capture", "Motor Settings"]
        assert not window.log.isHidden() and window.stop_button.isHidden()
        window.tabs.setCurrentWidget(window.experiments_view)
        assert window.log.isHidden() and not window.stop_button.isHidden()
        assert window.experiments_view.tabs.currentWidget() is window.experiments_view.history_page
        window.tabs.setCurrentWidget(window.settings_page)
        assert not window.stop_button.isHidden() and not window.log.isHidden()
        window.tabs.setCurrentWidget(simple)
        assert window.tabs.currentWidget() is simple and "Connect" in simple.hint.text()

        window._connected = True
        window._controls()
        assert "Detect motor" in simple.hint.text() and simple.detect.isEnabled()
        assert "current or PWM" in simple.signal_note.text() and not simple.signal_note.isHidden()
        window._capabilities = frozenset({"MODE_OBSERVE1", "MODE_OBSERVE20", "MODE_OBSERVE_AUX1"})
        window._controls()
        assert simple.signal_note.isHidden()
        simple.test.setCurrentIndex(simple.test.findData(7))
        assert "Mode 7" in simple.signal_note.text()
        simple.test.setCurrentIndex(simple.test.findData(1))
        assert simple.signal_note.isHidden()
        window._mode_node = 4
        window._controls()
        assert "nameplate" in simple.hint.text() and not simple.initialize.isEnabled()
        simple.supply.setCurrentIndex(simple.supply.findData(24))
        assert window.mode_view.settings().nominal_voltage == 24
        assert "Initialize" in simple.hint.text() and simple.initialize.isEnabled()
        assert not simple.start.isEnabled() and not simple.prepare.isEnabled()
        simple.test.setCurrentIndex(simple.test.findData(3))
        assert window.mode_view.mode.currentData() == 3
        simple.name.setText("J4 velocity")
        assert window.experiments_view.run_name.text() == "J4 velocity"
        window.experiments_view.run_name.setText("Copied run")
        assert simple.name.text() == "Copied run"

        window._mode_status(ModeState(3, 3, 2, 16, 0, 0, 0x437, "NONE"))
        assert "Step 2 of 16" in simple.hint.text() and simple.stop.isEnabled() and window.stop_button.isEnabled() and not simple.detect.isEnabled()
        window._mode_status(ModeState(6, 3, 2, 16, 0, 0, 0x414, "MOTOR_VOLTAGE"))
        assert "MOTOR_VOLTAGE" in simple.hint.text()
        window._failed("detect", "Timed out waiting for a controller response", True)
        assert "Timed out" in simple.hint.text()

        window.show()
        path = velocity_run(window.experiments)
        simple.refresh()
        assert simple.readouts["output_velocity_rpm"].text() == "0.00" and simple.readouts["current_A"].text() == "0.000"
        assert str(path / matlab_export.FILE_NAME) in simple.saved.text() and simple.save_as.isEnabled()
        assert not math.isnan(float(simple.readouts["voltage_V"].text()))
    finally:
        window.close()
        app.processEvents()


# ---- Custom speed table -------------------------------------------------

class FakeTiva:
    """Stands in for the serial link and answers like the new firmware."""
    connected = True

    def __init__(self):
        self.capabilities = {"MODE_OBSERVE1", "MODE_OBSERVE20", "MODE3_PROFILE1"}
        self.sent, self.steps, self.prepared = [], [], None
        self._waiting = None

    @property
    def pending(self):
        return self._waiting is not None

    def request(self, command, parser, timeout):
        assert self._waiting is None
        line = command(7)
        self.sent.append(line)
        self._waiting = (line, parser)

    def poll(self):
        from robot_studio.communication.connection import Completion
        if self._waiting is None:
            return None
        (line, parser), self._waiting = self._waiting, None
        fields = line.split(",")
        if fields[0] == "PROFILE_CLEAR":
            self.steps = []
        elif fields[0] == "PROFILE_STEP":
            assert int(fields[2]) == len(self.steps)
            self.steps.append((int(fields[3]), int(fields[4])))
        if fields[0].startswith("PROFILE"):
            return Completion(parser(f"STUDIO,3,7,PROFILE,{len(self.steps)},{sum(s[1] for s in self.steps)}", 7))
        if fields[0] == "MODE_PREPARE":
            self.prepared = fields
        total = len(self.steps) if self.prepared and len(self.prepared) > 6 else 16
        return Completion(parser(f"STUDIO,3,7,MODE_STATE,2,3,0,{total},1000,0,1076,NONE", 7))

    def close(self):
        pass


def test_custom_table_rules():
    from robot_studio.communication.protocol import ProtocolError, VelocityProfile, profile_command
    from robot_studio.modules.simple.view import profile_from_rows
    # Typed at the output, sent to the drive at the motor: 9 motor turns per output turn.
    assert profile_from_rows([("20", "3"), ("-40", "2.5")]).steps == ((180, 3000), (-360, 2500), (0, 1000))
    assert profile_from_rows([("20", "3"), ("0", "2")]).steps == ((180, 3000), (0, 2000))
    assert profile_from_rows([("2.5", "1")]).steps[0] == (22, 1000)
    assert profile_from_rows([("0.5", "1")], 50, 101).steps[0] == (50, 1000)
    for rows, message in (([("167", "1")], "between -166 and 166"), ([("20", "0.1")], "at least 0.2"),
                          ([("0.01", "1")], "slowest output speed is 0.111"), ([("x", "1")], "type a number"),
                          ([("inf", "1")], "between"), ([("1e999", "1")], "between"),
                          ([("nan", "1")], "between"), ([("20", "inf")], "hold time"),
                          ([("20", "30"), ("20", "30")], "at most 60"), ([], "at least one step"),
                          ([("10", "1")] * 32, "1 to 32")):
        with pytest.raises(ValueError, match=message):
            profile_from_rows(rows)
    with pytest.raises(ProtocolError, match="last step"):
        VelocityProfile(((20, 1000),)).values()
    assert profile_command(9) == "PROFILE_CLEAR,9"
    assert profile_command(9, 2, -30, 1500) == "PROFILE_STEP,9,2,-30,1500"
    assert len("PROFILE_STEP,4294967295,31,-50,60000") < 64      # Tiva line buffer
    with pytest.raises(ProtocolError):
        profile_command(9, 0, 1501, 1000)
    with pytest.raises(ValueError, match="between -166 and 166"):      # J4 to J6: 1495 at the motor
        profile_from_rows([("166.12", "1")])
    assert profile_from_rows([("166", "1")]).steps[0] == (1494, 1000)
    with pytest.raises(ValueError, match="between -5.5 and 5.5"):
        profile_from_rows([("6", "1")], 50)
    assert profile_from_rows([("18.4", "1")], 166).steps[0] == (166, 1000)
    assert mode_command(9, "PREPARE", 3, SettlingSettings(), profile_steps=3) == "MODE_PREPARE,9,3,1200,3,20,3"
    assert mode_command(9, "PREPARE", 3, SettlingSettings()) == "MODE_PREPARE,9,3,1200,3,20"
    with pytest.raises(ProtocolError):
        mode_command(9, "PREPARE", 1, SettlingSettings(), profile_steps=3)
    assert parse_mode_state("STUDIO,3,9,MODE_STATE,3,3,1,5,0,0,1079,NONE", 9).total == 5
    with pytest.raises(ProtocolError):
        parse_mode_state("STUDIO,3,9,MODE_STATE,3,3,1,33,0,0,1079,NONE", 9)
    with pytest.raises(ProtocolError):
        parse_mode_state("STUDIO,3,9,MODE_STATE,3,1,1,5,0,0,1079,NONE", 9)


def test_worker_loads_the_table_then_prepares():
    from robot_studio.communication.protocol import VelocityProfile
    from robot_studio.modules.mode_testing.service import ModeTestingService
    from robot_studio.worker import Worker
    app = QApplication.instance() or QApplication([])
    worker, tiva = Worker(), FakeTiva()
    worker._connection, worker._modes = tiva, ModeTestingService(tiva)
    done, failed = [], []
    worker.completed.connect(lambda action, value: done.append((action, value)))
    worker.failed.connect(lambda action, message, connected: failed.append(message))
    profile = VelocityProfile(((20, 3000), (-40, 2500), (0, 1000)))
    worker.execute("mode_prepare", "COM3", (3, SettlingSettings(), profile))
    for _ in range(10):
        worker._poll()
    assert not failed and [action for action, _ in done] == ["mode_prepare"]
    assert done[0][1].total == 3 and tiva.steps == list(profile.steps)
    assert [line.split(",")[0] for line in tiva.sent[:5]] == [
        "PROFILE_CLEAR", "PROFILE_STEP", "PROFILE_STEP", "PROFILE_STEP", "MODE_PREPARE"]
    assert tiva.prepared[-1] == "3"
    # The fixed test still sends one plain Prepare.
    worker._mode_session = False            # stop the background status requests
    worker._poll()
    tiva.sent.clear()
    worker.execute("mode_prepare", "COM3", (3, SettlingSettings()))
    worker._poll()
    assert tiva.sent == ["MODE_PREPARE,7,3,1200,3,20"] and len(done) == 2
    app.processEvents()


def test_simple_page_custom_speed_table(tmp_path):
    from robot_studio.modules.simple.view import CUSTOM
    app = QApplication.instance() or QApplication([])
    from robot_studio.main_window import MainWindow
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        simple, modes = window.simple_view, window.mode_view
        window.show()
        assert simple.table_group.isHidden() and modes.custom_profile is None
        simple.test.setCurrentIndex(simple.test.findData(CUSTOM))
        app.processEvents()
        assert window.minimumSizeHint().height() <= 700     # STOP must fit on a laptop screen
        assert not simple.table_group.isHidden() and modes.mode.currentData() == 3
        assert modes.custom_profile.steps == ((18, 3000), (36, 3000), (0, 2000), (-18, 3000), (0, 1000))
        assert len(modes.prepare_args()) == 3 and "stop step" in simple.table_note.text()

        window._connected, window._mode_node = True, 4
        window._capabilities = frozenset({"MODE_OBSERVE1"})
        simple.supply.setCurrentIndex(simple.supply.findData(24))
        modes._session.initialized(modes.settings())
        window._motion_state = 1
        window._controls()
        assert not modes.prepare_button.isEnabled() and not simple.prepare.isEnabled()
        assert "cannot run a custom speed table" in modes.prepare_button.toolTip()
        assert "cannot run a custom speed table" in simple.hint.text()
        window._capabilities = frozenset({"MODE_OBSERVE1", "MODE3_PROFILE1"})
        window._controls()
        assert modes.prepare_button.isEnabled()
        assert simple.prepare.isEnabled() and "Prepare" in simple.hint.text()

        simple.table.item(1, 0).setText("8")
        assert modes.custom_profile is None and not simple.prepare.isEnabled()
        assert "between -5.5 and 5.5" in simple.hint.text()
        # An invalid table never falls back to the previous table or the fixed test.
        for text in ("inf", "1e999", "abc"):
            simple.table.item(1, 0).setText("5")
            assert modes.prepare_button.isEnabled()
            simple.table.item(1, 0).setText(text)
            assert modes.custom_profile is None and "Step 2" in simple.table_note.text()
            assert not modes.prepare_button.isEnabled() and not simple.prepare.isEnabled()
        # Leaving the custom test on the Advanced page clears the block.
        modes.mode.setCurrentIndex(modes.mode.findData(1))
        assert modes.prepare_button.isEnabled() and simple.prepare.isEnabled()
        modes.mode.setCurrentIndex(modes.mode.findData(3))
        assert modes.prepare_button.isEnabled() and len(modes.prepare_args()) == 2
        simple.test.setCurrentIndex(simple.test.findData(CUSTOM))
        assert not modes.prepare_button.isEnabled()
        simple.table.item(1, 0).setText("5")
        assert modes.custom_profile.steps[1] == (45, 3000) and simple.prepare.isEnabled()

        # A recording keeps the table that was run.
        token = window.experiments.begin({"node": 4, "mode": 3, "name": "custom", "type": "custom velocity profile",
                                          "profile": [{"speed_rpm": 18, "output_rpm": 2.0, "hold_ms": 3000},
                                                      {"speed_rpm": 0, "output_rpm": 0.0, "hold_ms": 1000}]}, "MODE_START")
        assert token
        recorder = window.experiments.recorder
        window.experiments.finish("interrupted", "test")
        assert recorder.done.wait(5)
        assert (recorder.path / "profile.csv").read_text().splitlines()[1:] == ["1,18,2.0,3000", "2,0,0.0,1000"]

        simple.test.setCurrentIndex(simple.test.findData(1))
        assert simple.table_group.isHidden() and modes.custom_profile is None and modes.mode.currentData() == 1
        assert len(modes.prepare_args()) == 2
    finally:
        window.close()
        app.processEvents()


def test_touchpad_scrolling_never_loses_the_plot():
    from PySide6.QtCore import QPoint, QPointF, Qt
    from PySide6.QtGui import QWheelEvent
    from robot_studio.modules.experiments.plot import Plot
    app = QApplication.instance() or QApplication([])
    plot = Plot(show_legend=False)
    plot.resize(400, 300)
    plot.show()
    plot.draw([("Measured", [(0, 0.004), (10, 0.008)], "solid")], "Time (s)", "Current (A)", 1)
    app.processEvents()

    def scroll(delta, count):
        for _ in range(count):
            plot.wheelEvent(QWheelEvent(QPointF(300, 150), QPointF(300, 150), QPoint(), QPoint(0, delta),
                                        Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier,
                                        Qt.ScrollPhase.NoScrollPhase, False))
    before = plot.time_range()
    scroll(-4, 1)
    low, high = plot.time_range()
    assert high - low < (before[1] - before[0]) * 1.05
    scroll(-120, 300)
    low, high = plot.time_range()
    assert -10 <= low <= 0 and 10 <= high <= 20
    scroll(120, 5)
    low, high = plot.time_range()
    assert 0 < high - low < 15
    plot.mouseDoubleClickEvent(QWheelEvent(QPointF(), QPointF(), QPoint(), QPoint(), Qt.MouseButton.NoButton,
                                           Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False))
    assert plot.time_range() == pytest.approx((-0.2, 10.2))
    plot.close()


def test_speed_limit_follows_firmware_and_motor(tmp_path):
    from robot_studio.main_window import MainWindow
    from robot_studio.modules.simple.view import CUSTOM
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        simple, modes = window.simple_view, window.mode_view
        simple.test.setCurrentIndex(simple.test.findData(CUSTOM))
        simple.table.item(0, 0).setText("166")
        assert modes.custom_profile.steps[0] == (1494, 3000)
        assert "not proven on the bench" in simple.table_note.text()
        old = frozenset({"MODE_OBSERVE1", "MODE3_PROFILE1"})
        window._connected = True
        middle = old | {"MODE3_SPEED166"}
        new = middle | {"MODE3_SPEED1494"}
        # Shown at the output. The same motor limit is about 11 times lower on joint 2 (gear 101).
        joints = new | {"JOINT_LIMITS1"}
        for node, capabilities, limit in ((4, old, "5.5"), (4, middle, "18.4"), (4, new, "166"),
                                          (2, new, "0.4"), (6, new, "166"), (6, joints, "166"),
                                          (1, joints, "14.8"), (2, joints, "9.9"), (3, joints, "14.8"), (7, joints, "50")):
            window._mode_node, window._capabilities = node, capabilities
            window._controls()
            assert (modes.custom_profile is not None) == (limit == "166"), (node, capabilities)
            assert f"±{limit} rpm" in simple.table.horizontalHeaderItem(0).text()
        # Each joint says what has been proven for it, and which supply it uses.
        simple.table.item(0, 0).setText("9")
        for node, warned, supply in ((5, False, "24 V"), (4, False, "24 V"), (1, True, "36 V"), (2, True, "36 V")):
            window._mode_node = node
            window._controls()
            assert ("not proven on the bench" in simple.table_note.text()) == warned, node
            assert f"Joint {node} of this robot uses {supply}" in simple.hint.text()
        simple.supply.setCurrentIndex(simple.supply.findData(24))
        assert "uses 36 V, but 24 V is chosen" in simple.hint.text()
        simple.supply.setCurrentIndex(simple.supply.findData(36))
        assert "but" not in simple.hint.text()
    finally:
        window.close()
        app.processEvents()


def test_recording_off_still_plots_and_says_so(tmp_path):
    from robot_studio.main_window import MainWindow
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        simple, record = window.simple_view, window.experiments_view.record
        window.show()
        assert simple.signal_note.isHidden()
        record.setChecked(False)
        assert "Recording is off" in simple.signal_note.text() and not simple.signal_note.isHidden()
        velocity_run(window.experiments, save=False)
        simple.refresh()
        assert simple.readouts["voltage_V"].text() == "24.38"
        assert simple.plots["output_velocity_rpm"].chart().series()
        assert "Not saved" in simple.saved.text()
        assert not simple.open_folder.isEnabled() and not simple.save_as.isEnabled()
        simple.supply.setCurrentIndex(simple.supply.findData(24))
        window._connected, window._mode_node, window._motion_state = True, 4, 5
        window._controls()
        assert "NOT saved" in simple.hint.text()
        window.experiments_view._refresh()
        assert list(tmp_path.iterdir()) == []
        # Prepared with recording off, then switched on before Start: the run is saved.
        window._motion_state = 2
        args = (3, SettlingSettings())
        window._begin_capture(args, "MODE_PREPARE")
        assert not window.experiments.recorder.saves
        record.setChecked(True)
        assert simple.signal_note.text().find("Recording is off") < 0
        window._prepared_args, window._busy = args, False
        with patch.object(window.mode_view.start_button, "isEnabled", return_value=True):
            window._start("mode_start")
        recorder = window.experiments.recorder
        assert recorder.saves and window.experiments.capturing
        window._finish_capture("interrupted", "test")
        assert recorder.done.wait(5) and (recorder.path / "manifest.json").is_file()
    finally:
        window.close()
        app.processEvents()


def test_untouched_table_always_fits_the_detected_joint(tmp_path):
    from robot_studio.main_window import MainWindow
    from robot_studio.modules.simple.view import CUSTOM
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        simple, modes = window.simple_view, window.mode_view
        simple.test.setCurrentIndex(simple.test.findData(CUSTOM))
        window._connected, window._capabilities = True, frozenset({"MODE_OBSERVE1", "MODE3_PROFILE1"})
        for node, first in ((4, 18), (1, 20), (5, 18)):
            window._mode_node = node
            window._controls()
            assert modes.custom_profile.steps[0] == (first, 3000)
        # A table saved by an older version holds motor rpm and must turn the motor as before.
        saved = tmp_path / "old.csv"
        saved.write_text("speed_rpm,hold_s\n45,2\n0,1\n", encoding="utf-8")
        with patch("robot_studio.modules.simple.view.QFileDialog.getOpenFileName", return_value=(str(saved), "")):
            simple._load_table()
        assert modes.custom_profile.steps == ((45, 2000), (0, 1000)) and simple.table.item(0, 0).text() == "5"
    finally:
        window.close()
        app.processEvents()


def test_csv_and_plots_show_the_output_side():
    from robot_studio.modules.experiments.reporting import output_speeds
    rows = [native(0, 100, speed=90, sent=50, node="4", actual_velocity="900"),
            native(1, 200, speed=90, sent=50, node="4", actual_velocity="900", actual_position=str(7 + 9 * 32768))]
    first, last = matlab_export.table(rows)
    assert (first["velocity_rpm"], first["command_velocity_rpm"]) == (90, 90)       # motor
    assert (last["output_velocity_rpm"], last["output_command_rpm"], last["gear_ratio"]) == (10, 10, 9)
    assert (first["output_angle_deg"], last["output_angle_deg"]) == (0, 360)
    unknown = matlab_export.table([native(0, 100, node="9", actual_velocity="900")])[0]
    assert unknown["velocity_rpm"] == 90 and unknown["output_velocity_rpm"] != unknown["output_velocity_rpm"]
    assert output_speeds(rows[0], "900", "90") == (10, 10)
    assert output_speeds({"source": "SYNTHETIC", "node": None}, 50, 50) == (50, 50)


def test_detect_scans_then_uses_only_the_chosen_motor(tmp_path):
    from robot_studio.communication.connection import Completion
    from robot_studio.communication.protocol import ProtocolError, parse_bus_nodes
    from robot_studio.main_window import MainWindow
    from robot_studio.modules.motor_testing.service import MotorService
    from robot_studio.worker import Worker

    class Bus:
        connected = pending = False

        def __init__(self, nodes):
            self.nodes, self.capabilities, self.sent, self.selected = nodes, {"BUS_SCAN1"}, [], None

        def request(self, command, parser, timeout):
            line = command(7)
            self.sent.append(line)
            name, node = line.split(",")[0], line.split(",")[-1]
            if name == "BUS_SCAN":
                reply = f"NODES,{len(self.nodes)}," + ",".join(f"{n},5" for n in self.nodes)
            elif name == "SELECT_NODE":
                self.selected, reply = int(node), f"SELECTED,{node}"
            else:
                reply = f"OK,{self.selected},5,{self.selected},0,1076,3,0,0"
            self.pending, self.connected = True, True
            self.reply = lambda: Completion(parser(f"STUDIO,3,7,{reply}", 7))

        def poll(self):
            if self.pending:
                self.pending = False
                return self.reply()

        def close(self):
            self.connected = False

    def detect(nodes, args):
        worker, bus = Worker(), Bus(nodes)
        worker._connection, worker._motor = bus, MotorService(bus)
        done, failed, seen = [], [], []
        worker.completed.connect(lambda action, value: done.append(value.node))
        worker.failed.connect(lambda action, message, connected: failed.append((message, connected)))
        worker.bus_nodes.connect(seen.append)
        worker.execute("detect", "COM4", args)
        for _ in range(5):
            worker._poll()
        return done, failed, seen, [line.split(",")[0] for line in bus.sent]

    assert detect([5], ()) == ([5], [], [((5, 5),)], ["BUS_SCAN", "SELECT_NODE", "DETECT"])
    assert detect([4, 5, 6], ())[:2] == ([], [("CHOOSE_MOTOR", True)])      # never guesses
    assert detect([4, 5, 6], (6,))[0] == [6]
    assert detect([4, 5], (6,))[:2] == ([], [("CHOOSE_MOTOR", True)])
    for bad in ("NODES,2,4,5", "NODES,2,4,5,4,5", "NODES,0", "NODES,1,4,9", "NODES,7" + ",1,5" * 7):
        with pytest.raises(ProtocolError):
            parse_bus_nodes("STUDIO,3,7," + bad, 7)

    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        simple, modes = window.simple_view, window.mode_view
        simple.set_motors(((4, 5),))
        assert simple.motor_choice.isHidden()
        simple.set_motors(((4, 5), (5, 5)))
        assert not simple.motor_choice.isHidden() and simple.chosen_motor() is None
        window._connected, window._mode_node, window._motion_state = True, 4, 1
        simple.supply.setCurrentIndex(simple.supply.findData(24))
        modes._session.initialized(modes.settings())
        simple.motor_choice.setCurrentIndex(simple.motor_choice.findData(4))
        window._controls()
        assert simple.prepare.isEnabled()
        simple.motor_choice.setCurrentIndex(simple.motor_choice.findData(5))
        assert not simple.prepare.isEnabled() and not simple.initialize.isEnabled()
        assert "Click Detect motor first" in simple.hint.text()
    finally:
        window.close()
        app.processEvents()


def test_newest_run_is_first_in_results(tmp_path):
    import json
    from robot_studio.main_window import MainWindow
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        for name in ("zz oldest", "mm middle", "aa newest"):
            path = velocity_run(window.experiments, samples=20)
            manifest = json_file(path / "manifest.json")
            day = {"zz oldest": 1, "mm middle": 2, "aa newest": 3}[name]
            manifest.update(name=name, created_at=f"2026-12-0{day}T12:00:00+00:00")
            (path / "manifest.json").write_text(json.dumps(manifest), encoding="utf8")
        page = window.experiments_view
        page._load_history()
        assert [page.history.item(row, 0).text() for row in range(3)] == ["aa newest", "mm middle", "zz oldest"]
        local = datetime.fromisoformat("2026-12-03T12:00:00+00:00").astimezone()
        assert page.history.item(0, 4).text() == local.strftime("%Y-%m-%d %H:%M:%S")
        page.history.sortItems(0)               # the operator's own order is kept
        page._load_history()
        assert page.history.item(0, 0).text() == "aa newest" and page.history.item(2, 0).text() == "zz oldest"
    finally:
        window.close()
        app.processEvents()


def test_ack_errors_are_shown_for_each_run(tmp_path):
    from robot_studio.main_window import MainWindow
    app = QApplication.instance() or QApplication([])
    window = MainWindow()
    try:
        window.experiments.root = tmp_path
        paths = velocity_run(window.experiments, samples=20, can=True), velocity_run(window.experiments, samples=20)
        assert "CAN ACK errors: 42 in 1000 messages." in (paths[0] / "summary.md").read_text(encoding="utf8")
        page = window.experiments_view
        page._load_history()
        shown = {page.history.item(row, 0).data(Qt.ItemDataRole.UserRole): page.history.item(row, 7).text()
                 for row in range(2)}
        assert shown == {str(paths[0]): "42 in 1000 messages", str(paths[1]): "Not recorded"}
        page._replay([paths[0]])
        assert "CAN ACK errors · 42 in 1000 messages" in page.history_preview.toPlainText()
    finally:
        window.close()
        app.processEvents()
