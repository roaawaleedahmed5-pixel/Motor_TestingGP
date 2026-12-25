"""Data Acquisition tab; synthetic folders only, never opens a serial port."""
import csv
import json
import os

import pytest

from robot_studio.modules.acquisition import dataset

GOOD = {"terminal_reason": "COMPLETE", "hybrid_complete_data": True,
        "transport_missing_expected_frames": 0, "mcu_capture_dropped_minimum": 0,
        "timer_test": {"restoration": "VERIFIED"}, "started_us": 1_000_000,
        "rate_hz": 100, "duration_ms": 30, "hybrid_requested_slots": 3}


def make(folder, quality=GOOD, valid=("1", "1", "1")):
    folder.mkdir()
    (folder / "acquisition_quality.json").write_text(json.dumps(quality))
    with (folder / "hybrid_samples.csv").open("w", newline="") as out:
        writer = csv.DictWriter(out, ["current_raw", "current_time_us", "current_valid"])
        writer.writeheader()
        for i, flag in enumerate(valid):
            writer.writerow({"current_raw": 2000 if flag == "1" else "",
                             "current_time_us": 1_000_000 + i * 10_000, "current_valid": flag})
    return folder


def test_complete_run_scales_only_on_request(tmp_path):
    run = dataset.load(make(tmp_path / "aq-a"))
    assert run.problems == []
    assert run.segments("current")[0][1] == (0.01, 2000.0)
    assert run.segments("current", converted=True)[0][1] == (0.01, 1.0)


def test_missing_sample_stays_missing(tmp_path):
    run = dataset.load(make(tmp_path / "aq-a", valid=("1", "0", "1")))
    assert [len(part) for part in run.segments("current")] == [1, 1]
    assert run.valid_count("current") == 2


@pytest.mark.parametrize("change", [
    {"terminal_reason": "HEARTBEAT_STALE"}, {"hybrid_complete_data": False},
    {"transport_missing_expected_frames": None}, {"mcu_capture_dropped_minimum": 1},
    {"timer_test": {"restoration": "FAILED"}}, {"aligned_sequence_errors": ["x"]}])
def test_unproven_completeness_is_reported(tmp_path, change):
    assert dataset.load(make(tmp_path / "aq-a", {**GOOD, **change})).problems


def test_find_and_reject(tmp_path):
    make(tmp_path / "aq-b")
    (tmp_path / "other").mkdir()
    assert [p.name for p in dataset.find(tmp_path)] == ["aq-b"]
    with pytest.raises(ValueError):
        dataset.load(tmp_path / "other")


def _window(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from robot_studio import main_window
    monkeypatch.setattr(main_window, "available_ports", lambda: ["COM_TEST"])
    app = QApplication.instance() or QApplication([])
    return app, main_window.MainWindow()


def test_capture_is_gated(monkeypatch):
    app, window = _window(monkeypatch)
    view = window.acquisition_view
    assert not view.start.isEnabled()
    view.inhibited.setChecked(True)
    assert view.start.isEnabled()
    window._connected = True
    window._controls()
    assert not view.start.isEnabled()
    window._connected = False
    window.close()


def test_capture_runs_qualified_path_and_blocks_close(tmp_path, monkeypatch):
    from PySide6.QtWidgets import QMessageBox
    from robot_studio.modules.acquisition import view as module
    app, window = _window(monkeypatch)
    calls = []

    def fake(port, node, output, **options):
        calls.append((port, node, options))
        make(output)
        return 0

    monkeypatch.setattr(module.acquisition, "run", fake)
    monkeypatch.setattr(QMessageBox, "question", lambda *a: QMessageBox.StandardButton.Yes)
    view = window.acquisition_view
    view.root = tmp_path
    view.inhibited.setChecked(True)
    view.start.click()
    assert view.running and not window.close() and not window.connect_button.isEnabled()
    view.thread.wait(5000)
    app.processEvents()
    assert not view.running and not view.inhibited.isChecked()
    assert calls == [("COM_TEST", 5, module.capture_options(100, 10, True, False, True))]
    assert view.current.problems == []
    window.close()


def test_options_match_command_line_rules():
    from robot_studio.modules.acquisition.view import capture_options
    with pytest.raises(ValueError):
        capture_options(100, 10, True, False, False)
    full = capture_options(100, 60, True, False, True)
    assert full["duration_ms"] == 59000 and full["timer"] == (3, 10)
    assert capture_options(100, 60, False, False, True)["duration_ms"] == 60000


def test_matlab_table_keeps_measured_times_and_gaps(tmp_path):
    from robot_studio.modules.acquisition import matlab_export
    folder = tmp_path / "aq-m"
    folder.mkdir()
    (folder / "acquisition_quality.json").write_text(json.dumps(GOOD))
    fields = ["slot_index", "all_signals_valid"] + [
        f"{n}_{k}" for n in dataset.SIGNALS for k in ("raw", "time_us", "valid")]
    with (folder / "hybrid_samples.csv").open("w", newline="") as out:
        writer = csv.DictWriter(out, fields)
        writer.writeheader()
        for i, current_ok in enumerate((True, False)):
            row = {"slot_index": i, "all_signals_valid": int(current_ok)}
            for n in dataset.SIGNALS:
                ok = current_ok or n != "current"
                row.update({n + "_raw": 2000 if ok else "", n + "_valid": int(ok),
                            n + "_time_us": 1_000_000 + i * 10_000 + (2500 if n == "current" else 0)})
            writer.writerow(row)
    with matlab_export.write(folder).open(newline="") as stream:
        first, second = csv.DictReader(stream)
    assert (first["time_s"], first["current_A"], first["current_time_s"]) == ("0", "1", "0.0025")
    assert second["time_s"] == "0.01"
    assert second["current_A"] == second["current_time_s"] == "NaN"
    info = json.loads((folder / "matlab_info.json").read_text())
    assert info["complete"] and info["rate_hz"] == 100
