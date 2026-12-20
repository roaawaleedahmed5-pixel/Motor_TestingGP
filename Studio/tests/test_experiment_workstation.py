from pathlib import Path
from time import monotonic_ns, time_ns

import pytest

from robot_studio.communication.protocol import ModeState
from robot_studio.modules.experiments import datasets, reporting, storage
from robot_studio.modules.experiments.session import ExperimentSession


@pytest.fixture(scope="module")
def demos(tmp_path_factory):
    root = tmp_path_factory.mktemp("demo-records")
    return root, datasets.demonstrations(root)


def test_demonstrations_are_distinct_offline_evidence(demos):
    root, paths = demos
    assert len(paths) == 5 and datasets.demonstrations(root) == paths
    assert all(storage.json_file(path / "manifest.json")["provenance"] == "synthetic" for path in paths)
    for path in paths:
        assert not storage.json_file(path / "manifest.json")["firmware_result"]["authoritative"]
    assert storage.json_file(paths[0] / "metrics.json")["step_response"]["availability"] == "available"
    fault = storage.json_file(paths[3] / "metrics.json")
    assert fault["firmware_result"]["state"] == "fault"
    assert fault["trajectory_completion_percent"] == 100
    assert fault["disable_verified"] is True
    assert len(list(reporting.shutdown_rows(storage.iter_events(paths[3]), storage.iter_samples(paths[3])))) == 7
    assert storage.json_file(paths[4] / "metrics.json")["observed_sequence_gaps"] == 14


def test_import_preserves_source_and_fault(tmp_path):
    original = tmp_path / "raw.txt"
    raw = (
        "# Captured activity lines; older lines evicted: 3\n"
        "2026-12-19T10:00:00.100+02:00  > MODE_START,11\n"
        "2026-12-19T10:00:00.115+02:00  STUDIO,3,11,MODE_STATE,3,7,0,4800,0,0,55,NONE\n"
        "2026-12-19T10:00:00.350+02:00  MODE7_STREAM,COMPLETE,cycles=4800\n"
        "2026-12-19T10:00:00.400+02:00  MODE7_FINAL_SAMPLE,i=0,t_us=40000,pos=2,vel=-3,sw=0414,current_valid=1,current=4\n"
        "2026-12-19T10:00:00.450+02:00  STUDIO,3,12,MODE_STATE,6,7,4800,4800,2,65533,1044,MODE7_EXIT_VELOCITY\n"
        "2026-12-19T10:00:00.500+02:00  UNKNOWN_DIAGNOSTIC,message=keep this\n"
    ).encode()
    original.write_bytes(raw)
    imported, = datasets.import_activity(original, tmp_path / "runs")
    manifest, config, metrics = reporting.load_report(imported)
    assert manifest["provenance"] == "historical activity" and manifest["capture_state"] == "incomplete"
    assert config["export_evicted_lines"] == 3
    assert (imported / "source_activity_log.txt").read_bytes() == raw
    assert "UNKNOWN_DIAGNOSTIC" in (imported / "raw_traffic.jsonl").read_text()
    assert metrics["firmware_result"]["state"] == "fault"
    assert metrics["trajectory_completion_percent"] == 100
    assert metrics["firmware_result"]["authoritative"] is False
    first, after, final = list(storage.iter_samples(imported))
    assert first["firmware_time_us"] == "" and first["validity"] == "snapshot_freshness_unknown"
    assert after["current_raw"] == "4" and final["actual_velocity"] == "-3"
    assert list(storage.iter_events(imported))[0]["original_timestamp"] == "2026-12-19T10:00:00.115+02:00"


def test_workstation_replay_filter_compare_and_interval(demos, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from robot_studio.modules.experiments.view import ExperimentsView
    from robot_studio.modules.mode_testing.view import ModeTestingView

    app = QApplication.instance() or QApplication([])
    root, paths = demos
    mode_view = ModeTestingView()
    page = ExperimentsView(ExperimentSession(root), mode_view)
    assert page.record.isChecked()
    assert "Disconnected" in page.context.text()
    assert page.preview_plot.chart().series()[0].name() == "Absolute offsets from start"
    page.kind.setCurrentIndex(1)
    assert page.segments.grid.horizontalHeaderItem(2).text() == "Reference origin"
    assert page.fixed.isHidden() and "Offline" in page.qualification.text()
    page.kind.setCurrentIndex(2)
    assert page.segments.grid.horizontalHeaderItem(2).text() == "Ramp (ms)"
    page.kind.setCurrentIndex(3)
    assert page.preview_velocity.chart().series()

    page.filter.setText("shutdown fault")
    assert page.history.rowCount() == 1
    page.filter.clear()
    assert page.history.rowCount() == 5
    page._replay(paths[2:4])
    assert len(page._replays) == 2
    assert page.plot.chart().series() and page.velocity_plot.chart().series()
    assert page.plot.time_range() == page.velocity_plot.time_range()
    page.plot.navigated.emit()
    page.plot.range_changed.emit(1, 4)
    assert page.velocity_plot.time_range() == (1, 4)
    page.signal.setCurrentText("Position error (counts)")
    assert page.extra_plot.time_range() == (1, 4)
    assert "SYNTHETIC" in page.dashboard.text()
    page._show_results(paths[3:5])
    assert page.results.columnCount() == 6
    assert "fault" in {page.results.item(i, 2).text() for i in range(page.results.rowCount())}
    assert page.shutdown.rowCount() == 7 and page.timeline.rowCount() > 1
    page.window_start.setText("1")
    page.window_end.setText("3")
    page._analyze_window()
    assert "Selected capture-time interval" in page.result_note.text()
    assert page._reports[0][1]["firmware_result"]["state"] == "fault"
    page.close()
    mode_view.close()
    app.processEvents()


def test_connected_and_recording_keep_shared_lifecycle(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from robot_studio.modules.experiments.view import ExperimentsView
    from robot_studio.modules.mode_testing.view import ModeTestingView

    app = QApplication.instance() or QApplication([])
    session = ExperimentSession(tmp_path)
    modes = ModeTestingView()
    page = ExperimentsView(session, modes)
    modes.set_context(5, True)
    modes._session.initialized(modes.settings())
    running = ModeState(3, 1, 1, 10, 120, 3, 55, "NONE")
    modes.show_mode_state(running)
    page.set_context(5, True, False, 3, set())
    assert page.live_stop.isEnabled() and not page.start.isEnabled()
    assert "Legacy status" in page.context.text()
    named = {"node": 5, "mode": 1, "name": "Paused live", "type": "fixed regression"}
    session.begin(named, "MODE_START")
    page.follow_live()
    page.pause.setChecked(True)
    session.observe("raw", "> MODE_START,17", monotonic_ns(), time_ns())
    session.observe("status", running, monotonic_ns(), time_ns())
    page._refresh_plot()
    assert not page.plot.chart().series() and len(session.samples) == 1
    page.pause.setChecked(False)
    assert page.plot.chart().series()
    stopped = ModeState(7, 1, 1, 10, 120, 0, 1044, "NONE")
    session.observe("status", stopped, monotonic_ns(), time_ns())
    session.finish("interrupted", "ignored after terminal")
    assert session.recorder.done.wait(5)
    assert storage.json_file(session.recorder.path / "manifest.json")["firmware_result"]["state"] == "stopped"
    page.close()
    modes.close()
    app.processEvents()
