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
    step = storage.json_file(paths[0] / "metrics.json")
    assert step["step_response"]["availability"] == "available"
    assert step["initial_position_snapshot"] == 0
    assert step["initial_position_source"] == "SYNTHETIC"
    assert step["initialization_position"] is None
    manifest = storage.json_file(paths[0] / "manifest.json")
    rows = reporting.report_rows(manifest, step)
    assert any(name == "10\u201390% rise time" and category == "Position performance" and value > 0
               for category, name, value, *_ in rows)
    assert any(name == "10\u201390% rise time" and category == "Velocity performance" and
               value == reporting.NOT_APPLICABLE for category, name, value, *_ in rows)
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
        "2026-12-19T09:59:59.700+02:00  > DETECT,6\n"
        "2026-12-19T09:59:59.710+02:00  STUDIO,3,6,OK,5,4,5,0,1044,1,0,0\n"
        "2026-12-19T09:59:59.800+02:00  > MOTOR_INIT,8,5,100,2000,3503,100,100\n"
        "2026-12-19T09:59:59.810+02:00  STUDIO,3,8,INITIALIZED,5,127,7,0,1076,0,0,0,44,0,10,0,8,100,8325072,3503,11772,100,100,0\n"
        "2026-12-19T10:00:00.050+02:00  TIVA_CAN_STATUS,ack=10,tec=0,rec=0,peak_tec=30,peak_rec=6,tx_ok=101,tx_att=103\n"
        "2026-12-19T10:00:00.100+02:00  > MODE_START,11\n"
        "2026-12-19T10:00:00.115+02:00  STUDIO,3,11,MODE_STATE,3,7,0,4800,0,0,55,NONE\n"
        "2026-12-19T10:00:00.350+02:00  MODE7_STREAM,MODE7_STATIONARY_VELOCITY,cycles=4800,rpdo=4800,sync=4800,pending=0\n"
        "2026-12-19T10:00:00.380+02:00  MODE7_FINAL_HOLD,frames=8,age_us=22000,pos=3,vel=0,disable_verified=1,disable_us=3500\n"
        "2026-12-19T10:00:00.400+02:00  MODE7_FINAL_SAMPLE,i=0,t_us=40000,pos=2,vel=-7,sw=0414,current_valid=1,current=4\n"
        "2026-12-19T10:00:00.450+02:00  STUDIO,3,12,MODE_STATE,6,7,4800,4800,2,65529,1044,MODE7_STATIONARY_VELOCITY\n"
        "2026-12-19T10:00:00.460+02:00  TIVA_CAN_STATUS,ack=17,tec=0,rec=2,peak_tec=38,peak_rec=8,tx_ok=110,tx_att=115\n"
        "2026-12-19T10:00:00.470+02:00  MODE7_PASSIVE_VEL,t_observed_us=100000,pos=-2,vel=0\n"
        "2026-12-19T10:00:00.480+02:00  MODE7_SHUTDOWN_OBSERVATION,result=STATIONARY_OBSERVED,regression=FAULT\n"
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
    first, after, final, passive = list(storage.iter_samples(imported))
    assert first["firmware_time_us"] == "" and first["validity"] == "snapshot_freshness_unknown"
    assert after["current_raw"] == "4" and final["actual_velocity"] == "-7"
    retained = next(e for e in storage.iter_events(imported) if e["type"] == "MODE_STATE")
    assert retained["original_timestamp"] == "2026-12-19T10:00:00.115+02:00"
    assert manifest["node"] == 5 and metrics["initialization_position"] == 10
    assert metrics["initial_position_snapshot"] == 0
    assert metrics["capture_duration_s"] == pytest.approx(0.8)
    assert metrics["motion_duration_s"] == 9.6
    assert metrics["observed_sequence_gaps"] is None
    assert metrics["can"]["ack"] == 17 and metrics["can"]["ack_delta"] == 7
    assert metrics["can"]["peak_tec"] == 38 and metrics["can"]["tx_att"] == 115
    assert metrics["shutdown"]["trigger_velocity"] == -7
    assert metrics["shutdown"]["trigger_time_s"] == 0.04
    assert metrics["shutdown"]["last_passive_velocity_raw"] == 0
    assert metrics["shutdown"]["post_disable_displacement_counts"] == -4
    assert metrics["shutdown"]["stationary_evidence"] == "STATIONARY_OBSERVED"
    assert not any(row["reference_position"] for row in (first, after, final, passive))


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
    assert page.basis.currentText() == "Synthetic model time"
    assert [manifest["run_id"] for manifest, _ in page._reports] == [p.name for p in paths[2:4]]
    assert page.shutdown_velocity.chart().series()
    assert set(page._selected()) == set(paths[2:4])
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
    assert [manifest["run_id"] for manifest, *_ in page._replays] == [p.name for p in paths[3:5]]
    assert set(page._selected()) == set(paths[3:5])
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
    assert modes.stop_button.isEnabled() and not modes.start_button.isEnabled()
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


def test_staircase_and_lines_break_at_missing_samples():
    from robot_studio.modules.experiments.plot import trace_segments

    points = [(0, 1, 0), (0.1, 2, 1), (0.2, 3, 3), (0.6, 5, 4), (0.7, 6, 5)]
    assert trace_segments(points, 0.16) == [[(0, 1), (0.1, 2)], [(0.2, 3)], [(0.6, 5), (0.7, 6)]]
    assert trace_segments(points, 0.16, staircase=True) == [
        [(0, 1), (0.1, 1), (0.1, 2)], [(0.2, 3)], [(0.6, 5), (0.7, 5), (0.7, 6)]]

def test_mode7_live_host_fallback_until_native_arrives(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication
    from robot_studio.modules.experiments.telemetry import Sample
    from robot_studio.modules.experiments.view import ExperimentsView
    from robot_studio.modules.mode_testing.view import ModeTestingView

    app = QApplication.instance() or QApplication([])
    session = ExperimentSession(tmp_path)
    page = ExperimentsView(session, ModeTestingView())
    page.set_context(5, True, False, 3, {"MODE_OBSERVE1"})
    session.begin({"node": 5, "mode": 7, "name": "Live Mode 7", "type": "fixed regression"}, "MODE_START")
    try:
        page.follow_live()
        now = monotonic_ns()
        session.observe("raw", "> MODE_START,17", now, time_ns())
        session.observe("status", ModeState(3, 7, 120, 4800, 301, 6, 55, "NONE"), now, time_ns())
        page._refresh_plot()
        assert page.basis.currentIndex() == 0 and page._rendered_basis == 1
        assert [p.y() for p in page.plot.chart().series()[0].points()] == [301]
        assert [p.y() for p in page.velocity_plot.chart().series()[0].points()] == [pytest.approx(6 / 10 / 9)]     # output rpm
        assert "Host status fallback" in page.plot_note.text()
        session._sample(Sample(session.recorder.run_id, 5, 7, "MODE_OBSERVE1", "running",
                               now+20_000_000, time_ns(), firmware_sequence=0, firmware_time_us=12300,
                               position_time_us=12000, velocity_time_us=12005, actual_position=314,
                               actual_velocity=8, validity="fresh"))
        page._refresh_plot()
        assert page._rendered_basis == 0
        assert [p.y() for p in page.plot.chart().series()[0].points()] == [314]
        assert "Host status fallback" not in page.plot_note.text()
        assert session.terminal is None
    finally:
        session.finish("interrupted", "end of test")
        assert session.recorder.done.wait(5)
        page.close()
        app.processEvents()
