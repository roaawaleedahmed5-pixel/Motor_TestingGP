"""Portable synchronization transaction and offline planner tests."""
from pathlib import Path
import shutil
import subprocess

import pytest
from robot_studio.modules.sync_testing.service import SyncProfile, degrees_to_counts, counts_to_degrees


def test_profile_common_timeline():
    p = SyncProfile((3, 4), (100, -200), 4000)
    assert p.at(0) == (0, 0)
    assert p.at(1000) == (50, -100)
    assert p.at(2000) == (100, -200)
    assert p.at(4000) == (0, 0)


@pytest.mark.parametrize("nodes,offsets", [((3,), (0,)), ((3, 3), (0, 0)), ((3, 7), (0, 0)), ((3, 4), (0,))])
def test_invalid_group(nodes, offsets):
    with pytest.raises(ValueError):
        SyncProfile(nodes, offsets, 4000)


def test_confirmed_group_transaction(tmp_path):
    cc = shutil.which("gcc") or shutil.which("cc")
    if not cc:
        pytest.skip("C compiler not available")
    studio = Path(__file__).resolve().parents[1]
    repo = studio.parent
    service = studio / "firmware/components/sync_service"
    avatar = repo / "ServoDrive/AvatarM"
    executable = tmp_path / "sync_group.exe"
    subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I" + str(service / "include"), "-I" + str(repo / "CANComm"),
                    "-I" + str(repo / "CANComm/CANopen"), "-I" + str(avatar),
                    str(studio / "tests/test_sync_group.c"), str(service / "sync_service.c"),
                    str(avatar / "avatar_m_pdo.c"), "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True, timeout=10)


def test_sync_tab_preview():
    qt = pytest.importorskip("PySide6.QtWidgets")
    from robot_studio.modules.sync_testing.view import SyncTestingView

    app = qt.QApplication.instance() or qt.QApplication([])
    view = SyncTestingView()
    try:
        view.set_context(True, True)
        assert view.scan.isEnabled()
        view.set_motors(((3, 5), (4, 5)))
        for row, offset in enumerate((100, -200)):
            view.table.cellWidget(row, 0).setChecked(True)
            view.table.cellWidget(row, 4).setValue(offset)
        view.preview.click()
        assert view.samples.rowCount() == 9
        assert view.samples.item(4, 1).text() == "100.00"
        assert view.samples.item(4, 2).text() == "-200.00"
        view.set_context(False, False)
        assert not view.scan.isEnabled()
        assert view.table.rowCount() == 0
    finally:
        view.close()
        app.processEvents()


def test_sync_wire_and_per_motor_configuration():
    from robot_studio.communication.protocol import MotorSettings, ProtocolError
    from robot_studio.modules.sync_testing.service import SyncTestingService, parse_sync_status
    from robot_studio.motor_config import MOTOR_CONFIG

    sent = []
    class MockConnection:
        def request(self, command, parser, timeout):
            sent.append(command(4294967295))

    profile = SyncProfile((3, 4), (1000, -2000), 4000)
    for request in SyncTestingService(MockConnection()).prepare_requests(profile, MotorSettings(), True):
        request()
    assert sent[0] == "SYNC_CLEAR,4294967295,4000,2"
    assert sent[-1] == "SYNC_PREPARE,4294967295"
    for node, offset, command in zip(profile.nodes, profile.offsets, sent[1:-1]):
        assert command.startswith(f"SYNC_ADD,4294967295,{node},{offset},{MOTOR_CONFIG[node]['voltage']},")
        assert command.endswith(f",{MOTOR_CONFIG[node]['max_rpm']},2048")
        assert len(command) < 80
    result = parse_sync_status("STUDIO,3,9,SYNC_STATE,3,2,2,10,2800,4,-100,123,1079,1,0,NONE", 9)
    assert result.target == -100 and result.actual == 123 and result.feedback_valid
    with pytest.raises(ProtocolError):
        parse_sync_status("STUDIO,3,9,SYNC_STATE,3,2,3,10,2800,4,-100,123,1079,1,0,NONE", 9)


def test_live_group_controls():
    qt = pytest.importorskip("PySide6.QtWidgets")
    from robot_studio.modules.sync_testing.view import SyncTestingView
    from robot_studio.modules.sync_testing.service import SyncStatus
    app = qt.QApplication.instance() or qt.QApplication([])
    view = SyncTestingView()
    try:
        view.set_context(True, True, live=True)
        view.set_motors(((3, 5), (4, 5)))
        assert view.prepare.isEnabled() and not view.start.isEnabled()
        view.show_status(SyncStatus(2,2,2,0,2800,3,0,0,1044,False,True,"NONE"))
        assert view.start.isEnabled() and view.stop.isEnabled()
        assert not view.prepare.isEnabled() and not view.scan.isEnabled() and not view.period.isEnabled()
        assert view.table.horizontalHeaderItem(2).text() == "NMT at scan"
        view.table.cellWidget(0,4).setValue(360)
        assert view.table.cellWidget(0,4).value() == 360
        view.show_status(SyncStatus(3,2,2,0,2800,3,0,0,1079,False,False,"ARMING"))
        assert view.table.item(0,7).text() == "Enabled (0x0437)"
        view.show_status(SyncStatus(3,2,2,100,2800,3,3309568,3309567,55,True,False,"NONE",0))
        assert view.table.item(0,7).text() == "Enabled (0x0037)"
        assert not view.start.isEnabled() and view.stop.isEnabled()
        assert view.table.item(0,5).text()=="360.000" and view.table.item(0,6).text()=="360.000"
        view.show_status(SyncStatus(7,2,2,101,2800,3,100,99,1079,True,True,"STOPPED"))
        assert not view.stop.isEnabled() and view.prepare.isEnabled()
        assert view.table.item(0,7).text()=="Disabled (verified)"
    finally:
        view.close()
        app.processEvents()

def test_angle_conversion_and_duration():
    p = SyncProfile.from_degrees((2, 3, 4), (360, -360, 90), 4000)
    assert p.offsets == (32768*101, -32768*101, 32768*9//4)
    assert p.minimum_duration == 30300
    assert p.automatic_duration == 33332
    assert p.at(2000) == p.offsets
    assert counts_to_degrees(2, p.offsets[0]) == 360
    assert degrees_to_counts(4, -360) == -32768*9
    multi = SyncProfile.from_degrees((2,3), (720,-720), 70000)
    assert multi.offsets == (2*32768*101,-2*32768*101)

def test_large_angle_wire_and_reference():
    from robot_studio.modules.sync_testing.service import parse_sync_status
    r = parse_sync_status("STUDIO,3,9,SYNC_STATE,3,2,2,100,152300,2,183836500,183836499,1079,1,0,NONE,183836400", 9)
    assert r.reference == 183836400 and r.target-r.reference == 100

def test_automatic_duration_from_joint_angles():
    qt = pytest.importorskip("PySide6.QtWidgets")
    from robot_studio.modules.sync_testing.view import SyncTestingView
    app = qt.QApplication.instance() or qt.QApplication([])
    view = SyncTestingView()
    try:
        view.set_context(True, True, live=True)
        view.set_motors(((2,4),(3,4)))
        for row in (0,1):
            view.table.cellWidget(row,0).setChecked(True)
            view.table.cellWidget(row,4).setValue(360)
        assert view.auto_duration.isChecked()
        assert view.duration.value()==33332 and not view.duration.isEnabled()
        submitted=[]
        view.prepare_requested.connect(submitted.append)
        view.prepare.click()
        assert submitted[0].duration_ms==33332 and submitted[0].period_ms==2
        assert submitted[0].offsets==(3309568,3309568)
        assert view.samples.item(4,1).text()=="360.00"
        view.period.setCurrentIndex(view.period.findData(4))
        assert view.duration.value()==33336
        view.prepare.click()
        assert submitted[-1].period_ms==4 and submitted[-1].duration_ms==33336
        view.auto_duration.setChecked(False)
        assert view.duration.isEnabled()
        view.duration.setValue(400000)
        view.prepare.click()
        assert submitted[-1].duration_ms==400000
    finally:
        view.close()
        app.processEvents()

def test_period_validation_and_wire():
    from robot_studio.communication.protocol import MotorSettings
    from robot_studio.modules.sync_testing.service import SyncTestingService
    with pytest.raises(ValueError):
        SyncProfile((2,3),(0,0),4000,3)
    with pytest.raises(ValueError):
        SyncProfile((2,3),(0,0),4004,4)
    p = SyncProfile.from_degrees((2,3),(360,360),33336,4)
    assert p.automatic_duration==33336
    assert p.at(p.duration_ms/2)==p.offsets
    sent=[]
    class Connection:
        def request(self, command, parser, timeout):
            sent.append(command(7))
    for request in SyncTestingService(Connection()).prepare_requests(p,MotorSettings(),True):
        request()
    assert sent[0]=="SYNC_CLEAR,7,33336,4"
