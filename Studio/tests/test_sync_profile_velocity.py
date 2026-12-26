import pytest
from robot_studio.communication.protocol import MotorSettings, ProtocolError, PROFILE_MAX_RPM
from robot_studio.modules.sync_testing.service import SyncProfile, SyncTestingService
from robot_studio.motor_config import MOTOR_CONFIG


@pytest.mark.parametrize("rpm", [100, 600, 1500])
def test_sync_add_uses_selected_rpm(rpm):
    sent = []
    class Connection:
        def request(self, command, parser, timeout, **kwargs):
            sent.append(command(7))
    profile = SyncProfile((2, 3), (1000, -1000), 4000, desired_rpm=rpm)
    settings = MotorSettings()
    for request in SyncTestingService(Connection()).prepare_requests(profile, settings, True):
        request()
    assert settings.profile_velocity == 100
    for node, line in zip(profile.nodes, sent[1:-1]):
        fields = line.split(",")
        assert fields[0] == "SYNC_ADD"
        assert int(fields[8]) == rpm
        assert int(fields[11]) == MOTOR_CONFIG[node]["max_rpm"]


def test_profile_velocity_register_range():
    assert MotorSettings(profile_velocity=600).values()[3] == 600
    assert MotorSettings(profile_velocity=PROFILE_MAX_RPM).values()[3] == PROFILE_MAX_RPM
    with pytest.raises(ProtocolError):
        MotorSettings(profile_velocity=PROFILE_MAX_RPM + 1).values()
