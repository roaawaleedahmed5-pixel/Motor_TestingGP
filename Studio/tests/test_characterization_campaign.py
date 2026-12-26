import pytest
from PySide6.QtWidgets import QApplication

from robot_studio.modules.dynamic_characterization.controller import CampaignController
from robot_studio.modules.dynamic_characterization.dynamic_characterization import Campaign
from robot_studio.modules.sync_testing.service import SyncStatus


@pytest.mark.parametrize("fault", [False, True])
def test_campaign_waits_for_terminal_collection(tmp_path, fault):
    app = QApplication.instance() or QApplication([])
    controller = CampaignController()
    profiles, starts = [], []
    controller.prepare_requested.connect(profiles.append)
    controller.prepared.connect(lambda: starts.append(True))
    campaign = Campaign((2, 3), (10, -10), 5.0, (100, 300), (2,), 1)
    controller.start(campaign, tmp_path)
    def status(node, state, disabled=False):
        return SyncStatus(state, 2, 2, 0, 100, node, 0, 0, 0, True, disabled,
                          "FAULT" if state == 6 else "NONE", 0)
    for node in (2, 3):
        controller.operation_ready(status(node, 2))
    assert len(starts) == 1
    controller.observe_status(status(2, 3))
    for node in (2, 3):
        controller.observe_log(
            f"SYNC_TRACK_STATS,node={node},samples=10,peak_counts=5,sum_counts=20,mean_squared_counts=4")
        controller.observe_status(status(node, 6 if fault else 5, not fault))
    assert len(profiles) == 1
    controller.terminal_collected()
    assert len(profiles) == (1 if fault else 2)
    assert controller.active is not fault
    if controller.active:
        controller.cancel()
        controller.terminal_collected()
    assert not controller.active
