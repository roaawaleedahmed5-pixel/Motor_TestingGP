from unittest.mock import Mock

import pytest

from robot_studio.modules.dynamic_characterization.controller import CampaignController


@pytest.mark.parametrize(
    "outcome,cancelled,expected",
    [
        ("complete", False, "complete"),
        (None, False, "communication_failure"),
        ("failed", False, "communication_failure"),
        ("complete", True, "communication_failure"),
    ],
)
def test_link_loss_result_preservation(outcome, cancelled, expected):
    controller = CampaignController()
    executor = Mock()
    executor.active = True
    executor.outcome.return_value = outcome
    executor.finish.return_value = False
    controller.executor = executor
    controller._cancelled = cancelled

    controller._prepare_next = Mock()
    controller.fail("Serial connection lost")

    executor.finish.assert_called_once_with(expected)
    controller._prepare_next.assert_not_called()


def test_link_loss_never_starts_next_experiment():
    controller = CampaignController()
    executor = Mock()
    executor.active = True
    executor.outcome.return_value = "complete"
    executor.finish.return_value = True
    controller.executor = executor

    controller._prepare_next = Mock()
    controller.fail("Serial connection lost")

    executor.finish.assert_called_once_with("complete")
    controller._prepare_next.assert_not_called()
