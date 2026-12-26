"""Mode Testing uses the existing shared serial connection."""
from ...motor_config import MOTOR_CONFIG
from ...communication.protocol import (
    initialize_command, parse_initialized, mode_command, parse_mode_state, parse_profile, profile_command,
)


class ModeTestingService:
    def __init__(self, connection):
        self.connection = connection

    def initialize(self, node, settings, pending_clearance_confirmed=False):
        return self.connection.request(
            lambda rid: initialize_command(rid, node, settings, pending_clearance_confirmed),
            lambda line, rid: parse_initialized(line, rid, node, settings), 85)

    def operation(self, name, mode=None, settling=None, observation_token=None, observation_rate=None,
                  observation_auxiliary=False, profile_steps=None):
        timeout = (35 if mode == 7 else 15) if name == "PREPARE" else 5
        return self.connection.request(
            lambda rid: mode_command(rid, name, mode, settling, observation_token, observation_rate,
                                     observation_auxiliary, profile_steps), parse_mode_state,
            timeout)

    def profile_requests(self, mode, settling, profile, node):
        """Requests that load a custom Mode 3 table and then prepare with it."""
        config = MOTOR_CONFIG.get(node)
        if config is None:
            raise ValueError("No configuration for detected motor")

        max_rpm = config["max_rpm"]
        steps = profile.values()

        if any(abs(rpm) > max_rpm for rpm, _ in steps):
            raise ValueError("Profile exceeds configured motor speed")

        def step(index):
            rpm, hold_ms = steps[index]
            return lambda: self.connection.request(
                lambda rid: profile_command(rid, index, rpm, hold_ms),
                lambda line, rid: parse_profile(line, rid, index + 1), 2)

        return [lambda: self.connection.request(
                    lambda rid: profile_command(
                        rid, node=node, max_rpm=max_rpm
                    ),
                    lambda line, rid: parse_profile(line, rid, 0), 2),
                *(step(index) for index in range(len(steps))),
                lambda: self.operation("PREPARE", mode, settling, profile_steps=len(steps))]
