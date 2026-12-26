"""Central configuration for the six robot joint actuators.

Nominal encoder and reducer values from the AVATAR CANopen manual,
M8010 E17B100L catalogue (101:1) and M6030G9 datasheet (9:1).
Verify model assignment and effective command/feedback scaling on the bench.
"""
# Relative output angle; direction and any measured effective scaling belong here.
ENCODER_COUNTS_PER_MOTOR_REV = 32768

MOTOR_CONFIG = {
    1: {"voltage": 36, "max_rpm": 1500, "gear_ratio": 101, "direction": 1, "max_test_angle_deg": 360},
    2: {"voltage": 36, "max_rpm": 1500, "gear_ratio": 101, "direction": 1, "max_test_angle_deg": 360},
    3: {"voltage": 36, "max_rpm": 1500, "gear_ratio": 101, "direction": 1, "max_test_angle_deg": 360},
    4: {"voltage": 24, "max_rpm": 1500, "gear_ratio": 9, "direction": 1, "max_test_angle_deg": 360},
    5: {"voltage": 24, "max_rpm": 1500, "gear_ratio": 9, "direction": 1, "max_test_angle_deg": 360},
    6: {"voltage": 24, "max_rpm": 1500, "gear_ratio": 9, "direction": 1, "max_test_angle_deg": 360},
}
