"""Real motor firmware logic against simulated motors on one bus. No hardware."""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

STUDIO = Path(__file__).resolve().parents[1]
ROOT = STUDIO.parent
SOURCE = STUDIO / "tests/test_motor_bus.c"
SCENARIOS = ("speed", "rated", "rated_stop", "rated_overspeed", "too_weak", "short_steps", "overspeed_slow", "overspeed_fast", "stop_fast", "other_joint", "joint1", "joint2", "joint3", "scan",
             "scan_seven", "scan_conflict", "scan_single", "new_motor", "six_run", "peer_silent", "peer_enabled",
             "peer_emergency", "peer_restart", "peer_stopped")


@pytest.fixture(scope="module")
def simulator(tmp_path_factory):
    compiler = shutil.which("gcc")
    if compiler is None:
        pytest.skip("Native GCC is required for the simulated motor test")
    folder = tmp_path_factory.mktemp("motor_bus")
    probe = folder / "probe.c"
    probe.write_text("#include <stdatomic.h>\nint main(void) { return 0; }\n")
    old = subprocess.run([compiler, "-std=gnu99", str(probe), "-o", str(folder / "probe.exe")],
                         capture_output=True).returncode
    canopen = ROOT / "CANComm/CANopen"
    avatar = ROOT / "ServoDrive/AvatarM"
    includes = [STUDIO / "firmware/components/motor_service/include", ROOT / "CANComm", canopen, avatar,
                ROOT / "ServoDrive/CiA402", *([STUDIO / "tests/host_compat"] if old else [])]
    sources = [SOURCE, *sorted((STUDIO / "firmware/components/motor_service").glob("*.c")),
               *(canopen / f"canopen_{name}.c" for name in ("sdo", "nmt", "heartbeat")), avatar / "avatar_m_pdo.c"]
    executable = folder / "motor_bus.exe"
    subprocess.run([compiler, "-std=gnu99", "-D__USE_MINGW_ANSI_STDIO=1", *(f"-I{path}" for path in includes),
                    *map(str, sources), "-o", str(executable)], check=True)
    return executable


@pytest.mark.parametrize("scenario", SCENARIOS)
def test_simulated_bus(simulator, scenario):
    result = subprocess.run([str(simulator), scenario], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    assert result.stdout.rstrip().endswith(f"MOTOR_BUS PASS {scenario}")


def test_desktop_and_firmware_limits_agree():
    from robot_studio.communication import protocol
    header = (STUDIO / "firmware/components/motor_service/include/motor_service.h").read_text(encoding="utf-8")
    values = {name: int(value) for name, value in re.findall(r"#define MOTOR_PROFILE_(\w+) (\d+)", header)}
    assert (values["MAX_RPM"], values["COMMON_RPM"], values["MAX_STEPS"], values["MAX_TOTAL_MS"]) == (
        protocol.PROFILE_MAX_RPM, protocol.PROFILE_COMMON_RPM, protocol.PROFILE_MAX_STEPS,
        protocol.PROFILE_MAX_TOTAL_MS)
    m8010, m8025, m6030 = (int(value) for value in re.findall(r"#define MOTOR_PROFILE_M\d+_RPM (\d+)", header))
    assert protocol.PROFILE_JOINT_RPM == {1: m8010, 2: m8025, 3: m8010, 4: m6030, 5: m6030, 6: m6030}
    assert max(protocol.PROFILE_JOINT_RPM.values()) == protocol.PROFILE_MAX_RPM


def _run_counters(lines):
    from robot_studio.modules.experiments.analysis import _run_can
    from robot_studio.modules.experiments.telemetry import diagnostic
    return _run_can([event for line in lines if (event := diagnostic(line, 0, 0))])


@pytest.mark.parametrize("scenario, end", (("speed", "FINISHED"), ("stop_fast", "FINISHED"), ("peer_silent", "FAULT")))
def test_every_run_reports_its_can_counters(simulator, scenario, end):
    """Completed, stopped and faulted runs. The simulator checks that the motor is disabled at each report."""
    lines = subprocess.run([str(simulator), scenario], capture_output=True, text=True, timeout=30).stdout.splitlines()
    assert [line for line in lines if line.startswith("MODE_CAN_REPORT")] == [
        "MODE_CAN_REPORT,PREPARED", f"MODE_CAN_REPORT,{end}"]
    run = _run_counters(lines)
    assert run["messages"] > 100 and run["not_delivered"] == 0
    assert abs(run["ack_errors"] - run["messages"] / 100) <= 1      # the simulator reports one error per 100


def test_counters_are_never_guessed():
    status = "TIVA_CAN_STATUS,tx_ok={},tx_att={},ack={},bit1=0,bit0=0,stuff=0,form=0,crc=0"
    start, end = "MODE_CAN_REPORT,PREPARED", "MODE_CAN_REPORT,FINISHED"
    assert _run_counters([start, status.format(50, 50, 7), end, status.format(150, 151, 30)]) == {
        "messages": 101, "ack_errors": 23, "not_delivered": 1, "bit_errors": 0, "receive_errors": 0}
    assert _run_counters([start, status.format(50, 50, 7)]) is None                                 # no end report
    assert _run_counters([start, status.format(50, 50, 7), end, status.format(9, 9, 0)]) is None    # Tiva restarted
    assert _run_counters([status.format(50, 50, 7), status.format(150, 150, 9)]) is None            # older firmware
    assert _run_counters([start, "TIVA_CAN_STATUS,tx_ok=5", end, status.format(150, 150, 9)]) is None
