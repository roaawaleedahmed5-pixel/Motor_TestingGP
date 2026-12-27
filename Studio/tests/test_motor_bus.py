"""Real motor firmware logic against simulated motors on one bus. No hardware."""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

STUDIO = Path(__file__).resolve().parents[1]
ROOT = STUDIO.parent
SOURCE = STUDIO / "tests/test_motor_bus.c"
SCENARIOS = ("speed", "short_steps", "overspeed_slow", "overspeed_fast", "stop_fast", "other_joint", "scan",
             "scan_seven", "scan_conflict", "scan_single", "new_motor", "six_run", "peer_silent", "peer_enabled",
             "peer_emergency", "peer_restart", "peer_stopped", "sync_run", "sync_stop", "sync_missing", "sync_six", "sync_peer", "sync_watchdog", "sync_settle", "sync_moving", "sync_settle_jitter", "sync_large", "sync_watchdog_retained", "sync_watchdog_variant", "sync_unknown_alarm", "sync_final_settle", "sync_final_timeout", "sync_repeat", "sync_run_4ms", "sync_large_4ms", "sync_missing_4ms", "sync_final_settle_4ms", "sync_final_timeout_4ms", "sync_final_jitter", "sync_missing_ack_4ms",
             "sync_heartbeat_loss",
             "sync_heartbeat_disable_failure")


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
    includes = [STUDIO / "firmware/components/motor_service/include", ROOT / "CANComm", canopen, avatar, STUDIO / "firmware/components/sync_service/include",
                ROOT / "ServoDrive/CiA402", *([STUDIO / "tests/host_compat"] if old else [])]
    sources = [SOURCE, *sorted((STUDIO / "firmware/components/motor_service").glob("*.c")),
               *(canopen / f"canopen_{name}.c" for name in ("sdo", "nmt", "heartbeat")), avatar / "avatar_m_pdo.c", STUDIO / "firmware/components/sync_service/sync_service.c"]
    executable = folder / "motor_bus.exe"
    subprocess.run([compiler, "-std=gnu99", "-D__USE_MINGW_ANSI_STDIO=1", *(f"-I{path}" for path in includes),
                    *map(str, sources), "-o", str(executable)], check=True)
    return executable


@pytest.mark.parametrize("scenario", SCENARIOS)
def test_simulated_bus(simulator, scenario):
    result = subprocess.run([str(simulator), scenario], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    assert result.stdout.rstrip().endswith(f"MOTOR_BUS PASS {scenario}")
    if scenario.startswith("sync_missing"):
        delta=next(line for line in result.stdout.splitlines() if line.startswith("SYNC_CAN_CYCLE_DELTA,"))
        fields=dict(pair.split("=") for pair in delta.split(",")[1:])
        assert fields["ack"]==("1" if "_ack_" in scenario else "0")
        assert fields["tx_attempts"]==fields["tx_ok"]
        assert "stage=TPDO" in result.stdout and "tx_confirmed=1" in result.stdout
        assert "SYNC_AXIS_FAULT," in result.stdout
        assert "SYNC_AXIS_TERMINAL," in result.stdout


def test_desktop_and_firmware_limits_agree():
    from robot_studio.communication import protocol
    header = (STUDIO / "firmware/components/motor_service/include/motor_service.h").read_text(encoding="utf-8")
    values = {name: int(value) for name, value in re.findall(r"#define MOTOR_PROFILE_(\w+) (\d+)", header)}
    protocol_max = int(re.search(
        r"#define MOTOR_CANOPEN_MAX_RPM (\d+)",
        (STUDIO / "firmware/components/motor_service/include/motor_initialization.h").read_text(encoding="utf-8")
    ).group(1))
    assert (protocol_max, values["COMMON_RPM"], values["MAX_STEPS"], values["MAX_TOTAL_MS"]) == (
        protocol.PROFILE_MAX_RPM, protocol.PROFILE_COMMON_RPM, protocol.PROFILE_MAX_STEPS,
        protocol.PROFILE_MAX_TOTAL_MS)
