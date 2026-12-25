# Setup on a new PC

Everything here was written on a laptop that could not build the full firmware. Lines marked "expected" have not been run.

## 1. Tools

| Tool | Check | Needed for |
| --- | --- | --- |
| git | `git --version` | getting the code |
| uv | `uv --version` | the desktop program and its tests |
| Arm GNU Toolchain | `arm-none-eabi-gcc --version` | building the firmware |
| TivaWare 2.2.0.295 | the file `C:\ti\TivaWare_C_Series-2.2.0.295\driverlib\gcc\libdriver.a` exists | building the firmware |
| LM Flash Programmer, Build 1613 exactly | `LMFlash.exe --version` | flashing |
| TI Stellaris ICDI driver | Device Manager shows "Stellaris ICDI JTAG/SWD Interface" without a warning | flashing |
| gcc for Windows (for example WinLibs or MSYS2) | `gcc --version` | host C tests |
| MATLAB | | the two .m files |

## 2. Code and desktop tests

```powershell
git clone https://github.com/roaawaleedahmed5-pixel/Motor_TestingGP
cd Motor_TestingGP\Studio
uv sync --python 3.13
uv run pytest
```

Expected with `gcc` on the PATH: 103 passed. Without it: 102 passed, 1 skipped.

## 3. Host C tests (expected commands, from `Studio/`)

```powershell
gcc -std=gnu99 -Ifirmware/components/motor_service/include tests/test_motor_lifecycle.c firmware/components/motor_service/motor_lifecycle.c -o $env:TEMP\lifecycle.exe
& $env:TEMP\lifecycle.exe
```

It must print `MOTOR_LIFECYCLE_POLICY PASS`.

## 4. Build the firmware (from the repository root)

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\build.ps1 -Studio
```

It must end with `BUILD_OK,...\build\studio_j6.bin,SHA256=...`.

## 5. Flash (a person at the bench, torque inhibited)

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\Firmware\TivaC\flash.ps1 -Action Program -Inhibited -Studio
```

The first line only inspects. The second backs up the old image to `Firmware\TivaC\build\backup-<time>.bin`, then erases, programs and verifies. Close Robot Studio first.

## 6. Run the program

```powershell
cd Studio
uv run robot-studio
```

Follow the PDF guide: `Studio/docs/Robot_Studio_User_Guide.pdf`.

## 7. Standstill capture (no motion command is sent)

Close Robot Studio. Replace `COM3` and the node number.

```powershell
cd Studio
$out = "aq-j4-$(Get-Date -Format yyyyMMdd-HHmmss)"
uv run python -m robot_studio.acquisition --port COM3 --node 4 --output $out --capture --hybrid --stream --aligned --torque-inhibited --rate 100 --duration-ms 10000 --test-timer 3 10
uv run python -m robot_studio.matlab_export $out
```

Add `--prepare-disable` once after the motor has been powered up. A good run has `terminal_reason: COMPLETE` and zero error counts in `acquisition_quality.json`.

## 8. MATLAB check

```matlab
cd Studio
params = estimate_motor_parameters("docs\example_matlab_data.csv");
```

Expected: R 1.5, Ke 1.2, J 0.02, B 0.05, Tc 0.15.
