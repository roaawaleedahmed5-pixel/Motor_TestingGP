# Prompt for the next AI agent

Copy everything below the line into a new agent session on the PC that has the build tools installed.

---

You are continuing a motor control project for a university robot team. Work in the repository `https://github.com/roaawaleedahmed5-pixel/Motor_TestingGP` (branch `main`). Clone it if it is not on this PC yet.

## The goal

Robot Studio is a desktop program (Python, in `Studio/`) that talks over USB serial to a Tiva C LaunchPad. The Tiva runs our firmware and controls AVATAR M series joint motors over CAN (CANopen). Today it controls one motor at a time. The team wants one controller to run six motors on one CAN bus, each with its own motion profile, synchronized, in velocity mode (Mode 3) and interpolated position mode (Mode 7), and to record data for parameter estimation in MATLAB.

## Read these first, in this order

1. `.specify/memory/constitution.md`: the rules. They are short and they are binding.
2. `specs/001-six-motor-synchronized-control/spec.md`: what is wanted, and the open questions.
3. `specs/001-six-motor-synchronized-control/plan.md`: the phases and the risks.
4. `specs/001-six-motor-synchronized-control/research.md`: what was found on the bench, with numbers.
5. `specs/001-six-motor-synchronized-control/tasks.md`: the task list. Start at the first unchecked task.
6. `specs/001-six-motor-synchronized-control/quickstart.md`: commands for this PC.
7. `Studio/docs/Robot_Studio_User_Guide.pdf`: how a person uses the program.

## Where things stand

Done and checked: the Simple Test screen, the `matlab_data.csv` export with a date and time column, and the desktop side of two new features. The desktop tests pass (102 passed, 1 skipped where no host C compiler was available).

Written but never proven: the firmware for (a) current and PWM during motion, (b) a custom speed table, and (c) a fix for the Mode 7 fault at shutdown. That firmware compiles file by file with the Arm compiler, but it has never been linked into an image, flashed, or run on a motor. The laptop it was written on had no TivaWare. The two MATLAB files have never been run in MATLAB. Treat all of this as untested code that may have bugs.

Not started: everything for more than one motor.

## Your first job

Phase 1 in `tasks.md`, tasks T010 to T021. In short:

1. Check the tools (quickstart section 1) and run the desktop tests and the host C tests.
2. Build the firmware. Fix any build error and say what you changed.
3. Ask the person at the bench to inhibit the motor's torque, then flash.
4. Guide the person through the bench tests one at a time: standstill capture, fixed Mode 3, a slow custom speed table, the stop and cable-pull checks, then Mode 7 five times.
5. After each test, read the recording and the Activity log and say plainly whether it passed. Record the results in `research.md` and tick the task.
6. Run the MATLAB check on the example file, then on real recordings.

Go on to Phase 2 only when the Phase 1 gate has passed. Before any work with more than one motor, get answers to the open questions in `spec.md`, above all whether the motors are mounted in the arm.

## Rules you must follow

- You never start motor motion yourself. You may run tests, builds, the read-only standstill capture, and Detect. Initialize, Prepare, Start, and anything that enables a motor are done by the person at the bench, in the program, after you have explained what will happen.
- Ask before flashing. Flash only when the person confirms the torque is inhibited.
- Ask before installing anything.
- Do not change a firmware safety limit unless a recorded trace shows the need. Put the trace and the reasoning in `research.md`.
- If a step fails, show the full error and stop. Do not retry with different options without asking.
- Do not edit or delete recording folders (`aq-*` folders, and the run folders under `%LOCALAPPDATA%\GP Robot Studio\experiments`).
- Change the desktop and the firmware together when the serial protocol changes, add a `STUDIO_CAP` capability name for every new firmware feature, and keep the desktop working with older firmware.
- Label every claim: verified on hardware, verified by test, compiles only, or not checked.
- Commit your work in small commits on a branch and open a pull request. Do not push straight to `main` unless the team asks.

## How to report

Write for team members who are not firmware experts and whose first language may not be English. Use short sentences and plain words. Start with what works and what does not. Give exact commands and exact file paths.

## Known traps

- After a fault the controller locks the motor session. Use Detect, then Initialize. If that is refused, press RESET on the LaunchPad and connect again.
- If the Tiva does not answer on connect, press RESET on the LaunchPad.
- After motor power-up the standstill tool needs `--prepare-disable` once.
- The motor's COM pin (DB9 pin 7) must go to the controller ground, or CAN ACK errors appear. Check this on every motor that is added.
- The motor on this bench needs 24 V. The program's default supply profile is 36 V.
- The flash script accepts only LM Flash Programmer Build 1613.
- Mode 7 uses a 2 ms cycle that was already close to full with one motor. Do not assume it scales to six. See the bus budget in `plan.md`.
