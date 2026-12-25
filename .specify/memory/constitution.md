# Project constitution

Rules that every change in this repository follows. They come from how the project has been run on the bench so far.

## 1. Bench safety comes first

- The software can make a motor turn. Treat every motion command as a physical action.
- An AI agent never sends a motion command on its own decision. A person at the bench starts every motion, with a hand on the supply cutoff.
- STOP in the program is a software request. The supply cutoff is the only real stop.
- Flashing halts and resets the controller. Flash only with the motor's torque inhibited, and only after the person at the bench agrees.
- Wiring changes are made with everything switched off.
- A firmware safety limit is changed only with recorded bench evidence that justifies the new value. The evidence and the reasoning go in `research.md` and in a comment next to the limit.

## 2. Say what was checked

- Every claim is labelled: verified on hardware, verified by test, compiles only, or not checked.
- "Compiles" is not "works". Firmware is not called working until it has run on a motor and the log shows the expected result.
- A failed step is reported with the full error text. No silent retries with different options.

## 3. One owner of the CAN bus

- One controller (the Tiva C) owns the bus. The desktop program talks only to the controller, over serial.
- Desktop and firmware are updated together whenever the serial protocol changes. New firmware features are announced with a `STUDIO_CAP` capability line, and the desktop must keep working with older firmware.

## 4. Small steps, proven in order

- One motor before two, two before six. A step is finished only when its bench test has passed.
- Recorded data is never filled in, interpolated or invented. A value that was not measured is `NaN`.
- Recording folders are evidence. They are not edited or deleted.

## 5. Keep it simple for the operator

- The Simple Test screen shows only what a test needs. Everything else stays behind the Advanced tick box.
- Every recording produces one `matlab_data.csv` with the same columns.
