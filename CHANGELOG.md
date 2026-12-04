# Changelog

The car was built and demonstrated in the Winter 2022 term as coursework. The photos and videos are from then (December 2022 to January 2023).

## 2026

Re-implementation of the firmware, with tests, a simulation and documentation.

### Contents

- `firmware/mega_vehicle`: Arduino Mega 2560 sketch with six FreeRTOS tasks at four priority levels. Four ultrasonic sensors read one at a time through echo interrupts, emergency stop in the sensing task, manual driving with a dead-man timeout, auto-parking, rain wiper, fuel level as 1, 2 or 3 on the 7-segment display.
- `firmware/uno_infotainment`: Arduino Uno sketch with three FreeRTOS tasks. Touchscreen with play, stop, "-" and "+", a TEA5767 FM tuner on software I2C, the frequency on the screen.
- `firmware/lib/logic`: the decision logic as plain C++ headers with no Arduino dependencies.
- Mutexes with priority inheritance and time limits around the shared state, the motor pins, the ADC and the display bus. Stack overflow and out-of-memory hooks that switch the motors off.
- `docs/architecture.md` and `docs/wiring.md`. Schematics for both boards and a top view of the car (`docs/*.svg`), generated from `docs/tools/wiring.json`.
- `sim/wokwi`: Wokwi project files for both boards.
- Demo GIFs and still pictures cut from the 2022 videos.

### Verification

- 111 unit test cases for the logic, on a PC (`firmware/tests`, `make test`).
- `docs/tools/check_pins.py`: `config.h`, the pin tables, the schematics and the Wokwi diagrams agree. `make test` runs it.
- 15 scenarios in a host simulation that compiles both sketch files against a model of the kernel and the hardware (`sim/host`, `make run`).
- Both sketches compile with `arduino-cli` for their boards, with all warnings on.
