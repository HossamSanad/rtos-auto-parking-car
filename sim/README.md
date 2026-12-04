# Simulation

The firmware is exercised in a host simulation on a PC.

| Folder | What it is |
| --- | --- |
| `host/` | The two sketch files, compiled for the PC against a model of the FreeRTOS kernel and of the hardware. 15 scenarios pass. |
| `wokwi/` | Wokwi project files (`diagram.json`, `wokwi.toml`) for both boards. |

## Host simulation

```sh
cd sim/host
make run      # needs g++ with C++17; builds into ./build
make clean
```

`mega_scenarios.cpp` and `uno_scenarios.cpp` include the real `.ino` files with `#include`. The sketch code is not copied or changed. The headers in `shim/` stand in for `Arduino.h`, `Arduino_FreeRTOS.h` and the display, touch and servo libraries.

What is modelled:

- Kernel (`shim/sim.cpp`): tasks with priorities, a 16 ms tick, preemption, round-robin on equal priority, `vTaskDelayUntil`, queues, mutexes with priority inheritance and timeouts, critical sections. Each task is a host thread; only one runs at a time. Simulated time advances by a cost for each hardware and kernel call.
- Hardware (`shim/sim.cpp`): pins, PWM, pin interrupts, the ADC (with detection of two tasks using it at once), the serial port (with the time a line takes to send), the servo, the TFT as a record of text and fills, the touch panel (with detection of a read during a draw).
- World (`world.h`): HC-SR04 sensors that answer a trigger with an echo of the right length, an I2C device that decodes the bit-banged bus, and a 2D car with four ray-cast sensors among boxes.

`kernel_selftest.cpp` tests the kernel model itself, so that the scenario results mean something.

### Scenarios

| Program | Scenario | What it shows |
| --- | --- | --- |
| kernel_selftest | priority-order, preemption, round-robin, inheritance, mutex-timeout, queue-handoff, critical-section | The kernel model behaves like FreeRTOS in these respects. |
| mega_sim | parking | The car finds the gap between two boxes on its right, backs in and stops 6 to 12.5 cm from the box behind it, without touching anything. |
| mega_sim | front-obstacle | Driving at a wall: the car slows, then stops short of it. When commands stop arriving, the car stops. |
| mega_sim | rain | The wiper speeds up with rain while the car keeps driving. |
| mega_sim | fuel | The digit follows the water level: 1, 2, 3, and `E` when dry. |
| mega_sim | priorities | Wiper runs before Drive, and Sense before Wiper, every time they are ready in the same tick. A telemetry line is preempted by the tasks above it. The ADC is never used by two tasks at once. Pings are at least 30 ms apart. |
| uno_sim | radio | Each button sends the expected 5 bytes to the TEA5767 at address 0x60, and the screen shows the frequency and status. A held button counts once. |
| uno_sim | no-radio | With no chip on the bus the screen says "no radio" and keeps working. |
| uno_sim | priorities | Touch runs before Radio before Display. Display inherits Touch's priority on the bus mutex. The panel is never read during a draw. |

### What passing looks like

Each check prints `[ ok ]` or `[FAIL]`. Each scenario ends with `PASS` or `FAIL`. The run ends with `ALL SCENARIOS PASSED` and exit code 0.

Transcript of 2026-12-04, shortened to three scenarios:

```text
== parking: find a gap on the right, reverse into it, stop before the box
  [ ok ] motors are off until a command arrives
       t=  1.04s  F=-- B=-- L=-- R=12 park=search fault=none motion=fwd duty=140 rain=dry fuel=2 estop=0
       t=  6.08s  F=-- B=-- L=-- R=50 park=center fault=none motion=rev duty=140 rain=dry fuel=2 estop=0
       t=  7.08s  F=-- B=40 L=-- R=56 park=creep fault=none motion=rev duty=110 rain=dry fuel=2 estop=0
       t=  9.95s  F=-- B=8 L=19 R=14 park=parked fault=none motion=stop duty=0 rain=dry fuel=2 estop=1
       states seen: search center turn reverse creep parked
       final pose: x=87.5 cm, y=-36.1 cm, heading=92 deg; rear gap 8.9 cm; side gaps 19.5 / 14.5 cm
  [ ok ] parking ends in the Parked state
  [ ok ] it went through Search, Center, Turn, Reverse and Creep, in that order
  [ ok ] telemetry reports parked, stopped, duty 0
  [ ok ] both motor enable pins are at 0 % PWM
  [ ok ] the car stands 6 to 12.5 cm from the box behind it (true distance)
  [ ok ] the car is inside the gap
  [ ok ] the car turned about a quarter turn, tail into the gap
  [ ok ] the car never touched a box
  [ ok ] it never drove faster than the parking duties
  [ ok ] it stays put afterwards
PASS parking

== priorities: who runs first when tasks compete
       wiper and drive became ready in the same tick 107 times; wiper ran first 107 times
       sense and wiper became ready in the same tick 321 times; sense ran first 321 times
  [ ok ] rain (wiper) always runs before driving when both are ready in the same tick
  [ ok ] sensing always runs before the wiper when both are ready in the same tick
  [ ok ] no task ever ran before a higher-priority task woken at the same instant
       10 telemetry lines; the slowest took 24.7 ms; each was interrupted at least 4 times by higher tasks
  [ ok ] printing a telemetry line (long, lowest priority) is preempted by the tasks above it
       worst wait from ready to running: sense 0.00 ms, wiper 0.10 ms, drive 0.41 ms, tele 0.62 ms
  [ ok ] sensing never waits more than 0.5 ms
  [ ok ] the wiper never waits more than 1.5 ms, even while driving and printing
  [ ok ] the two ADC users never overlapped (ADC mutex)
  [ ok ] no lock ever timed out
       pings: front 159, rear 55, left 54, right 54; closest two pings 32.0 ms apart
  [ ok ] the sensors fire one at a time, at least 30 ms apart
  [ ok ] driving forward, the front sensor gets every second ping and the others share the rest
PASS priorities

== radio: buttons tune and mute the TEA5767; the screen follows
       I2C frame 1: C0 B0 14 10 10 00   screen: 100.60 MHz, stopped
  [ ok ] power-up: tuned to 100.60 MHz with the mute bit set
  [ ok ] the screen shows 100.60, as in the photo of the car
  [ ok ] and the word stopped
  [ ok ] the four buttons are labelled play, stop, - and +
       I2C frame 2: C0 30 14 10 10 00   screen: 100.60 MHz, playing
  [ ok ] play: same frequency, mute bit cleared
       I2C frame 3: C0 30 20 10 10 00   screen: 100.70 MHz, playing
  [ ok ] +: tuned to 100.70 MHz, still playing
       I2C frame 5: C0 30 08 10 10 00   screen: 100.50 MHz, playing
  [ ok ] - twice: tuned to 100.50 MHz
       I2C frame 6: C0 B0 08 10 10 00   screen: 100.50 MHz, stopped
  [ ok ] stop: same frequency, mute bit set
  [ ok ] a held button is drawn in the pressed colour
       I2C frame 7: C0 B0 14 10 10 00   screen: 100.60 MHz, stopped
  [ ok ] holding + for 2 s steps once, to 100.60 MHz
  [ ok ] and returns to the normal colour on release
  [ ok ] a touch between the buttons sends nothing
  [ ok ] the touch panel was never read in the middle of a draw (TFT bus mutex)
PASS radio
...
ALL SCENARIOS PASSED
```

In the parking transcript `estop=1` at the end is expected: the sensing task saw the rear stop distance in the same moment the parking logic did.

### Scope of the model

- The sketches are compiled for the PC. The model covers their logic, task interplay and I/O, and leaves out the AVR compiler, the processor and the FreeRTOS port.
- Time is a model. Hardware and kernel calls have a cost; plain computation between them is free.
- Stack use is outside the model.
- The car model is simple: two speeds with a lag, no slip, ideal sensors with a narrow beam. The parking times in `config.h` fit this model and need tuning on a real car.
- The radio model checks the bytes on the bus.

## Wokwi

`wokwi/mega_vehicle` and `wokwi/uno_infotainment` each hold a `diagram.json` and a `wokwi.toml`. The part types and pin names follow the Wokwi parts documentation, and `docs/tools/check_pins.py` checks the connections against `config.h`.

To open them, build into a `build` folder next to the `wokwi.toml` and open the folder with the Wokwi extension for VS Code (or `wokwi-cli`):

```sh
cd firmware
arduino-cli compile --fqbn arduino:avr:mega --libraries lib \
    --output-dir ../sim/wokwi/mega_vehicle/build mega_vehicle

arduino-cli lib install "Adafruit ILI9341"
arduino-cli compile --fqbn arduino:avr:uno --libraries lib \
    --build-property "compiler.cpp.extra_flags=-DWOKWI_SIM" \
    --output-dir ../sim/wokwi/uno_infotainment/build uno_infotainment
```

Mega diagram: four HC-SR04 parts (set the distance by clicking a sensor), a servo, a common-cathode 7-segment digit, two potentiometers in place of the rain and water sensors, LEDs on the six motor driver inputs, and a logic analyzer. Type drive commands into the serial monitor.

Uno diagram: Wokwi has no parallel TFT shield, no resistive touch panel and no TEA5767. The sketch has a `WOKWI_SIM` build for this. It swaps in an SPI ILI9341 display and four push buttons (play, stop, -, +), and moves the software I2C to A4 and A5, where a logic analyzer records the frames. The tasks, queues, priorities and the radio logic are the same code. The display and touch drivers are specific to this build. It compiles to 22332 bytes of flash and 490 bytes of RAM.
