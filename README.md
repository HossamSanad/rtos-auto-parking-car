# RTOS Auto-Parking Car

An Arduino-based model car that runs its subsystems as concurrent real-time tasks under FreeRTOS.
Project for the Embedded Systems course (CSEN 701) at the German University in Cairo, Winter 2022.

![Driving demo](media/driving-demo.gif)

The car was built and demonstrated in 2022. The photos and videos show it. The original firmware was not preserved. This repository contains a 2026 re-implementation of the same design, verified by 111 unit tests and a host simulation of both boards. See [Verification](#verification).

## What the car does

- Runs its features as separate tasks under FreeRTOS on two Arduino boards.
- Parks itself with four ultrasonic sensors, one on the front, one on the back and one on each side.
- Detects rain and drives a servo "wiper" automatically.
- Shows the fuel level as 1, 2 or 3 on a 7-segment display, from a water level sensor.
- Has an FM radio with a touchscreen: buttons "play", "stop", "-" and "+", and the tuned frequency below them (100.60 MHz in the [photo](media/touchscreen-front.jpg)). The radio has a telescopic antenna and a speaker.
- Drives four DC motors through an H-bridge motor driver.

| Touchscreen and sensors | Final build |
| --- | --- |
| ![Touchscreen](media/touchscreen-and-sensors.gif) | ![Final build](media/final-build.jpg) |

| Early chassis test | Wiring from above |
| --- | --- |
| ![Chassis](media/chassis.jpg) | ![Wiring](media/top-wiring.jpg) |

## Hardware

The parts this firmware is written for:

| Part | Role |
| --- | --- |
| Arduino Mega 2560 | vehicle controller |
| Arduino Uno | radio controller |
| 4 HC-SR04 ultrasonic sensors | front, rear, left, right: obstacles and parking |
| Raindrop sensor module | rain detection |
| SG90 micro servo | wiper |
| Water level sensor | fuel level |
| 7-segment display | fuel level 1 to 3 |
| L298N dual H-bridge module | DC motor control |
| 2.4" TFT touchscreen (MCUFRIEND-type parallel shield) | radio buttons and frequency |
| TEA5767 FM radio module, PAM8403-class amplifier, antenna, speaker | radio |
| 4WD chassis with DC motors, battery pack | vehicle |

Where the parts sit:

![Top view of the car](docs/layout-top-view.svg)

## Firmware

### Structure

| Path | Board | Content |
| --- | --- | --- |
| [firmware/mega_vehicle](firmware/mega_vehicle) | Arduino Mega 2560 | motors, four distance sensors, emergency stop, auto-parking, rain wiper, fuel level |
| [firmware/uno_infotainment](firmware/uno_infotainment) | Arduino Uno | touchscreen, FM radio tuner |
| [firmware/lib/logic](firmware/lib/logic) | none | decision logic as plain C++ headers |
| [firmware/tests](firmware/tests) | PC | unit tests for the logic |
| [sim](sim) | PC | host simulation of both sketches, Wokwi project files |
| [docs/tools](docs/tools) | PC | wiring source file, schematic generator, pin map check |

### Task priorities

Each board runs FreeRTOS with preemption. A higher number wins. The kernel on these boards has four levels, 0 to 3.

Arduino Mega 2560:

| Priority | Task | Period | Why |
| --- | --- | --- | --- |
| 3 | Sense | 32 ms | Distance sensing and emergency stop. Safety comes first. |
| 2 | Wiper | 32 ms | Rain detection and wiper. The project rule: rain is more important than acceleration. |
| 1 | Command | 32 ms | Reads drive commands from serial. |
| 1 | Drive | 48 ms | Manual driving and auto-parking. Shares its level with Command, round-robin. |
| 0 | Fuel | 256 ms | Fuel level on the 7-segment display. |
| 0 | Telemetry | about 1 s | Status line on serial. Runs only when nothing else is ready. |

Arduino Uno:

| Priority | Task | Period | Why |
| --- | --- | --- | --- |
| 3 | Touch | 48 ms | A press must never be missed. |
| 2 | Radio | 96 ms | Tunes and mutes the radio chip. |
| 1 | Display | 96 ms | Drawing is slow and can wait. |

The project rule is that rain is more important than the radio and more important than acceleration.
Rain and acceleration are on the Mega, so the kernel enforces that part: Wiper is above Drive.
The radio is on the Uno. The two boards are not connected, and each has its own processor, so the radio can never delay the wiper. There is nothing for a priority to enforce between them.

Shared data is guarded by mutexes with priority inheritance. Every wait for a mutex has a time limit.
See [docs/architecture.md](docs/architecture.md) for the task diagrams, the shared resources and the parking state machine.

Safety behaviour on the Mega:

- The Sense task stops the motors itself when the sensor in the direction of travel reads at or below the stop distance. It does not wait for the Drive task.
- Manual drive commands expire after 480 ms unless the sender repeats them. A lost serial link stops the car.
- The four sensors are fired one at a time, 32 ms apart, so they do not hear each other. The sensor that faces the direction of travel is fired every second slot.
- Echoes are timed by interrupts, so no task waits for one.
- Auto-parking gives up with a fault when the way ahead is blocked, when it finds no gap in 12 s, when the rear sensor goes silent, when the gap is too narrow, or when reversing takes more than 15 s.
- A stack overflow or failed allocation switches the motors off before halting.

### Auto-parking

The car drives forward along a row of obstacles. A side sensor finds a gap: an obstacle first, then free space for long enough. The car backs up to the middle of the gap, turns a quarter turn on the spot with its tail toward the gap, and reverses in. The side sensors keep it off the walls. The rear sensor slows it down and stops it. The front sensor aborts the search if the way is blocked.

The car has no wheel encoders. Gap length and the quarter turn are timed, so they depend on battery and floor and must be tuned on the car.

### Wiring

![Mega schematic](docs/schematic-mega.svg)

![Uno schematic](docs/schematic-uno.svg)

Arduino Mega 2560:

<!-- BEGIN GENERATED: pins-mega -->
| Pin | Connected to | Constant in `config.h` | Note |
| --- | --- | --- | --- |
| D2 | HC-SR04 front: Echo | `PIN_SONAR_ECHO_FRONT` | INT4 |
| D3 | HC-SR04 rear: Echo | `PIN_SONAR_ECHO_REAR` | INT5 |
| D5 | L298N dual H-bridge: ENA | `PIN_MOTOR_ENA` | left speed |
| D6 | L298N dual H-bridge: ENB | `PIN_MOTOR_ENB` | right speed |
| D9 | SG90 servo (wiper): Signal (orange) | `PIN_WIPER_SERVO` |  |
| D18 | HC-SR04 left side: Echo | `PIN_SONAR_ECHO_LEFT` | INT3 |
| D19 | HC-SR04 right side: Echo | `PIN_SONAR_ECHO_RIGHT` | INT2 |
| D22 | L298N dual H-bridge: IN1 | `PIN_MOTOR_IN1` |  |
| D23 | L298N dual H-bridge: IN2 | `PIN_MOTOR_IN2` |  |
| D24 | L298N dual H-bridge: IN3 | `PIN_MOTOR_IN3` |  |
| D25 | L298N dual H-bridge: IN4 | `PIN_MOTOR_IN4` |  |
| D30 | HC-SR04 front: Trig | `PIN_SONAR_TRIG_FRONT` |  |
| D31 | HC-SR04 rear: Trig | `PIN_SONAR_TRIG_REAR` |  |
| D32 | HC-SR04 left side: Trig | `PIN_SONAR_TRIG_LEFT` |  |
| D33 | HC-SR04 right side: Trig | `PIN_SONAR_TRIG_RIGHT` |  |
| D38 | 7-segment display (fuel 1-3): a | `PIN_SEGMENT_A` | 220 Ω |
| D39 | 7-segment display (fuel 1-3): b | `PIN_SEGMENT_B` | 220 Ω |
| D40 | 7-segment display (fuel 1-3): c | `PIN_SEGMENT_C` | 220 Ω |
| D41 | 7-segment display (fuel 1-3): d | `PIN_SEGMENT_D` | 220 Ω |
| D42 | 7-segment display (fuel 1-3): e | `PIN_SEGMENT_E` | 220 Ω |
| D43 | 7-segment display (fuel 1-3): f | `PIN_SEGMENT_F` | 220 Ω |
| D44 | 7-segment display (fuel 1-3): g | `PIN_SEGMENT_G` | 220 Ω |
| A0 | Raindrop sensor module: AO | `PIN_RAIN_SENSOR` | falls when wet |
| A1 | Water level sensor (fuel): S | `PIN_FUEL_SENSOR` | 100 kΩ to GND |
| USB | USB serial (commands, telemetry): 9600 baud | `SERIAL_BAUD` | F B L R S P |
<!-- END GENERATED: pins-mega -->

Arduino Uno:

<!-- BEGIN GENERATED: pins-uno -->
| Pin | Connected to | Constant in `config.h` | Note |
| --- | --- | --- | --- |
| D2 | 2.4" TFT touch screen (8-bit parallel): LCD_D2 | fixed by the display library |  |
| D3 | 2.4" TFT touch screen (8-bit parallel): LCD_D3 | fixed by the display library |  |
| D4 | 2.4" TFT touch screen (8-bit parallel): LCD_D4 | fixed by the display library |  |
| D5 | 2.4" TFT touch screen (8-bit parallel): LCD_D5 | fixed by the display library |  |
| D6 | 2.4" TFT touch screen (8-bit parallel): LCD_D6 / touch XP | `PIN_TOUCH_XP` |  |
| D7 | 2.4" TFT touch screen (8-bit parallel): LCD_D7 / touch YM | `PIN_TOUCH_YM` |  |
| D8 | 2.4" TFT touch screen (8-bit parallel): LCD_D0 | fixed by the display library |  |
| D9 | 2.4" TFT touch screen (8-bit parallel): LCD_D1 | fixed by the display library |  |
| D10 | TEA5767 FM radio module: SDA | `PIN_RADIO_SDA` | software I2C |
| D11 | TEA5767 FM radio module: SCL | `PIN_RADIO_SCL` | software I2C |
| A0 | 2.4" TFT touch screen (8-bit parallel): LCD_RD | fixed by the display library |  |
| A1 | 2.4" TFT touch screen (8-bit parallel): LCD_WR / touch YP | `PIN_TOUCH_YP` |  |
| A2 | 2.4" TFT touch screen (8-bit parallel): LCD_RS / touch XM | `PIN_TOUCH_XM` |  |
| A3 | 2.4" TFT touch screen (8-bit parallel): LCD_CS | fixed by the display library |  |
| A4 | 2.4" TFT touch screen (8-bit parallel): LCD_RST | fixed by the display library | so A4 is not free for I2C |
<!-- END GENERATED: pins-uno -->

All pins and thresholds are named constants in the `config.h` of each sketch.
The schematics, these tables and the Wokwi diagrams are generated from [docs/tools/wiring.json](docs/tools/wiring.json). `python3 docs/tools/check_pins.py` fails if they and the two `config.h` files disagree. `make test` runs it.
See [docs/wiring.md](docs/wiring.md) for the wiring notes of each part.

### Radio

This implementation uses a TEA5767 module on I2C, with a small amplifier (PAM8403 class) and the speaker behind it.

- play clears the chip's mute bit. stop sets it.
- "-" and "+" move the frequency by 0.1 MHz between 87.5 and 108.0 MHz. At the end of the band it wraps around to the other end.
- The screen shows the frequency in the same form as the photo, for example `100.60`.
- The 5-byte tuning frame is built by hand in [radio_logic.h](firmware/lib/logic/radio_logic.h) and tested against the datasheet formula.
- The display uses pin A4 as its reset line, and A4 is also the Uno's hardware I2C data pin. The sketch therefore does I2C in software on D10 and D11, which the display leaves free.
- The firmware only writes to the radio chip. It does not read signal strength or search for stations.

### Fuel level

The display shows 1, 2 or 3. The level changes with hysteresis, so it does not flicker at a boundary.
When the sensor is dry or unplugged the display shows `E` (empty). An unplugged input floats, so the wiring adds a 100 kΩ resistor from the signal pin to ground.

### Design choices

This implementation makes the following choices:

- The Mega runs the vehicle and the Uno runs the radio. The two boards share only ground.
- The radio is a TEA5767 FM module with a PAM8403-class amplifier.
- The motor driver is an L298N module, fed by the battery pack.
- The touchscreen is a 2.4" MCUFRIEND-type parallel shield, wired to the Uno.
- Drive commands are single characters over serial: `F` `B` `L` `R` `S` `P`.
- Thresholds and times are named constants in `config.h`: parking distances and times, motor duties, rain levels, fuel calibration, touch calibration, the 480 ms command timeout.
- The FreeRTOS port uses the AVR watchdog timer as its tick, so the watchdog is not used as a reset.
- The tick is 16 ms from an oscillator with about 10 % tolerance. All periods are multiples of 16 ms and approximate.
- The Uno RAM budget leaves about 80 bytes to spare. See [docs/architecture.md](docs/architecture.md).

### Build

Libraries: `FreeRTOS`, `Servo`, `MCUFRIEND_kbv`, `Adafruit GFX Library`, `Adafruit TouchScreen`.

```sh
arduino-cli core install arduino:avr
arduino-cli lib install FreeRTOS Servo MCUFRIEND_kbv "Adafruit GFX Library" "Adafruit TouchScreen"

cd firmware
arduino-cli compile --fqbn arduino:avr:mega --libraries lib --warnings all mega_vehicle
arduino-cli compile --fqbn arduino:avr:uno  --libraries lib --warnings all uno_infotainment
```

In the Arduino IDE, copy `firmware/lib/logic` into the sketchbook `libraries` folder first.

## Verification

### Unit tests

```sh
cd firmware/tests
make test
```

This needs `g++` with C++17 and `python3`. It runs 111 test cases and the pin map check. The tests cover the parking state machine and its faults, the sensor rotation, the emergency stop rule, the dead-man timeout, echo capture, the distance and speed mapping, rain level and wiper speed, fuel level, 7-segment encoding, the radio frame and the touch logic.

### Host simulation

```sh
cd sim/host
make run
```

This compiles the two sketch files unchanged for the PC, against a model of the FreeRTOS kernel and of the hardware, and runs 15 scenarios. Among them: the car parks between two boxes in a 2D world, the sensing task stops it in front of a wall, the wiper task runs before the drive task every time both are ready, and the radio chip receives the expected bytes.

[sim/README.md](sim/README.md) describes the model and the scenarios. The same folder has Wokwi project files for both boards.

### Pin map check

`python3 docs/tools/check_pins.py` checks that the 30 pin constants in the two `config.h` files agree with `wiring.json`, the pin tables, the schematics and the Wokwi diagrams.

### Compile

Both sketches compile with `arduino-cli` for their boards, with all warnings on.

| Sketch | Flash | Global RAM |
| --- | --- | --- |
| `mega_vehicle` | 25106 of 253952 bytes (9%) | 723 of 8192 bytes |
| `uno_infotainment` | 28122 of 32256 bytes (87%) | 477 of 2048 bytes |

Measured with arduino-cli, AVR core 1.8.8 and FreeRTOS 11.3.3-0. Task stacks are allocated on top of the global RAM. The Uno budget is in [docs/architecture.md](docs/architecture.md).

## Videos

Full clips are in [media/](media).

## History

- Winter 2022 term: the car was built and demonstrated for the course, with all the features above running on the hardware. The videos are from then (December 2022 to January 2023). The GIFs and still pictures were cut from those videos in 2026.
- 2026: the firmware was re-implemented, together with its tests, the simulation, the schematics and the documents in `docs/`. See [CHANGELOG.md](CHANGELOG.md).
