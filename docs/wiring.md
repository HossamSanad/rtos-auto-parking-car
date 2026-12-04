# Wiring

This is the wiring the firmware in `firmware/` uses.

All pins are named constants in the `config.h` of each sketch. Change them there if your wiring differs.

The schematics and the pin tables on this page are generated from [tools/wiring.json](tools/wiring.json):

```sh
python3 docs/tools/gen_schematics.py   # redraw after editing wiring.json
python3 docs/tools/check_pins.py       # fails if config.h, the tables, the schematics or the Wokwi diagrams disagree
```

## Where the parts sit

![Top view](layout-top-view.svg)

Solid outlines are parts that can be seen in the photos. Dashed outlines are parts that the photos do not show; their position is approximate.

## Arduino Mega 2560 (`firmware/mega_vehicle`)

![Mega schematic](schematic-mega.svg)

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

Notes:

- L298N. Remove the ENA and ENB jumpers, so the Mega controls the speed. The two left motors share OUT1/OUT2, the two right motors share OUT3/OUT4. If a side runs backwards, swap its two motor wires. D5 and D6 use Timer3 and Timer4. The Servo library takes Timer5, so D44 to D46 must not be used for motor PWM.
- HC-SR04. Each sensor needs 5 V. Each echo pin must be an interrupt pin: on a Mega these are D2, D3, D18, D19, D20 and D21. D20 and D21 are left free. The firmware fires one sensor every 32 ms, so the sensors need no shielding from each other.
- Raindrop sensor. Use the analog output (AO). The reading falls when the board gets wet.
- Servo. An SG90 can be powered from the Mega's 5 V pin for a test. A separate 5 V supply is better when the motors run.
- Water level sensor. Add 100 kΩ from the signal pin to ground. Without it an unplugged sensor leaves A1 floating and the display shows a random level. With it the display shows `E`.
- 7-segment display. Common cathode, one 220 Ω resistor per segment. For a common anode display, connect the common pin to 5 V and set `SEGMENT_COMMON_ANODE` in `config.h`. The decimal point is not used.
- Serial. 9600 baud over USB. Commands are single characters: `F` forward, `B` back, `L` left, `R` right, `S` stop, `P` park. Movement commands must be repeated at least every 480 ms.
- Power. The battery pack beside the car feeds the motor supply terminal of the L298N (VBAT in the schematic). All grounds must be joined: Mega, L298N, battery and every module.

## Arduino Uno (`firmware/uno_infotainment`)

![Uno schematic](schematic-uno.svg)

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

Notes:

- Display. A 2.4" MCUFRIEND-type shield with an 8-bit parallel interface. Its pins are fixed by the `MCUFRIEND_kbv` library. In the photos the display sits at the front of the car on jumper wires, not plugged onto the board. The resistive touch panel shares four of the display pins.
- Radio. This implementation uses a TEA5767 module. Its I2C address is 0x60. The Uno's hardware I2C pins are A4 and A5, but the display uses A4 as its reset line. Moving the reset line is not possible on the shield. The sketch therefore does I2C in software on D10 (SDA) and D11 (SCL), two of the pins the display leaves free. The lines are open-drain with the Uno's internal pull-ups. Most TEA5767 modules add their own pull-ups.
- Audio. The TEA5767 has a line-level output. A small amplifier (for example a PAM8403) drives the speaker. The firmware does not control the amplifier. Volume is set on the amplifier.
- Antenna. The telescopic antenna goes to the ANT pin of the radio module.

## Between the boards

Nothing. The two boards do not exchange data. Each runs its own FreeRTOS scheduler. They only share ground.
