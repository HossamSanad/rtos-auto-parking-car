# Firmware architecture

This describes the firmware in this repository, the 2026 re-implementation of the 2022 design.

## Layout

| Path | Content |
| --- | --- |
| `firmware/mega_vehicle` | Arduino Mega 2560 sketch: driving, sensing, parking, wiper, fuel |
| `firmware/uno_infotainment` | Arduino Uno sketch: touchscreen and FM radio |
| `firmware/lib/logic` | decision logic as plain C++ headers, no Arduino code |
| `firmware/tests` | unit tests for the logic, run on a PC |
| `sim/host` | host simulation of both sketches |

The sketches hold the tasks and the hardware access. Every decision (what to do with a reading, which state comes next, which bytes to send) is a pure function or a small class in `lib/logic`, so it can be tested without a board.

## Scheduling

Both boards run Arduino_FreeRTOS 11.3.3 with preemption and time slicing.

- The tick comes from the AVR watchdog timer: 16 ms, accurate to about 10 %. Periods are multiples of 16 ms.
- The library is built with four priority levels, 0 to 3. A higher number wins.
- A task that becomes ready preempts any lower task at once. Tasks on the same level take turns, one tick each.
- Mutexes are FreeRTOS mutexes, so they have priority inheritance: a low task that holds a mutex a higher task is waiting for runs at the higher task's priority until it gives the mutex back.
- Every wait for a mutex has a time limit. On a timeout the task skips its work for that period. It never blocks forever.

## Priorities

This table is the same as the one in each `config.h`. A `static_assert` in each sketch fails the build if the order is broken.

| Board | Priority | Task | Period | Rationale |
| --- | --- | --- | --- | --- |
| Mega | 3 | Sense | 32 ms | Distance sensing and emergency stop. Safety first. |
| Mega | 2 | Wiper | 32 ms | Rain. The project rule: rain is more important than acceleration. |
| Mega | 1 | Command | 32 ms | Serial drive commands. |
| Mega | 1 | Drive | 48 ms | Manual driving and auto-parking. Round-robin with Command. |
| Mega | 0 | Fuel | 256 ms | Fuel level display. |
| Mega | 0 | Telemetry | 1008 ms | Status line. Round-robin with Fuel and the idle task. |
| Uno | 3 | Touch | 48 ms | A press must not be missed. |
| Uno | 2 | Radio | 96 ms | Tune and mute the radio chip. |
| Uno | 1 | Display | 96 ms | Drawing is slow and can wait. |

The project rule also says that rain is more important than the radio. Rain is handled on the Mega and the radio on the Uno. The boards are not connected and each has its own processor and its own scheduler. The radio cannot take processor time from the wiper, so no priority is needed between them, and none can be set.

## Mega 2560 tasks

```mermaid
flowchart LR
    serial([USB serial]) --> command
    subgraph P3 [priority 3]
        sense[Sense<br>32 ms]
    end
    subgraph P2 [priority 2]
        wiper[Wiper<br>32 ms]
    end
    subgraph P1 [priority 1]
        command[Command<br>32 ms]
        drive[Drive<br>48 ms]
    end
    subgraph P0 [priority 0]
        fuel[Fuel<br>256 ms]
        telemetry[Telemetry<br>1008 ms]
    end
    sonars([4 x HC-SR04]) -- echo interrupts --> sense
    command -- command queue --> drive
    sense -- ranges --> state[(vehicle state<br>state mutex)]
    drive <--> state
    wiper --> state
    fuel --> state
    state --> telemetry
    sense -- emergency stop --> motors([L298N<br>motor mutex])
    drive --> motors
    rain([rain sensor]) -- ADC mutex --> wiper
    wiper --> servo([servo])
    water([water sensor]) -- ADC mutex --> fuel
    fuel --> seg([7-segment])
    telemetry --> serial
```

| Task | What it does each period |
| --- | --- |
| Sense | Collects the echo of the previous ping, publishes the range, checks the emergency stop, fires the next sensor. |
| Wiper | Reads the rain sensor, picks the rain level, moves the servo one step. |
| Command | Reads characters from serial and queues the commands. |
| Drive | Applies commands, runs manual drive or the parking state machine, limits speed near obstacles, sets the motors. |
| Fuel | Reads the water sensor, averages 8 samples, shows 1, 2, 3 or `E`. |
| Telemetry | Prints one status line. |

### Shared resources

| Resource | Guard | Used by | Held for |
| --- | --- | --- | --- |
| vehicle state | state mutex | all tasks | a copy of one small struct |
| motor pins | motor mutex | Sense (3), Drive (1) | six pin writes |
| ADC | ADC mutex | Wiper (2), Fuel (0) | one `analogRead`, about 0.1 ms |
| command queue | queue | Command to Drive | |
| echo timestamps | interrupts off | echo ISRs, Sense | a few instructions |

No task holds two mutexes at once, so there is no lock order to get wrong.

Priority inversion on the ADC mutex. Fuel (0) and Wiper (2) share the ADC. If Fuel holds the mutex when Wiper needs it, Fuel inherits priority 2 for the rest of its one conversion. Drive and Command (1) cannot run in between and keep Wiper waiting. The same holds for the motor mutex between Drive and Sense. The wait is bounded by one conversion or six pin writes.

### Distance sensing

The four sensors are fired one at a time, one per 32 ms slot. A sensor only listens to its own ping, and 32 ms is long enough for the echoes of the last ping to die out.

The rotation gives every second slot to the focus sensor: the front one when driving forward, the rear one when reversing. The other three share the remaining slots. So the focus sensor is read every 64 ms and the others every 192 ms. When the car stands still all four are read every 128 ms. The same sensor is never fired twice in a row.

Each echo pin has its own external interrupt. The interrupt stores `micros()` on both edges. No task waits for an echo. Echoes longer than 12 ms (about 2 m) count as "no echo". Drive treats a reading older than 320 ms as missing.

### Emergency stop

Sense checks the reading it has just collected. If it is from the sensor in the direction of travel and at or below the stop distance (front 20 cm, rear 12 cm), Sense takes the motor mutex and switches the motors off itself. It does not wait for Drive, which runs at a lower priority and a longer period. Drive then sees the same reading and keeps the motors off.

Other limits, applied by Drive:

- Speed drops to a creep inside the slow band (front 45 cm, rear 40 cm).
- A manual command expires after 480 ms unless it is repeated.
- Any manual command cancels auto-parking.

## Auto-parking state machine

The code is `ParkingController` in `lib/logic/parking_logic.h`. It is stepped once per Drive period (48 ms).

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Search: P command
    Search --> Center: a side sensor saw an obstacle,<br>then free space for 1.4 s
    Search --> Fault: front at or below 20 cm<br>or no gap within 12 s
    Center --> Turn: backed up for 0.67 s
    Turn --> Reverse: spun for 0.53 s,<br>tail toward the gap
    Reverse --> Creep: rear at or below 40 cm
    Creep --> Reverse: rear above 45 cm
    Reverse --> Parked: rear at or below 12 cm
    Creep --> Parked: rear at or below 12 cm
    Reverse --> Fault: rear sensor silent, gap too narrow,<br>or 15 s passed
    Creep --> Fault: rear sensor silent, gap too narrow,<br>or 15 s passed
    Parked --> Search: P command
    Fault --> Search: P command
    Search --> Idle: any other command
    Center --> Idle: any other command
    Turn --> Idle: any other command
    Reverse --> Idle: any other command
    Creep --> Idle: any other command
```

| State | Motors | Sensors used |
| --- | --- | --- |
| Search | forward, duty 140 | left and right look for a gap, front watches the way ahead |
| Center | reverse, duty 140 | rear (emergency stop) |
| Turn | spin on the spot, duty 120 | none; the turn is timed |
| Reverse | reverse, duty 150 | rear for distance, left and right for the walls |
| Creep | reverse, duty 110 | the same |
| Parked, Fault, Idle | off | none |

Details:

- A gap only counts on a side where the sensor has first seen an obstacle. Open floor beside the car is not a gap.
- If both sides find a gap in the same step, the right side wins.
- While reversing, a wall at or below 8 cm on one side makes the car curve away from it. Both walls at or below 3 cm is a fault (too narrow).
- Eight Drive periods without a rear reading while reversing is a fault.
- Faults: front blocked, no gap, rear lost, timeout, too narrow. The telemetry line names the fault.

The car has no wheel encoders. The gap length, the centring move and the quarter turn are times at a fixed duty. They depend on the battery and the floor and must be tuned on the car.

## Uno tasks

```mermaid
flowchart LR
    panel([touch panel]) --> touch
    subgraph P3 [priority 3]
        touch[Touch<br>48 ms]
    end
    subgraph P2 [priority 2]
        radio[Radio<br>96 ms]
    end
    subgraph P1 [priority 1]
        display[Display<br>96 ms]
    end
    touch -- command queue --> radio
    touch -- display queue<br>held button --> display
    radio -- display queue<br>status --> display
    radio -- software I2C --> tea([TEA5767])
    display --> tft([TFT])
    touch -. TFT bus mutex .- display
```

| Task | What it does each period |
| --- | --- |
| Touch | Reads the panel, debounces, turns a new press into one command. |
| Radio | Applies commands to the radio model, sends the 5-byte frame, reports the status. |
| Display | Draws the pressed button and the status line. The only task that draws. |

The touch panel shares four pins with the display. Touch and Display therefore share the TFT bus mutex. Display holds it for one item at a time (one button or the status line). If Touch needs the bus meanwhile, Display inherits priority 3, so Radio cannot hold it up. Touch waits at most one of its periods and then skips that sample.

A held button sends one command. `-` and `+` step by 0.1 MHz and wrap around at the ends of the band (87.5 to 108.0 MHz).

### Radio frame

The TEA5767 is write-only here. Each change sends five bytes to address 0x60:

| Byte | Content |
| --- | --- |
| 1 | mute bit (0x80) and the high 6 bits of the PLL word |
| 2 | low 8 bits of the PLL word |
| 3 | 0x10: high-side injection |
| 4 | 0x10: 32.768 kHz crystal |
| 5 | 0x00 |

PLL word = 4 × (frequency + 225 kHz) / 32.768 kHz, rounded. For 100.60 MHz it is 12308 (0x3014).

I2C is done in software on D10 and D11, because the display uses A4. The Uno is the only master and generates the clock, so a preemption in the middle of a frame only stretches it.

### Uno RAM budget

The Uno has 2048 bytes of RAM. Globals take 477. The FreeRTOS heap is the C heap in the remaining 1571 bytes, minus a 128 byte margin that `malloc` keeps below the stack: 1443 bytes.

| Allocation | Bytes |
| --- | --- |
| command queue, display queue | 94 |
| TFT bus mutex | 33 |
| Touch task: stack 168 + control block | 220 |
| Radio task: stack 152 + control block | 204 |
| Display task: stack 288 + control block | 340 |
| idle task: stack 192 + control block | 244 |
| timer task and its queue | 227 |
| total | 1362 |

That leaves about 80 bytes. The figures are calculated from the library sources, with a few bytes of `malloc` overhead per block.

Estimated worst stack use, from the compiler's `-fstack-usage` output plus the 40 bytes or so the kernel saves on a context switch: Display about 220 of 288, Touch about 110 of 168, Radio about 105 of 152. These are estimates. The stack overflow hook halts the board with a blinking LED if one is wrong.

The Mega has 8192 bytes of RAM and uses about 3 KB with all stacks, so it has no such limit.

## Other logic modules

| Header | Content |
| --- | --- |
| `distance_logic.h` | echo time to centimetres, echo edge capture, sensor rotation |
| `drive_logic.h` | command parsing, motions to motor outputs, dead-man timeout, obstacle limit, emergency stop rule |
| `parking_logic.h` | the parking state machine |
| `wiper_logic.h` | rain level with hysteresis, wiper sweep |
| `fuel_logic.h` | fuel level 1 to 3 with hysteresis, 8-sample average |
| `seven_segment.h` | segment patterns |
| `radio_logic.h` | radio model, frequency steps and text, TEA5767 frame |
| `touch_logic.h` | hit test, debounce, press detection |
