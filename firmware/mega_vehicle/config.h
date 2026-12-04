// Pin map, task priorities, timing and thresholds for the vehicle controller
// (Arduino Mega 2560).
//
// 2026 re-implementation of the 2022 design. See README.
// docs/tools/check_pins.py verifies that this file, the wiring tables and
// the schematics agree.
#ifndef MEGA_VEHICLE_CONFIG_H
#define MEGA_VEHICLE_CONFIG_H

#include <Arduino.h>

#include <distance_logic.h>
#include <fuel_logic.h>
#include <parking_logic.h>
#include <wiper_logic.h>

// --- Task priorities ----------------------------------------------------------
// A higher number wins. When two tasks are ready at the same moment the
// kernel always runs the one with the higher priority, and a task that
// becomes ready preempts any lower one at once.
//
//   3  Sense      distance sensing and emergency stop. Safety comes first.
//   2  Wiper      rain detection and wiper. The project rule: rain handling
//                 is more important than acceleration.
//   1  Command    } driving: serial commands, manual drive, auto-parking.
//   1  Drive      } Equal priority, so these two take turns (round-robin).
//   0  Fuel       } comfort and reporting. They share the idle priority and
//   0  Telemetry  } only run when nothing above is ready. Round-robin.
//
// Arduino_FreeRTOS is built with configMAX_PRIORITIES = 4, so 0 to 3 are all
// the levels there are. Priority 0 is also the idle task's priority; FreeRTOS
// allows application tasks there.
const uint8_t PRIORITY_SENSE = 3;
const uint8_t PRIORITY_WIPER = 2;
const uint8_t PRIORITY_COMMAND = 1;
const uint8_t PRIORITY_DRIVE = 1;
const uint8_t PRIORITY_FUEL = 0;
const uint8_t PRIORITY_TELEMETRY = 0;

// --- Task timing ------------------------------------------------------------------
// Arduino_FreeRTOS on AVR ticks from the watchdog timer every 16 ms (nominal;
// the watchdog oscillator is only accurate to about 10 %), so periods are
// multiples of 16 ms and none of them is precise.
const uint16_t PERIOD_SENSE_MS = 32;      // one ping slot; one sensor per slot
const uint16_t PERIOD_WIPER_MS = 32;
const uint16_t PERIOD_COMMAND_MS = 32;
const uint16_t PERIOD_DRIVE_MS = 48;
const uint16_t PERIOD_FUEL_MS = 256;
const uint16_t PERIOD_TELEMETRY_MS = 1008;

// Task stacks in bytes. The Mega has 8 KB of RAM; these are generous.
const uint16_t STACK_SENSE = 224;
const uint16_t STACK_WIPER = 192;
const uint16_t STACK_COMMAND = 192;
const uint16_t STACK_DRIVE = 288;
const uint16_t STACK_FUEL = 192;
const uint16_t STACK_TELEMETRY = 256;

// Longest time any task waits for a mutex. Every lock is held for well under
// a millisecond, so a timeout means something is badly wrong; the task then
// skips its work for this period instead of hanging.
const uint16_t LOCK_TIMEOUT_MS = 32;

const uint8_t COMMAND_QUEUE_LENGTH = 8;

// On-board LED half-periods for the two fatal error loops (motors are off).
const uint16_t HALT_BLINK_SETUP_MS = 100;    // RTOS objects could not be created
const uint16_t HALT_BLINK_RUNTIME_MS = 500;  // stack overflow or malloc failure

// --- Serial command link (USB) ----------------------------------------------
// Single characters: F forward, B reverse, L left, R right, S stop, P park.
const unsigned long SERIAL_BAUD = 9600;

// --- L298N dual H-bridge ------------------------------------------------------
// The two left motors share channel A, the two right motors share channel B.
// ENA/ENB must be PWM pins that do not use Timer5 (taken by the Servo library).
const uint8_t PIN_MOTOR_ENA = 5;   // PWM, left speed
const uint8_t PIN_MOTOR_IN1 = 22;  // left direction
const uint8_t PIN_MOTOR_IN2 = 23;
const uint8_t PIN_MOTOR_IN3 = 24;  // right direction
const uint8_t PIN_MOTOR_IN4 = 25;
const uint8_t PIN_MOTOR_ENB = 6;   // PWM, right speed

const uint8_t DUTY_DRIVE = 200;  // manual forward / reverse (0-255)
const uint8_t DUTY_TURN = 180;   // manual spin left / right
// While curving in reverse, the slower side runs at this share of the duty.
const uint8_t CURVE_INNER_PERCENT = 50;

// Dead-man timeout. A manual command (F, B, L, R) only stays in force this
// long; the sender must repeat it to keep the car moving. If the serial link
// drops, the car stops by itself. 0 disables the timeout.
const uint16_t MANUAL_TIMEOUT_MS = 480;

// --- Four HC-SR04 ultrasonic sensors -----------------------------------------
// Index order is logic::Sensor: Front, Rear, Left, Right.
const uint8_t PIN_SONAR_TRIG_FRONT = 30;
const uint8_t PIN_SONAR_TRIG_REAR = 31;
const uint8_t PIN_SONAR_TRIG_LEFT = 32;
const uint8_t PIN_SONAR_TRIG_RIGHT = 33;
// Each echo is timed by an external interrupt, so the echo pins must be
// interrupt pins. On a Mega those are D2, D3, D18, D19, D20 and D21.
const uint8_t PIN_SONAR_ECHO_FRONT = 2;
const uint8_t PIN_SONAR_ECHO_REAR = 3;
const uint8_t PIN_SONAR_ECHO_LEFT = 18;
const uint8_t PIN_SONAR_ECHO_RIGHT = 19;

const uint8_t PIN_SONAR_TRIG[logic::SENSOR_COUNT] = {
    PIN_SONAR_TRIG_FRONT, PIN_SONAR_TRIG_REAR, PIN_SONAR_TRIG_LEFT,
    PIN_SONAR_TRIG_RIGHT};
const uint8_t PIN_SONAR_ECHO[logic::SENSOR_COUNT] = {
    PIN_SONAR_ECHO_FRONT, PIN_SONAR_ECHO_REAR, PIN_SONAR_ECHO_LEFT,
    PIN_SONAR_ECHO_RIGHT};

const uint8_t TRIG_SETTLE_US = 2;   // trigger line low before the pulse
const uint8_t TRIG_PULSE_US = 10;   // trigger pulse width from the datasheet
// Longest echo that counts as a reading. 12 ms of sound travel is about 2 m.
// Longer pulses (the sensor holds the line high for ~38 ms when nothing is
// in range) are reported as "no echo".
const unsigned long ECHO_MAX_US = 12000UL;
// A reading older than this is treated as missing by the drive task. With a
// focus sensor the other three are refreshed every 6 slots (192 ms).
const uint16_t DISTANCE_MAX_AGE_MS = 320;

// --- Obstacle limits for manual driving and the emergency stop -------------------
const uint16_t FRONT_SLOW_CM = 45;
const uint16_t FRONT_STOP_CM = 20;
const uint16_t REAR_SLOW_CM = 40;
const uint16_t REAR_STOP_CM = 12;
const uint8_t DUTY_CREEP = 110;

// --- Auto-parking ------------------------------------------------------------------
// The car has no wheel encoders. These times stand in for distances and
// angles at the given duties and must be tuned on the car.
const uint16_t PARK_GAP_MS = 1392;        // free space this long is a gap
const uint16_t PARK_SEARCH_MAX_MS = 12000;
const uint16_t PARK_CENTER_MS = 672;      // back up to the middle of the gap
const uint16_t PARK_TURN_MS = 528;        // quarter turn on the spot
const uint16_t PARK_REVERSE_MAX_MS = 15000;

const logic::ParkConfig PARK_CONFIG = {
    /* gapDepthCm      */ 35,
    /* gapSteps        */ PARK_GAP_MS / PERIOD_DRIVE_MS,
    /* searchMaxSteps  */ PARK_SEARCH_MAX_MS / PERIOD_DRIVE_MS,
    /* frontStopCm     */ FRONT_STOP_CM,
    /* searchDuty      */ 140,
    /* centerSteps     */ PARK_CENTER_MS / PERIOD_DRIVE_MS,
    /* turnSteps       */ PARK_TURN_MS / PERIOD_DRIVE_MS,
    /* turnDuty        */ 120,
    /* slowCm          */ REAR_SLOW_CM,
    /* stopCm          */ REAR_STOP_CM,
    /* hysteresisCm    */ 5,
    /* reverseDuty     */ 150,
    /* creepDuty       */ DUTY_CREEP,
    /* maxInvalid      */ 8,  // drive periods without a rear reading
    /* reverseMaxSteps */ PARK_REVERSE_MAX_MS / PERIOD_DRIVE_MS,
    /* sideMinCm       */ 8,
    /* sideStopCm      */ 3,
};

// --- Raindrop sensor and SG90 wiper servo ---------------------------------------
// Both analog sensors share the one ADC. The sketch guards it with a mutex.
const uint8_t PIN_RAIN_SENSOR = A0;  // analog output, falls when wet
const uint8_t PIN_WIPER_SERVO = 9;

const logic::RainConfig RAIN_CONFIG = {
    /* lightBelow */ 800,
    /* heavyBelow */ 500,
    /* hysteresis */ 40,
};

// Steps are degrees per wiper task period (32 ms):
// light rain about 125 deg/s, heavy rain about 310 deg/s.
const logic::WiperConfig WIPER_CONFIG = {
    /* parkAngle */ 10,
    /* maxAngle  */ 130,
    /* lightStep */ 4,
    /* heavyStep */ 10,
};

// --- Water level sensor ("fuel") and 7-segment display --------------------------
const uint8_t PIN_FUEL_SENSOR = A1;
// Raw ADC thresholds (0-1023). The display shows 1, 2 or 3. Below
// level1From the sensor is dry or unplugged and the display shows "E".
// A 100 kOhm pull-down on the signal line makes an unplugged sensor read 0.
const logic::FuelConfig FUEL_CONFIG = {
    /* level1From */ 100,
    /* level2From */ 350,
    /* level3From */ 550,
    /* hysteresis */ 30,
};

// Segments a, b, c, d, e, f, g, each through its own series resistor.
const uint8_t PIN_SEGMENT_A = 38;
const uint8_t PIN_SEGMENT_B = 39;
const uint8_t PIN_SEGMENT_C = 40;
const uint8_t PIN_SEGMENT_D = 41;
const uint8_t PIN_SEGMENT_E = 42;
const uint8_t PIN_SEGMENT_F = 43;
const uint8_t PIN_SEGMENT_G = 44;
const uint8_t PIN_SEGMENTS[7] = {PIN_SEGMENT_A, PIN_SEGMENT_B, PIN_SEGMENT_C,
                                 PIN_SEGMENT_D, PIN_SEGMENT_E, PIN_SEGMENT_F,
                                 PIN_SEGMENT_G};
const bool SEGMENT_COMMON_ANODE = false;  // false = common cathode

#endif  // MEGA_VEHICLE_CONFIG_H
