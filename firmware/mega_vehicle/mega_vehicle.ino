// Vehicle controller for the RTOS auto-parking car (Arduino Mega 2560).
//
// 2026 re-implementation of the 2022 design. See README.
//
// Six FreeRTOS tasks on a preemptive, priority-based kernel. A task that
// becomes ready preempts every task of lower priority at once. Tasks of the
// same priority take turns (round-robin, switched on the 16 ms tick).
// Every task is a periodic loop around vTaskDelayUntil.
//
//   Prio  Task        Period   Role
//   ----  ----------  -------  ----------------------------------------------
//    3    Sense         32 ms  Fires one of the four HC-SR04 sensors per
//                              slot, reads the echo an interrupt timed, and
//                              stops the motors at once if the car is about
//                              to hit something (emergency stop).
//    2    Wiper         32 ms  Reads the raindrop sensor and moves the wiper
//                              servo one small step.
//    1    Command       32 ms  Reads characters from Serial and queues them
//                              as commands.
//    1    Drive         48 ms  Manual driving, dead-man timeout, obstacle
//                              limits and the auto-parking state machine.
//    0    Fuel         256 ms  Reads the water level sensor and shows the
//                              fuel level (1, 2, 3 or E) on the 7-segment
//                              display.
//    0    Telemetry   1008 ms  Prints one status line on Serial.
//
// Why this order: not hitting things matters most, so sensing is on top. The
// project rule is that rain handling beats acceleration, so the wiper is
// above driving. The fuel digit and the status line can wait for everything
// else. docs/architecture.md has the full rationale.
//
// Shared resources and who guards them:
//
//   gCommandQueue  Command -> Drive. A queue, so no lock is needed.
//   gState         One writer per field. Guarded by gStateMutex; readers
//                  take a whole copy.
//   Motor pins     Written by Drive and, for the emergency stop, by Sense.
//                  Guarded by gMotorMutex.
//   ADC            Used by Wiper and Fuel. analogRead() is not reentrant.
//                  Guarded by gAdcMutex.
//   gEcho[]        Written by the echo pin interrupts, read by Sense inside
//                  a critical section.
//   Serial         Command only reads, Telemetry only writes.
//
// All three locks are FreeRTOS mutexes, not binary semaphores, so they have
// priority inheritance: if Fuel (priority 0) holds the ADC when Wiper
// (priority 2) wants it, Fuel runs at priority 2 until it lets go, and Drive
// (priority 1) cannot keep the wiper waiting. No task ever holds two locks
// at once. Every lock is taken with a timeout (LOCK_TIMEOUT_MS).
//
// Safety behaviour:
//
//   - Emergency stop from the highest-priority task, on the reading itself.
//   - Manual drive commands expire after MANUAL_TIMEOUT_MS unless repeated.
//   - Auto-parking has a time limit in every phase and stops with a fault
//     if the rear sensor goes silent while reversing.
//   - Stack overflow and out-of-memory hooks switch the motors off.
//   - There is no hardware watchdog reset: Arduino_FreeRTOS uses the AVR
//     watchdog timer as its tick source. A hung task is not detected.
//
// Decisions (state machines, thresholds, encodings) live in firmware/lib/logic
// and are unit-tested on a PC. This file only does I/O and scheduling.
// All pins, priorities, periods and thresholds are in config.h.

#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <semphr.h>
#include <Servo.h>
#include <util/delay.h>

#include <distance_logic.h>
#include <drive_logic.h>
#include <fuel_logic.h>
#include <parking_logic.h>
#include <seven_segment.h>
#include <wiper_logic.h>

#include "config.h"

// --- Shared state -------------------------------------------------------------

struct VehicleState {
  uint16_t distanceCm[logic::SENSOR_COUNT];      // DISTANCE_INVALID: no echo
  TickType_t distanceTick[logic::SENSOR_COUNT];  // tick when it was pinged
  logic::ParkState parkState;
  logic::ParkFault parkFault;
  logic::Motion motion;
  uint8_t duty;
  logic::RainLevel rain;
  uint8_t fuelLevel;       // 1-3, or logic::FUEL_EMPTY
  uint16_t emergencyStops; // times the Sense task cut the motors
};

static VehicleState gState = {
    {logic::DISTANCE_INVALID, logic::DISTANCE_INVALID, logic::DISTANCE_INVALID,
     logic::DISTANCE_INVALID},
    {0, 0, 0, 0},
    logic::ParkState::Idle,
    logic::ParkFault::None,
    logic::Motion::Stop,
    0,
    logic::RainLevel::Dry,
    logic::FUEL_EMPTY,
    0,
};
static SemaphoreHandle_t gStateMutex = NULL;
static SemaphoreHandle_t gMotorMutex = NULL;
static SemaphoreHandle_t gAdcMutex = NULL;
static QueueHandle_t gCommandQueue = NULL;  // items: logic::Command

static Servo gWiperServo;

// Echo pulse timing per sensor, filled in by the echo pin interrupts.
static logic::EchoCapture gEcho[logic::SENSOR_COUNT];

// A ping slot must cover the longest accepted echo even though a delay can
// end almost one tick early.
static_assert(PERIOD_SENSE_MS >= 2 * portTICK_PERIOD_MS &&
                  (PERIOD_SENSE_MS - portTICK_PERIOD_MS) * 1000UL > ECHO_MAX_US,
              "PERIOD_SENSE_MS is too short for ECHO_MAX_US");
// The project's priority rule, checked at compile time.
static_assert(PRIORITY_SENSE > PRIORITY_WIPER &&
                  PRIORITY_WIPER > PRIORITY_DRIVE &&
                  PRIORITY_DRIVE > PRIORITY_FUEL,
              "task priorities must be: sensing > rain > driving > fuel");
static_assert(PRIORITY_SENSE < configMAX_PRIORITIES,
              "priority out of range for this FreeRTOS build");

// Converts a time in milliseconds to ticks, never less than one tick.
static TickType_t ticksFromMs(uint16_t ms) {
  const TickType_t ticks = ms / portTICK_PERIOD_MS;
  return ticks == 0 ? 1 : ticks;
}

// Takes a mutex with the standard timeout. False means "skip this period".
static bool lock(SemaphoreHandle_t mutex) {
  return xSemaphoreTake(mutex, ticksFromMs(LOCK_TIMEOUT_MS)) == pdTRUE;
}

static void unlock(SemaphoreHandle_t mutex) { xSemaphoreGive(mutex); }

// Copies the shared state. Returns false if the lock could not be taken.
static bool readState(VehicleState* copy) {
  if (!lock(gStateMutex)) {
    return false;
  }
  *copy = gState;
  unlock(gStateMutex);
  return true;
}

// --- Hardware helpers -----------------------------------------------------------

// Writes the motor pins. Callers in tasks hold gMotorMutex.
static void writeMotorPins(const logic::MotorOutput& out) {
  digitalWrite(PIN_MOTOR_IN1, out.leftDir > 0 ? HIGH : LOW);
  digitalWrite(PIN_MOTOR_IN2, out.leftDir < 0 ? HIGH : LOW);
  digitalWrite(PIN_MOTOR_IN3, out.rightDir > 0 ? HIGH : LOW);
  digitalWrite(PIN_MOTOR_IN4, out.rightDir < 0 ? HIGH : LOW);
  analogWrite(PIN_MOTOR_ENA, out.leftDir != 0 ? out.leftDuty : 0);
  analogWrite(PIN_MOTOR_ENB, out.rightDir != 0 ? out.rightDuty : 0);
}

static void writeMotorsStopped() {
  writeMotorPins(logic::motorOutputFor(logic::Motion::Stop, 0, 0));
}

// Echo pin interrupts (both edges), one per sensor. They only timestamp the
// edge and make no RTOS calls, so they are safe whatever the scheduler is
// doing.
static void onEchoEdge(logic::Sensor sensor) {
  const uint8_t i = static_cast<uint8_t>(sensor);
  gEcho[i].onEdge(digitalRead(PIN_SONAR_ECHO[i]) == HIGH, micros());
}
static void onEchoFront() { onEchoEdge(logic::Sensor::Front); }
static void onEchoRear() { onEchoEdge(logic::Sensor::Rear); }
static void onEchoLeft() { onEchoEdge(logic::Sensor::Left); }
static void onEchoRight() { onEchoEdge(logic::Sensor::Right); }

// Fires one ping on one sensor. The echo is timed by its interrupt while the
// caller sleeps. Interrupts are off for about 15 us: arming and the trigger
// pulse form one unit, and the pulse cannot be stretched by a task switch.
static void triggerPing(logic::Sensor sensor) {
  const uint8_t i = static_cast<uint8_t>(sensor);
  taskENTER_CRITICAL();
  gEcho[i].arm();
  digitalWrite(PIN_SONAR_TRIG[i], LOW);
  delayMicroseconds(TRIG_SETTLE_US);
  digitalWrite(PIN_SONAR_TRIG[i], HIGH);
  delayMicroseconds(TRIG_PULSE_US);
  digitalWrite(PIN_SONAR_TRIG[i], LOW);
  taskEXIT_CRITICAL();
}

// Echo pulse width of a sensor's last ping in microseconds, 0 if none.
static uint32_t readEchoMicros(logic::Sensor sensor) {
  taskENTER_CRITICAL();  // 32-bit read must not be torn by the interrupt
  const uint32_t width = gEcho[static_cast<uint8_t>(sensor)].widthMicros();
  taskEXIT_CRITICAL();
  return width;
}

// analogRead() for use from tasks. Returns false if the ADC was busy for
// longer than the lock timeout; the caller then keeps its previous value.
static bool readAnalog(uint8_t pin, uint16_t* raw) {
  if (!lock(gAdcMutex)) {
    return false;
  }
  *raw = static_cast<uint16_t>(analogRead(pin));
  unlock(gAdcMutex);
  return true;
}

static void showFuelLevel(uint8_t level) {
  const uint8_t pattern = logic::segmentsForFuelLevel(level);
  for (uint8_t i = 0; i < logic::SEGMENT_COUNT; ++i) {
    digitalWrite(PIN_SEGMENTS[i],
                 logic::segmentPinLevel(pattern, i, SEGMENT_COMMON_ANODE));
  }
}

// --- Tasks ------------------------------------------------------------------------

// Priority 3. One ping slot per period: read the echo of the sensor fired
// in the previous slot, publish it, stop the motors if the car is about to
// hit something, then fire the next sensor. The sensor that looks in the
// direction of travel gets every second slot (see logic::SensorScan).
static void taskSense(void*) {
  logic::SensorScan scan;
  logic::Median3 filter[logic::SENSOR_COUNT];
  const TickType_t period = ticksFromMs(PERIOD_SENSE_MS);
  TickType_t lastWake = xTaskGetTickCount();
  logic::Motion motion = logic::Motion::Stop;

  for (;;) {
    // 1. Fire. The focus is the sensor facing the way the car is moving.
    logic::Sensor focus = logic::Sensor::Front;
    const bool hasFocus = logic::focusSensorFor(motion, &focus);
    const logic::Sensor sensor = scan.next(hasFocus, focus);
    const uint8_t i = static_cast<uint8_t>(sensor);
    const TickType_t pingTick = xTaskGetTickCount();
    triggerPing(sensor);

    // 2. Sleep for the slot. Lower-priority tasks run meanwhile.
    vTaskDelayUntil(&lastWake, period);

    // 3. Read and publish.
    const uint16_t cm = filter[i].update(
        logic::echoMicrosToCm(readEchoMicros(sensor), ECHO_MAX_US));
    if (lock(gStateMutex)) {
      gState.distanceCm[i] = cm;
      gState.distanceTick[i] = pingTick;
      motion = gState.motion;
      unlock(gStateMutex);
    }

    // 4. Emergency stop. This task outranks Drive, so the motors are off
    // before Drive runs again. Drive reaches the same verdict from the same
    // reading on its next pass and keeps them off.
    const logic::Range range = {logic::isDistanceValid(cm), cm};
    if (logic::mustStopNow(motion, sensor, range, FRONT_STOP_CM,
                           REAR_STOP_CM)) {
      if (lock(gMotorMutex)) {
        writeMotorsStopped();
        unlock(gMotorMutex);
      }
      motion = logic::Motion::Stop;
      if (lock(gStateMutex)) {
        gState.motion = logic::Motion::Stop;
        gState.duty = 0;
        ++gState.emergencyStops;
        unlock(gStateMutex);
      }
    }
  }
}

// Priority 2. Reads the raindrop sensor and moves the wiper one small step
// per period, faster in heavy rain. Never waits for a sweep to finish.
static void taskWiper(void*) {
  logic::WiperSweep sweep(WIPER_CONFIG);
  logic::RainLevel level = logic::RainLevel::Dry;
  uint8_t writtenAngle = WIPER_CONFIG.parkAngle;
  const TickType_t period = ticksFromMs(PERIOD_WIPER_MS);
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    uint16_t raw;
    if (readAnalog(PIN_RAIN_SENSOR, &raw)) {
      level = logic::classifyRain(raw, level, RAIN_CONFIG);
    }

    const uint8_t angle = sweep.step(level);
    if (angle != writtenAngle) {
      gWiperServo.write(angle);
      writtenAngle = angle;
    }

    if (lock(gStateMutex)) {
      gState.rain = level;
      unlock(gStateMutex);
    }

    vTaskDelayUntil(&lastWake, period);
  }
}

// Priority 1. Turns received characters into commands for the drive task.
// Serial.read() never blocks here: it is only called when a byte is waiting.
static void taskCommand(void*) {
  const TickType_t period = ticksFromMs(PERIOD_COMMAND_MS);
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    while (Serial.available() > 0) {
      const logic::Command command =
          logic::parseCommand(static_cast<char>(Serial.read()));
      if (command != logic::Command::None) {
        // If the queue is full the command is dropped; the sender can repeat.
        xQueueSend(gCommandQueue, &command, 0);
      }
    }
    vTaskDelayUntil(&lastWake, period);
  }
}

// Turns a published distance into what the logic sees: invalid if there was
// no echo or the reading is too old. The age is computed in TickType_t
// (16 bits) so it stays correct when the tick counter wraps.
static logic::Range rangeOf(const VehicleState& s, logic::Sensor sensor,
                            TickType_t now, TickType_t maxAge) {
  const uint8_t i = static_cast<uint8_t>(sensor);
  const bool fresh = static_cast<TickType_t>(now - s.distanceTick[i]) <= maxAge;
  const logic::Range range = {
      fresh && logic::isDistanceValid(s.distanceCm[i]), s.distanceCm[i]};
  return range;
}

// Priority 1. Decides what the motors do: driver commands with the dead-man
// timeout, the obstacle limits, and the auto-parking state machine. Every
// pass ends with one write to the motor pins.
static void taskDrive(void*) {
  logic::ParkingController parking(PARK_CONFIG);
  logic::ManualDrive manualDrive(MANUAL_TIMEOUT_MS / PERIOD_DRIVE_MS);
  const TickType_t period = ticksFromMs(PERIOD_DRIVE_MS);
  const TickType_t maxAge = ticksFromMs(DISTANCE_MAX_AGE_MS);
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    // 1. Drain pending commands. The last one wins.
    bool start = false;
    bool cancel = false;
    logic::Command command;
    while (xQueueReceive(gCommandQueue, &command, 0) == pdTRUE) {
      if (command == logic::Command::Park) {
        manualDrive.command(logic::Motion::Stop);
        start = true;
        cancel = false;
        continue;
      }
      // Any manual command takes control back from auto-parking.
      start = false;
      cancel = true;
      switch (command) {
        case logic::Command::Forward:
          manualDrive.command(logic::Motion::Forward);
          break;
        case logic::Command::Reverse:
          manualDrive.command(logic::Motion::Reverse);
          break;
        case logic::Command::Left:
          manualDrive.command(logic::Motion::SpinLeft);
          break;
        case logic::Command::Right:
          manualDrive.command(logic::Motion::SpinRight);
          break;
        default:
          manualDrive.command(logic::Motion::Stop);
          break;
      }
    }
    const logic::Motion manual = manualDrive.step();

    // 2. Latest distances. If the state cannot be read, every distance
    // counts as missing and the logic below takes its fail-safe paths.
    const TickType_t now = xTaskGetTickCount();
    const logic::Range none = {false, 0};
    logic::Range front = none, rear = none, left = none, right = none;
    VehicleState snapshot;
    if (readState(&snapshot)) {
      front = rangeOf(snapshot, logic::Sensor::Front, now, maxAge);
      rear = rangeOf(snapshot, logic::Sensor::Rear, now, maxAge);
      left = rangeOf(snapshot, logic::Sensor::Left, now, maxAge);
      right = rangeOf(snapshot, logic::Sensor::Right, now, maxAge);
    }

    // 3. Decide.
    const logic::ParkInput input = {start, cancel, front, rear, left, right};
    parking.step(input);

    logic::DriveOutput out = {manual, 0};
    if (parking.active()) {
      out = parking.output();
    } else if (manual == logic::Motion::Forward) {
      out.duty = logic::obstacleLimitedDuty(DUTY_DRIVE, front, FRONT_SLOW_CM,
                                            FRONT_STOP_CM, DUTY_CREEP);
    } else if (manual == logic::Motion::Reverse) {
      out.duty = logic::obstacleLimitedDuty(DUTY_DRIVE, rear, REAR_SLOW_CM,
                                            REAR_STOP_CM, DUTY_CREEP);
    } else if (manual != logic::Motion::Stop) {
      out.duty = DUTY_TURN;
    }
    if (out.duty == 0) {
      out.motion = logic::Motion::Stop;
    }

    // 4. Act and publish. If the motor lock cannot be taken the pins keep
    // their last value for one period; the Sense task can still stop them.
    if (lock(gMotorMutex)) {
      writeMotorPins(
          logic::motorOutputFor(out.motion, out.duty, CURVE_INNER_PERCENT));
      unlock(gMotorMutex);
    }
    if (lock(gStateMutex)) {
      gState.parkState = parking.state();
      gState.parkFault = parking.fault();
      gState.motion = out.motion;
      gState.duty = out.duty;
      unlock(gStateMutex);
    }

    vTaskDelayUntil(&lastWake, period);
  }
}

// Priority 0. Reads the water level sensor and shows the fuel level:
// 1, 2 or 3, or "E" when the sensor is dry or unplugged.
static void taskFuel(void*) {
  logic::Average8 average;
  uint8_t level = logic::FUEL_EMPTY;
  const TickType_t period = ticksFromMs(PERIOD_FUEL_MS);
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    uint16_t raw;
    if (readAnalog(PIN_FUEL_SENSOR, &raw)) {
      level = logic::fuelLevel(average.update(raw), level, FUEL_CONFIG);
    }
    showFuelLevel(level);

    if (lock(gStateMutex)) {
      gState.fuelLevel = level;
      unlock(gStateMutex);
    }

    vTaskDelayUntil(&lastWake, period);
  }
}

static const __FlashStringHelper* parkStateName(logic::ParkState state) {
  switch (state) {
    case logic::ParkState::Search:  return F("search");
    case logic::ParkState::Center:  return F("center");
    case logic::ParkState::Turn:    return F("turn");
    case logic::ParkState::Reverse: return F("reverse");
    case logic::ParkState::Creep:   return F("creep");
    case logic::ParkState::Parked:  return F("parked");
    case logic::ParkState::Fault:   return F("fault");
    default:                        return F("idle");
  }
}

static const __FlashStringHelper* parkFaultName(logic::ParkFault fault) {
  switch (fault) {
    case logic::ParkFault::FrontBlocked: return F("front");
    case logic::ParkFault::NoGap:        return F("nogap");
    case logic::ParkFault::RearLost:     return F("rearlost");
    case logic::ParkFault::Timeout:      return F("timeout");
    case logic::ParkFault::TooNarrow:    return F("narrow");
    default:                             return F("none");
  }
}

static const __FlashStringHelper* motionName(logic::Motion motion) {
  switch (motion) {
    case logic::Motion::Forward:           return F("fwd");
    case logic::Motion::Reverse:           return F("rev");
    case logic::Motion::SpinLeft:          return F("left");
    case logic::Motion::SpinRight:         return F("right");
    case logic::Motion::ReverseCurveLeft:  return F("rev-l");
    case logic::Motion::ReverseCurveRight: return F("rev-r");
    default:                               return F("stop");
  }
}

static const __FlashStringHelper* rainName(logic::RainLevel level) {
  switch (level) {
    case logic::RainLevel::Light: return F("light");
    case logic::RainLevel::Heavy: return F("heavy");
    default:                      return F("dry");
  }
}

static void printDistance(const __FlashStringHelper* label, uint16_t cm) {
  Serial.print(label);
  if (logic::isDistanceValid(cm)) {
    Serial.print(cm);
  } else {
    Serial.print(F("--"));
  }
}

// Priority 0. Prints one status line per second, for the serial monitor.
// The state is copied first, so the mutex is not held while printing.
// The line is longer than the 64-byte transmit buffer, so Serial.print()
// busy-waits for part of it. That is harmless at the lowest priority: every
// other task preempts it.
static void taskTelemetry(void*) {
  const TickType_t period = ticksFromMs(PERIOD_TELEMETRY_MS);
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    VehicleState s;
    if (readState(&s)) {
      printDistance(F("F="), s.distanceCm[0]);
      printDistance(F(" B="), s.distanceCm[1]);
      printDistance(F(" L="), s.distanceCm[2]);
      printDistance(F(" R="), s.distanceCm[3]);
      Serial.print(F(" park="));
      Serial.print(parkStateName(s.parkState));
      Serial.print(F(" fault="));
      Serial.print(parkFaultName(s.parkFault));
      Serial.print(F(" motion="));
      Serial.print(motionName(s.motion));
      Serial.print(F(" duty="));
      Serial.print(s.duty);
      Serial.print(F(" rain="));
      Serial.print(rainName(s.rain));
      Serial.print(F(" fuel="));
      if (s.fuelLevel == logic::FUEL_EMPTY) {
        Serial.print('E');
      } else {
        Serial.print(s.fuelLevel);
      }
      Serial.print(F(" estop="));
      Serial.println(s.emergencyStops);
    }
    vTaskDelayUntil(&lastWake, period);
  }
}

// --- Fatal errors -----------------------------------------------------------------

// Switches the motors off and blinks the on-board LED for ever.
// Uses _delay_ms() (a plain busy loop) so it works with interrupts off and
// with the scheduler in any state.
static void haltWithMotorsOff(uint16_t blinkHalfPeriodMs) {
  writeMotorsStopped();
  pinMode(LED_BUILTIN, OUTPUT);
  for (;;) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    for (uint16_t i = 0; i < blinkHalfPeriodMs; ++i) {
      _delay_ms(1);
    }
  }
}

// The RTOS objects could not be created. Runs before the scheduler starts.
static void haltOnSetupFailure() {
  Serial.println(F("FATAL: could not create RTOS objects"));
  Serial.flush();
  haltWithMotorsOff(HALT_BLINK_SETUP_MS);
}

// These two hooks replace the library's weak defaults, which only blink the
// LED and would leave the motors running at their last duty.
void vApplicationStackOverflowHook(TaskHandle_t, char*) {
  noInterrupts();
  haltWithMotorsOff(HALT_BLINK_RUNTIME_MS);
}

void vApplicationMallocFailedHook(void) {
  noInterrupts();
  haltWithMotorsOff(HALT_BLINK_RUNTIME_MS);
}

// --- Setup -------------------------------------------------------------------------

static void createTask(TaskFunction_t fn, const char* name, uint16_t stack,
                       uint8_t priority) {
  if (xTaskCreate(fn, name, stack, NULL, priority, NULL) != pdPASS) {
    haltOnSetupFailure();
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  // Motors first, so the H-bridge inputs are never left floating.
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_MOTOR_IN3, OUTPUT);
  pinMode(PIN_MOTOR_IN4, OUTPUT);
  pinMode(PIN_MOTOR_ENA, OUTPUT);
  pinMode(PIN_MOTOR_ENB, OUTPUT);
  writeMotorsStopped();

  for (uint8_t i = 0; i < logic::SENSOR_COUNT; ++i) {
    pinMode(PIN_SONAR_TRIG[i], OUTPUT);
    digitalWrite(PIN_SONAR_TRIG[i], LOW);
    pinMode(PIN_SONAR_ECHO[i], INPUT);
  }
  attachInterrupt(digitalPinToInterrupt(PIN_SONAR_ECHO_FRONT), onEchoFront,
                  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_SONAR_ECHO_REAR), onEchoRear,
                  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_SONAR_ECHO_LEFT), onEchoLeft,
                  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_SONAR_ECHO_RIGHT), onEchoRight,
                  CHANGE);

  for (uint8_t i = 0; i < logic::SEGMENT_COUNT; ++i) {
    pinMode(PIN_SEGMENTS[i], OUTPUT);
  }
  showFuelLevel(logic::FUEL_EMPTY);

  gWiperServo.attach(PIN_WIPER_SERVO);
  gWiperServo.write(WIPER_CONFIG.parkAngle);

  // Mutexes, not binary semaphores: they give priority inheritance.
  gStateMutex = xSemaphoreCreateMutex();
  gMotorMutex = xSemaphoreCreateMutex();
  gAdcMutex = xSemaphoreCreateMutex();
  gCommandQueue = xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(logic::Command));
  if (gStateMutex == NULL || gMotorMutex == NULL || gAdcMutex == NULL ||
      gCommandQueue == NULL) {
    haltOnSetupFailure();
  }

  createTask(taskSense, "sense", STACK_SENSE, PRIORITY_SENSE);
  createTask(taskWiper, "wiper", STACK_WIPER, PRIORITY_WIPER);
  createTask(taskCommand, "cmd", STACK_COMMAND, PRIORITY_COMMAND);
  createTask(taskDrive, "drive", STACK_DRIVE, PRIORITY_DRIVE);
  createTask(taskFuel, "fuel", STACK_FUEL, PRIORITY_FUEL);
  createTask(taskTelemetry, "tele", STACK_TELEMETRY, PRIORITY_TELEMETRY);

  // Arduino_FreeRTOS starts the scheduler when setup() returns.
}

// Runs in the FreeRTOS idle task. Nothing to do.
void loop() {}
