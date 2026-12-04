// Drive commands, motor mapping, dead-man timeout and obstacle limits.
// No Arduino dependencies.
#ifndef CAR_LOGIC_DRIVE_LOGIC_H
#define CAR_LOGIC_DRIVE_LOGIC_H

#include <stdint.h>

#include "distance_logic.h"

namespace logic {

enum class Command : uint8_t { None, Forward, Reverse, Left, Right, Stop, Park };

// Maps one received character to a command. Letters are case-insensitive.
// Unknown characters (including line endings) map to Command::None.
inline Command parseCommand(char c) {
  switch (c) {
    case 'F': case 'f': return Command::Forward;
    case 'B': case 'b': return Command::Reverse;
    case 'L': case 'l': return Command::Left;
    case 'R': case 'r': return Command::Right;
    case 'S': case 's': return Command::Stop;
    case 'P': case 'p': return Command::Park;
    default:            return Command::None;
  }
}

enum class Motion : uint8_t {
  Stop,
  Forward,
  Reverse,
  SpinLeft,           // turn on the spot, nose to the left
  SpinRight,          // turn on the spot, nose to the right
  ReverseCurveLeft,   // reverse while drifting toward the car's left side
  ReverseCurveRight   // reverse while drifting toward the car's right side
};

inline bool isReversing(Motion m) {
  return m == Motion::Reverse || m == Motion::ReverseCurveLeft ||
         m == Motion::ReverseCurveRight;
}

// What a controller wants the car to do in one control period.
struct DriveOutput {
  Motion motion;
  uint8_t duty;  // PWM duty 0-255
};

// Direction per side: +1 forward, -1 reverse, 0 stopped, with a PWM duty
// per side.
struct MotorOutput {
  int8_t leftDir;
  int8_t rightDir;
  uint8_t leftDuty;
  uint8_t rightDuty;
};

inline bool operator==(const MotorOutput& a, const MotorOutput& b) {
  return a.leftDir == b.leftDir && a.rightDir == b.rightDir &&
         a.leftDuty == b.leftDuty && a.rightDuty == b.rightDuty;
}

// Differential (tank) steering. Spinning runs the two sides in opposite
// directions. Curving slows the side the car should drift toward to
// `curveInnerPercent` of the duty. A duty of 0 always yields a full stop.
inline MotorOutput motorOutputFor(Motion motion, uint8_t duty,
                                  uint8_t curveInnerPercent) {
  const MotorOutput stopped = {0, 0, 0, 0};
  if (duty == 0) {
    return stopped;
  }
  if (curveInnerPercent > 100) {
    curveInnerPercent = 100;
  }
  const uint8_t inner =
      static_cast<uint8_t>(static_cast<uint16_t>(duty) * curveInnerPercent / 100);
  switch (motion) {
    case Motion::Forward:           return MotorOutput{+1, +1, duty, duty};
    case Motion::Reverse:           return MotorOutput{-1, -1, duty, duty};
    case Motion::SpinLeft:          return MotorOutput{-1, +1, duty, duty};
    case Motion::SpinRight:         return MotorOutput{+1, -1, duty, duty};
    case Motion::ReverseCurveLeft:  return MotorOutput{-1, -1, inner, duty};
    case Motion::ReverseCurveRight: return MotorOutput{-1, -1, duty, inner};
    case Motion::Stop:
    default:                        return stopped;
  }
}

// Dead-man timeout for manual driving.
//
// A drive command is latched: one 'F' keeps the car moving. If the sender
// then goes away (cable pulled, Bluetooth link lost, phone app closed) nothing
// would ever stop the car. ManualDrive therefore drops the latched motion to
// Stop unless a command arrives at least every `timeoutSteps` control
// periods. Any command, including a repeat of the current one, restarts the
// countdown, so a controller only has to resend the command while a button
// is held.
class ManualDrive {
 public:
  // timeoutSteps: control periods a command stays valid. 0 = never expires.
  explicit ManualDrive(uint16_t timeoutSteps)
      : timeoutSteps_(timeoutSteps), motion_(Motion::Stop), age_(0) {}

  // Latches a new motion and restarts the countdown.
  void command(Motion motion) {
    motion_ = motion;
    age_ = 0;
  }

  // Call once per control period. Returns the motion to apply in this
  // period: the latched motion for `timeoutSteps` periods after the last
  // command, then Motion::Stop.
  Motion step() {
    if (motion_ != Motion::Stop && timeoutSteps_ != 0) {
      if (age_ >= timeoutSteps_) {
        motion_ = Motion::Stop;
      } else {
        ++age_;
      }
    }
    return motion_;
  }

  Motion motion() const { return motion_; }

 private:
  uint16_t timeoutSteps_;
  Motion motion_;
  uint16_t age_;  // periods since the last command
};

// Distance to speed mapping for manual driving toward a sensor: the full
// requested duty when clear, capped to creepDuty inside the slow band, 0
// inside the stop band.
// An invalid reading means "nothing in range" here and does not limit speed;
// the driver is in the loop (auto-parking is stricter, see parking_logic.h).
inline uint8_t obstacleLimitedDuty(uint8_t requestedDuty, Range range,
                                   uint16_t slowCm, uint16_t stopCm,
                                   uint8_t creepDuty) {
  if (!range.valid) {
    return requestedDuty;
  }
  if (range.cm <= stopCm) {
    return 0;
  }
  if (range.cm <= slowCm) {
    return requestedDuty < creepDuty ? requestedDuty : creepDuty;
  }
  return requestedDuty;
}

// The sensor that looks where the car is going. Returns false when the car
// is not moving along its axis (stopped or spinning).
inline bool focusSensorFor(Motion motion, Sensor* focus) {
  if (motion == Motion::Forward) {
    *focus = Sensor::Front;
    return true;
  }
  if (isReversing(motion)) {
    *focus = Sensor::Rear;
    return true;
  }
  return false;
}

// Emergency stop rule, used by the sensing task the moment a reading comes
// in: true when the car is moving toward `sensor` and the reading is at or
// inside the stop distance for that direction.
inline bool mustStopNow(Motion motion, Sensor sensor, Range range,
                        uint16_t frontStopCm, uint16_t rearStopCm) {
  if (!range.valid) {
    return false;
  }
  if (motion == Motion::Forward && sensor == Sensor::Front) {
    return range.cm <= frontStopCm;
  }
  if (isReversing(motion) && sensor == Sensor::Rear) {
    return range.cm <= rearStopCm;
  }
  return false;
}

}  // namespace logic

#endif  // CAR_LOGIC_DRIVE_LOGIC_H
