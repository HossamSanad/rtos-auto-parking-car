// Auto-parking state machine. No Arduino dependencies.
//
// The manoeuvre parks the car backwards into a gap beside it, using all four
// ultrasonic sensors:
//
//   Idle -> Search -> Center -> Turn -> Reverse -> Creep -> Parked
//
//   Search   drive forward along the row. The two side sensors look for a
//            gap: an obstacle first, then free space for long enough. The
//            front sensor stops the search if the way is blocked.
//   Center   back up half the gap length, so the car stands in front of the
//            middle of the gap.
//   Turn     spin on the spot by a quarter turn, tail toward the gap.
//   Reverse  back into the gap. The side sensors keep the car away from
//            the gap's walls.
//   Creep    the same, slowly, once the rear sensor is inside the slow band.
//   Parked   the rear sensor reached the stop distance. Motors off.
//   Fault    gave up. Motors off. fault() says why.
//
// The car has no wheel encoders. Gap length, centring and the quarter turn
// are measured in control periods at a known duty, so they depend on the
// battery and the floor and must be tuned on the car.
//
// See docs/architecture.md for the transition table.
#ifndef CAR_LOGIC_PARKING_LOGIC_H
#define CAR_LOGIC_PARKING_LOGIC_H

#include <stdint.h>

#include "distance_logic.h"
#include "drive_logic.h"

namespace logic {

enum class ParkState : uint8_t {
  Idle, Search, Center, Turn, Reverse, Creep, Parked, Fault
};

enum class ParkFault : uint8_t {
  None,
  FrontBlocked,  // obstacle ahead while searching
  NoGap,         // searched for too long without finding a gap
  RearLost,      // rear sensor silent while reversing
  Timeout,       // reversing took too long
  TooNarrow      // both side walls too close while reversing
};

enum class ParkSide : uint8_t { None, Left, Right };

struct ParkConfig {
  // Search
  uint16_t gapDepthCm;      // side reading above this, or no echo: free space
  uint16_t gapSteps;        // free periods in a row that make a usable gap
  uint16_t searchMaxSteps;  // give up searching after this many periods
  uint16_t frontStopCm;     // obstacle ahead at or below this: stop searching
  uint8_t searchDuty;       // PWM duty while searching and centring
  // Center
  uint16_t centerSteps;     // periods to back up after the gap was measured
  // Turn
  uint16_t turnSteps;       // periods that make a quarter turn at turnDuty
  uint8_t turnDuty;
  // Reverse and Creep
  uint16_t slowCm;          // rear at or below this: creep
  uint16_t stopCm;          // rear at or below this: parked
  uint8_t hysteresisCm;     // rear must exceed slowCm by this to speed up
  uint8_t reverseDuty;
  uint8_t creepDuty;
  uint8_t maxInvalid;       // missing rear readings in a row before a Fault
  uint16_t reverseMaxSteps; // periods allowed for Reverse + Creep
  uint16_t sideMinCm;       // one side at or below this: curve away from it
  uint16_t sideStopCm;      // both sides at or below this: gap too narrow
};

struct ParkInput {
  bool start;   // driver asked to park
  bool cancel;  // driver asked to abort (takes priority over start)
  Range front;
  Range rear;
  Range left;
  Range right;
};

class ParkingController {
 public:
  explicit ParkingController(const ParkConfig& config) : config_(config) {
    reset();
  }

  // Advances the state machine by one control period.
  ParkState step(const ParkInput& in) {
    if (in.cancel) {
      reset();
      return state_;
    }
    if (!active()) {
      // Idle, Parked and Fault are left only by a start request.
      if (!in.start) {
        return state_;
      }
      reset();
      state_ = ParkState::Search;
    }

    switch (state_) {
      case ParkState::Search:  stepSearch(in);  break;
      case ParkState::Center:  stepCenter(in);  break;
      case ParkState::Turn:    stepTurn();      break;
      case ParkState::Reverse:
      case ParkState::Creep:   stepReverse(in); break;
      default: break;
    }
    return state_;
  }

  void reset() {
    state_ = ParkState::Idle;
    fault_ = ParkFault::None;
    side_ = ParkSide::None;
    curve_ = Motion::Reverse;
    steps_ = 0;
    leftFree_ = 0;
    rightFree_ = 0;
    leftRowSeen_ = false;
    rightRowSeen_ = false;
    invalidCount_ = 0;
  }

  ParkState state() const { return state_; }
  ParkFault fault() const { return fault_; }
  ParkSide side() const { return side_; }  // side of the chosen gap

  // True while the state machine is driving the car.
  bool active() const {
    return state_ != ParkState::Idle && state_ != ParkState::Parked &&
           state_ != ParkState::Fault;
  }

  // What the motors should do in the current state.
  DriveOutput output() const {
    switch (state_) {
      case ParkState::Search:
        return DriveOutput{Motion::Forward, config_.searchDuty};
      case ParkState::Center:
        return DriveOutput{Motion::Reverse, config_.searchDuty};
      case ParkState::Turn:
        // Tail toward the gap: a gap on the right needs the nose to go left.
        return DriveOutput{side_ == ParkSide::Right ? Motion::SpinLeft
                                                    : Motion::SpinRight,
                           config_.turnDuty};
      case ParkState::Reverse:
        return DriveOutput{curve_, invalidCount_ > 0 ? config_.creepDuty
                                                     : config_.reverseDuty};
      case ParkState::Creep:
        return DriveOutput{curve_, config_.creepDuty};
      default:
        return DriveOutput{Motion::Stop, 0};
    }
  }

 private:
  void enter(ParkState next) {
    state_ = next;
    steps_ = 0;
  }

  void fail(ParkFault why) {
    state_ = ParkState::Fault;
    fault_ = why;
  }

  // Counts free periods in a row on one side. A gap is a hole in a row of
  // obstacles, so the count only starts once that side has seen an obstacle.
  // Otherwise the open room on the other side of the car would pass as a
  // gap at once.
  uint16_t countFree(Range side, uint16_t count, bool* rowSeen) const {
    const bool free = !side.valid || side.cm > config_.gapDepthCm;
    if (!free) {
      *rowSeen = true;
      return 0;
    }
    return *rowSeen ? static_cast<uint16_t>(count + 1) : 0;
  }

  void stepSearch(const ParkInput& in) {
    if (in.front.valid && in.front.cm <= config_.frontStopCm) {
      fail(ParkFault::FrontBlocked);
      return;
    }
    if (steps_ >= config_.searchMaxSteps) {
      fail(ParkFault::NoGap);
      return;
    }
    ++steps_;
    leftFree_ = countFree(in.left, leftFree_, &leftRowSeen_);
    rightFree_ = countFree(in.right, rightFree_, &rightRowSeen_);
    // If both sides qualify in the same period the right side wins.
    if (rightFree_ >= config_.gapSteps) {
      side_ = ParkSide::Right;
    } else if (leftFree_ >= config_.gapSteps) {
      side_ = ParkSide::Left;
    } else {
      return;
    }
    enter(config_.centerSteps == 0 ? ParkState::Turn : ParkState::Center);
  }

  void stepCenter(const ParkInput& in) {
    // Something close behind: do not back up any further.
    const bool rearBlocked = in.rear.valid && in.rear.cm <= config_.stopCm;
    ++steps_;
    if (rearBlocked || steps_ >= config_.centerSteps) {
      enter(ParkState::Turn);
    }
  }

  void stepTurn() {
    ++steps_;
    if (steps_ >= config_.turnSteps) {
      enter(ParkState::Reverse);
      curve_ = Motion::Reverse;
      invalidCount_ = 0;
    }
  }

  void stepReverse(const ParkInput& in) {
    // Overall time limit. Without it a sensor that keeps returning a valid
    // but wrong "far away" distance would let the car reverse for ever.
    if (steps_ >= config_.reverseMaxSteps) {
      fail(ParkFault::Timeout);
      return;
    }
    ++steps_;

    if (!in.rear.valid) {
      // Reversing blind is not acceptable: slow down at once (see output())
      // and give up if the sensor stays silent.
      if (invalidCount_ < 0xFF) {
        ++invalidCount_;
      }
      if (invalidCount_ >= config_.maxInvalid) {
        fail(ParkFault::RearLost);
      }
      return;
    }
    invalidCount_ = 0;

    if (in.rear.cm <= config_.stopCm) {
      state_ = ParkState::Parked;
      return;
    }

    const bool leftClose = in.left.valid && in.left.cm <= config_.sideMinCm;
    const bool rightClose = in.right.valid && in.right.cm <= config_.sideMinCm;
    if (in.left.valid && in.left.cm <= config_.sideStopCm &&
        in.right.valid && in.right.cm <= config_.sideStopCm) {
      fail(ParkFault::TooNarrow);
      return;
    }
    if (leftClose && !rightClose) {
      curve_ = Motion::ReverseCurveRight;  // away from the left wall
    } else if (rightClose && !leftClose) {
      curve_ = Motion::ReverseCurveLeft;   // away from the right wall
    } else {
      curve_ = Motion::Reverse;
    }

    if (state_ == ParkState::Reverse) {
      if (in.rear.cm <= config_.slowCm) {
        state_ = ParkState::Creep;
      }
    } else if (in.rear.cm >
               static_cast<uint32_t>(config_.slowCm) + config_.hysteresisCm) {
      state_ = ParkState::Reverse;
    }
  }

  ParkConfig config_;
  ParkState state_;
  ParkFault fault_;
  ParkSide side_;
  Motion curve_;           // Reverse, ReverseCurveLeft or ReverseCurveRight
  uint16_t steps_;         // periods spent in the current phase
  uint16_t leftFree_;      // free periods in a row on each side (Search)
  uint16_t rightFree_;
  bool leftRowSeen_;       // that side has seen an obstacle since the start
  bool rightRowSeen_;
  uint8_t invalidCount_;   // missing rear readings in a row
};

}  // namespace logic

#endif  // CAR_LOGIC_PARKING_LOGIC_H
