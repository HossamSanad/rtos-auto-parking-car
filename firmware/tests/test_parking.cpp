#include "parking_logic.h"
#include "test_runner.h"

using namespace logic;

namespace {

const ParkConfig CFG = {
    /*gapDepthCm*/ 35,  /*gapSteps*/ 10,    /*searchMaxSteps*/ 100,
    /*frontStopCm*/ 20, /*searchDuty*/ 140,
    /*centerSteps*/ 5,
    /*turnSteps*/ 8,    /*turnDuty*/ 150,
    /*slowCm*/ 40,      /*stopCm*/ 12,      /*hysteresisCm*/ 5,
    /*reverseDuty*/ 170, /*creepDuty*/ 110,
    /*maxInvalid*/ 3,   /*reverseMaxSteps*/ 200,
    /*sideMinCm*/ 8,    /*sideStopCm*/ 4,
};

Range at(uint16_t cm) { return Range{true, cm}; }
const Range NONE = {false, 0};

// A reading set: front, rear, left, right.
ParkInput in(Range front, Range rear, Range left, Range right) {
  return ParkInput{false, false, front, rear, left, right};
}
ParkInput start(ParkInput i) {
  i.start = true;
  return i;
}
ParkInput cancel() {
  ParkInput i = in(NONE, NONE, NONE, NONE);
  i.cancel = true;
  return i;
}

// Driving along a row of parked boxes 15 cm to the right, nothing to the left
// within 35 cm... the left side is a wall at 30 cm so only the right can win.
const ParkInput ROW = in(NONE, NONE, at(30), at(15));
// Next to a gap on the right.
const ParkInput GAP_RIGHT = in(NONE, NONE, at(30), at(60));
const ParkInput GAP_LEFT = in(NONE, NONE, at(60), at(15));

// Runs Search -> Center -> Turn and leaves the controller in Reverse.
void driveToReverse(ParkingController& p, const ParkInput& gap) {
  p.step(start(ROW));
  for (int i = 0; i < CFG.gapSteps; ++i) p.step(gap);
  for (int i = 0; i < CFG.centerSteps; ++i) p.step(in(NONE, at(100), NONE, NONE));
  for (int i = 0; i < CFG.turnSteps; ++i) p.step(in(NONE, at(100), NONE, NONE));
}

ParkInput rear(uint16_t cm) { return in(NONE, at(cm), at(20), at(20)); }

}  // namespace

TEST(parking_idle_until_started) {
  ParkingController p(CFG);
  CHECK(p.step(GAP_RIGHT) == ParkState::Idle);
  CHECK(!p.active());
  CHECK(p.output().motion == Motion::Stop);
  CHECK_EQ(p.output().duty, 0);
}

TEST(parking_search_drives_forward) {
  ParkingController p(CFG);
  CHECK(p.step(start(ROW)) == ParkState::Search);
  CHECK(p.active());
  CHECK(p.output().motion == Motion::Forward);
  CHECK_EQ(p.output().duty, CFG.searchDuty);
  for (int i = 0; i < 50; ++i) CHECK(p.step(ROW) == ParkState::Search);
}

TEST(parking_gap_needs_enough_free_periods_in_a_row) {
  ParkingController p(CFG);
  p.step(start(ROW));
  for (int i = 0; i < CFG.gapSteps - 1; ++i) {
    CHECK(p.step(GAP_RIGHT) == ParkState::Search);
  }
  CHECK(p.step(ROW) == ParkState::Search);  // a box again: count restarts
  for (int i = 0; i < CFG.gapSteps - 1; ++i) {
    CHECK(p.step(GAP_RIGHT) == ParkState::Search);
  }
  CHECK(p.step(GAP_RIGHT) == ParkState::Center);
  CHECK(p.side() == ParkSide::Right);
}

TEST(parking_gap_boundary_is_exclusive_and_no_echo_counts_as_free) {
  ParkingController p(CFG);
  p.step(start(ROW));
  // Exactly gapDepthCm is not free.
  for (int i = 0; i < 30; ++i) {
    CHECK(p.step(in(NONE, NONE, at(30), at(35))) == ParkState::Search);
  }
  // No echo at all on the right is free space.
  ParkState s = ParkState::Search;
  for (int i = 0; i < CFG.gapSteps; ++i) s = p.step(in(NONE, NONE, at(30), NONE));
  CHECK(s == ParkState::Center);
}

TEST(parking_gap_on_the_left) {
  ParkingController p(CFG);
  p.step(start(ROW));
  ParkState s = ParkState::Search;
  for (int i = 0; i < CFG.gapSteps; ++i) s = p.step(GAP_LEFT);
  CHECK(s == ParkState::Center);
  CHECK(p.side() == ParkSide::Left);
}

TEST(parking_right_side_wins_a_tie) {
  ParkingController p(CFG);
  ParkState s = p.step(start(ROW));  // obstacles on both sides first
  for (int i = 0; i < CFG.gapSteps; ++i) s = p.step(in(NONE, NONE, at(60), at(60)));
  CHECK(s == ParkState::Center);
  CHECK(p.side() == ParkSide::Right);
}

TEST(parking_open_space_without_a_row_is_not_a_gap) {
  // Nothing on the left at any time: that is the open room, not a gap.
  // The right side still finds its gap after its row.
  ParkingController p(CFG);
  p.step(start(in(NONE, NONE, NONE, at(15))));
  for (int i = 0; i < 3 * CFG.gapSteps; ++i) {
    CHECK(p.step(in(NONE, NONE, NONE, at(15))) == ParkState::Search);
  }
  ParkState s = ParkState::Search;
  for (int i = 0; i < CFG.gapSteps; ++i) s = p.step(in(NONE, NONE, NONE, at(60)));
  CHECK(s == ParkState::Center);
  CHECK(p.side() == ParkSide::Right);
}

TEST(parking_free_space_before_the_row_does_not_count) {
  ParkingController p(CFG);
  p.step(start(in(NONE, NONE, NONE, NONE)));
  for (int i = 0; i < CFG.gapSteps - 1; ++i) p.step(in(NONE, NONE, NONE, NONE));
  p.step(ROW);  // the row begins
  for (int i = 0; i < CFG.gapSteps - 1; ++i) {
    CHECK(p.step(GAP_RIGHT) == ParkState::Search);
  }
  CHECK(p.step(GAP_RIGHT) == ParkState::Center);
}

TEST(parking_search_stops_for_obstacle_ahead) {
  ParkingController p(CFG);
  p.step(start(ROW));
  CHECK(p.step(in(at(21), NONE, at(30), at(15))) == ParkState::Search);
  CHECK(p.step(in(at(20), NONE, at(30), at(15))) == ParkState::Fault);
  CHECK(p.fault() == ParkFault::FrontBlocked);
  CHECK(p.output().motion == Motion::Stop);
  CHECK_EQ(p.output().duty, 0);
}

TEST(parking_start_with_obstacle_ahead_never_moves) {
  ParkingController p(CFG);
  CHECK(p.step(start(in(at(10), NONE, at(30), at(15)))) == ParkState::Fault);
  CHECK_EQ(p.output().duty, 0);
}

TEST(parking_search_gives_up_without_a_gap) {
  ParkingController p(CFG);
  p.step(start(ROW));
  ParkState s = ParkState::Search;
  int steps = 1;
  while (s == ParkState::Search && steps < 1000) {
    s = p.step(ROW);
    ++steps;
  }
  CHECK(s == ParkState::Fault);
  CHECK(p.fault() == ParkFault::NoGap);
  CHECK_EQ(steps, CFG.searchMaxSteps + 1);
}

TEST(parking_center_backs_up_for_the_set_time) {
  ParkingController p(CFG);
  p.step(start(ROW));
  for (int i = 0; i < CFG.gapSteps; ++i) p.step(GAP_RIGHT);
  CHECK(p.state() == ParkState::Center);
  CHECK(p.output().motion == Motion::Reverse);
  CHECK_EQ(p.output().duty, CFG.searchDuty);
  for (int i = 0; i < CFG.centerSteps - 1; ++i) {
    CHECK(p.step(GAP_RIGHT) == ParkState::Center);
  }
  CHECK(p.step(GAP_RIGHT) == ParkState::Turn);
}

TEST(parking_center_ends_early_if_something_is_close_behind) {
  ParkingController p(CFG);
  p.step(start(ROW));
  for (int i = 0; i < CFG.gapSteps; ++i) p.step(GAP_RIGHT);
  CHECK(p.step(in(NONE, at(12), NONE, at(60))) == ParkState::Turn);
}

TEST(parking_center_can_be_disabled) {
  ParkConfig cfg = CFG;
  cfg.centerSteps = 0;
  ParkingController p(cfg);
  p.step(start(ROW));
  ParkState s = ParkState::Search;
  for (int i = 0; i < cfg.gapSteps; ++i) s = p.step(GAP_RIGHT);
  CHECK(s == ParkState::Turn);
}

TEST(parking_turn_puts_the_tail_toward_the_gap) {
  {
    ParkingController p(CFG);
    p.step(start(ROW));
    for (int i = 0; i < CFG.gapSteps + CFG.centerSteps; ++i) p.step(GAP_RIGHT);
    CHECK(p.state() == ParkState::Turn);
    CHECK(p.output().motion == Motion::SpinLeft);  // gap right: nose left
    CHECK_EQ(p.output().duty, CFG.turnDuty);
    for (int i = 0; i < CFG.turnSteps - 1; ++i) {
      CHECK(p.step(GAP_RIGHT) == ParkState::Turn);
    }
    CHECK(p.step(GAP_RIGHT) == ParkState::Reverse);
  }
  {
    ParkingController p(CFG);
    p.step(start(ROW));
    for (int i = 0; i < CFG.gapSteps + CFG.centerSteps; ++i) p.step(GAP_LEFT);
    CHECK(p.output().motion == Motion::SpinRight);  // gap left: nose right
  }
}

TEST(parking_turn_ignores_the_sensors) {
  // While spinning, the readings sweep across everything nearby.
  ParkingController p(CFG);
  p.step(start(ROW));
  for (int i = 0; i < CFG.gapSteps + CFG.centerSteps; ++i) p.step(GAP_RIGHT);
  for (int i = 0; i < CFG.turnSteps - 1; ++i) {
    CHECK(p.step(in(at(1), at(1), at(1), at(1))) == ParkState::Turn);
  }
}

TEST(parking_reverse_creep_parked_sequence) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  CHECK(p.state() == ParkState::Reverse);
  CHECK(p.step(rear(41)) == ParkState::Reverse);
  CHECK(p.output().motion == Motion::Reverse);
  CHECK_EQ(p.output().duty, CFG.reverseDuty);
  CHECK(p.step(rear(40)) == ParkState::Creep);  // boundary is inclusive
  CHECK_EQ(p.output().duty, CFG.creepDuty);
  CHECK(p.step(rear(13)) == ParkState::Creep);
  CHECK(p.step(rear(12)) == ParkState::Parked);  // boundary is inclusive
  CHECK(!p.active());
  CHECK(p.output().motion == Motion::Stop);
  CHECK_EQ(p.output().duty, 0);
  CHECK(p.fault() == ParkFault::None);
}

TEST(parking_fast_approach_can_skip_creep) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  CHECK(p.step(rear(10)) == ParkState::Parked);
}

TEST(parking_creep_hysteresis) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  p.step(rear(39));
  CHECK(p.step(rear(45)) == ParkState::Creep);    // 40 + 5: not yet
  CHECK(p.step(rear(46)) == ParkState::Reverse);  // beyond the margin
}

TEST(parking_side_sensors_curve_away_from_a_close_wall) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  p.step(in(NONE, at(60), at(8), at(20)));  // left wall close
  CHECK(p.output().motion == Motion::ReverseCurveRight);
  p.step(in(NONE, at(60), at(20), at(7)));  // right wall close
  CHECK(p.output().motion == Motion::ReverseCurveLeft);
  p.step(in(NONE, at(60), at(9), at(9)));   // both clear of sideMinCm
  CHECK(p.output().motion == Motion::Reverse);
  p.step(in(NONE, at(60), at(7), at(7)));   // both close: go straight
  CHECK(p.output().motion == Motion::Reverse);
  p.step(in(NONE, at(60), NONE, at(6)));    // no echo on a side is "far"
  CHECK(p.output().motion == Motion::ReverseCurveLeft);
  // Curving keeps the speed of the current phase.
  CHECK_EQ(p.output().duty, CFG.reverseDuty);
  p.step(in(NONE, at(30), at(6), at(20)));
  CHECK(p.state() == ParkState::Creep);
  CHECK(p.output().motion == Motion::ReverseCurveRight);
  CHECK_EQ(p.output().duty, CFG.creepDuty);
}

TEST(parking_gap_too_narrow_is_a_fault) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  CHECK(p.step(in(NONE, at(60), at(5), at(4))) == ParkState::Reverse);
  CHECK(p.step(in(NONE, at(60), at(4), at(4))) == ParkState::Fault);
  CHECK(p.fault() == ParkFault::TooNarrow);
  CHECK_EQ(p.output().duty, 0);
}

TEST(parking_reaching_the_stop_distance_beats_a_narrow_gap) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  CHECK(p.step(in(NONE, at(12), at(3), at(3))) == ParkState::Parked);
}

TEST(parking_missing_rear_reading_slows_then_faults) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  p.step(rear(100));
  CHECK(p.step(in(NONE, NONE, at(20), at(20))) == ParkState::Reverse);
  CHECK_EQ(p.output().duty, CFG.creepDuty);  // slowed at once
  CHECK(p.step(in(NONE, NONE, at(20), at(20))) == ParkState::Reverse);
  CHECK(p.step(in(NONE, NONE, at(20), at(20))) == ParkState::Fault);
  CHECK(p.fault() == ParkFault::RearLost);
  CHECK_EQ(p.output().duty, 0);
}

TEST(parking_valid_rear_reading_clears_the_missing_count) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  p.step(in(NONE, NONE, NONE, NONE));
  p.step(in(NONE, NONE, NONE, NONE));
  CHECK(p.step(rear(100)) == ParkState::Reverse);
  CHECK_EQ(p.output().duty, CFG.reverseDuty);
  p.step(in(NONE, NONE, NONE, NONE));
  CHECK(p.step(in(NONE, NONE, NONE, NONE)) == ParkState::Reverse);
}

TEST(parking_reverse_time_limit) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  ParkState s = ParkState::Reverse;
  int steps = 0;
  while (p.active() && steps < 1000) {
    s = p.step(rear(steps % 2 ? 30 : 100));  // never arrives
    ++steps;
  }
  CHECK(s == ParkState::Fault);
  CHECK(p.fault() == ParkFault::Timeout);
  CHECK_EQ(steps, CFG.reverseMaxSteps + 1);
}

TEST(parking_parked_and_fault_are_latched) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_RIGHT);
  p.step(rear(10));
  CHECK(p.step(rear(200)) == ParkState::Parked);  // obstacle removed
  CHECK(p.step(in(NONE, NONE, NONE, NONE)) == ParkState::Parked);
  CHECK_EQ(p.output().duty, 0);

  ParkingController q(CFG);
  q.step(start(in(at(5), NONE, NONE, NONE)));
  CHECK(q.step(GAP_RIGHT) == ParkState::Fault);
  CHECK(q.fault() == ParkFault::FrontBlocked);
}

TEST(parking_restart_from_parked_and_fault_clears_everything) {
  ParkingController p(CFG);
  driveToReverse(p, GAP_LEFT);
  p.step(rear(10));
  CHECK(p.step(start(ROW)) == ParkState::Search);
  CHECK(p.side() == ParkSide::None);
  CHECK(p.fault() == ParkFault::None);

  ParkingController q(CFG);
  q.step(start(in(at(5), NONE, NONE, NONE)));
  CHECK(q.step(start(ROW)) == ParkState::Search);
  CHECK(q.fault() == ParkFault::None);
}

TEST(parking_start_while_active_is_ignored) {
  ParkingController p(CFG);
  p.step(start(ROW));
  for (int i = 0; i < 5; ++i) p.step(GAP_RIGHT);
  p.step(start(GAP_RIGHT));  // must not reset the gap count
  ParkState s = ParkState::Search;
  for (int i = 0; i < 4; ++i) s = p.step(GAP_RIGHT);
  CHECK(s == ParkState::Center);
}

TEST(parking_cancel_from_every_state) {
  for (int phase = 0; phase < 5; ++phase) {
    ParkingController p(CFG);
    p.step(start(ROW));
    if (phase >= 1) for (int i = 0; i < CFG.gapSteps; ++i) p.step(GAP_RIGHT);
    if (phase >= 2) for (int i = 0; i < CFG.centerSteps; ++i) p.step(GAP_RIGHT);
    if (phase >= 3) for (int i = 0; i < CFG.turnSteps; ++i) p.step(GAP_RIGHT);
    if (phase >= 4) p.step(rear(30));
    CHECK(p.active());
    CHECK(p.step(cancel()) == ParkState::Idle);
    CHECK(p.output().motion == Motion::Stop);
    CHECK_EQ(p.output().duty, 0);
    CHECK(p.side() == ParkSide::None);
  }
}

TEST(parking_cancel_beats_start) {
  ParkingController p(CFG);
  ParkInput both = start(ROW);
  both.cancel = true;
  CHECK(p.step(both) == ParkState::Idle);
}

TEST(parking_never_reverses_inside_the_stop_band) {
  // From Reverse and from Creep: a valid rear reading at or below stopCm
  // always ends with the motors off.
  for (uint16_t first = 13; first <= 60; ++first) {
    for (uint16_t second = 0; second <= CFG.stopCm; ++second) {
      ParkingController p(CFG);
      driveToReverse(p, GAP_RIGHT);
      p.step(rear(first));
      p.step(rear(second));
      CHECK_EQ(p.output().duty, 0);
      CHECK(p.state() == ParkState::Parked);
    }
  }
}

TEST(parking_output_is_stopped_whenever_inactive) {
  ParkingController p(CFG);
  CHECK_EQ(p.output().duty, 0);
  driveToReverse(p, GAP_RIGHT);
  p.step(rear(5));
  CHECK_EQ(p.output().duty, 0);
  p.step(cancel());
  CHECK_EQ(p.output().duty, 0);
}
