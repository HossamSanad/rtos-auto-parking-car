#include "drive_logic.h"
#include "test_runner.h"

using namespace logic;

namespace {
Range at(uint16_t cm) { return Range{true, cm}; }
const Range NO_ECHO = {false, 0};
}  // namespace

TEST(parse_command_letters) {
  CHECK(parseCommand('F') == Command::Forward);
  CHECK(parseCommand('f') == Command::Forward);
  CHECK(parseCommand('B') == Command::Reverse);
  CHECK(parseCommand('L') == Command::Left);
  CHECK(parseCommand('R') == Command::Right);
  CHECK(parseCommand('S') == Command::Stop);
  CHECK(parseCommand('P') == Command::Park);
  CHECK(parseCommand('p') == Command::Park);
}

TEST(parse_command_ignores_noise) {
  CHECK(parseCommand('\n') == Command::None);
  CHECK(parseCommand('\r') == Command::None);
  CHECK(parseCommand(' ') == Command::None);
  CHECK(parseCommand('x') == Command::None);
  CHECK(parseCommand('\0') == Command::None);
}

TEST(motor_output_directions) {
  CHECK(motorOutputFor(Motion::Forward, 200, 50) ==
        (MotorOutput{+1, +1, 200, 200}));
  CHECK(motorOutputFor(Motion::Reverse, 200, 50) ==
        (MotorOutput{-1, -1, 200, 200}));
  CHECK(motorOutputFor(Motion::SpinLeft, 150, 50) ==
        (MotorOutput{-1, +1, 150, 150}));
  CHECK(motorOutputFor(Motion::SpinRight, 150, 50) ==
        (MotorOutput{+1, -1, 150, 150}));
  CHECK(motorOutputFor(Motion::Stop, 200, 50) == (MotorOutput{0, 0, 0, 0}));
}

TEST(motor_output_curves_slow_the_side_the_car_drifts_toward) {
  CHECK(motorOutputFor(Motion::ReverseCurveLeft, 200, 50) ==
        (MotorOutput{-1, -1, 100, 200}));
  CHECK(motorOutputFor(Motion::ReverseCurveRight, 200, 50) ==
        (MotorOutput{-1, -1, 200, 100}));
  CHECK(motorOutputFor(Motion::ReverseCurveLeft, 110, 0) ==
        (MotorOutput{-1, -1, 0, 110}));
  // A percentage above 100 never speeds the inner side up.
  CHECK(motorOutputFor(Motion::ReverseCurveLeft, 200, 250) ==
        (MotorOutput{-1, -1, 200, 200}));
}

TEST(motor_output_zero_duty_is_full_stop) {
  for (Motion m : {Motion::Forward, Motion::Reverse, Motion::SpinLeft,
                   Motion::SpinRight, Motion::ReverseCurveLeft,
                   Motion::ReverseCurveRight}) {
    CHECK(motorOutputFor(m, 0, 50) == (MotorOutput{0, 0, 0, 0}));
  }
}

TEST(is_reversing) {
  CHECK(isReversing(Motion::Reverse));
  CHECK(isReversing(Motion::ReverseCurveLeft));
  CHECK(isReversing(Motion::ReverseCurveRight));
  CHECK(!isReversing(Motion::Forward));
  CHECK(!isReversing(Motion::SpinLeft));
  CHECK(!isReversing(Motion::Stop));
}

TEST(obstacle_limit_bands) {
  const uint16_t slow = 40, stop = 12;
  const uint8_t creep = 110;
  CHECK_EQ(obstacleLimitedDuty(200, at(100), slow, stop, creep), 200);
  CHECK_EQ(obstacleLimitedDuty(200, at(41), slow, stop, creep), 200);
  CHECK_EQ(obstacleLimitedDuty(200, at(40), slow, stop, creep), 110);
  CHECK_EQ(obstacleLimitedDuty(200, at(13), slow, stop, creep), 110);
  CHECK_EQ(obstacleLimitedDuty(200, at(12), slow, stop, creep), 0);
  CHECK_EQ(obstacleLimitedDuty(200, at(0), slow, stop, creep), 0);
}

TEST(obstacle_limit_never_raises_duty) {
  CHECK_EQ(obstacleLimitedDuty(60, at(30), 40, 12, 110), 60);
  for (int cm = 0; cm < 300; ++cm) {
    CHECK(obstacleLimitedDuty(90, at(static_cast<uint16_t>(cm)), 40, 12,
                              110) <= 90);
  }
}

TEST(obstacle_limit_no_echo_means_clear) {
  CHECK_EQ(obstacleLimitedDuty(200, NO_ECHO, 40, 12, 110), 200);
}

TEST(focus_sensor_follows_direction_of_travel) {
  Sensor s = Sensor::Left;
  CHECK(focusSensorFor(Motion::Forward, &s));
  CHECK(s == Sensor::Front);
  CHECK(focusSensorFor(Motion::Reverse, &s));
  CHECK(s == Sensor::Rear);
  CHECK(focusSensorFor(Motion::ReverseCurveLeft, &s));
  CHECK(s == Sensor::Rear);
  CHECK(!focusSensorFor(Motion::Stop, &s));
  CHECK(!focusSensorFor(Motion::SpinLeft, &s));
  CHECK(!focusSensorFor(Motion::SpinRight, &s));
}

TEST(emergency_stop_only_for_the_sensor_ahead_of_travel) {
  const uint16_t frontStop = 15, rearStop = 12;
  // Forward: only the front sensor counts.
  CHECK(mustStopNow(Motion::Forward, Sensor::Front, at(15), frontStop, rearStop));
  CHECK(!mustStopNow(Motion::Forward, Sensor::Front, at(16), frontStop, rearStop));
  CHECK(!mustStopNow(Motion::Forward, Sensor::Rear, at(3), frontStop, rearStop));
  CHECK(!mustStopNow(Motion::Forward, Sensor::Left, at(3), frontStop, rearStop));
  // Reversing (straight or curving): only the rear sensor counts.
  CHECK(mustStopNow(Motion::Reverse, Sensor::Rear, at(12), frontStop, rearStop));
  CHECK(mustStopNow(Motion::ReverseCurveLeft, Sensor::Rear, at(5), frontStop, rearStop));
  CHECK(!mustStopNow(Motion::Reverse, Sensor::Rear, at(13), frontStop, rearStop));
  CHECK(!mustStopNow(Motion::Reverse, Sensor::Front, at(3), frontStop, rearStop));
  // Not moving along the axis, or no reading: never.
  CHECK(!mustStopNow(Motion::Stop, Sensor::Front, at(1), frontStop, rearStop));
  CHECK(!mustStopNow(Motion::SpinLeft, Sensor::Front, at(1), frontStop, rearStop));
  CHECK(!mustStopNow(Motion::Forward, Sensor::Front, NO_ECHO, frontStop, rearStop));
}

TEST(manual_drive_starts_stopped) {
  ManualDrive m(3);
  CHECK(m.step() == Motion::Stop);
  CHECK(m.step() == Motion::Stop);
}

TEST(manual_drive_expires_without_new_commands) {
  ManualDrive m(3);
  m.command(Motion::Forward);
  CHECK(m.step() == Motion::Forward);
  CHECK(m.step() == Motion::Forward);
  CHECK(m.step() == Motion::Forward);
  CHECK(m.step() == Motion::Stop);  // fourth period: timed out
  CHECK(m.step() == Motion::Stop);  // and stays stopped
  CHECK(m.motion() == Motion::Stop);
}

TEST(manual_drive_repeat_command_keeps_it_alive) {
  ManualDrive m(2);
  m.command(Motion::Reverse);
  for (int i = 0; i < 50; ++i) {
    CHECK(m.step() == Motion::Reverse);
    m.command(Motion::Reverse);  // sender repeats every period
  }
  CHECK(m.step() == Motion::Reverse);
  CHECK(m.step() == Motion::Reverse);
  CHECK(m.step() == Motion::Stop);  // sender went away
}

TEST(manual_drive_new_command_replaces_old_and_restarts_countdown) {
  ManualDrive m(2);
  m.command(Motion::Forward);
  m.step();
  m.step();
  m.command(Motion::SpinLeft);
  CHECK(m.step() == Motion::SpinLeft);
  CHECK(m.step() == Motion::SpinLeft);
  CHECK(m.step() == Motion::Stop);
}

TEST(manual_drive_stop_command_is_immediate) {
  ManualDrive m(10);
  m.command(Motion::Forward);
  m.step();
  m.command(Motion::Stop);
  CHECK(m.step() == Motion::Stop);
}

TEST(manual_drive_zero_timeout_never_expires) {
  ManualDrive m(0);
  m.command(Motion::Forward);
  for (int i = 0; i < 70000; ++i) {
    CHECK(m.step() == Motion::Forward);
  }
}
