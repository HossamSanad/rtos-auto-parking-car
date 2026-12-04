#include "test_runner.h"
#include "wiper_logic.h"

using namespace logic;

namespace {
const RainConfig RAIN = {/*lightBelow*/ 800, /*heavyBelow*/ 500,
                         /*hysteresis*/ 40};
const WiperConfig WIPER = {/*parkAngle*/ 10, /*maxAngle*/ 130,
                           /*lightStep*/ 4, /*heavyStep*/ 10};
}  // namespace

TEST(rain_levels_from_dry) {
  CHECK(classifyRain(1023, RainLevel::Dry, RAIN) == RainLevel::Dry);
  CHECK(classifyRain(800, RainLevel::Dry, RAIN) == RainLevel::Dry);
  CHECK(classifyRain(799, RainLevel::Dry, RAIN) == RainLevel::Light);
  CHECK(classifyRain(500, RainLevel::Dry, RAIN) == RainLevel::Light);
  CHECK(classifyRain(499, RainLevel::Dry, RAIN) == RainLevel::Heavy);
  CHECK(classifyRain(0, RainLevel::Dry, RAIN) == RainLevel::Heavy);
}

TEST(rain_hysteresis_holds_wetter_level) {
  CHECK(classifyRain(820, RainLevel::Light, RAIN) == RainLevel::Light);
  CHECK(classifyRain(839, RainLevel::Light, RAIN) == RainLevel::Light);
  CHECK(classifyRain(840, RainLevel::Light, RAIN) == RainLevel::Dry);
  CHECK(classifyRain(520, RainLevel::Heavy, RAIN) == RainLevel::Heavy);
  CHECK(classifyRain(540, RainLevel::Heavy, RAIN) == RainLevel::Light);
  CHECK(classifyRain(900, RainLevel::Heavy, RAIN) == RainLevel::Dry);
}

TEST(rain_no_flicker_on_threshold_noise) {
  RainLevel level = RainLevel::Dry;
  int changes = 0;
  for (int i = 0; i < 100; ++i) {
    const uint16_t raw = static_cast<uint16_t>(800 + (i % 2 ? 10 : -10));
    const RainLevel next = classifyRain(raw, level, RAIN);
    if (next != level) ++changes;
    level = next;
  }
  CHECK_EQ(changes, 1);
}

TEST(wiper_step_per_level) {
  CHECK_EQ(wiperStepFor(RainLevel::Dry, WIPER), 0);
  CHECK_EQ(wiperStepFor(RainLevel::Light, WIPER), 4);
  CHECK_EQ(wiperStepFor(RainLevel::Heavy, WIPER), 10);
}

TEST(wiper_stays_parked_when_dry) {
  WiperSweep w(WIPER);
  for (int i = 0; i < 50; ++i) {
    CHECK_EQ(w.step(RainLevel::Dry), WIPER.parkAngle);
  }
}

TEST(wiper_sweeps_between_limits) {
  WiperSweep w(WIPER);
  int minSeen = 255, maxSeen = 0;
  for (int i = 0; i < 500; ++i) {
    const int a = w.step(RainLevel::Light);
    if (a < minSeen) minSeen = a;
    if (a > maxSeen) maxSeen = a;
    CHECK(a >= WIPER.parkAngle && a <= WIPER.maxAngle);
  }
  CHECK_EQ(minSeen, WIPER.parkAngle);
  CHECK_EQ(maxSeen, WIPER.maxAngle);
}

TEST(wiper_heavy_rain_is_faster) {
  WiperSweep light(WIPER), heavy(WIPER);
  int lightSteps = 0, heavySteps = 0;
  while (light.step(RainLevel::Light) != WIPER.maxAngle) ++lightSteps;
  while (heavy.step(RainLevel::Heavy) != WIPER.maxAngle) ++heavySteps;
  CHECK_EQ(lightSteps, 29);  // 120 degrees at 4 per step
  CHECK_EQ(heavySteps, 11);  // 120 degrees at 10 per step
  CHECK(heavySteps < lightSteps);
}

TEST(wiper_returns_to_park_when_rain_stops) {
  WiperSweep w(WIPER);
  for (int i = 0; i < 7; ++i) w.step(RainLevel::Heavy);  // mid-sweep, rising
  CHECK(w.angle() > WIPER.parkAngle);
  int previous = w.angle();
  int steps = 0;
  while (w.angle() != WIPER.parkAngle && steps < 100) {
    const int a = w.step(RainLevel::Dry);
    CHECK(a < previous);  // heads straight back, never further out
    previous = a;
    ++steps;
  }
  CHECK_EQ(w.angle(), WIPER.parkAngle);
  CHECK_EQ(w.step(RainLevel::Dry), WIPER.parkAngle);
  CHECK(w.step(RainLevel::Light) > WIPER.parkAngle);  // restarts upward
}

TEST(wiper_step_not_dividing_range_still_hits_limits) {
  const WiperConfig odd = {0, 100, 7, 13};
  WiperSweep w(odd);
  bool sawMax = false, sawParkAgain = false;
  for (int i = 0; i < 100; ++i) {
    const int a = w.step(RainLevel::Heavy);
    CHECK(a >= 0 && a <= 100);
    if (a == 100) sawMax = true;
    if (sawMax && a == 0) sawParkAgain = true;
  }
  CHECK(sawMax);
  CHECK(sawParkAgain);
}
