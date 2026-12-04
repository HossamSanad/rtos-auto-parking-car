#include "fuel_logic.h"
#include "seven_segment.h"
#include "test_runner.h"

using namespace logic;

namespace {
const FuelConfig FUEL = {/*level1From*/ 100, /*level2From*/ 350,
                         /*level3From*/ 550, /*hysteresis*/ 30};
}

TEST(fuel_levels_rising_from_empty) {
  CHECK_EQ(fuelLevel(0, 0, FUEL), 0);
  CHECK_EQ(fuelLevel(99, 0, FUEL), 0);
  CHECK_EQ(fuelLevel(100, 0, FUEL), 1);
  CHECK_EQ(fuelLevel(349, 0, FUEL), 1);
  CHECK_EQ(fuelLevel(350, 0, FUEL), 2);
  CHECK_EQ(fuelLevel(549, 0, FUEL), 2);
  CHECK_EQ(fuelLevel(550, 0, FUEL), 3);
  CHECK_EQ(fuelLevel(1023, 0, FUEL), 3);
}

TEST(fuel_hysteresis_holds_the_level_on_the_way_down) {
  CHECK_EQ(fuelLevel(540, 3, FUEL), 3);  // 550 - 30 = 520 still holds
  CHECK_EQ(fuelLevel(520, 3, FUEL), 3);
  CHECK_EQ(fuelLevel(519, 3, FUEL), 2);
  CHECK_EQ(fuelLevel(330, 2, FUEL), 2);
  CHECK_EQ(fuelLevel(319, 2, FUEL), 1);
  CHECK_EQ(fuelLevel(80, 1, FUEL), 1);
  CHECK_EQ(fuelLevel(69, 1, FUEL), 0);
}

TEST(fuel_hysteresis_does_not_help_on_the_way_up) {
  CHECK_EQ(fuelLevel(349, 1, FUEL), 1);
  CHECK_EQ(fuelLevel(330, 1, FUEL), 1);
  CHECK_EQ(fuelLevel(540, 2, FUEL), 2);
}

TEST(fuel_can_drop_several_levels_at_once) {
  CHECK_EQ(fuelLevel(0, 3, FUEL), 0);
  CHECK_EQ(fuelLevel(200, 3, FUEL), 1);
  CHECK_EQ(fuelLevel(1023, 0, FUEL), 3);
}

TEST(fuel_no_flicker_on_threshold_noise) {
  uint8_t level = 1;
  int changes = 0;
  for (int i = 0; i < 100; ++i) {
    const uint16_t raw = static_cast<uint16_t>(350 + (i % 2 ? 12 : -12));
    const uint8_t next = fuelLevel(raw, level, FUEL);
    if (next != level) ++changes;
    level = next;
  }
  CHECK_EQ(changes, 1);
  CHECK_EQ(level, 2);
}

TEST(fuel_is_monotonic_and_in_range_for_any_previous_level) {
  for (uint8_t previous = 0; previous <= 3; ++previous) {
    uint8_t last = 0;
    for (uint16_t raw = 0; raw <= 1023; ++raw) {
      const uint8_t level = fuelLevel(raw, previous, FUEL);
      CHECK(level <= FUEL_LEVEL_MAX);
      CHECK(level >= last);
      last = level;
    }
    CHECK_EQ(last, 3);
  }
}

TEST(fuel_hysteresis_larger_than_threshold_does_not_underflow) {
  const FuelConfig odd = {10, 20, 30, 50};
  CHECK_EQ(fuelLevel(0, 3, odd), 3);  // every threshold falls to 0
  CHECK_EQ(fuelLevel(0, 0, odd), 0);
}

TEST(fuel_display_shows_digit_or_e) {
  CHECK_EQ(segmentsForFuelLevel(1), segmentsForDigit(1));
  CHECK_EQ(segmentsForFuelLevel(2), segmentsForDigit(2));
  CHECK_EQ(segmentsForFuelLevel(3), segmentsForDigit(3));
  CHECK_EQ(segmentsForFuelLevel(0), SEGMENTS_LETTER_E);
  CHECK_EQ(segmentsForFuelLevel(4), SEGMENTS_LETTER_E);
  CHECK_EQ(SEGMENTS_LETTER_E, 0x79);  // a, d, e, f, g
  for (uint8_t d = 0; d < 10; ++d) {
    CHECK(segmentsForDigit(d) != SEGMENTS_LETTER_E);
  }
}

TEST(average_partial_then_sliding_window) {
  Average8 a;
  CHECK_EQ(a.update(100), 100);
  CHECK_EQ(a.update(200), 150);
  for (int i = 0; i < 6; ++i) a.update(200);  // window: 100 + 7 x 200
  CHECK_EQ(a.update(200), 200);               // the 100 has dropped out
  for (int i = 0; i < 7; ++i) a.update(1023);
  CHECK_EQ(a.update(1023), 1023);             // no overflow at ADC maximum
}

TEST(seven_segment_known_patterns) {
  const uint8_t expected[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66,
                                0x6D, 0x7D, 0x07, 0x7F, 0x6F};
  for (uint8_t d = 0; d < 10; ++d) {
    CHECK_EQ(segmentsForDigit(d), expected[d]);
  }
}

TEST(seven_segment_digits_are_distinct_and_seven_bit) {
  for (uint8_t a = 0; a < 10; ++a) {
    CHECK_EQ(segmentsForDigit(a) & 0x80, 0);
    for (uint8_t b = static_cast<uint8_t>(a + 1); b < 10; ++b) {
      CHECK(segmentsForDigit(a) != segmentsForDigit(b));
    }
  }
}

TEST(seven_segment_out_of_range_is_blank) {
  CHECK_EQ(segmentsForDigit(10), SEGMENTS_BLANK);
  CHECK_EQ(segmentsForDigit(255), SEGMENTS_BLANK);
}

TEST(seven_segment_pin_levels) {
  const uint8_t one = segmentsForDigit(1);  // b and c lit
  CHECK(!segmentPinLevel(one, 0, false));
  CHECK(segmentPinLevel(one, 1, false));
  CHECK(segmentPinLevel(one, 2, false));
  CHECK(!segmentPinLevel(one, 6, false));
  // Common anode inverts every pin.
  for (uint8_t i = 0; i < SEGMENT_COUNT; ++i) {
    CHECK(segmentPinLevel(one, i, true) != segmentPinLevel(one, i, false));
  }
  CHECK(!segmentPinLevel(one, 7, false));  // out-of-range index is unlit
}
