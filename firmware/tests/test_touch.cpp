#include "test_runner.h"
#include "touch_logic.h"

using namespace logic;

namespace {
const Rect BUTTONS[4] = {
    {10, 10, 140, 60}, {170, 10, 140, 60}, {10, 90, 140, 60},
    {170, 90, 140, 60}};
}

TEST(map_clamped_forward_axis) {
  CHECK_EQ(mapClamped(100, 100, 900, 0, 320), 0);
  CHECK_EQ(mapClamped(900, 100, 900, 0, 320), 320);
  CHECK_EQ(mapClamped(500, 100, 900, 0, 320), 160);
  CHECK_EQ(mapClamped(50, 100, 900, 0, 320), 0);     // clamped low
  CHECK_EQ(mapClamped(1000, 100, 900, 0, 320), 320); // clamped high
}

TEST(map_clamped_reversed_axis) {
  CHECK_EQ(mapClamped(900, 900, 100, 0, 240), 0);
  CHECK_EQ(mapClamped(100, 900, 100, 0, 240), 240);
  CHECK_EQ(mapClamped(500, 900, 100, 0, 240), 120);
  CHECK_EQ(mapClamped(1000, 900, 100, 0, 240), 0);
  CHECK_EQ(mapClamped(0, 900, 100, 0, 240), 240);
}

TEST(map_clamped_degenerate_input_range) {
  CHECK_EQ(mapClamped(5, 7, 7, 3, 9), 3);
}

TEST(hit_test_buttons) {
  CHECK_EQ(hitTest(BUTTONS, 4, 20, 20), 0);
  CHECK_EQ(hitTest(BUTTONS, 4, 300, 20), 1);
  CHECK_EQ(hitTest(BUTTONS, 4, 20, 100), 2);
  CHECK_EQ(hitTest(BUTTONS, 4, 300, 140), 3);
}

TEST(hit_test_edges_and_gaps) {
  CHECK_EQ(hitTest(BUTTONS, 4, 10, 10), 0);            // top-left inclusive
  CHECK_EQ(hitTest(BUTTONS, 4, 149, 69), 0);           // last pixel inside
  CHECK_EQ(hitTest(BUTTONS, 4, 150, 30), NO_BUTTON);   // right edge exclusive
  CHECK_EQ(hitTest(BUTTONS, 4, 160, 30), NO_BUTTON);   // gap between columns
  CHECK_EQ(hitTest(BUTTONS, 4, 20, 80), NO_BUTTON);    // gap between rows
  CHECK_EQ(hitTest(BUTTONS, 4, 20, 200), NO_BUTTON);   // readout area
  CHECK_EQ(hitTest(BUTTONS, 0, 20, 20), NO_BUTTON);
}

TEST(debounce_needs_consecutive_samples) {
  PressDebouncer d(2);
  CHECK_EQ(d.update(1), NO_BUTTON);
  CHECK_EQ(d.update(1), 1);
  CHECK_EQ(d.held(), 1);
}

TEST(debounce_fires_once_per_press) {
  PressDebouncer d(2);
  d.update(3);
  CHECK_EQ(d.update(3), 3);
  for (int i = 0; i < 20; ++i) CHECK_EQ(d.update(3), NO_BUTTON);
  CHECK_EQ(d.update(NO_BUTTON), NO_BUTTON);  // release
  CHECK_EQ(d.held(), NO_BUTTON);
  d.update(3);
  CHECK_EQ(d.update(3), 3);  // second press
}

TEST(debounce_ignores_single_sample_glitch) {
  PressDebouncer d(2);
  CHECK_EQ(d.update(0), NO_BUTTON);
  CHECK_EQ(d.update(NO_BUTTON), NO_BUTTON);
  CHECK_EQ(d.update(0), NO_BUTTON);  // count restarted
  CHECK_EQ(d.update(0), 0);
}

TEST(debounce_sliding_to_another_button_does_not_fire) {
  PressDebouncer d(2);
  d.update(0);
  CHECK_EQ(d.update(0), 0);
  CHECK_EQ(d.update(1), NO_BUTTON);
  CHECK_EQ(d.update(1), NO_BUTTON);  // finger never lifted
}

TEST(debounce_changing_button_before_firing_restarts_count) {
  PressDebouncer d(3);
  d.update(0);
  d.update(0);
  CHECK_EQ(d.update(1), NO_BUTTON);
  CHECK_EQ(d.update(1), NO_BUTTON);
  CHECK_EQ(d.update(1), 1);
}
