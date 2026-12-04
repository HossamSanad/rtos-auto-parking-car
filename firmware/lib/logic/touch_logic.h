// Touch coordinate mapping, button hit-testing and press debouncing.
// No Arduino dependencies.
#ifndef CAR_LOGIC_TOUCH_LOGIC_H
#define CAR_LOGIC_TOUCH_LOGIC_H

#include <stdint.h>

namespace logic {

const int8_t NO_BUTTON = -1;

// Linear map of value from [inA, inB] to [outA, outB], clamped to the output
// range. inA may be larger than inB (reversed axis). inA must differ from inB.
inline int16_t mapClamped(int16_t value, int16_t inA, int16_t inB,
                          int16_t outA, int16_t outB) {
  if (inA == inB) {
    return outA;
  }
  const int32_t lo = inA < inB ? inA : inB;
  const int32_t hi = inA < inB ? inB : inA;
  int32_t v = value;
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  const int32_t scaled =
      (v - inA) * (static_cast<int32_t>(outB) - outA) /
      (static_cast<int32_t>(inB) - inA);
  return static_cast<int16_t>(scaled + outA);
}

struct Rect {
  int16_t x;
  int16_t y;
  int16_t w;
  int16_t h;
};

inline bool rectContains(const Rect& r, int16_t x, int16_t y) {
  return x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h;
}

// Index of the first rectangle containing the point, or NO_BUTTON.
inline int8_t hitTest(const Rect* rects, uint8_t count, int16_t x, int16_t y) {
  for (uint8_t i = 0; i < count; ++i) {
    if (rectContains(rects[i], x, y)) {
      return static_cast<int8_t>(i);
    }
  }
  return NO_BUTTON;
}

// Turns noisy per-sample hits into one event per press. A press is reported
// once the same button has been seen for `samplesNeeded` samples in a row;
// the finger must then lift before another press is reported.
class PressDebouncer {
 public:
  explicit PressDebouncer(uint8_t samplesNeeded)
      : samplesNeeded_(samplesNeeded == 0 ? 1 : samplesNeeded),
        candidate_(NO_BUTTON),
        count_(0),
        fired_(false) {}

  // Feed the button under the finger (or NO_BUTTON) once per sample.
  // Returns the pressed button exactly once per press, else NO_BUTTON.
  int8_t update(int8_t hit) {
    if (hit == NO_BUTTON) {
      candidate_ = NO_BUTTON;
      count_ = 0;
      fired_ = false;
      return NO_BUTTON;
    }
    if (hit != candidate_) {
      candidate_ = hit;
      count_ = 1;
    } else if (count_ < 0xFF) {
      ++count_;
    }
    if (!fired_ && count_ >= samplesNeeded_) {
      fired_ = true;
      return candidate_;
    }
    return NO_BUTTON;
  }

  // Button currently held down after a confirmed press, else NO_BUTTON.
  int8_t held() const { return fired_ ? candidate_ : NO_BUTTON; }

 private:
  uint8_t samplesNeeded_;
  int8_t candidate_;
  uint8_t count_;
  bool fired_;
};

}  // namespace logic

#endif  // CAR_LOGIC_TOUCH_LOGIC_H
