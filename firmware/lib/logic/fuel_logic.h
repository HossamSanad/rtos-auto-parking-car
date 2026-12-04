// Fuel gauge logic for the water level sensor. No Arduino dependencies.
#ifndef CAR_LOGIC_FUEL_LOGIC_H
#define CAR_LOGIC_FUEL_LOGIC_H

#include <stdint.h>

#include "seven_segment.h"

namespace logic {

// The gauge shows 1 (low), 2 (medium) or 3 (full).
// Level 0 means the sensor reads as dry: the tank is empty or the sensor is
// not connected. The display then shows "E".
const uint8_t FUEL_EMPTY = 0;
const uint8_t FUEL_LEVEL_MAX = 3;

struct FuelConfig {
  uint16_t level1From;  // raw reading at or above this: level 1
  uint16_t level2From;  // at or above this: level 2
  uint16_t level3From;  // at or above this: level 3
  uint16_t hysteresis;  // a level is only left when the reading has fallen
                        // this far below the threshold that entered it
};

// Maps a raw ADC reading to a level. `previous` provides the hysteresis, so
// the digit does not flicker when the liquid sits on a threshold.
inline uint8_t fuelLevel(uint16_t raw, uint8_t previous,
                         const FuelConfig& cfg) {
  const uint16_t thresholds[FUEL_LEVEL_MAX] = {cfg.level1From, cfg.level2From,
                                               cfg.level3From};
  uint8_t level = 0;
  for (uint8_t i = 0; i < FUEL_LEVEL_MAX; ++i) {
    uint16_t threshold = thresholds[i];
    if (previous > i) {
      // Already above this threshold: lower it by the hysteresis.
      threshold = threshold > cfg.hysteresis
                      ? static_cast<uint16_t>(threshold - cfg.hysteresis)
                      : 0;
    }
    if (raw < threshold) {
      break;
    }
    level = static_cast<uint8_t>(i + 1);
  }
  return level;
}

// Segment pattern for a fuel level: the digit 1, 2 or 3, or "E" for empty.
inline uint8_t segmentsForFuelLevel(uint8_t level) {
  if (level >= 1 && level <= FUEL_LEVEL_MAX) {
    return segmentsForDigit(level);
  }
  return SEGMENTS_LETTER_E;
}

// Running average over the last eight samples, to steady the reading when
// the liquid sloshes. Before eight samples exist it averages what it has.
class Average8 {
 public:
  Average8() : sum_(0), count_(0), next_(0) {}

  uint16_t update(uint16_t sample) {
    if (count_ == SIZE) {
      sum_ -= samples_[next_];
    } else {
      ++count_;
    }
    samples_[next_] = sample;
    sum_ += sample;
    next_ = static_cast<uint8_t>((next_ + 1) % SIZE);
    return static_cast<uint16_t>(sum_ / count_);
  }

 private:
  static const uint8_t SIZE = 8;
  uint16_t samples_[SIZE];
  uint32_t sum_;
  uint8_t count_;
  uint8_t next_;
};

}  // namespace logic

#endif  // CAR_LOGIC_FUEL_LOGIC_H
