// Host stand-in for the Adafruit TouchScreen library. getPoint() returns the
// raw reading the scenario set with sim::touch(). See sim.h.
#ifndef SIM_TOUCHSCREEN_H
#define SIM_TOUCHSCREEN_H

#include "Arduino.h"

struct TSPoint {
  int16_t x, y, z;
};

class TouchScreen {
 public:
  TouchScreen(uint8_t, uint8_t, uint8_t, uint8_t, uint16_t) {}
  TSPoint getPoint();
};

#endif  // SIM_TOUCHSCREEN_H
