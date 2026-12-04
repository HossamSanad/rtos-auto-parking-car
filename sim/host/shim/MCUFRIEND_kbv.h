// Host stand-in for MCUFRIEND_kbv.h. See Adafruit_GFX.h and sim.h.
#ifndef SIM_MCUFRIEND_KBV_H
#define SIM_MCUFRIEND_KBV_H

#include "Adafruit_GFX.h"

class MCUFRIEND_kbv : public Adafruit_GFX {
 public:
  void reset() {}
  uint16_t readID() { return 0x9341; }
  void begin(uint16_t) {}
};

#endif  // SIM_MCUFRIEND_KBV_H
