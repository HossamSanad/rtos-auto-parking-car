// Host stand-in for avr-libc util/delay.h. See sim.h.
#ifndef SIM_UTIL_DELAY_H
#define SIM_UTIL_DELAY_H
#include "../Arduino.h"
inline void _delay_ms(double ms) { delayMicroseconds(static_cast<unsigned int>(ms * 1000)); }
#endif
