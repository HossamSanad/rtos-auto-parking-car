// Host stand-in for Servo.h. Records every angle written. See sim.h.
#ifndef SIM_SERVO_H
#define SIM_SERVO_H

#include "Arduino.h"

class Servo {
 public:
  uint8_t attach(int pin);
  void write(int angle);
};

#endif  // SIM_SERVO_H
