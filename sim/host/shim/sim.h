// Host simulator: a small model of the FreeRTOS kernel and of the Arduino
// hardware, so the real sketch sources can run on a PC.
//
// What it is: the .ino files are compiled unchanged against the headers in
// this folder. Each FreeRTOS task runs in its own thread, but only one
// thread runs at a time and simulated time only moves when the running code
// calls into the Arduino or FreeRTOS API (every call has a cost in
// microseconds). On every 16 ms tick, and whenever a task becomes ready,
// the kernel model picks the highest-priority ready task, exactly as a
// preemptive fixed-priority scheduler with time slicing would.
//
// What it is not: an AVR simulator. It does not run the compiled binary,
// does not model stack use, and plain C++ computation between API calls
// takes no simulated time.
#ifndef SIM_H
#define SIM_H

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace sim {

typedef uint64_t Micros;

// --- Running --------------------------------------------------------------
void boot();                 // runs setup() and starts the scheduler
void runFor(double ms);      // lets the firmware run for this much sim time
Micros now();
void at(Micros when, std::function<void()> fn);       // one-shot world event
void every(Micros period, std::function<void()> fn);  // recurring world event

// --- Pins -------------------------------------------------------------------
int outputLevel(int pin);          // level the MCU drives (0/1)
bool isOutput(int pin);
int pwmDuty(int pin);              // 0-255; a plain HIGH counts as 255
void setInput(int pin, int level); // world drives a pin; fires its interrupt
void setAnalog(int pin, int raw);  // value analogRead() will return
// Called after every digitalWrite / pinMode / analogWrite on any pin.
void onPinChange(std::function<void(int pin)> hook);

// --- Serial -----------------------------------------------------------------
void serialInject(const std::string& text);
const std::string& serialOutput();
std::vector<std::string> serialLines();

// --- Servo ------------------------------------------------------------------
struct ServoWrite { Micros t; int angle; };
const std::vector<ServoWrite>& servoWrites();
int servoAngle();

// --- Display and touch (Uno) ------------------------------------------------
std::string textAt(int x, int y);   // last text printed from this cursor
int fillAt(int x, int y);           // colour of the last fillRect starting here, -1 if none
void touch(int rawX, int rawY, int pressure);  // raw panel reading
void release();

// --- Kernel trace -----------------------------------------------------------
struct TraceEvent {
  enum Kind { Wake, Run, Block } kind;
  Micros t;
  std::string task;
  int priority;  // effective priority at that moment
};
const std::vector<TraceEvent>& trace();

struct Stats {
  int adcCollisions;      // analogRead() entered while another was in progress
  int busCollisions;      // touch read while a display draw was in progress
  int priorityInherits;   // a mutex owner was boosted by a waiter
  int mutexTimeouts;
};
const Stats& stats();

// --- For the shim headers ---------------------------------------------------
void consume(Micros us);  // the running code spends CPU time
bool tftBusy();
void setTftBusy(bool busy);

}  // namespace sim

#endif  // SIM_H
