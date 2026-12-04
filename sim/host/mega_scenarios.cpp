// Scenarios for the vehicle controller. The real sketch source is compiled
// into this file and runs against the kernel and hardware models in shim/
// and the world models in world.h.
#include <cmath>
#include <map>
#include <set>
#include <string>

#include "check.h"
#include "sim.h"
#include "world.h"

#include "../../firmware/mega_vehicle/mega_vehicle.ino"

namespace {

world::CarModel gCar;
std::shared_ptr<world::Sonar> gSonar[4];

int motorDir(int forwardPin, int reversePin) {
  if (sim::outputLevel(forwardPin)) return +1;
  if (sim::outputLevel(reversePin)) return -1;
  return 0;
}

// Puts the car, its four sensors and the motor driver into the world and
// boots the firmware.
void startCar() {
  gSonar[0] = world::addSonar(PIN_SONAR_TRIG_FRONT, PIN_SONAR_ECHO_FRONT,
                              [] { return gCar.front(); });
  gSonar[1] = world::addSonar(PIN_SONAR_TRIG_REAR, PIN_SONAR_ECHO_REAR,
                              [] { return gCar.rear(); });
  gSonar[2] = world::addSonar(PIN_SONAR_TRIG_LEFT, PIN_SONAR_ECHO_LEFT,
                              [] { return gCar.left(); });
  gSonar[3] = world::addSonar(PIN_SONAR_TRIG_RIGHT, PIN_SONAR_ECHO_RIGHT,
                              [] { return gCar.right(); });
  sim::setAnalog(PIN_RAIN_SENSOR, 1000);  // dry
  sim::setAnalog(PIN_FUEL_SENSOR, 400);
  sim::boot();
  sim::every(2000, [] {
    gCar.step(2.0, motorDir(PIN_MOTOR_IN1, PIN_MOTOR_IN2),
              sim::pwmDuty(PIN_MOTOR_ENA),
              motorDir(PIN_MOTOR_IN3, PIN_MOTOR_IN4),
              sim::pwmDuty(PIN_MOTOR_ENB));
  });
}

// Sends a command character now and then every periodMs for durationMs.
void sendRepeatedly(char c, double periodMs, double durationMs) {
  for (double t = 0; t < durationMs; t += periodMs) {
    sim::at(sim::now() + static_cast<sim::Micros>(t * 1000),
            [c] { sim::serialInject(std::string(1, c)); });
  }
}

bool motorsOff() {
  return sim::pwmDuty(PIN_MOTOR_ENA) == 0 && sim::pwmDuty(PIN_MOTOR_ENB) == 0;
}

std::string lastLine() {
  const auto lines = sim::serialLines();
  return lines.empty() ? std::string() : lines.back();
}

void printLine(const std::string& line) {
  std::printf("       t=%6.2fs  %s\n", sim::now() / 1e6, line.c_str());
}

// Segments lit on the 7-segment display, as letters, e.g. "bc" for a 1.
std::string segments() {
  std::string lit;
  for (int i = 0; i < 7; ++i) {
    const bool high = sim::outputLevel(PIN_SEGMENTS[i]) != 0;
    if (high != SEGMENT_COMMON_ANODE) lit += static_cast<char>('a' + i);
  }
  return lit;
}

bool parkingActive() {
  return gState.parkState != logic::ParkState::Idle &&
         gState.parkState != logic::ParkState::Parked &&
         gState.parkState != logic::ParkState::Fault;
}

// --- parking ------------------------------------------------------------------
// A row of boxes along the car's right side with a 50 cm gap in it, and a
// box at the back of the gap. The car must find the gap, turn its tail into
// it, reverse and stop short of the box at the back.
void parking() {
  gCar.boxes = {
      {-60, -60, 60, -20},    // row, before the gap
      {110, -60, 230, -20},   // row, after the gap
      {50, -90, 120, -58},    // the box at the back of the gap
  };
  gCar.x = -20;
  startCar();
  sim::runFor(500);
  EXPECT_MSG(motorsOff(), "motors are off until a command arrives");

  sim::serialInject("P");
  const char* const names[] = {"idle", "search", "center", "turn",
                               "reverse", "creep", "parked", "fault"};
  std::vector<std::string> seen;
  logic::ParkState last = logic::ParkState::Idle;
  std::string printedState;
  size_t printedLines = sim::serialLines().size();
  double maxDuty = 0;
  for (int i = 0; i < 2500; ++i) {
    sim::runFor(10);
    maxDuty = std::max<double>(maxDuty, sim::pwmDuty(PIN_MOTOR_ENA));
    if (gState.parkState != last) {
      last = gState.parkState;
      seen.push_back(names[static_cast<int>(last)]);
    }
    // Print the first telemetry line of each state.
    const auto lines = sim::serialLines();
    if (lines.size() > printedLines) {
      printedLines = lines.size();
      const std::string& line = lines.back();
      const size_t p = line.find("park=");
      const std::string state = line.substr(p, line.find(' ', p) - p);
      if (state != printedState) {
        printedState = state;
        printLine(line);
      }
    }
    if (!parkingActive() && i > 100) break;
  }
  sim::runFor(1500);
  if (lastLine().find(printedState) == std::string::npos) printLine(lastLine());

  std::string order;
  for (const auto& s : seen) order += s + " ";
  std::printf("       states seen: %s\n", order.c_str());
  std::printf("       final pose: x=%.1f cm, y=%.1f cm, heading=%.0f deg; rear gap %.1f cm; side gaps %.1f / %.1f cm\n",
              gCar.x, gCar.y, gCar.heading * 180 / M_PI, gCar.rear(),
              gCar.left(), gCar.right());

  EXPECT_MSG(gState.parkState == logic::ParkState::Parked, "parking ends in the Parked state");
  EXPECT_MSG(order == "search center turn reverse creep parked ",
             "it went through Search, Center, Turn, Reverse and Creep, in that order");
  EXPECT_MSG(lastLine().find("park=parked") != std::string::npos &&
                 lastLine().find("motion=stop duty=0") != std::string::npos,
             "telemetry reports parked, stopped, duty 0");
  EXPECT_MSG(motorsOff(), "both motor enable pins are at 0 % PWM");
  EXPECT_MSG(gCar.rear() >= 6.0 && gCar.rear() <= REAR_STOP_CM + 0.5,
             "the car stands 6 to 12.5 cm from the box behind it (true distance)");
  EXPECT_MSG(gCar.x > 62 && gCar.x < 108, "the car is inside the gap");
  EXPECT_MSG(std::fabs(gCar.heading * 180 / M_PI - 90) < 20,
             "the car turned about a quarter turn, tail into the gap");
  EXPECT_MSG(!gCar.collided, "the car never touched a box");
  EXPECT_MSG(maxDuty <= 150, "it never drove faster than the parking duties");
  const double x = gCar.x, y = gCar.y;
  sim::runFor(3000);
  EXPECT_MSG(std::hypot(gCar.x - x, gCar.y - y) < 0.1 && motorsOff(),
             "it stays put afterwards");
}

// --- obstacle ahead, dead-man timeout --------------------------------------------
void frontObstacle() {
  gCar.boxes = {{150, -60, 170, 60}};  // a wall 1.37 m ahead of the bumper
  startCar();
  sim::runFor(300);
  sendRepeatedly('F', 200, 12000);

  bool sawFull = false, sawCreep = false;
  for (int i = 0; i < 1200; ++i) {
    sim::runFor(10);
    const int duty = sim::pwmDuty(PIN_MOTOR_ENA);
    if (duty == DUTY_DRIVE) sawFull = true;
    if (duty == DUTY_CREEP) sawCreep = true;
    if (i == 100 || i == 400) printLine(lastLine());
  }
  printLine(lastLine());
  std::printf("       true distance to the wall at the end: %.1f cm\n", gCar.front());
  EXPECT_MSG(sawFull, "far from the wall the car drives at the full duty");
  EXPECT_MSG(sawCreep, "inside the slow band it drops to the creep duty");
  EXPECT_MSG(motorsOff(), "it stops although F is still being sent");
  EXPECT_MSG(gCar.front() > 8.0 && gCar.front() <= FRONT_STOP_CM + 0.5,
             "it stops 8 to 20.5 cm short of the wall (true distance)");
  EXPECT_MSG(!gCar.collided, "it never touched the wall");
  EXPECT_MSG(gState.emergencyStops >= 1,
             "the sensing task's emergency stop fired");

  // Dead-man timeout: one B, then silence.
  sim::runFor(1000);
  sim::serialInject("B");
  sim::runFor(250);
  EXPECT_MSG(sim::pwmDuty(PIN_MOTOR_ENA) == DUTY_DRIVE &&
                 sim::outputLevel(PIN_MOTOR_IN2) == 1,
             "a single B makes the car reverse");
  sim::runFor(450);
  EXPECT_MSG(motorsOff(), "with no repeat it stops by itself within 0.7 s");
}

// --- rain while driving --------------------------------------------------------------
// Time between two visits of the wiper to its far end, over the last sweeps.
double sweepPeriodMs(size_t fromIndex) {
  std::vector<double> tops;
  const auto& writes = sim::servoWrites();
  for (size_t i = fromIndex; i < writes.size(); ++i) {
    if (writes[i].angle == WIPER_CONFIG.maxAngle) tops.push_back(writes[i].t / 1000.0);
  }
  return tops.size() < 2 ? -1 : (tops.back() - tops.front()) / (tops.size() - 1);
}

void rain() {
  startCar();
  sim::runFor(300);
  sendRepeatedly('F', 200, 30000);

  sim::runFor(3000);
  EXPECT_MSG(sim::servoAngle() == WIPER_CONFIG.parkAngle && sim::servoWrites().size() == 1,
             "dry: the wiper rests at its park angle and is never moved");
  EXPECT_MSG(sim::pwmDuty(PIN_MOTOR_ENA) == DUTY_DRIVE, "the car is driving");

  size_t mark = sim::servoWrites().size();
  sim::setAnalog(PIN_RAIN_SENSOR, 700);  // light rain
  sim::runFor(8000);
  const double light = sweepPeriodMs(mark);
  printLine(lastLine());
  EXPECT_MSG(lastLine().find("rain=light") != std::string::npos, "telemetry reports light rain");
  EXPECT_MSG(std::fabs(light - 1920) < 100, "light rain: one full sweep takes about 1.9 s");
  EXPECT_MSG(sim::pwmDuty(PIN_MOTOR_ENA) == DUTY_DRIVE, "still driving at the full duty");

  mark = sim::servoWrites().size();
  sim::setAnalog(PIN_RAIN_SENSOR, 300);  // heavy rain
  sim::runFor(8000);
  const double heavy = sweepPeriodMs(mark);
  printLine(lastLine());
  EXPECT_MSG(lastLine().find("rain=heavy") != std::string::npos, "telemetry reports heavy rain");
  EXPECT_MSG(std::fabs(heavy - 768) < 60, "heavy rain: one full sweep takes about 0.77 s");
  EXPECT_MSG(heavy < light / 2, "the wiper is more than twice as fast in heavy rain");
  EXPECT_MSG(sim::pwmDuty(PIN_MOTOR_ENA) == DUTY_DRIVE, "still driving at the full duty");
  std::printf("       sweep period: light %.0f ms, heavy %.0f ms\n", light, heavy);

  int lo = 999, hi = -1;
  for (const auto& w : sim::servoWrites()) {
    lo = std::min(lo, w.angle);
    hi = std::max(hi, w.angle);
  }
  EXPECT_MSG(lo == WIPER_CONFIG.parkAngle && hi == WIPER_CONFIG.maxAngle,
             "the servo stays between the park angle and the far end");

  sim::setAnalog(PIN_RAIN_SENSOR, 1000);  // dry again
  sim::runFor(3000);
  mark = sim::servoWrites().size();
  sim::runFor(2000);
  EXPECT_MSG(sim::servoAngle() == WIPER_CONFIG.parkAngle && sim::servoWrites().size() == mark,
             "dry again: the wiper returns to park and stays there");
}

// --- fuel gauge ----------------------------------------------------------------------
void fuel() {
  startCar();
  struct Step { int raw; const char* lit; const char* shows; };
  const Step steps[] = {
      {0, "adefg", "E (dry or unplugged)"},
      {200, "bc", "1"},
      {400, "abdeg", "2"},
      {700, "abcdg", "3"},
      {535, "abcdg", "3 (inside the hysteresis band)"},
      {480, "abdeg", "2"},
      {150, "bc", "1"},
      {40, "adefg", "E"},
  };
  for (const Step& s : steps) {
    sim::setAnalog(PIN_FUEL_SENSOR, s.raw);
    sim::runFor(3000);  // the 8-sample average needs 2 s to settle
    char what[96];
    std::snprintf(what, sizeof what, "sensor reads %d: segments %s lit, display shows %s",
                  s.raw, s.lit, s.shows);
    EXPECT_MSG(segments() == s.lit, what);
  }
  printLine(lastLine());
}

// --- task priorities, from the kernel trace -------------------------------------------
void priorities() {
  startCar();
  sim::setAnalog(PIN_RAIN_SENSOR, 300);  // heavy rain keeps the wiper busy
  sim::runFor(300);
  sendRepeatedly('F', 200, 10000);
  sim::runFor(10000);

  const auto& trace = sim::trace();
  // Group the wake-ups by instant. Tasks woken by the same tick share one.
  std::map<sim::Micros, std::vector<size_t>> wakes;
  for (size_t i = 0; i < trace.size(); ++i) {
    if (trace[i].kind == sim::TraceEvent::Wake) wakes[trace[i].t].push_back(i);
  }
  auto firstRunAfter = [&](size_t from, const std::string& task) {
    for (size_t i = from; i < trace.size(); ++i) {
      if (trace[i].kind == sim::TraceEvent::Run && trace[i].task == task) return i;
    }
    return trace.size();
  };

  int together = 0, wiperBeforeDrive = 0, senseBeforeWiper = 0, senseWiper = 0;
  int outOfOrder = 0, comparisons = 0;
  for (const auto& entry : wakes) {
    const auto& group = entry.second;
    for (size_t a : group) {
      for (size_t b : group) {
        if (trace[a].priority <= trace[b].priority) continue;
        ++comparisons;
        const size_t ra = firstRunAfter(a, trace[a].task);
        const size_t rb = firstRunAfter(b, trace[b].task);
        if (ra > rb) ++outOfOrder;
        if (trace[a].task == "wiper" && trace[b].task == "drive") {
          ++together;
          if (ra < rb) ++wiperBeforeDrive;
        }
        if (trace[a].task == "sense" && trace[b].task == "wiper") {
          ++senseWiper;
          if (ra < rb) ++senseBeforeWiper;
        }
      }
    }
  }
  std::printf("       wiper and drive became ready in the same tick %d times; wiper ran first %d times\n",
              together, wiperBeforeDrive);
  std::printf("       sense and wiper became ready in the same tick %d times; sense ran first %d times\n",
              senseWiper, senseBeforeWiper);
  EXPECT_MSG(together >= 50 && wiperBeforeDrive == together,
             "rain (wiper) always runs before driving when both are ready in the same tick");
  EXPECT_MSG(senseWiper >= 50 && senseBeforeWiper == senseWiper,
             "sensing always runs before the wiper when both are ready in the same tick");
  EXPECT_MSG(comparisons > 500 && outOfOrder == 0,
             "no task ever ran before a higher-priority task woken at the same instant");

  // The telemetry line is long, slow work at the lowest priority.
  int lines = 0, minPreemptions = 999;
  double longestMs = 0;
  for (size_t i = 0; i < trace.size(); ++i) {
    if (trace[i].kind != sim::TraceEvent::Wake || trace[i].task != "tele") continue;
    size_t end = i;
    int preemptions = 0;
    for (size_t j = i + 1; j < trace.size(); ++j) {
      if (trace[j].kind == sim::TraceEvent::Block && trace[j].task == "tele") {
        end = j;
        break;
      }
      if (trace[j].kind == sim::TraceEvent::Run && trace[j].task != "tele" &&
          trace[j].priority > 0) {
        ++preemptions;
      }
    }
    if (end == i) continue;
    ++lines;
    minPreemptions = std::min(minPreemptions, preemptions);
    longestMs = std::max(longestMs, (trace[end].t - trace[i].t) / 1000.0);
  }
  std::printf("       %d telemetry lines; the slowest took %.1f ms; each was interrupted at least %d times by higher tasks\n",
              lines, longestMs, minPreemptions);
  EXPECT_MSG(lines >= 9 && minPreemptions >= 3,
             "printing a telemetry line (long, lowest priority) is preempted by the tasks above it");

  // How long the important tasks wait after their tick.
  std::map<std::string, double> worst;
  for (size_t i = 0; i < trace.size(); ++i) {
    if (trace[i].kind != sim::TraceEvent::Wake) continue;
    const size_t r = firstRunAfter(i, trace[i].task);
    if (r == trace.size()) continue;
    worst[trace[i].task] =
        std::max(worst[trace[i].task], (trace[r].t - trace[i].t) / 1000.0);
  }
  std::printf("       worst wait from ready to running: sense %.2f ms, wiper %.2f ms, drive %.2f ms, tele %.2f ms\n",
              worst["sense"], worst["wiper"], worst["drive"], worst["tele"]);
  EXPECT_MSG(worst["sense"] < 0.5, "sensing never waits more than 0.5 ms");
  EXPECT_MSG(worst["wiper"] < 1.5, "the wiper never waits more than 1.5 ms, even while driving and printing");

  EXPECT_MSG(sim::stats().adcCollisions == 0,
             "the two ADC users never overlapped (ADC mutex)");
  EXPECT_MSG(sim::stats().mutexTimeouts == 0, "no lock ever timed out");

  // One sensor at a time.
  const auto& pings = world::pingTimes();
  sim::Micros closest = UINT64_MAX;
  for (size_t i = 1; i < pings.size(); ++i) {
    closest = std::min(closest, pings[i] - pings[i - 1]);
  }
  std::printf("       pings: front %d, rear %d, left %d, right %d; closest two pings %.1f ms apart\n",
              gSonar[0]->pings, gSonar[1]->pings, gSonar[2]->pings,
              gSonar[3]->pings, closest / 1000.0);
  EXPECT_MSG(closest >= 30000, "the sensors fire one at a time, at least 30 ms apart");
  EXPECT_MSG(gSonar[0]->pings > 2 * gSonar[1]->pings && gSonar[1]->pings > 20 &&
                 gSonar[2]->pings > 20 && gSonar[3]->pings > 20,
             "driving forward, the front sensor gets every second ping and the others share the rest");
}

const check::Scenario SCENARIOS[] = {
    {"parking", "find a gap on the right, reverse into it, stop before the box", parking},
    {"front-obstacle", "a wall ahead stops forward driving; a lost link stops the car", frontObstacle},
    {"rain", "rain speeds the wiper up while the car keeps driving", rain},
    {"fuel", "the 7-segment digit follows the water level", fuel},
    {"priorities", "who runs first when tasks compete", priorities},
};

}  // namespace

int main(int argc, char** argv) {
  return check::run(SCENARIOS, sizeof SCENARIOS / sizeof SCENARIOS[0], argc, argv);
}
