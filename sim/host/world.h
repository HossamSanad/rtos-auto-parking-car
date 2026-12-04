// Models of the things outside the microcontroller, for the scenarios:
// HC-SR04 sensors, an I2C device, and a small 2D world with a car in it.
#ifndef SIM_WORLD_H
#define SIM_WORLD_H

#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include "sim.h"

namespace world {

// --- HC-SR04 ---------------------------------------------------------------
// A falling edge on the trigger pin starts a ping. The echo pin goes high
// about 450 us later and stays high for 58 us per centimetre, or for 38 ms
// when nothing is in range.
struct Sonar {
  int trigPin, echoPin;
  std::function<double()> distanceCm;  // negative: nothing in range
  int lastTrig = 0;
  bool echoing = false;
  int pings = 0;
};

inline std::vector<sim::Micros>& pingTimes() {
  static std::vector<sim::Micros> times;
  return times;
}

inline std::shared_ptr<Sonar> addSonar(int trigPin, int echoPin,
                                       std::function<double()> distanceCm) {
  auto s = std::make_shared<Sonar>();
  s->trigPin = trigPin;
  s->echoPin = echoPin;
  s->distanceCm = std::move(distanceCm);
  sim::onPinChange([s](int pin) {
    if (pin != s->trigPin) return;
    const int level = sim::outputLevel(s->trigPin);
    if (s->lastTrig == 1 && level == 0 && !s->echoing) {
      s->echoing = true;
      ++s->pings;
      pingTimes().push_back(sim::now());
      const double d = s->distanceCm();
      const sim::Micros width = (d >= 2.0 && d <= 400.0)
                                    ? static_cast<sim::Micros>(d * 58.0)
                                    : 38000;
      const sim::Micros start = sim::now() + 450;
      sim::at(start, [s] { sim::setInput(s->echoPin, 1); });
      sim::at(start + width, [s] {
        sim::setInput(s->echoPin, 0);
        s->echoing = false;
      });
    }
    s->lastTrig = level;
  });
  return s;
}

// --- I2C device (write only) -------------------------------------------------
// Watches two open-drain lines, acknowledges its address and records every
// frame written to it, address byte first.
struct I2cDevice {
  int sdaPin, sclPin;
  uint8_t address;
  bool present = true;  // false: the device never acknowledges
  std::vector<std::vector<uint8_t>> frames;

  bool slaveLow = false, inFrame = false, addressed = false;
  int prevSda = 1, prevScl = 1, bitCount = 0;
  uint8_t current = 0;
  std::vector<uint8_t> bytes;
};

inline int masterLine(int pin) {
  return (sim::isOutput(pin) && sim::outputLevel(pin) == 0) ? 0 : 1;
}

inline std::shared_ptr<I2cDevice> addI2cDevice(int sdaPin, int sclPin,
                                               uint8_t address) {
  auto d = std::make_shared<I2cDevice>();
  d->sdaPin = sdaPin;
  d->sclPin = sclPin;
  d->address = address;
  sim::setInput(sdaPin, 1);  // pull-ups
  sim::setInput(sclPin, 1);
  sim::onPinChange([d](int pin) {
    if (pin != d->sdaPin && pin != d->sclPin) return;
    const int scl = masterLine(d->sclPin);
    const int masterSda = masterLine(d->sdaPin);
    int sda = (masterSda && !d->slaveLow) ? 1 : 0;

    if (scl == 1 && d->prevScl == 1 && sda != d->prevSda) {
      if (sda == 0) {  // START
        d->inFrame = true;
        d->addressed = false;
        d->bitCount = 0;
        d->bytes.clear();
      } else if (d->inFrame) {  // STOP
        d->frames.push_back(d->bytes);
        d->inFrame = false;
      }
    } else if (d->inFrame && d->prevScl == 0 && scl == 1) {  // clock rises
      if (d->bitCount < 8) {
        d->current = static_cast<uint8_t>((d->current << 1) | masterSda);
        ++d->bitCount;
      } else {  // ninth clock: acknowledge slot
        d->bytes.push_back(d->current);
        d->bitCount = 0;
      }
    } else if (d->inFrame && d->prevScl == 1 && scl == 0) {  // clock falls
      if (d->bitCount == 8) {
        if (d->bytes.empty()) {
          d->addressed = d->present && d->current == (d->address << 1);
        }
        d->slaveLow = d->addressed;
      } else {
        d->slaveLow = false;
      }
      sda = (masterSda && !d->slaveLow) ? 1 : 0;
    }
    d->prevScl = scl;
    d->prevSda = sda;
    sim::setInput(d->sdaPin, sda);  // what digitalRead(SDA) will see
  });
  return d;
}

// --- 2D world ------------------------------------------------------------------
// Top view. The car's own frame has x forward and y to its left.
struct Box {
  double x0, y0, x1, y1;
};

struct CarModel {
  // Geometry in centimetres.
  double length = 26, width = 16, track = 14;
  // Motor response: top speed at full duty, dead band, first-order lag.
  double topSpeedCmS = 45, minDuty = 60, lagMs = 80;

  double x = 0, y = 0, heading = 0;  // pose of the car's centre
  double vLeft = 0, vRight = 0;      // wheel speeds, cm/s
  std::vector<Box> boxes;
  bool collided = false;
  double travelled = 0;

  // Distance along a ray from a point on the car, or -1 beyond 4 m.
  double ray(double localX, double localY, double dirX, double dirY) const {
    const double c = std::cos(heading), s = std::sin(heading);
    const double ox = x + c * localX - s * localY;
    const double oy = y + s * localX + c * localY;
    const double dx = c * dirX - s * dirY, dy = s * dirX + c * dirY;
    double best = -1;
    for (const Box& b : boxes) {
      double tMin = 0, tMax = 400;
      bool hit = true;
      const double o[2] = {ox, oy}, d[2] = {dx, dy};
      const double lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1};
      for (int k = 0; k < 2 && hit; ++k) {
        if (std::fabs(d[k]) < 1e-9) {
          hit = o[k] >= lo[k] && o[k] <= hi[k];
        } else {
          double t1 = (lo[k] - o[k]) / d[k], t2 = (hi[k] - o[k]) / d[k];
          if (t1 > t2) std::swap(t1, t2);
          tMin = std::max(tMin, t1);
          tMax = std::min(tMax, t2);
          hit = tMin <= tMax;
        }
      }
      if (hit && (best < 0 || tMin < best)) best = tMin;
    }
    return best;
  }

  double front() const { return ray(length / 2, 0, 1, 0); }
  double rear() const { return ray(-length / 2, 0, -1, 0); }
  double left() const { return ray(0, width / 2, 0, 1); }
  double right() const { return ray(0, -width / 2, 0, -1); }

  bool touchesBox() const {
    const double c = std::cos(heading), s = std::sin(heading);
    for (double u = -length / 2; u <= length / 2 + 1e-9; u += 1.0) {
      for (double v = -width / 2; v <= width / 2 + 1e-9; v += 1.0) {
        const bool edge = std::fabs(std::fabs(u) - length / 2) < 0.5 ||
                          std::fabs(std::fabs(v) - width / 2) < 0.5;
        if (!edge) continue;
        const double px = x + c * u - s * v, py = y + s * u + c * v;
        for (const Box& b : boxes) {
          if (px > b.x0 && px < b.x1 && py > b.y0 && py < b.y1) return true;
        }
      }
    }
    return false;
  }

  double speedFor(int dir, int duty) const {
    if (dir == 0 || duty < minDuty) return 0;
    return dir * topSpeedCmS * duty / 255.0;
  }

  // Advances the car by dtMs given the H-bridge inputs.
  void step(double dtMs, int leftDir, int leftDuty, int rightDir,
            int rightDuty) {
    const double a = dtMs / (lagMs + dtMs);
    vLeft += a * (speedFor(leftDir, leftDuty) - vLeft);
    vRight += a * (speedFor(rightDir, rightDuty) - vRight);
    const double dt = dtMs / 1000.0;
    const double v = (vLeft + vRight) / 2, w = (vRight - vLeft) / track;
    x += v * std::cos(heading) * dt;
    y += v * std::sin(heading) * dt;
    heading += w * dt;
    travelled += std::fabs(v) * dt;
    if (touchesBox()) collided = true;
  }
};

}  // namespace world

#endif  // SIM_WORLD_H
