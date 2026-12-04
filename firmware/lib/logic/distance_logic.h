// Ultrasonic distance helpers. No Arduino dependencies.
#ifndef CAR_LOGIC_DISTANCE_LOGIC_H
#define CAR_LOGIC_DISTANCE_LOGIC_H

#include <stdint.h>

namespace logic {

// Marker for "no echo received" (timeout or out of range).
const uint16_t DISTANCE_INVALID = 0xFFFF;

// HC-SR04: sound travels about 1 cm out and back in 58 microseconds.
const uint16_t ECHO_MICROS_PER_CM = 58;

// Converts an echo pulse width to centimetres.
// A width of 0 means the echo read timed out and yields DISTANCE_INVALID.
inline uint16_t echoMicrosToCm(uint32_t echoMicros) {
  if (echoMicros == 0) {
    return DISTANCE_INVALID;
  }
  const uint32_t cm = echoMicros / ECHO_MICROS_PER_CM;
  return cm >= DISTANCE_INVALID ? static_cast<uint16_t>(DISTANCE_INVALID - 1)
                                : static_cast<uint16_t>(cm);
}

// Same, but also rejects pulses longer than maxMicros. An HC-SR04 with
// nothing in range holds its echo line high for about 38 ms; that must read
// as "no echo", not as an object 6 m away.
inline uint16_t echoMicrosToCm(uint32_t echoMicros, uint32_t maxMicros) {
  return echoMicros > maxMicros ? DISTANCE_INVALID : echoMicrosToCm(echoMicros);
}

inline bool isDistanceValid(uint16_t cm) { return cm != DISTANCE_INVALID; }

// Median of the last three samples. Rejects a single outlier in either
// direction: one dropped echo (DISTANCE_INVALID sorts as "very far") or one
// spurious short reading. Starts out invalid until two real samples arrive.
class Median3 {
 public:
  Median3() : next_(0) {
    samples_[0] = samples_[1] = samples_[2] = DISTANCE_INVALID;
  }

  uint16_t update(uint16_t sample) {
    samples_[next_] = sample;
    next_ = static_cast<uint8_t>((next_ + 1) % 3);
    return median();
  }

  uint16_t median() const {
    const uint16_t a = samples_[0], b = samples_[1], c = samples_[2];
    if (a <= b) {
      if (b <= c) return b;
      return a <= c ? c : a;
    }
    if (a <= c) return a;
    return b <= c ? c : b;
  }

 private:
  uint16_t samples_[3];
  uint8_t next_;
};

// Echo pulse timing from pin-change edges.
//
// The sketch calls onEdge() from the echo pin's interrupt with the pin level
// and a microsecond timestamp. The measuring task calls arm() just before it
// fires the trigger and reads widthMicros() once the echo window has passed.
// Edges that do not fit the armed sequence (rise, then fall) are ignored, so
// the late falling edge of a previous out-of-range ping cannot be mistaken
// for a new echo.
//
// The members are volatile because onEdge() runs in interrupt context. The
// task side must still call arm() and widthMicros() with interrupts off: the
// 32-bit fields are not read atomically on an 8-bit MCU.
class EchoCapture {
 public:
  EchoCapture() : phase_(Phase::Idle), riseMicros_(0), widthMicros_(0) {}

  void arm() {
    phase_ = Phase::WaitRise;
    widthMicros_ = 0;
  }

  void onEdge(bool levelHigh, uint32_t nowMicros) {
    if (levelHigh && phase_ == Phase::WaitRise) {
      riseMicros_ = nowMicros;
      phase_ = Phase::WaitFall;
    } else if (!levelHigh && phase_ == Phase::WaitFall) {
      // Unsigned subtraction stays correct when micros() wraps (every 71 min).
      widthMicros_ = nowMicros - riseMicros_;
      phase_ = Phase::Done;
    }
  }

  // Echo pulse width, or 0 if no complete pulse was seen since arm().
  uint32_t widthMicros() const {
    return phase_ == Phase::Done ? widthMicros_ : 0;
  }

 private:
  enum class Phase : uint8_t { Idle, WaitRise, WaitFall, Done };
  volatile Phase phase_;
  volatile uint32_t riseMicros_;
  volatile uint32_t widthMicros_;
};

// The four HC-SR04 sensors on the car.
enum class Sensor : uint8_t { Front = 0, Rear = 1, Left = 2, Right = 3 };
const uint8_t SENSOR_COUNT = 4;

// One distance reading as the decision logic sees it.
struct Range {
  bool valid;    // false: no echo, or the reading is too old
  uint16_t cm;   // ignored when valid is false
};

// Decides which sensor to fire next. Only one sensor pings at a time, so
// that no sensor hears another one's echo.
//
// Without a focus the four sensors take turns. With a focus (the sensor
// that looks in the direction of travel) every second ping is the focus
// sensor and the other three share the remaining slots:
//
//   no focus:      Front Rear Left Right Front Rear ...
//   focus = Rear:  Rear Left Rear Right Rear Front Rear Left ...
//
// So the focus sensor is refreshed every 2 slots and each other sensor
// every 6 slots. The same sensor is never fired in two slots in a row, even
// when the focus changes: an HC-SR04 that heard no echo keeps its echo line
// high for about 38 ms and would ignore a trigger in the very next slot.
class SensorScan {
 public:
  SensorScan()
      : rotation_(SENSOR_COUNT - 1), last_(NO_SENSOR), focusNext_(true) {}

  Sensor next(bool hasFocus, Sensor focus) {
    const uint8_t focusIndex = static_cast<uint8_t>(focus);
    uint8_t pick;
    if (hasFocus && focusNext_ && focusIndex != last_) {
      focusNext_ = false;
      pick = focusIndex;
    } else {
      focusNext_ = true;
      do {
        rotation_ = static_cast<uint8_t>((rotation_ + 1) % SENSOR_COUNT);
      } while ((hasFocus && rotation_ == focusIndex) || rotation_ == last_);
      pick = rotation_;
    }
    last_ = pick;
    return static_cast<Sensor>(pick);
  }

 private:
  static const uint8_t NO_SENSOR = 0xFF;
  uint8_t rotation_;  // last sensor handed out by the plain rotation
  uint8_t last_;      // sensor fired in the previous slot
  bool focusNext_;    // true: the next slot belongs to the focus sensor
};

}  // namespace logic

#endif  // CAR_LOGIC_DISTANCE_LOGIC_H
