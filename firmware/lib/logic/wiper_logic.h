// Rain classification and wiper sweep generation. No Arduino dependencies.
#ifndef CAR_LOGIC_WIPER_LOGIC_H
#define CAR_LOGIC_WIPER_LOGIC_H

#include <stdint.h>

namespace logic {

enum class RainLevel : uint8_t { Dry, Light, Heavy };

// The raindrop module's analog output FALLS as the board gets wetter.
struct RainConfig {
  uint16_t lightBelow;   // raw reading below this: at least light rain
  uint16_t heavyBelow;   // raw reading below this: heavy rain
  uint16_t hysteresis;   // extra margin needed to step back to a drier level
};

// Classifies a raw ADC reading. `previous` provides hysteresis so the level
// does not flicker when the reading sits on a threshold.
inline RainLevel classifyRain(uint16_t raw, RainLevel previous,
                              const RainConfig& cfg) {
  const uint32_t heavyLimit =
      static_cast<uint32_t>(cfg.heavyBelow) +
      (previous == RainLevel::Heavy ? cfg.hysteresis : 0);
  const uint32_t lightLimit =
      static_cast<uint32_t>(cfg.lightBelow) +
      (previous != RainLevel::Dry ? cfg.hysteresis : 0);
  if (raw < heavyLimit) return RainLevel::Heavy;
  if (raw < lightLimit) return RainLevel::Light;
  return RainLevel::Dry;
}

struct WiperConfig {
  uint8_t parkAngle;   // rest position, degrees
  uint8_t maxAngle;    // far end of the sweep, degrees (> parkAngle)
  uint8_t lightStep;   // degrees per update in light rain
  uint8_t heavyStep;   // degrees per update in heavy rain
};

// Degrees the wiper moves per update for a rain level (0 = no wiping).
inline uint8_t wiperStepFor(RainLevel level, const WiperConfig& cfg) {
  switch (level) {
    case RainLevel::Light: return cfg.lightStep;
    case RainLevel::Heavy: return cfg.heavyStep;
    case RainLevel::Dry:
    default:               return 0;
  }
}

// Generates the servo angle one small step at a time, so the wiper task
// never has to wait for a sweep to finish.
class WiperSweep {
 public:
  explicit WiperSweep(const WiperConfig& config)
      : config_(config), angle_(config.parkAngle), rising_(true) {}

  // Returns the next servo angle. When dry, the arm returns to the park
  // position and stays there.
  uint8_t step(RainLevel level) {
    uint8_t stride = wiperStepFor(level, config_);
    if (stride == 0) {
      rising_ = false;  // head back to park
      stride = config_.lightStep;
      if (angle_ == config_.parkAngle) {
        rising_ = true;
        return angle_;
      }
    }

    if (rising_) {
      const uint16_t next = static_cast<uint16_t>(angle_) + stride;
      if (next >= config_.maxAngle) {
        angle_ = config_.maxAngle;
        rising_ = false;
      } else {
        angle_ = static_cast<uint8_t>(next);
      }
    } else {
      const int16_t next = static_cast<int16_t>(angle_) - stride;
      if (next <= config_.parkAngle) {
        angle_ = config_.parkAngle;
        rising_ = true;
      } else {
        angle_ = static_cast<uint8_t>(next);
      }
    }
    return angle_;
  }

  uint8_t angle() const { return angle_; }

 private:
  WiperConfig config_;
  uint8_t angle_;
  bool rising_;
};

}  // namespace logic

#endif  // CAR_LOGIC_WIPER_LOGIC_H
