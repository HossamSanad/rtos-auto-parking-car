// FM radio state and TEA5767 tuning frames. No Arduino dependencies.
#ifndef CAR_LOGIC_RADIO_LOGIC_H
#define CAR_LOGIC_RADIO_LOGIC_H

#include <stdint.h>

namespace logic {

// The four buttons on the screen.
enum class RadioCommand : uint8_t { None, Play, Stop, Down, Up };

// Frequencies are held in units of 10 kHz: 10060 means 100.60 MHz.
typedef uint16_t RadioFreq;

struct RadioConfig {
  RadioFreq bandMin;   // lowest station frequency, e.g. 8750
  RadioFreq bandMax;   // highest station frequency, e.g. 10800
  RadioFreq step;      // change per "-" or "+" press, e.g. 10 (0.1 MHz)
  RadioFreq initial;   // frequency after power-up
};

// One step down or up. The band wraps around: one step above bandMax lands
// on bandMin and the other way round, like the tuning buttons of a car
// radio. A frequency outside the band is pulled to the nearest edge first.
inline RadioFreq stepFrequency(RadioFreq current, bool up,
                               const RadioConfig& cfg) {
  if (current < cfg.bandMin) current = cfg.bandMin;
  if (current > cfg.bandMax) current = cfg.bandMax;
  if (up) {
    return (cfg.bandMax - current < cfg.step)
               ? cfg.bandMin
               : static_cast<RadioFreq>(current + cfg.step);
  }
  return (current - cfg.bandMin < cfg.step)
             ? cfg.bandMax
             : static_cast<RadioFreq>(current - cfg.step);
}

// What the radio is doing: tuned frequency, and whether the sound is on.
// "play" unmutes, "stop" mutes. The tuner stays on the frequency either way.
class RadioModel {
 public:
  explicit RadioModel(const RadioConfig& config)
      : config_(config), frequency_(config.initial), playing_(false) {}

  // Applies a button press. Returns true if the radio chip needs a new
  // frame (anything but None).
  bool apply(RadioCommand command) {
    switch (command) {
      case RadioCommand::Play: playing_ = true;  return true;
      case RadioCommand::Stop: playing_ = false; return true;
      case RadioCommand::Down:
        frequency_ = stepFrequency(frequency_, false, config_);
        return true;
      case RadioCommand::Up:
        frequency_ = stepFrequency(frequency_, true, config_);
        return true;
      case RadioCommand::None:
      default:
        return false;
    }
  }

  RadioFreq frequency() const { return frequency_; }
  bool playing() const { return playing_; }

 private:
  RadioConfig config_;
  RadioFreq frequency_;
  bool playing_;
};

// Writes the frequency as "100.60" or " 87.50" plus a terminating NUL into
// out (7 bytes). Always six characters, so a new value overwrites the old.
inline void formatFrequency(RadioFreq freq, char out[7]) {
  const uint16_t mhz = freq / 100;
  const uint8_t frac = static_cast<uint8_t>(freq % 100);
  out[0] = mhz >= 100 ? static_cast<char>('0' + (mhz / 100) % 10) : ' ';
  out[1] = static_cast<char>('0' + (mhz / 10) % 10);
  out[2] = static_cast<char>('0' + mhz % 10);
  out[3] = '.';
  out[4] = static_cast<char>('0' + frac / 10);
  out[5] = static_cast<char>('0' + frac % 10);
  out[6] = '\0';
}

// --- TEA5767 FM receiver chip (I2C, write-only use) -------------------------

const uint8_t TEA5767_I2C_ADDRESS = 0x60;  // 7-bit address
const uint8_t TEA5767_FRAME_LENGTH = 5;

const uint32_t TEA5767_IF_HZ = 225000UL;   // intermediate frequency
const uint32_t TEA5767_REF_HZ = 32768UL;   // reference from the 32.768 kHz crystal

const uint8_t TEA5767_B1_MUTE = 0x80;  // byte 1: mute both channels
const uint8_t TEA5767_B3_HLSI = 0x10;  // byte 3: high-side LO injection
const uint8_t TEA5767_B4_XTAL = 0x10;  // byte 4: 32.768 kHz crystal

// The 14-bit PLL word for a station frequency with high-side injection,
// from the TEA5767 datasheet:
//
//   N = 4 * (f_RF + f_IF) / f_ref
//
// Rounded to the nearest integer.
inline uint16_t tea5767PllWord(RadioFreq freq) {
  const uint32_t rfHz = static_cast<uint32_t>(freq) * 10000UL;
  const uint32_t n =
      (4UL * (rfHz + TEA5767_IF_HZ) + TEA5767_REF_HZ / 2) / TEA5767_REF_HZ;
  return static_cast<uint16_t>(n & 0x3FFF);
}

// Builds the five data bytes written to the chip:
//
//   byte 1  MUTE | SM=0 | PLL[13:8]
//   byte 2  PLL[7:0]
//   byte 3  HLSI=1 (high-side injection), stereo, no search, ports low
//   byte 4  XTAL=1 (32.768 kHz crystal), US/Europe band, not in standby
//   byte 5  PLLREF=0, DTC=0 (50 us de-emphasis)
inline void buildTea5767Frame(RadioFreq freq, bool mute,
                              uint8_t out[TEA5767_FRAME_LENGTH]) {
  const uint16_t pll = tea5767PllWord(freq);
  out[0] = static_cast<uint8_t>((mute ? TEA5767_B1_MUTE : 0) | (pll >> 8));
  out[1] = static_cast<uint8_t>(pll & 0xFF);
  out[2] = TEA5767_B3_HLSI;
  out[3] = TEA5767_B4_XTAL;
  out[4] = 0x00;
}

}  // namespace logic

#endif  // CAR_LOGIC_RADIO_LOGIC_H
