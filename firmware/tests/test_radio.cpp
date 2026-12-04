#include <cmath>
#include <cstring>

#include "radio_logic.h"
#include "test_runner.h"

using namespace logic;

namespace {
const RadioConfig BAND = {/*bandMin*/ 8750, /*bandMax*/ 10800, /*step*/ 10,
                          /*initial*/ 10060};
}

TEST(radio_starts_muted_on_the_initial_frequency) {
  RadioModel r(BAND);
  CHECK(!r.playing());
  CHECK_EQ(r.frequency(), 10060);
}

TEST(radio_play_and_stop_only_change_the_sound) {
  RadioModel r(BAND);
  CHECK(r.apply(RadioCommand::Play));
  CHECK(r.playing());
  CHECK_EQ(r.frequency(), 10060);
  CHECK(r.apply(RadioCommand::Stop));
  CHECK(!r.playing());
  CHECK_EQ(r.frequency(), 10060);
}

TEST(radio_minus_and_plus_step_a_tenth_of_a_megahertz) {
  RadioModel r(BAND);
  r.apply(RadioCommand::Up);
  CHECK_EQ(r.frequency(), 10070);
  r.apply(RadioCommand::Down);
  r.apply(RadioCommand::Down);
  CHECK_EQ(r.frequency(), 10050);
  CHECK(!r.playing());  // tuning does not unmute
  r.apply(RadioCommand::Play);
  r.apply(RadioCommand::Up);
  CHECK(r.playing());   // and does not mute
}

TEST(radio_none_changes_nothing) {
  RadioModel r(BAND);
  CHECK(!r.apply(RadioCommand::None));
  CHECK_EQ(r.frequency(), 10060);
  CHECK(!r.playing());
}

TEST(radio_band_wraps_at_both_ends) {
  CHECK_EQ(stepFrequency(10800, true, BAND), 8750);
  CHECK_EQ(stepFrequency(8750, false, BAND), 10800);
  CHECK_EQ(stepFrequency(10790, true, BAND), 10800);
  CHECK_EQ(stepFrequency(8760, false, BAND), 8750);
  // Off-grid values near an edge still wrap instead of leaving the band.
  CHECK_EQ(stepFrequency(10795, true, BAND), 8750);
  CHECK_EQ(stepFrequency(8755, false, BAND), 10800);
}

TEST(radio_never_leaves_the_band) {
  RadioModel r(BAND);
  for (int i = 0; i < 500; ++i) {
    r.apply(RadioCommand::Up);
    CHECK(r.frequency() >= 8750 && r.frequency() <= 10800);
  }
  for (int i = 0; i < 1000; ++i) {
    r.apply(RadioCommand::Down);
    CHECK(r.frequency() >= 8750 && r.frequency() <= 10800);
  }
  CHECK_EQ(stepFrequency(5000, true, BAND), 8760);    // pulled in first
  CHECK_EQ(stepFrequency(20000, false, BAND), 10790);
}

TEST(radio_full_band_round_trip) {
  // 87.5 to 108.0 in 0.1 MHz steps is 206 stations.
  RadioFreq f = 8750;
  int steps = 0;
  do {
    f = stepFrequency(f, true, BAND);
    ++steps;
  } while (f != 8750 && steps < 1000);
  CHECK_EQ(steps, 206);
}

TEST(format_frequency) {
  char buf[7];
  formatFrequency(10060, buf);
  CHECK(std::strcmp(buf, "100.60") == 0);  // as on the original screen
  formatFrequency(8750, buf);
  CHECK(std::strcmp(buf, " 87.50") == 0);
  formatFrequency(10800, buf);
  CHECK(std::strcmp(buf, "108.00") == 0);
  formatFrequency(9995, buf);
  CHECK(std::strcmp(buf, " 99.95") == 0);
  formatFrequency(10005, buf);
  CHECK(std::strcmp(buf, "100.05") == 0);
}

TEST(tea5767_pll_word_matches_datasheet_formula) {
  // N = 4 * (f_RF + f_IF) / f_ref with f_IF = 225 kHz, f_ref = 32.768 kHz,
  // computed here independently in floating point for every station.
  for (RadioFreq f = 8750; f <= 10800; f = static_cast<RadioFreq>(f + 10)) {
    const double exact = 4.0 * (f * 10000.0 + 225000.0) / 32768.0;
    const long expected = std::lround(exact);
    CHECK_EQ(tea5767PllWord(f), expected);
    CHECK(tea5767PllWord(f) <= 0x3FFF);  // fits the 14-bit field
  }
}

TEST(tea5767_pll_word_known_values) {
  // 100.0 MHz: 4 * 100 225 000 / 32768 = 12234.5 -> 0x2FCA, the value
  // commonly quoted for this chip.
  CHECK_EQ(tea5767PllWord(10000), 0x2FCA);
  // 100.6 MHz, the frequency on the original screen: 12307.7 -> 12308.
  CHECK_EQ(tea5767PllWord(10060), 12308);
}

TEST(tea5767_pll_word_error_is_within_half_a_step) {
  // The tuned frequency implied by the rounded word is within 4.1 kHz
  // (half of f_ref / 4) of the requested station.
  for (RadioFreq f = 8750; f <= 10800; f = static_cast<RadioFreq>(f + 10)) {
    const double tunedHz = tea5767PllWord(f) * 32768.0 / 4.0 - 225000.0;
    CHECK(std::fabs(tunedHz - f * 10000.0) <= 4096.0);
  }
}

TEST(tea5767_frame_layout) {
  uint8_t frame[TEA5767_FRAME_LENGTH];
  buildTea5767Frame(10000, false, frame);
  const uint8_t playing[5] = {0x2F, 0xCA, 0x10, 0x10, 0x00};
  CHECK(std::memcmp(frame, playing, 5) == 0);

  buildTea5767Frame(10000, true, frame);
  const uint8_t muted[5] = {0xAF, 0xCA, 0x10, 0x10, 0x00};
  CHECK(std::memcmp(frame, muted, 5) == 0);
}

TEST(tea5767_frame_fixed_bits_for_every_station) {
  for (RadioFreq f = 8750; f <= 10800; f = static_cast<RadioFreq>(f + 10)) {
    for (int mute = 0; mute < 2; ++mute) {
      uint8_t b[TEA5767_FRAME_LENGTH];
      buildTea5767Frame(f, mute != 0, b);
      CHECK_EQ(b[0] & 0x80, mute ? 0x80 : 0x00);  // MUTE
      CHECK_EQ(b[0] & 0x40, 0);                   // SM: search mode off
      CHECK_EQ(((b[0] & 0x3F) << 8) | b[1], tea5767PllWord(f));
      CHECK_EQ(b[2], 0x10);                       // HLSI only
      CHECK_EQ(b[3] & 0x40, 0);                   // not in standby
      CHECK_EQ(b[3] & 0x10, 0x10);                // 32.768 kHz crystal
      CHECK_EQ(b[4], 0x00);
    }
  }
}
