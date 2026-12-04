// Scenarios for the radio controller. The real sketch source is compiled
// into this file and runs against the kernel and hardware models in shim/.
// Touches are injected as raw panel readings; the TEA5767 is an I2C device
// model that acknowledges its address and records every frame.
#include <map>
#include <string>

#include "check.h"
#include "sim.h"
#include "world.h"

#include "../../firmware/uno_infotainment/uno_infotainment.ino"

namespace {

std::shared_ptr<world::I2cDevice> gRadio;

void startRadio(bool present) {
  gRadio = world::addI2cDevice(PIN_RADIO_SDA, PIN_RADIO_SCL, 0x60);
  gRadio->present = present;
  sim::boot();
}

// Raw panel reading for a point on the screen: the inverse of the
// calibration in config.h.
void touchScreenAt(int x, int y) {
  const int rawY = TOUCH_RAW_TOP + (TOUCH_RAW_BOTTOM - TOUCH_RAW_TOP) * x / (SCREEN_WIDTH - 1);
  const int rawX = TOUCH_RAW_RIGHT + (TOUCH_RAW_LEFT - TOUCH_RAW_RIGHT) * y / (SCREEN_HEIGHT - 1);
  sim::touch(rawX, rawY, 500);
}

void press(int button) {
  const logic::Rect& r = BUTTON_RECTS[button];
  touchScreenAt(r.x + r.w / 2, r.y + r.h / 2);
}

void tap(int button, double holdMs = 250) {
  press(button);
  sim::runFor(holdMs);
  sim::release();
  sim::runFor(450);
}

std::string readout() { return sim::textAt(READOUT_TEXT_X, READOUT_TEXT_Y); }
std::string statusWord() { return sim::textAt(STATUS_TEXT_X, STATUS_TEXT_Y); }

std::string hex(const std::vector<uint8_t>& bytes) {
  std::string s;
  char buf[4];
  for (uint8_t b : bytes) {
    std::snprintf(buf, sizeof buf, "%02X ", b);
    s += buf;
  }
  return s;
}

// Checks the newest I2C frame: address byte 0xC0, then the five data bytes.
void expectFrame(size_t count, uint8_t b1, uint8_t b2, const char* what) {
  const bool ok = gRadio->frames.size() == count &&
                  gRadio->frames.back() ==
                      std::vector<uint8_t>({0xC0, b1, b2, 0x10, 0x10, 0x00});
  std::printf("       I2C frame %zu: %s  screen: %s MHz, %s\n",
              gRadio->frames.size(),
              gRadio->frames.empty() ? "(none)" : hex(gRadio->frames.back()).c_str(),
              readout().c_str(), statusWord().c_str());
  EXPECT_MSG(ok, what);
}

// --- buttons, frames and screen --------------------------------------------------
void radio() {
  startRadio(true);
  sim::runFor(600);
  // PLL words by hand from N = 4 * (f + 225 kHz) / 32.768 kHz:
  // 100.6 MHz -> 12308 = 0x3014, 100.7 -> 12320 = 0x3020, 100.5 -> 12296 = 0x3008.
  expectFrame(1, 0xB0, 0x14, "power-up: tuned to 100.60 MHz with the mute bit set");
  EXPECT_MSG(readout() == "100.60", "the screen shows 100.60, as in the photo of the car");
  EXPECT_MSG(statusWord() == "stopped ", "and the word stopped");
  EXPECT_MSG(sim::textAt(BUTTON_RECTS[0].x + BUTTON_LABEL_INSET_X, BUTTON_RECTS[0].y + 22) == "play" &&
                 sim::textAt(BUTTON_RECTS[1].x + BUTTON_LABEL_INSET_X, BUTTON_RECTS[1].y + 22) == "stop" &&
                 sim::textAt(BUTTON_RECTS[2].x + BUTTON_LABEL_INSET_X, BUTTON_RECTS[2].y + 22) == "-" &&
                 sim::textAt(BUTTON_RECTS[3].x + BUTTON_LABEL_INSET_X, BUTTON_RECTS[3].y + 22) == "+",
             "the four buttons are labelled play, stop, - and +");

  tap(0);
  expectFrame(2, 0x30, 0x14, "play: same frequency, mute bit cleared");
  EXPECT(statusWord() == "playing ");

  tap(3);
  expectFrame(3, 0x30, 0x20, "+: tuned to 100.70 MHz, still playing");
  EXPECT(readout() == "100.70");

  tap(2);
  tap(2);
  expectFrame(5, 0x30, 0x08, "- twice: tuned to 100.50 MHz");
  EXPECT(readout() == "100.50");

  tap(1);
  expectFrame(6, 0xB0, 0x08, "stop: same frequency, mute bit set");
  EXPECT(statusWord() == "stopped ");

  // A long press is one press.
  press(3);
  sim::runFor(300);
  EXPECT_MSG(sim::fillAt(BUTTON_RECTS[3].x, BUTTON_RECTS[3].y) == COLOR_BUTTON_PRESSED,
             "a held button is drawn in the pressed colour");
  sim::runFor(1700);
  sim::release();
  sim::runFor(450);
  expectFrame(7, 0xB0, 0x14, "holding + for 2 s steps once, to 100.60 MHz");
  EXPECT_MSG(sim::fillAt(BUTTON_RECTS[3].x, BUTTON_RECTS[3].y) == COLOR_BUTTON,
             "and returns to the normal colour on release");

  // A touch between the buttons does nothing.
  touchScreenAt(160, 86);
  sim::runFor(400);
  sim::release();
  sim::runFor(300);
  EXPECT_MSG(gRadio->frames.size() == 7, "a touch between the buttons sends nothing");

  EXPECT_MSG(sim::stats().busCollisions == 0,
             "the touch panel was never read in the middle of a draw (TFT bus mutex)");
}

// --- radio module missing ---------------------------------------------------------
void noRadio() {
  startRadio(false);
  sim::runFor(600);
  EXPECT_MSG(statusWord() == "no radio", "no acknowledge on I2C: the screen says no radio");
  EXPECT_MSG(!gRadio->frames.empty() && gRadio->frames[0].size() == 1,
             "the frame is abandoned after the address byte");
  tap(0);
  EXPECT_MSG(statusWord() == "no radio" && readout() == "100.60",
             "the screen keeps working without the module");
}

// --- task priorities, from the kernel trace ------------------------------------------
void priorities() {
  startRadio(true);
  sim::runFor(300);
  // Tap every button over and over, so all three tasks stay busy.
  for (int i = 0; i < 24; ++i) tap(i % 4, 200);

  const auto& trace = sim::trace();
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
  int touchRadio = 0, radioDisplay = 0, outOfOrder = 0;
  for (const auto& entry : wakes) {
    for (size_t a : entry.second) {
      for (size_t b : entry.second) {
        if (trace[a].priority <= trace[b].priority) continue;
        if (firstRunAfter(a, trace[a].task) > firstRunAfter(b, trace[b].task)) ++outOfOrder;
        if (trace[a].task == "touch" && trace[b].task == "radio") ++touchRadio;
        if (trace[a].task == "radio" && trace[b].task == "disp") ++radioDisplay;
      }
    }
  }
  std::printf("       ready in the same tick: touch+radio %d times, radio+display %d times; out of order: %d\n",
              touchRadio, radioDisplay, outOfOrder);
  EXPECT_MSG(touchRadio >= 50 && radioDisplay >= 50 && outOfOrder == 0,
             "touch runs before radio, and radio before display, every time they compete");

  double worstTouch = 0;
  for (size_t i = 0; i < trace.size(); ++i) {
    if (trace[i].kind != sim::TraceEvent::Wake || trace[i].task != "touch") continue;
    const size_t r = firstRunAfter(i, "touch");
    if (r < trace.size()) worstTouch = std::max(worstTouch, (trace[r].t - trace[i].t) / 1000.0);
  }
  std::printf("       priority inheritance on the TFT bus mutex: %d times; mutex timeouts: %d; worst touch wait %.2f ms\n",
              sim::stats().priorityInherits, sim::stats().mutexTimeouts, worstTouch);
  EXPECT_MSG(sim::stats().priorityInherits >= 1,
             "the display task was boosted while the touch task waited for the bus");
  EXPECT_MSG(sim::stats().busCollisions == 0,
             "the touch panel was never read in the middle of a draw");
  EXPECT_MSG(gRadio->frames.size() == 25, "all 24 taps reached the radio chip");
}

const check::Scenario SCENARIOS[] = {
    {"radio", "buttons tune and mute the TEA5767; the screen follows", radio},
    {"no-radio", "the screen reports a missing radio module", noRadio},
    {"priorities", "touch before radio before display; no bus collisions", priorities},
};

}  // namespace

int main(int argc, char** argv) {
  return check::run(SCENARIOS, sizeof SCENARIOS / sizeof SCENARIOS[0], argc, argv);
}
