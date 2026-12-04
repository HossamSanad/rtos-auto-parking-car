// FM radio controller for the RTOS auto-parking car (Arduino Uno).
//
// 2026 re-implementation of the 2022 design. See README.
//
// The touchscreen is an FM radio: buttons play, stop, - and +, and the tuned
// frequency below them. This implementation uses a TEA5767 module on I2C,
// feeding a small amplifier and a speaker.
//
// Three FreeRTOS tasks on a preemptive, priority-based kernel. A task that
// becomes ready preempts every task of lower priority at once.
//
//   Prio  Task     Period  Role
//   ----  -------  ------  --------------------------------------------------
//    3    Touch     48 ms  Polls the touch panel, debounces it and sends one
//                          command per press to the Radio task.
//    2    Radio     96 ms  Applies the command (mute, unmute, step the
//                          frequency) and writes the TEA5767 over I2C.
//    1    Display   96 ms  Redraws the held button and the frequency line.
//
//   Touch --gCommandQueue--> Radio --gDisplayQueue--> Display
//   Touch --------------gDisplayQueue (held button)-----^
//
// The touch panel and the display share pins. A touch read in the middle of
// a draw would corrupt the picture, so both tasks take gTftBusMutex first.
// It is a FreeRTOS mutex, so it has priority inheritance: while Touch
// (priority 3) waits for a draw to finish, Display runs at priority 3 and
// Radio (priority 2) cannot hold it up. Touch waits at most one of its own
// periods and then skips that sample.
//
// Nothing else is shared: the Radio task alone uses the I2C pins, the Touch
// task alone uses the ADC.
//
// Decisions live in firmware/lib/logic and are unit-tested on a PC.
// All pins, priorities, layout values and periods are in config.h.
//
// RAM is tight on an Uno (2 KB): no Serial, no String, no Wire library, text
// kept in flash with F(). The stack budget is in docs/architecture.md.

#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <semphr.h>

#include <Adafruit_GFX.h>
#ifdef WOKWI_SIM
#include <Adafruit_ILI9341.h>  // simulation build only, see config.h
#else
#include <MCUFRIEND_kbv.h>
#include <TouchScreen.h>
#endif

#include <radio_logic.h>
#include <touch_logic.h>

#include "config.h"

// What the Display task is asked to draw.
struct DisplayEvent {
  enum Kind : uint8_t { Held, Status };
  Kind kind;
  int8_t held;            // Held: button under the finger, or NO_BUTTON
  bool playing;           // Status
  bool radioOk;           // Status: the chip acknowledged the last frame
  logic::RadioFreq freq;  // Status
};

static QueueHandle_t gCommandQueue = NULL;  // Touch -> Radio, RadioCommand
static QueueHandle_t gDisplayQueue = NULL;  // Touch, Radio -> Display
static SemaphoreHandle_t gTftBusMutex = NULL;

static_assert(PRIORITY_TOUCH > PRIORITY_RADIO &&
                  PRIORITY_RADIO > PRIORITY_DISPLAY,
              "task priorities must be: touch > radio > display");
static_assert(PRIORITY_TOUCH < configMAX_PRIORITIES,
              "priority out of range for this FreeRTOS build");

#ifdef WOKWI_SIM
static Adafruit_ILI9341 gTft(PIN_SIM_TFT_CS, PIN_SIM_TFT_DC, PIN_SIM_TFT_RST);
#else
static MCUFRIEND_kbv gTft;
static TouchScreen gTouch(PIN_TOUCH_XP, PIN_TOUCH_YP, PIN_TOUCH_XM,
                          PIN_TOUCH_YM, TOUCH_PLATE_OHMS);
#endif

// Converts a time in milliseconds to ticks, never less than one tick.
static TickType_t ticksFromMs(uint16_t ms) {
  const TickType_t ticks = ms / portTICK_PERIOD_MS;
  return ticks == 0 ? 1 : ticks;
}

// --- Display ------------------------------------------------------------------

static void beginDisplay() {
#ifdef WOKWI_SIM
  gTft.begin();
#else
  gTft.reset();
  uint16_t id = gTft.readID();
  if (id == TFT_ID_WRITE_ONLY) {
    id = TFT_ID_FALLBACK;
  }
  gTft.begin(id);
#endif
  gTft.setRotation(SCREEN_ROTATION);
}

static const __FlashStringHelper* buttonLabel(uint8_t index) {
  switch (index) {
    case 0:  return F("play");
    case 1:  return F("stop");
    case 2:  return F("-");
    default: return F("+");
  }
}

static void drawButton(uint8_t index, bool pressed) {
  const logic::Rect& r = BUTTON_RECTS[index];
  const uint16_t fill = pressed ? COLOR_BUTTON_PRESSED : COLOR_BUTTON;
  gTft.fillRect(r.x, r.y, r.w, r.h, fill);
  gTft.drawRect(r.x, r.y, r.w, r.h, COLOR_TEXT);
  gTft.setTextSize(TEXT_SIZE_LABEL);
  gTft.setTextColor(COLOR_TEXT, fill);
  // Left-aligned with a fixed inset, centred vertically.
  gTft.setCursor(r.x + BUTTON_LABEL_INSET_X,
                 r.y + (r.h - GLYPH_HEIGHT * TEXT_SIZE_LABEL) / 2);
  gTft.print(buttonLabel(index));
}

// Text is drawn with a background colour, so it overwrites the old value
// without clearing the area first (no flicker).
static void drawStatus(const DisplayEvent& status) {
  char text[7];
  logic::formatFrequency(status.freq, text);
  gTft.setTextSize(TEXT_SIZE_READOUT);
  gTft.setTextColor(COLOR_TEXT, COLOR_BACKGROUND);
  gTft.setCursor(READOUT_TEXT_X, READOUT_TEXT_Y);
  gTft.print(text);

  gTft.setTextSize(TEXT_SIZE_LABEL);
  gTft.setCursor(UNIT_TEXT_X, STATUS_TEXT_Y);
  gTft.print(F("MHz"));
  gTft.setCursor(STATUS_TEXT_X, STATUS_TEXT_Y);
  // Same length on purpose: each word must overwrite the others.
  if (!status.radioOk) {
    gTft.print(F("no radio"));
  } else {
    gTft.print(status.playing ? F("playing ") : F("stopped "));
  }
}

// --- Touch panel -----------------------------------------------------------------

// Returns the button under the finger or NO_BUTTON. The caller holds
// gTftBusMutex.
static int8_t readTouchedButton() {
#ifdef WOKWI_SIM
  // Simulation build: four push buttons to ground stand in for the panel.
  for (uint8_t i = 0; i < BUTTON_COUNT; ++i) {
    if (digitalRead(PIN_SIM_BUTTONS[i]) == LOW) {
      return static_cast<int8_t>(i);
    }
  }
  return logic::NO_BUTTON;
#else
  // getPoint() takes four ADC samples and returns within about a millisecond.
  const TSPoint point = gTouch.getPoint();
  // The touch panel shares pins with the display bus. Hand them back.
  pinMode(PIN_TOUCH_XM, OUTPUT);
  pinMode(PIN_TOUCH_YP, OUTPUT);
  digitalWrite(PIN_TOUCH_XM, HIGH);
  digitalWrite(PIN_TOUCH_YP, HIGH);

  if (point.z < TOUCH_PRESSURE_MIN || point.z > TOUCH_PRESSURE_MAX) {
    return logic::NO_BUTTON;
  }
  // In landscape the panel's Y axis runs along the screen's X axis.
  const int16_t x = logic::mapClamped(point.y, TOUCH_RAW_TOP, TOUCH_RAW_BOTTOM,
                                      0, SCREEN_WIDTH - 1);
  const int16_t y = logic::mapClamped(point.x, TOUCH_RAW_RIGHT, TOUCH_RAW_LEFT,
                                      0, SCREEN_HEIGHT - 1);
  return logic::hitTest(BUTTON_RECTS, BUTTON_COUNT, x, y);
#endif
}

// --- Software I2C (write only) -----------------------------------------------------
// Open-drain: a line is pulled low by clearing its port bit and making the
// pin an output, and released by making it an input with the internal
// pull-up. It is never driven high. The master generates the clock, so
// being preempted in the middle of a frame only stretches it.

static void i2cLow(uint8_t pin) {
  digitalWrite(pin, LOW);  // on an input this only switches the pull-up off
  pinMode(pin, OUTPUT);
}
static void i2cRelease(uint8_t pin) { pinMode(pin, INPUT_PULLUP); }
static void i2cWait() { delayMicroseconds(I2C_HALF_PERIOD_US); }

static void i2cStart() {
  i2cRelease(PIN_RADIO_SDA);
  i2cRelease(PIN_RADIO_SCL);
  i2cWait();
  i2cLow(PIN_RADIO_SDA);  // SDA falls while SCL is high
  i2cWait();
  i2cLow(PIN_RADIO_SCL);
}

static void i2cStop() {
  i2cLow(PIN_RADIO_SDA);
  i2cWait();
  i2cRelease(PIN_RADIO_SCL);
  i2cWait();
  i2cRelease(PIN_RADIO_SDA);  // SDA rises while SCL is high
  i2cWait();
}

// Clocks out one byte, most significant bit first. Returns true if the
// device acknowledged it.
static bool i2cWriteByte(uint8_t value) {
  for (uint8_t bit = 0; bit < 8; ++bit) {
    if (value & 0x80) {
      i2cRelease(PIN_RADIO_SDA);
    } else {
      i2cLow(PIN_RADIO_SDA);
    }
    value = static_cast<uint8_t>(value << 1);
    i2cWait();
    i2cRelease(PIN_RADIO_SCL);
    i2cWait();
    i2cLow(PIN_RADIO_SCL);
  }
  i2cRelease(PIN_RADIO_SDA);  // ninth clock: the device answers
  i2cWait();
  i2cRelease(PIN_RADIO_SCL);
  i2cWait();
  const bool acknowledged = digitalRead(PIN_RADIO_SDA) == LOW;
  i2cLow(PIN_RADIO_SCL);
  return acknowledged;
}

// Tunes the TEA5767 and sets its mute bit. Returns false if the chip did
// not acknowledge (not connected, or no power).
static bool writeRadio(logic::RadioFreq freq, bool mute) {
  uint8_t frame[logic::TEA5767_FRAME_LENGTH];
  logic::buildTea5767Frame(freq, mute, frame);
  i2cStart();
  bool ok = i2cWriteByte(static_cast<uint8_t>(logic::TEA5767_I2C_ADDRESS << 1));
  for (uint8_t i = 0; ok && i < logic::TEA5767_FRAME_LENGTH; ++i) {
    ok = i2cWriteByte(frame[i]);
  }
  i2cStop();
  return ok;
}

// --- Tasks ------------------------------------------------------------------------

// Priority 3. Polls the touch panel, sends one command per press to the
// Radio task and tells the Display task which button is held.
static void taskTouch(void*) {
  logic::PressDebouncer debouncer(TOUCH_DEBOUNCE_SAMPLES);
  int8_t reportedHeld = logic::NO_BUTTON;
  const TickType_t period = ticksFromMs(PERIOD_TOUCH_MS);
  const TickType_t lockTimeout = ticksFromMs(TOUCH_LOCK_TIMEOUT_MS);
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    // If the display is in the middle of drawing an item, wait for it (it
    // inherits this task's priority meanwhile). After one period without
    // the bus, skip this sample.
    if (xSemaphoreTake(gTftBusMutex, lockTimeout) == pdTRUE) {
      const int8_t hit = readTouchedButton();
      xSemaphoreGive(gTftBusMutex);

      const int8_t pressed = debouncer.update(hit);
      if (pressed != logic::NO_BUTTON) {
        // If the queue is full the press is dropped; the user can tap again.
        xQueueSend(gCommandQueue, &BUTTON_COMMANDS[pressed], 0);
      }
    }

    // Show the held button in the pressed colour until the finger lifts.
    // If the display queue is full, try again next period.
    const int8_t held = debouncer.held();
    if (held != reportedHeld) {
      const DisplayEvent event = {DisplayEvent::Held, held, false, false, 0};
      if (xQueueSend(gDisplayQueue, &event, 0) == pdTRUE) {
        reportedHeld = held;
      }
    }

    vTaskDelayUntil(&lastWake, period);
  }
}

// Priority 2. Owns the radio chip. Applies one command per period and
// reports the result to the Display task.
static void taskRadio(void*) {
  logic::RadioModel model(RADIO_CONFIG);
  const TickType_t period = ticksFromMs(PERIOD_RADIO_MS);

  // Start tuned to the initial frequency, muted.
  vTaskDelay(ticksFromMs(RADIO_STARTUP_MS));
  bool radioOk = writeRadio(model.frequency(), !model.playing());
  bool statusPending = true;

  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    logic::RadioCommand command;
    if (xQueueReceive(gCommandQueue, &command, 0) == pdTRUE &&
        model.apply(command)) {
      radioOk = writeRadio(model.frequency(), !model.playing());
      statusPending = true;
    }

    if (statusPending) {
      const DisplayEvent event = {DisplayEvent::Status, logic::NO_BUTTON,
                                  model.playing(), radioOk, model.frequency()};
      // If the display queue is full, try again next period.
      statusPending = xQueueSend(gDisplayQueue, &event, 0) != pdTRUE;
    }

    vTaskDelayUntil(&lastWake, period);
  }
}

// Draws one button with the TFT bus held. Called only by the Display task.
static void redrawButton(int8_t index, bool pressed, TickType_t lockTimeout) {
  if (xSemaphoreTake(gTftBusMutex, lockTimeout) == pdTRUE) {
    drawButton(static_cast<uint8_t>(index), pressed);
    xSemaphoreGive(gTftBusMutex);
  }
}

// Priority 1. The only task that draws. The TFT bus is held for one item at
// a time (one button, or the status line), so a touch read never lands in
// the middle of a draw and never waits for more than one item.
static void taskDisplay(void*) {
  int8_t highlighted = logic::NO_BUTTON;
  const TickType_t period = ticksFromMs(PERIOD_DISPLAY_MS);
  const TickType_t lockTimeout = ticksFromMs(DISPLAY_LOCK_TIMEOUT_MS);
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    DisplayEvent event;
    while (xQueueReceive(gDisplayQueue, &event, 0) == pdTRUE) {
      if (event.kind == DisplayEvent::Status) {
        if (xSemaphoreTake(gTftBusMutex, lockTimeout) == pdTRUE) {
          drawStatus(event);
          xSemaphoreGive(gTftBusMutex);
        }
      } else if (event.held != highlighted) {
        if (highlighted != logic::NO_BUTTON) {
          redrawButton(highlighted, false, lockTimeout);
        }
        if (event.held != logic::NO_BUTTON) {
          redrawButton(event.held, true, lockTimeout);
        }
        highlighted = event.held;
      }
    }
    vTaskDelayUntil(&lastWake, period);
  }
}

// --- Setup -------------------------------------------------------------------------

// Shows an error and stops if the RTOS objects do not fit in RAM.
// Runs before the scheduler starts.
static void haltOnSetupFailure() {
  gTft.fillScreen(COLOR_BACKGROUND);
  gTft.setTextSize(TEXT_SIZE_LABEL);
  gTft.setTextColor(COLOR_TEXT);
  gTft.setCursor(STATUS_TEXT_X, BUTTON_RECTS[0].y);
  gTft.print(F("RTOS init failed"));
  for (;;) {
  }
}

void setup() {
  // I2C bus idle: both lines released.
  i2cRelease(PIN_RADIO_SDA);
  i2cRelease(PIN_RADIO_SCL);
#ifdef WOKWI_SIM
  for (uint8_t i = 0; i < BUTTON_COUNT; ++i) {
    pinMode(PIN_SIM_BUTTONS[i], INPUT_PULLUP);
  }
#endif

  beginDisplay();
  gTft.fillScreen(COLOR_BACKGROUND);
  for (uint8_t i = 0; i < BUTTON_COUNT; ++i) {
    drawButton(i, false);
  }

  gCommandQueue =
      xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(logic::RadioCommand));
  gDisplayQueue = xQueueCreate(DISPLAY_QUEUE_LENGTH, sizeof(DisplayEvent));
  // A mutex, not a binary semaphore: it gives priority inheritance.
  gTftBusMutex = xSemaphoreCreateMutex();
  if (gCommandQueue == NULL || gDisplayQueue == NULL || gTftBusMutex == NULL) {
    haltOnSetupFailure();
  }
  if (xTaskCreate(taskTouch, "touch", STACK_TOUCH, NULL, PRIORITY_TOUCH,
                  NULL) != pdPASS ||
      xTaskCreate(taskRadio, "radio", STACK_RADIO, NULL, PRIORITY_RADIO,
                  NULL) != pdPASS ||
      xTaskCreate(taskDisplay, "disp", STACK_DISPLAY, NULL, PRIORITY_DISPLAY,
                  NULL) != pdPASS) {
    haltOnSetupFailure();
  }

  // Arduino_FreeRTOS starts the scheduler when setup() returns.
}

// Runs in the FreeRTOS idle task. Nothing to do.
void loop() {}
