// Pin map, task priorities, layout and timing for the radio controller
// (Arduino Uno).
//
// 2026 re-implementation of the 2022 design. See README.
// The screen is an FM radio with the buttons play / stop / - / + and a
// frequency readout. docs/tools/check_pins.py verifies that this file, the
// wiring tables and the schematics agree.
#ifndef UNO_INFOTAINMENT_CONFIG_H
#define UNO_INFOTAINMENT_CONFIG_H

#include <Arduino.h>

#include <radio_logic.h>
#include <touch_logic.h>

// --- Task priorities ----------------------------------------------------------
// A higher number wins. When two tasks are ready at the same moment the
// kernel always runs the one with the higher priority.
//
//   3  Touch    the driver's finger must never be missed.
//   2  Radio    tuning and muting the receiver.
//   1  Display  redrawing the screen can wait for both.
//
// The project rule "rain is more important than the radio" cannot be shown
// on this board: the rain sensor is on the Mega, and the two boards are not
// connected. Each board applies its own order.
const uint8_t PRIORITY_TOUCH = 3;
const uint8_t PRIORITY_RADIO = 2;
const uint8_t PRIORITY_DISPLAY = 1;

// --- Task timing ------------------------------------------------------------------
// Arduino_FreeRTOS on AVR ticks from the watchdog timer every 16 ms (nominal),
// so periods are multiples of 16 ms.
const uint16_t PERIOD_TOUCH_MS = 48;
const uint16_t PERIOD_RADIO_MS = 96;
const uint16_t PERIOD_DISPLAY_MS = 96;

// Task stacks in bytes. The Uno has 2 KB of RAM in total; see
// docs/architecture.md for the budget.
const uint16_t STACK_TOUCH = 168;    // touch read + queue send
const uint16_t STACK_RADIO = 152;    // queue I/O + 5-byte I2C frame
const uint16_t STACK_DISPLAY = 288;  // GFX text drawing

// The TFT bus mutex. The touch panel shares pins with the display, so the
// Touch and Display tasks must not use them at the same time.
// Drawing one button or the status line takes a few tens of milliseconds.
// Touch waits up to one of its periods for that and otherwise skips the
// sample. Display can wait longer: Touch only holds the bus for about a
// millisecond.
const uint16_t TOUCH_LOCK_TIMEOUT_MS = 48;
const uint16_t DISPLAY_LOCK_TIMEOUT_MS = 64;

const uint8_t COMMAND_QUEUE_LENGTH = 4;
const uint8_t DISPLAY_QUEUE_LENGTH = 4;

#ifndef WOKWI_SIM
// --- 2.4" TFT touch shield (8-bit parallel, MCUFRIEND_kbv) ----------------------
// The display pins are fixed by the MCUFRIEND_kbv library on an Uno:
//   data D2-D9, LCD_RD A0, LCD_WR A1, LCD_RS A2, LCD_CS A3, LCD_RST A4.
// The resistive touch panel shares four of those pins:
const uint8_t PIN_TOUCH_XP = 6;
const uint8_t PIN_TOUCH_XM = A2;
const uint8_t PIN_TOUCH_YP = A1;
const uint8_t PIN_TOUCH_YM = 7;

// --- TEA5767 FM radio module (I2C) ------------------------------------------------
// The Uno's hardware I2C pins are A4 (SDA) and A5 (SCL), but the display
// uses A4 as its reset line. The sketch therefore drives I2C in software on
// two of the pins the display leaves free (D10-D13). The sketch switches on
// the Uno's internal pull-ups; most TEA5767 modules add their own.
const uint8_t PIN_RADIO_SDA = 10;
const uint8_t PIN_RADIO_SCL = 11;
#else
// --- Wokwi simulation build only (-DWOKWI_SIM) ------------------------------------
// Wokwi has no parallel TFT shield and no resistive touch panel. This build
// swaps in an SPI ILI9341 display and four push buttons, and nothing else.
// It is not for the real car. See sim/README.md.
const uint8_t PIN_SIM_TFT_CS = 10;
const uint8_t PIN_SIM_TFT_DC = 9;
const uint8_t PIN_SIM_TFT_RST = 8;
const uint8_t PIN_SIM_BUTTONS[4] = {2, 3, 4, 5};  // play, stop, -, + to GND
const uint8_t PIN_RADIO_SDA = A4;
const uint8_t PIN_RADIO_SCL = A5;
#endif

const uint16_t TOUCH_PLATE_OHMS = 300;  // resistance across the X plate

// Raw touch readings at the screen edges. These differ per panel: run the
// TouchScreen_Calibr_native example from MCUFRIEND_kbv and copy its values.
const int16_t TOUCH_RAW_LEFT = 907;
const int16_t TOUCH_RAW_RIGHT = 136;
const int16_t TOUCH_RAW_TOP = 942;
const int16_t TOUCH_RAW_BOTTOM = 139;

// Pressure window that counts as a finger on the panel.
const int16_t TOUCH_PRESSURE_MIN = 200;
const int16_t TOUCH_PRESSURE_MAX = 1000;
// Samples in a row on the same button before it counts as pressed.
const uint8_t TOUCH_DEBOUNCE_SAMPLES = 2;

// Half of one I2C clock period: 5 us gives about 100 kHz.
const uint8_t I2C_HALF_PERIOD_US = 5;
const uint16_t RADIO_STARTUP_MS = 96;  // let the module power up first

// FM broadcast band, in units of 10 kHz. "-" and "+" move 0.1 MHz and wrap
// around at the band edges. The start frequency is the one on the original
// screen in the photos.
const logic::RadioConfig RADIO_CONFIG = {
    /* bandMin */ 8750,
    /* bandMax */ 10800,
    /* step    */ 10,
    /* initial */ 10060,
};

// --- Screen layout (landscape, 320 x 240) -----------------------------------------
const uint8_t SCREEN_ROTATION = 1;
const int16_t SCREEN_WIDTH = 320;
const int16_t SCREEN_HEIGHT = 240;

const uint8_t BUTTON_COUNT = 4;
// Two rows of two buttons, as on the original screen.
const logic::Rect BUTTON_RECTS[BUTTON_COUNT] = {
    {10, 16, 140, 60},    // play
    {170, 16, 140, 60},   // stop
    {10, 96, 140, 60},    // -
    {170, 96, 140, 60},   // +
};
const logic::RadioCommand BUTTON_COMMANDS[BUTTON_COUNT] = {
    logic::RadioCommand::Play,
    logic::RadioCommand::Stop,
    logic::RadioCommand::Down,
    logic::RadioCommand::Up,
};

const int16_t BUTTON_LABEL_INSET_X = 12;  // label offset from the button's left edge

// Adafruit GFX built-in font: 8 pixel rows per glyph, times the text size.
const uint8_t GLYPH_HEIGHT = 8;
const uint8_t TEXT_SIZE_LABEL = 2;    // button labels, status word, unit
const uint8_t TEXT_SIZE_READOUT = 3;  // frequency

const int16_t STATUS_TEXT_X = 10;     // "playing" / "stopped" / "no radio"
const int16_t READOUT_TEXT_X = 150;   // frequency, e.g. "100.60"
const int16_t READOUT_TEXT_Y = 186;
const int16_t UNIT_TEXT_X = 266;      // "MHz"
// The smaller words sit on the same baseline as the readout.
const int16_t STATUS_TEXT_Y =
    READOUT_TEXT_Y + (TEXT_SIZE_READOUT - TEXT_SIZE_LABEL) * GLYPH_HEIGHT / 2;

// readID() returns 0xD3D3 on write-only shields. MCUFRIEND_kbv's examples
// then fall back to the ILI9486 driver.
const uint16_t TFT_ID_WRITE_ONLY = 0xD3D3;
const uint16_t TFT_ID_FALLBACK = 0x9486;

// RGB565 colours.
const uint16_t COLOR_BACKGROUND = 0x0000;      // black
const uint16_t COLOR_BUTTON = 0x001F;          // blue
const uint16_t COLOR_BUTTON_PRESSED = 0x07FF;  // cyan
const uint16_t COLOR_TEXT = 0xFFFF;            // white

#endif  // UNO_INFOTAINMENT_CONFIG_H
