// Host stand-in for Adafruit_GFX.h. Keeps a record of what was drawn instead
// of pixels: the text printed from each cursor position and the colour of
// each filled rectangle. Every draw call takes simulated time. See sim.h.
#ifndef SIM_ADAFRUIT_GFX_H
#define SIM_ADAFRUIT_GFX_H

#include "Arduino.h"

class Adafruit_GFX : public Print {
 public:
  void setRotation(uint8_t rotation);
  void fillScreen(uint16_t color);
  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
  void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
  void setTextSize(uint8_t size);
  void setTextColor(uint16_t color);
  void setTextColor(uint16_t color, uint16_t background);
  void setCursor(int16_t x, int16_t y);
  size_t write(uint8_t c) override;

 private:
  uint8_t textSize_ = 1;
  int16_t cursorX_ = 0, cursorY_ = 0;
  int16_t originX_ = 0, originY_ = 0;
};

#endif  // SIM_ADAFRUIT_GFX_H
