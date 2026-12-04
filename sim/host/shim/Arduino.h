// Host stand-in for Arduino.h. See sim.h.
#ifndef SIM_ARDUINO_H
#define SIM_ARDUINO_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 1
#define LED_BUILTIN 13

#ifdef SIM_BOARD_UNO
enum { A0 = 14, A1, A2, A3, A4, A5 };
#else
enum { A0 = 54, A1, A2, A3, A4, A5, A6, A7 };
#endif

class __FlashStringHelper;
#define F(text) (reinterpret_cast<const __FlashStringHelper*>(text))
#define PROGMEM

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t level);
int digitalRead(uint8_t pin);
int analogRead(uint8_t pin);
void analogWrite(uint8_t pin, int duty);
unsigned long micros();
unsigned long millis();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
void noInterrupts();
void interrupts();
inline uint8_t digitalPinToInterrupt(uint8_t pin) { return pin; }
void attachInterrupt(uint8_t interrupt, void (*handler)(), int mode);

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  size_t print(const char* text);
  size_t print(const __FlashStringHelper* text);
  size_t print(char c);
  size_t print(int value);
  size_t print(unsigned int value);
  size_t print(long value);
  size_t print(unsigned long value);
  size_t print(unsigned char value);
  size_t println();
  template <typename T>
  size_t println(T value) {
    const size_t n = print(value);
    return n + println();
  }
};

class HardwareSerial : public Print {
 public:
  void begin(unsigned long baud);
  int available();
  int read();
  void flush();
  size_t write(uint8_t c) override;
};
extern HardwareSerial Serial;

void setup();
void loop();

#endif  // SIM_ARDUINO_H
