// Arduino.h for the virtual bench (host build of the SimpleFOC sources): time comes from the plant model,
// delay() advances the plant (blocking library code such as calibrateDeadtimeCompensation runs as on the MCU).
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <string>

class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))
#define PROGMEM
typedef uint8_t byte;
typedef uint16_t word;

struct String {
  std::string s;
  String(const char* c = "") : s(c) {}
  String(const std::string& x) : s(x) {}
  const char* c_str() const { return s.c_str(); }
};
struct StringSumHelper : String { using String::String; };

class Print {
 public:
  virtual ~Print() {}
  bool quiet = true;  // output not shown unless asked
  std::string log;    // everything printed (the virtual bench parses the library debug lines)
  virtual void out(const char* x) { log += x; if (!quiet) fputs(x, stdout); }
  size_t print(const char* x) { out(x); return strlen(x); }
  size_t print(const __FlashStringHelper* x) { return print(reinterpret_cast<const char*>(x)); }
  size_t print(const String& x) { return print(x.c_str()); }
  size_t print(char x) { char b[2] = {x, 0}; return print(b); }
  size_t print(int x) { char b[32]; snprintf(b, 32, "%d", x); return print(b); }
  size_t print(unsigned x) { char b[32]; snprintf(b, 32, "%u", x); return print(b); }
  size_t print(long x) { char b[32]; snprintf(b, 32, "%ld", x); return print(b); }
  size_t print(unsigned long x) { char b[32]; snprintf(b, 32, "%lu", x); return print(b); }
  size_t print(double x, int d = 2) { char b[64]; snprintf(b, 64, "%.*f", d, x); return print(b); }
  size_t println() { return print("\n"); }
  template <class T> size_t println(T x) { print(x); return println(); }
  size_t println(double x, int d) { print(x, d); return println(); }
  virtual size_t write(uint8_t c) { return print((char)c); }
};
class Stream : public Print {
 public:
  virtual int available() { return 0; }
  virtual int read() { return -1; }
  virtual int peek() { return -1; }
  void begin(unsigned long) {}
};
extern Stream& Serial;  // the native firmware binds it to its RTT stub (boards with a serial port)

// pin names of the boards (any distinct numbers: the simulated hardware maps them)
enum : int {
  PA0 = 0, PA1, PA2, PA3, PA4, PA5, PA6, PA7, PA8, PA9, PA10, PA11, PA12, PA13, PA14, PA15,
  PB0, PB1, PB2, PB3, PB4, PB5, PB6, PB7, PB8, PB9, PB10, PB11, PB12, PB13, PB14, PB15,
  PC0, PC1, PC2, PC3, PC4, PC5, PC6, PC7, PC8, PC9, PC10, PC11, PC12, PC13, PC14, PC15,
  PF0 = 80, PF1, PF2, PF3, PF4, PF5, PF6, PF7,
  // B-G431B-ESC1 variant names (board_esc1.h)
  A_PHASE_UH = 100, A_PHASE_UL, A_PHASE_VH, A_PHASE_VL, A_PHASE_WH, A_PHASE_WL, A_OP1_OUT, A_OP2_OUT, A_OP3_OUT
};
#define INPUT_ANALOG 4
int analogRead(int pin);
#include <ctype.h>
inline bool isDigit(int c) { return isdigit(c) != 0; }
inline bool isSpace(int c) { return isspace(c) != 0; }
inline bool isAlpha(int c) { return isalpha(c) != 0; }

unsigned long micros();
unsigned long millis();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
void pinMode(int, int);
void digitalWrite(int, int);
int digitalRead(int pin);  // hall pins read the plant (benchsim.cpp)
inline int digitalPinToInterrupt(int p) { return p; }
void attachInterrupt(int irq, void (*isr)(), int mode);  // the plant calls the handler on each hall edge
inline void noInterrupts() {}
inline void interrupts() {}
unsigned long pulseIn(int pin, int state, unsigned long timeout = 1000000);  // magnetic sensor, PWM output (simfw.cpp)
#define CHANGE 3
#define RISING 4
#define FALLING 2
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define HIGH 1
#define LOW 0

#include <algorithm>  // STL headers before the min/max macros
#include <deque>
#include <map>
#include <vector>
#include <random>
#ifndef min
#define min(a,b) ((a)<(b)?(a):(b))
#endif
#ifndef max
#define max(a,b) ((a)>(b)?(a):(b))
#endif
