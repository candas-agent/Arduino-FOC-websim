// I2C of the page: sim/arduino/Wire.h with what sketches for an ESP32 write (pins in begin(), several buses). One sensor, on the
// pins pin_sda and pin_scl of the scenario when they are given: a bus begun on other pins finds nothing.
#pragma once
#include <Arduino.h>
void sim_i2c_clock(uint32_t hz);
void sim_i2c_begin(uint8_t address);
void sim_i2c_write(uint8_t x);
uint8_t sim_i2c_end(bool stop);
uint8_t sim_i2c_request(uint8_t address, uint8_t n, bool stop);
int sim_i2c_available();
int sim_i2c_read();
double sim_cfg(const char* key, double def);
class TwoWire : public Stream {
  int sda = SDA, scl = SCL; bool begun = false;
  bool wired() { const int a = (int)sim_cfg("pin_sda", -1000), c = (int)sim_cfg("pin_scl", -1000); return begun && (a < 0 || (a == sda && c == scl)); }
 public:
  TwoWire(int = 0) {}
  using Print::write;
  bool begin() { begun = true; return true; }
  bool begin(int d, int c, uint32_t hz = 0) { setPins(d, c); if (hz) setClock(hz); return begin(); }
  bool setPins(int d, int c) { if (d >= 0) sda = d; if (c >= 0) scl = c; return true; }
  void setSDA(int p) { sda = p; }
  void setSCL(int p) { scl = p; }
  void end() {}
  bool setClock(uint32_t hz) { sim_i2c_clock(hz); return true; }
  void beginTransmission(uint8_t address) { sim_i2c_begin(wired() ? address : 0); }
  size_t write(uint8_t x) override { sim_i2c_write(x); return 1; }
  uint8_t endTransmission(bool stop = true) { return sim_i2c_end(stop); }
  uint8_t requestFrom(uint8_t address, uint8_t n, bool stop = true) { return sim_i2c_request(wired() ? address : 0, n, stop); }
  int available() override { return sim_i2c_available(); }
  int read() override { return sim_i2c_read(); }
};
extern TwoWire Wire;
static TwoWire Wire1(1);
