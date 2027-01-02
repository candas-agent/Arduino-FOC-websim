// Arduino SPI library for the simulation: 16 bit transfers go to the simulated magnetic angle sensor
// (sim/simfw.cpp, AS5047 / AS5147 protocol, same model as Arduino-FOC-sim sim/hal.cpp); 8 bit transfers return 0.
#pragma once
#include <Arduino.h>
uint16_t sim_spi_transfer16(uint16_t x, int bus = 0);  // sim/simfw.cpp
#ifndef MSBFIRST
#define MSBFIRST 1
#endif
#define SPI_MODE0 0
#define SPI_MODE1 1
#define SPI_MODE2 2
#define SPI_MODE3 3
struct SPISettings { SPISettings(uint32_t = 0, int = 0, int = 0) {} };
class SPIClass {
 public:
  void begin() {}
  void end() {}
  void beginTransaction(SPISettings) {}
  void endTransaction() {}
  uint8_t transfer(uint8_t) { return 0; }
  uint16_t transfer16(uint16_t x) { return sim_spi_transfer16(x); }
};
extern SPIClass SPI;
