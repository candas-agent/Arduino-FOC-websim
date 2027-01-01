// setup() and loop() of the simulator around those of the user: the motor is wired to the pins of the scenario before the sketch starts
#include <Arduino.h>
#include "sim_truth.h"
void user_setup();
void user_loop();
void setup() {
#ifdef SIM_ESP32
  const auto pin = [](const char* k) { return (int)sim_cfg(k, -1); };
  SimMotorPins p{};
  p.pwm[0] = pin("pin_a"); p.pwm[1] = pin("pin_b"); p.pwm[2] = pin("pin_c");
  for (int k = 0; k < 3; k++) { p.en[k] = pin("pin_en"); p.cs[k] = -1; }
  for (int& x : p.in) x = -1;
  p.spi_cs = -1;
  simConnectMotor(p);
#endif
  user_setup();
}
void loop() { user_loop(); }
