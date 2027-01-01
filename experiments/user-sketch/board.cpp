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
  const char* const cs[3] = {"pin_cs_a", "pin_cs_b", "pin_cs_c"};
  const char* const in[7] = {"pin_hall_a", "pin_hall_b", "pin_hall_c", "pin_enc_a", "pin_enc_b", "pin_enc_i", "pin_mag_pwm"};
  for (int k = 0; k < 3; k++) { p.en[k] = pin("pin_en"); p.cs[k] = pin(cs[k]); }
  for (int k = 0; k < 7; k++) p.in[k] = pin(in[k]);
  p.spi_cs = pin("pin_spi_cs");
  p.i2c = sim_cfg("i2c_chip", 0) != 0;
  p.analog = pin("pin_mag_analog");
  simConnectMotor(p);
#endif
  user_setup();
}
void loop() { user_loop(); }
