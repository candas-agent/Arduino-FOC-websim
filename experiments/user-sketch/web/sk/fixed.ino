#include <SimpleFOC.h>
// open loop as in the examples written before SimpleFOC 2.4.0, pins of one motor of an MKS DualFOC
BLDCMotor motor = BLDCMotor(7);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, 22);
void setup() {
  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);
  driver.voltage_power_supply = 12;
  driver.init();
  motor.linkDriver(&driver);
  motor.voltage_limit = 3;
  motor.controller = MotionControlType::velocity_openloop;
  motor.init();
  Serial.println("Motor ready!");
}
void loop() {
  motor.loopFOC();
  motor.move(5);
}
