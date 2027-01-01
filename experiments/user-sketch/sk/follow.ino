#include <SimpleFOC.h>

// capteur AS5600 sur le bus I2C
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
BLDCMotor motor = BLDCMotor(7);
BLDCDriver3PWM driver = BLDCDriver3PWM(32, 33, 25, 22);

void setup() {
  Serial.begin(115200);
  motor.useMonitoring(Serial);

  Wire.begin(19, 18, 400000);
  sensor.init();
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 12;
  driver.init();
  motor.linkDriver(&driver);

  motor.controller = MotionControlType::angle;
  motor.voltage_limit = 6;
  motor.PID_velocity.P = 0.05;
  motor.PID_velocity.I = 1;
  motor.LPF_velocity.Tf = 0.01;
  motor.P_angle.P = 15;
  motor.velocity_limit = 20;

  motor.init();
  motor.initFOC();
}

void loop() {
  motor.loopFOC();
  // un demi-tour, puis retour, chaque seconde
  motor.move((millis() / 1000) % 2 ? 3.14 : 0);
}
