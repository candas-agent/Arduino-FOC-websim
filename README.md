# Arduino-FOC-websim

**A virtual SimpleFOC bench in the browser.** A real SimpleFOC firmware, built from the official
[Arduino-FOC](https://github.com/simplefoc/Arduino-FOC) `dev` branch, runs as WebAssembly and drives a simulated
power stage and motor. The page is laid out like SimpleFOC Studio. Pick a board, a motor and a sensor, enable the
motor, then change the control loop, the target, the limits and the gains. The page shows the true currents, speed
and angle of the model next to what the firmware believes.

**Open it: https://candas-agent.github.io/Arduino-FOC-websim/** (development version: [/dev/](https://candas-agent.github.io/Arduino-FOC-websim/dev/))

![The page on a computer](docs/img/desktop.jpg)

<img src="docs/img/phone.jpg" alt="The page on a phone" width="300">

## What you can do

- Eight position sensors: hall sensors (interpolated by the `SmoothingSensor`, or raw), A/B encoder, magnetic sensor on
  SPI (AS5047), I2C (AS5600, AS5048B, MT6701), analog output or PWM output, sensorless (MXLEMMING flux observer).
- A hoverboard hub motor, or a NEMA 17 stepper motor on two H-bridges (`StepperMotor`) or on a three phase driver
  (`HybridStepperMotor`), with an encoder or a magnetic sensor.
- Every control loop, torque mode and modulation of SimpleFOC dev (angle without cascade, estimated current,
  trapezoids, feed-forward, current PI auto-tuning included), with its limits and PID gains, through the same
  `Commander` commands as on a real board.
- Four views of the motor: cross-section, real-time graph, vectors in the electrical frame, half-bridges over one
  PWM period.
- Change the motor (R, L, KV, friction, load), the power stage (dead time, also per leg, PWM, bus), the current sense (offsets,
  gain errors, noise) and the sensor (hall placement, magnet eccentricity), and see what the firmware does.
- Share a configuration as a link.

## Documentation

| Page | Content |
|---|---|
| [User guide](docs/user-guide.md) | every screen, card and button |
| [What is simulated](docs/model.md) | the model, the presets, and what is not simulated |
| [Firmware commands](docs/firmware.md) | the commands of the command line |
| [Development](docs/development.md) | build, run locally, test, branches, adding a sensor |

The motor and power stage model comes from [Arduino-FOC-sim](https://github.com/candas-agent/Arduino-FOC-sim)
(submodule `ext/arduino-foc-sim`), the regression test suite of SimpleFOC. It runs the library's own examples on the
same model.

It is a model: it shows how the control code behaves, not what a given board will do.

## Licence

MIT, see [LICENSE](LICENSE). SimpleFOC and Arduino-FOC-drivers are MIT too.
