# What is simulated

The page runs a real SimpleFOC firmware against a model of the board and the motor. The model is the one of
[Arduino-FOC-sim](https://github.com/candas-agent/Arduino-FOC-sim) (`ext/arduino-foc-sim/sim/model/plant.cpp`).

## What runs

- **SimpleFOC**: the official `dev` branch of [Arduino-FOC](https://github.com/simplefoc/Arduino-FOC) (`BLDCMotor`,
  `BLDCDriver6PWM`, `LowsideCurrentSense`, `HallSensor`, `Encoder`, `MagneticSensorSPI`, `MagneticSensorI2C`, `MagneticSensorAnalog`, `MagneticSensorPWM`,
  `Commander`; stepper motors: `StepperMotor` or `HybridStepperMotor`) and two classes
  of [Arduino-FOC-drivers](https://github.com/simplefoc/Arduino-FOC-drivers) (`SmoothingSensor`,
  `MXLEMMINGObserverSensor`), compiled unmodified, with their defects. The commits are pinned in
  `.github/workflows/pages.yml`.
- **The bench firmware** (`firmware/`): the SimpleFOC set-up, the commands of [firmware.md](firmware.md) and the
  safety cuts. It runs in its plain SimpleFOC mode (`XR1`).
- Only the lowest layer is replaced (`sim/simfw.cpp`): `_configure6PWM` / `_writeDutyCycle6PWM`, the low side ADC
  functions, pins and interrupts, SPI, I2C, `analogRead()`, `pulseIn()`, `Serial`, `micros()` and `delay()`.

## The model

- **Motor**: three-phase PMSM in the d/q frame: R, Ld, Lq, KV, pole pairs, optional magnetic saturation, eddy currents (inductance that falls with frequency) and 5th /
  7th back-EMF harmonics; wheel inertia, dry and viscous friction, optional cogging and load torque. The firmware
  starts with the motor's true data; changing R, Ld, Lq or KV afterwards simulates wrong motor data.
- **Stepper motor** (NEMA 17 preset, `ext/arduino-foc-sim/sim/model/stepper.cpp`): two coils 90° apart (R, L each),
  torque constant (= back-EMF constant), detent torque, inertia and friction, on two ideal H-bridges (the duty x bus
  averaged over the period: no switching, no dead time), inline current sense on both coils with the sense noise only.
  The firmware is given R, L and the KV that matches the torque constant.
- **Hybrid stepper** (NEMA 17 on a three phase driver): the same motor model, coil A between phases A and C, coil B
  between phases B and C, `HybridStepperMotor` on `BLDCDriver3PWM`. Ideal half-bridges; inline current sense on phases
  A and B, or A, B and C (phase C carries both coil currents back).
- **Power stage**: centre-aligned PWM switched edge by edge in each period, dead time plus switching delay (and per leg differences), node
  capacitance, body diodes, R_ds_on.
- **Bus**: capacitor fed by a lab supply (absorbs nothing: braking raises the bus) or a battery; the firmware reads
  the bus voltage at start-up only.
- **Current sense**: low side, sampled at the start of each period; sense resistance and amplifier gain, 2 or 3
  phases, 12-bit ADC, noise, settling of the reading in the low side window, offset and gain errors appearing after
  the start-up calibration.
- **Sensors**: hall edges from the true angle (placement errors, duty errors, hysteresis, jitter); quadrature
  encoder counts (no index); one magnet (zero, eccentricity, direction) read by an AS5047 answering real
  SPI frames (14 bits, parity), by an AS5600, AS5048B or MT6701 on I2C (registers, duration of every byte), by an
  analog output (`analogRead()` on 10 or 12 bits) or by the PWM output of an AS5600 (115 to 920 Hz, interrupts at the
  true edges or `pulseIn()`). Same code as Arduino-FOC-sim (`sim/magnetic.h`). I2C or PWM readings can be lost.
- **Microcontroller**: only the duration of one firmware loop (with a small jitter), plus the time of the I2C, analog or
  `pulseIn()` readings; the motor keeps moving while
  the firmware computes. Blocking code (`delay()`, the sensor alignment) advances the model as on a board.
- **Sound**: synthesised from the simulated currents (torque ripple, radial force, PWM whine), not recorded.

## Presets

| Preset | Values |
|---|---|
| B-G431B-ESC1 | 12 V, 25 kHz, 3 shunts with op-amps. Dead time measured on a board; loop time, noise and capacitances estimated. Default board. |
| STM32F103 | 26 V, 16 kHz, current read across the low side MOSFETs on 2 phases. Loop time, noise, current sense gain and offsets, dead time measured on one board. |
| Hoverboard wheel | 15 pole pair hub motor, fitted on bench measurements. Default motor. |
| Stepper NEMA 17 (with a load) | 50 pole pairs, 1.4 Ω, 3 mH, datasheet values (17HS19-2004S1) and an estimated load, as `nema17_load` of Arduino-FOC-sim; velocity PI P 0.05, I 1. |
| Hybrid stepper NEMA 17 (3-phase driver) | the same motor and load, wired to a three phase driver. |
| Hoverboard wheel (F103 bench, Dec. 2026) | the same type of motor measured without the board (LCR meter, back-EMF on a calibrated scope, coast-downs). |

Each preset's description in the page (Configuration tabs) says which values are measured and which are estimates.

## What is not simulated

- Any specific microcontroller or driver chip: no timer or ADC registers, interrupt latency, clock, RAM or flash
  limits. A bug in a hardware driver of SimpleFOC does not show here.
- Temperature (resistance drift), iron losses, back-EMF harmonics other than the 5th and 7th, mechanical resonances,
  switching noise and EMI.
- Your own sketch: only the bench firmware runs, with its commands. To run the library's own examples on the same
  model, see [Arduino-FOC-sim](https://github.com/candas-agent/Arduino-FOC-sim).

It is a model: it shows how the control code behaves, not what a given board will do.
