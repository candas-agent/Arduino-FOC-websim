# Arduino-FOC-websim

**A virtual SimpleFOC bench in the browser.** A real SimpleFOC firmware (the official
[Arduino-FOC](https://github.com/simplefoc/Arduino-FOC) `dev` branch and two classes of
[Arduino-FOC-drivers](https://github.com/simplefoc/Arduino-FOC-drivers)) is compiled to WebAssembly and drives a
simulated power stage and motor. The page is laid out like SimpleFOC Studio: pick a sensor, a board and a motor,
enable the motor, change the control loop, the target, the limits and the PID gains, and watch the true currents,
speed and angle of the model next to what the firmware believes.

The motor and power stage model comes from [Arduino-FOC-sim](https://github.com/candas-agent/Arduino-FOC-sim)
(submodule `ext/arduino-foc-sim`), the regression test suite of SimpleFOC: the same model runs the library's own
examples there.

## Branches and pages

| Branch | Page | Arduino-FOC-sim (submodule) |
|---|---|---|
| `main` | https://candas-agent.github.io/Arduino-FOC-websim/ | pinned on a release tag |
| `dev` | https://candas-agent.github.io/Arduino-FOC-websim/dev/ | its `dev` branch, latest commit at each build |

One workflow builds both branches into the same GitHub Pages site whenever either of them is pushed.

## Sensors

One firmware build per position sensor:

| Sensor | SimpleFOC class | Start-up |
|---|---|---|
| Hall (smoothing) | `HallSensor` + `SmoothingSensor` (drivers) | known alignment, no motion |
| Hall (raw) | `HallSensor` alone (60° steps), same build | known alignment, no motion |
| Encoder | `Encoder`, A/B quadrature, no index | `initFOC()` aligns it, the motor moves |
| Magnetic | `MagneticSensorSPI` (AS5047, 14 bits, SPI) | `initFOC()` aligns it, the motor moves |
| Sensorless | `MXLEMMINGObserverSensor` (drivers) | the observer is the sensor from standstill |

The simulated AS5047 answers the real SPI frames (read command, angle in the next frame, parity); its zero on the
rotor and the eccentricity of the magnet are settings of the Sensor tab.

## What is simulated

- **Power stage**: 6PWM half-bridges with dead time, switching delay and node capacitance; bus capacitor fed by a
  lab supply or a battery.
- **Current sense**: low side (shunts or the R_ds_on of the low side MOSFETs), 2 or 3 phases, sampling window,
  noise, offsets and gain errors after the start-up calibration.
- **Motor**: three-phase PMSM in the d/q frame (R, Ld, Lq, KV, pole pairs, saturation, back-EMF harmonics), wheel
  inertia, dry and viscous friction, cogging, load torque.
- **Sensors**: hall edges from the true angle (placement errors, hysteresis, jitter), quadrature encoder counts,
  AS5047 angle register.
- **MCU**: each `loop()` takes the loop time of the board; `micros()` and `delay()` follow the model's time.

Only the lowest layer of SimpleFOC is replaced (`_configure6PWM`, `_writeDutyCycle6PWM`, the low side ADC
functions, pins, interrupts, SPI, time: `sim/simfw.cpp`). Everything above, from `BLDCMotor` to `Commander`,
is the library unchanged. It is a model: it shows how the control code behaves, not what a given board will do.

## Layout

| Path | Content |
|---|---|
| `firmware/` | the bench firmware: SimpleFOC setup, commands, safety cuts (run timeout, overcurrent, overspeed), recorder; `board_sim.h` is the simulated board |
| `sim/` | `simfw.cpp`: the simulated MCU (hardware API, pins, SPI, Serial, time) and the functions the page calls; `stub/`: Arduino and SPI headers for the PC |
| `ext/arduino-foc-sim/` | submodule: the motor and power stage model (`sim/model/plant.cpp`) |
| `web/index.html` | the page (one file, no framework) |
| `test/` | `page_test.js` (page in headless Chromium), `smoke.txt` (native smoke test) |
| `.github/workflows/pages.yml` | builds and tests every push; publishes `main` and `dev` on GitHub Pages |

## Build and run

```sh
git clone --recursive https://github.com/candas-agent/Arduino-FOC-websim
git clone https://github.com/simplefoc/Arduino-FOC        # any version, dev by default
git clone https://github.com/simplefoc/Arduino-FOC-drivers

# native, in a terminal
./build.sh ../Arduino-FOC ../Arduino-FOC-drivers magnetic
printf 'MT2\nMC1\nM5\nME1\n@3\n?\nME0\n' | ./simfw_magnetic

# browser (Emscripten: source <emsdk>/emsdk_env.sh)
for s in hall encoder magnetic sensorless; do ./build.sh ../Arduino-FOC ../Arduino-FOC-drivers $s web; done
cd web && python3 -m http.server     # then open http://localhost:8000
```

The workflow pins the library commits it publishes (`FOC_REF`, `DRV_REF` in `pages.yml`); any other checkout
builds the same way, e.g. to try a pull request in the page.

Native console: a line is a firmware command, `@<s>` runs the firmware for that simulated time, `?` prints the
firmware's view and the true motor state, `set <key>=<value>` changes a model parameter while running,
`trace <file> <ms>` writes a CSV. Model parameters are also given as `key=value` arguments (see `cfg` in
`sim/simfw.cpp`).

## Firmware commands

The SimpleFOC `Commander` motor commands (`M`: `ME1`, `MC1`, `MT2`, `M5`, `MLC1.5`, `MVP0.2`, ...) plus:

| Command | Action |
|---|---|
| `X` / `XC` | safety settings and last fault / clear the fault |
| `XT30`, `XI4`, `XS15`, `XH1` | run timeout [s], overcurrent cut [A], overspeed cut [rad/s], heartbeat (0 = off) |
| `XR1` / `XR0` | plain SimpleFOC behaviour (the page's default) / bench behaviour (current mode forced in closed loop) |
| `MLU4` | voltage limit of the current controllers [V] |
| `SA` | align the sensor again (the motor moves) |
| `ST5` | hall builds: `HallSensor` alone instead of the `SmoothingSensor` |
| `XO` | re-centre the current sense offsets |
| `R838` | record 800 samples every 838 µs, then dump them as CSV |

## Licence

MIT, see [LICENSE](LICENSE). SimpleFOC and Arduino-FOC-drivers are MIT too.
