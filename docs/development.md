# Development

## Layout

| Path | Content |
|---|---|
| `firmware/` | the bench firmware: SimpleFOC set-up, commands, safety cuts, recorder; `board_sim.h` is the simulated board, one position sensor per build; `SIM_STEPPER` builds (`stepper_encoder`, `stepper_magnetic`) use `StepperMotor`, `StepperDriver4PWM` and `InlineCurrentSense`; with `SIM_HYBRID` too (`hybrid_encoder`, `hybrid_magnetic`), `HybridStepperMotor` and `BLDCDriver3PWM`. The magnetic builds hold the four interfaces, `mag_if` chooses one at the start-up |
| `sim/simfw.cpp` | the simulated MCU (hardware API, pins, SPI, `Serial`, time), the native console and the functions the page calls (`sim_init`, `sim_cmd`, `sim_run`, …) |
| `sim/stub/` | Arduino and SPI headers for the PC |
| `ext/arduino-foc-sim/` | submodule: the motor and power stage model (`sim/model/`) and the magnetic sensors (`sim/magnetic.h`, `sim/arduino/Wire.h`) |
| `web/index.html` | the page (one file, no framework); the builds add `web/simfw_<sensor>.js` |
| `test/page_test.js` | the page in headless Chromium: about 100 pass / fail checks (sensors, boards, views, pop-ups, phone layout) |
| `test/smoke.txt` | native smoke test: calibration, open loop, closed loop, the three safety cuts |
| `.github/workflows/pages.yml` | builds and tests every push and pull request; publishes `main` and `dev` |

## Build

```sh
git clone --recursive https://github.com/candas-agent/Arduino-FOC-websim
git clone https://github.com/simplefoc/Arduino-FOC
git clone https://github.com/simplefoc/Arduino-FOC-drivers
cd Arduino-FOC-websim

# native, in a terminal (g++)
./build.sh ../Arduino-FOC ../Arduino-FOC-drivers magnetic
printf 'MT2\nMC1\nM5\nME1\n@3\n?\nME0\n' | ./simfw_magnetic
./simfw_hall script=test/smoke.txt

# browser (Emscripten: source <emsdk>/emsdk_env.sh)
for s in $(./build.sh list); do ./build.sh ../Arduino-FOC ../Arduino-FOC-drivers $s web; done
cd web && python3 -m http.server     # then open http://localhost:8000

# page test (needs the playwright package and its Chromium)
node test/page_test.js web
```

Any checkout of the library builds the same way, for example a pull request, to see its behaviour in the page.
The published page uses the commits pinned in `pages.yml` (`FOC_REF`, `DRV_REF`).

## Branches and publication

| Branch | Published at | Arduino-FOC-sim |
|---|---|---|
| `main` | the root of the site | the submodule commit, pinned on a release tag |
| `dev` | `/dev/` | its `dev` branch, fetched at each build |

A push to either branch runs the tests; then the run on `main` rebuilds both branches and publishes them together on GitHub Pages (a push to `dev` starts that run, since Pages deploys from `main` only)
(repository Settings > Pages > Source: GitHub Actions). Pull requests are built and tested, not published.

## Adding a sensor

1. `firmware/board_sim.h`: a `SIM_SENSOR_<NAME>` block that defines the sensor's pins.
2. `firmware/bench.cpp`: the sensor object, its `init()` and `motor.linkSensor()` in `bench_setup()`, and the
   sensor in the conditions that set `sensor_aligned` and `dbg.sensor_angle`.
3. `sim/simfw.cpp`: what the sensor reads from the model (pins, interrupts, SPI frames) and its parameters in `cfg`.
4. `build.sh`: the new sensor name, also in its `list` (the workflow builds that list).
5. `web/index.html`: an entry in `SENSORS`, its parameters in the `sensor` list of `MT` (with a flag that shows them
   for that sensor only) and its description in `mtn.sensor`.
6. `test/page_test.js`: the sensor in the first loop (starts, reaches 5 rad/s).
