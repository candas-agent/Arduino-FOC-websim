# Trial: a user's sketch compiled in the page

Clang and its linker run in the browser as WebAssembly ([@yowasp/clang](https://www.npmjs.com/package/@yowasp/clang)). The library, the simulator of
[Arduino-FOC-sim](https://github.com/candas-agent/Arduino-FOC-sim) and its simulated ESP32 are compiled beforehand by the same Clang; the page compiles the sketch only,
links it and plays it. Nothing is sent to a server. Not part of the published page.

    npm i
    node build.mjs <Arduino-FOC> <Arduino-FOC-sim> out/v-esp32 [<ESP-IDF copy made by suite/esp32core.py>]
    node try.mjs out/v-esp32            # the sketches of web/sk in Node
    sh page.sh out/v-esp32 <folder>     # the page as static files

## Measured (1 January 2027, SimpleFOC 2.4.0, headless Chromium, cloud machine, 3 s simulated after setup())

| | full speed | processor slowed 4 times | 6 times |
| --- | --- | --- | --- |
| compiler prepared, first time | 0.5 s | 2.1 s | 2.3 s |
| first sketch: compile + link | 1.2 s | 5.1 s | 6.7 s |
| next ones: compile + link | 0.6 s | 2.0 s | 3.1 s |
| simulation | 0.8 s | 3.7 s | 5.3 s |

- Download: 33 MB compressed for the generic board, 34 MB for the ESP32 (compiler 22.5, precompiled headers 7.8, C and C++ files 2.8, library and simulator 0.2 to 1). Once, then from the browser cache.
- Memory of the browser tab: 320 to 475 MB.
- Without the precompiled headers: 8 MB less, but 1.6 s per sketch (8 to 13 s when slowed 4 times).
- The trace of a sketch is identical, character for character, to that of the same program compiled by g++ for the PC (generic board, one sketch compared).
- The slowed processor is the setting of Chromium, not a real phone.

## The sketches

`old.ino` is an open loop sketch as written before SimpleFOC 2.4.0: `loop()` only calls `motor.move()`. With 2.3.5 the motor turns; with 2.4.0 no PWM comes out, `init()` succeeds
and nothing is printed, because `loopFOC()` now writes the voltage in open loop too.

`input_only_pins.ino` is found by the simulated ESP32 only (pins 34 and 35 have no output); the generic board accepts any pin.

## Limits

- One `.ino` file, with the SimpleFOC library only: other libraries must be added to the archive.
- The Arduino IDE writes the prototypes of functions used before their definition; the trial does not.
- The user gives the wiring of the board and the motor. Power supply, wires and dead parts are not seen.
- The Arduino functions of the ESP32 are imitated, its processor is not emulated. No Wi-Fi, no second core.
