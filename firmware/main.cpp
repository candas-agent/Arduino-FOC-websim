/**
 * Bench firmware of the virtual bench: SimpleFOC on a simulated board (board_sim.h).
 * Starts with the motor DISABLED, velocity open loop, voltage mode, target 0.
 * Commands on the serial port: see README.md.
 */
#include "bench.h"

void setup() {
  bench_setup();
  bench_io.println(F("Ready, motor DISABLED (ME1 to enable). Velocity open loop, target 0. 'D' prints the dead-time settings."));
}

void loop() {
  bench_loop();
}
