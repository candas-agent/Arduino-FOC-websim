# Firmware commands

Commands typed in the page's command line (or in the native console). The firmware starts with the motor
**disabled**, velocity open loop, voltage mode, target 0; the page then sends its own start-up sequence
(plain SimpleFOC mode, safety cuts off, FOC current torque mode, target 0.3 A, enabled).

## SimpleFOC motor commands (`M`)

The standard [Commander motor commands](https://docs.simplefoc.com/commander_interface): `ME1` / `ME0` enable /
disable, `MC0..5` control loop (5: angle without the velocity cascade), `MT0..3` torque mode (3: estimated current), `M<value>` target, `MLC` `MLV` `MLU` limits, `MVP` `MVI`
`MVD` `MVR` `MVL` `MVF` velocity PID (`MA…` angle, `MQ…` current q, `MD…` current d), `MCD` motion downsample,
`MSM` sensor offset, `MR` `MID` `MIQ` `MK` motor data, `MWT0..3` modulation (sine PWM, space vector PWM,
trapezoid 120°, trapezoid 150°), `MFC<Hz>` current PI auto-tuning (`tuneCurrentController`), `M` alone prints the state. The page's controls use them.

## Bench commands

| Command | Action |
|---|---|
| `?` | in the page: list of the commands |
| `X` | safety settings and the last fault (1 timeout, 2 overcurrent, 3 heartbeat, 4 overspeed, 5 wrong direction) |
| `XC` | clear the last fault |
| `XT30` | run timeout [s]: the motor is disabled after this time enabled (0 = off) |
| `XI4` | overcurrent cut [A] on any phase (0 = off) |
| `XS15` | closed loop runaway cuts [rad/s]: overspeed above this for 100 ms, wrong direction (0 = off) |
| `XH1` / `XH0` | heartbeat: the motor is disabled if no command arrives for 2 s |
| `XR1` / `XR0` | plain SimpleFOC behaviour (the page's mode) / bench behaviour (the bench resets the voltage limit every loop and forces the current mode in closed loop) |
| `MLU4` | voltage limit of the current controllers [V] |
| `XW1.5` | velocity feed-forward [rad/s] (`motor.feed_forward_velocity`: added to the angle loop output, angle mode) |
| `XQ0.2` | q current feed-forward [A] (`motor.feed_forward_current.q`) |
| `XU0.5` | q voltage feed-forward [V] (`motor.feed_forward_voltage.q`) |
| `XF0.3` | friction feed-forward [A]: a q current with the sign of the velocity target (velocity mode, linear below 0.5 rad/s) |
| `S` / `SA` | hall builds: sensor state / align the halls again (the motor moves) |
| `ST5` / `ST0` | hall builds: `HallSensor` alone (60° steps) / with the `SmoothingSensor` |
| `D` | open loop settings; `DB<V>` open loop voltage, `DE1` equal amplitude, `DO1` / `DO0` observer on / off, `DC<A>` dead-time loss measurement |
| `XO` | re-centre the current sense offsets (motor enabled at 0 V in open loop) |
| `XG0` / `XG7` | hall builds: inject an invalid hall state (000 / 111) for one loop |
| `R838` | record 800 samples every 838 µs, then disable the motor and print them as CSV; `RD` prints them again |
| `P` | ping (keeps the heartbeat alive) |

## Native console only

| Line | Action |
|---|---|
| `@<s>` | run the firmware for this simulated time |
| `?` | instead of the list: firmware values, the true motor state, bus voltage and supply current |
| `set <key>=<value>` | change a model parameter while running (`tl` load torque, `J`, `vbus`, `mag_offset`, …); magnetic sensor faults: `i2c_lost=<n>`, `pwm_lost=<n>` (next n readings / pulses lost), `i2c_stuck=1` / `0` (bus held low) |
| `trace <file> <ms>` / `trace off` | CSV of the firmware values and the true currents, speed and angle |
| `# …`, `quit` | comment, stop |

Model parameters can also be given as `key=value` arguments (`./simfw_magnetic mag_ecc=0.05`, `./simfw_magnetic mag_if=1 i2c_hz=400000`: `mag_if` 0 SPI, 1 I2C, 2 analog, 3 PWM); the list and the
defaults are in `cfg` at the top of `sim/simfw.cpp`.
