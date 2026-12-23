# User guide

Every screen, card and button of the page. The page works on a computer and on a phone; the phone layout is
described at the end. Every control sends a SimpleFOC `Commander` command to the firmware, as on a real board, and
every value shown is read back from it: the command line accepts the same commands.

![Desktop](img/desktop.jpg)

## Header

| Item | What it does |
|---|---|
| **i** | What the tool simulates and what it does not (same content as [model.md](model.md)). |
| `loop 16.4 kHz · real time` | Firmware loop rate (one `loopFOC()` + `move()`), and whether the simulation keeps up with real time (otherwise the ratio is shown). `replay (firmware busy)`: the firmware is inside a blocking call (alignment, `delay()`), shown as it runs. |
| **Restart** | Starts the firmware again from `setup()` with the current settings (the motor is disabled after the start-up). Also turns the supply back on when it is off. |
| **Re-arm** | Shown when a safety cut disabled the motor (banner with the reason): clears the fault and enables again. |

## Top row

![Top row](img/top.jpg)

### Supply card (lab supply)

The bench power source. Large figures: the source voltage setting and the current it delivers.

| Item | What it does |
|---|---|
| **CV / CC** | Constant voltage, or constant current when the current limit is reached (the bus sags). |
| **− / +** beside the voltage | Source voltage in 1 V steps. The firmware reads the bus voltage at start-up only: a change while running is a supply error for it. |
| **− / +** beside the current | Current limit of the source (0 = none). |
| **ON / OFF** | OFF: the board is off and the simulation stops. ON: the board starts again from `setup()`, as a real board would. |
| **⚙** (phone) | Opens the Supply tab. |

### Control card

| Item | What it does |
|---|---|
| **Board** | Preset of the power stage parameters: B-G431B-ESC1 (12 V, 3 shunts) or STM32F103 (26 V, current read across the low side MOSFETs). Restarts the firmware. The Configuration tabs show each value and say which ones were measured. |
| **Motor** | Preset of the motor and wheel: hoverboard hub wheel (two measured sets), or a NEMA 17 stepper with a load, on two H-bridges (`StepperMotor`, `StepperDriver4PWM`) or on a three phase driver (hybrid: `HybridStepperMotor`, `BLDCDriver3PWM`, coils between phases A-C and B-C). The steppers have their own firmware builds, with `InlineCurrentSense` and ideal bridges: encoder or magnetic sensor only (the other sensors are greyed out; a hall link opens the encoder), no half-bridge view, and the Configuration tabs only show what that model has (coil R and L, torque constant, detent torque…). |
| **Sensor** | Firmware build: Hall (smoothing), Hall (raw), Encoder, SPI magnetic (AS5047), I2C magnetic (AS5600, AS5048B, MT6701), Analog magnetic, PWM magnetic (AS5600), Sensorless (steppers: Encoder and the four magnetic ones). Loads that build and restarts; the control loop, torque mode, target and enable are kept. |
| **Control loop** | `motor.controller` (`MC`): Torque, Velocity, Angle, Velocity open loop, Angle open loop, Angle (no cascade). Closed loop modes are greyed out without a sensor. Angle (no cascade): the angle P outputs the torque target directly; choosing it with the angle D at 0 first sets P and D for this motor (15 rad/s, damping 0.7, from the model's inertia and KV, shown in the command line), and leaving it puts the gains back. |
| **Torque** | `motor.torque_controller` (`MT`): Voltage, DC current, FOC current, Estimated current (q voltage = R × target + back-EMF from the firmware R and KV, no current loop). |
| **Modulation** | `motor.foc_modulation` (`MWT`): Sine PWM, Space vector PWM, Trapezoid 120°, Trapezoid 150° (on a phone: in the Device tab). The trapezoids leave one leg floating: on the boards that read the current across the MOSFETs, that leg reads a wrong current, so the current torque modes fail there (voltage torque or the ESC1 shunts work). After a trapezoid, sine and space vector PWM do not switch the floating leg on again (library defect): the motor can stay without torque until it is disabled and enabled. The library has no trapezoid for the hybrid stepper: greyed out. |

### Target card

| Item | What it does |
|---|---|
| Target box | `motor.target` (`M<value>`): A or V in torque mode, rad/s in velocity, rad in angle. Type a value and press Enter. |
| **◀◀ ◀ ■ ▶ ▶▶** | Target − 2 steps, − 1 step, stop (0, or the present angle in angle modes), + 1 step, + 2 steps. |
| **Step** | Step of those buttons. |
| **Limits** | Pop-up: current limit (`MLC`), velocity limit (`MLV`), voltage limit (`MLU`), overspeed and overcurrent cuts (`XS`, `XI`). The limits that apply to the present mode are marked. |
| **Tuning** | Pop-up: P, I, D, output ramp and low pass filter of the loops the present mode runs (velocity, angle, current q, current d), and the motion downsample in velocity mode. |
| **Enable / Disable** (phone) | `ME1` / `ME0`. |

## Motor (simulated): four views

Buttons on the right of the card, in every view:

| Item | What it does |
|---|---|
| **Load** | Pop-up: load torque on the wheel (a brake, N·m), **No load**. |
| **Sound on / off** + slider | Sound synthesised from the simulated currents (torque ripple, radial force, PWM whine), and its volume. |
| **⋯** (phone) | Graph controls. |

### Cross-section

![Cross-section](img/view_mech.jpg)

The hub motor at its true mechanical angle: stator teeth coloured by the current in coils A, B and C (brighter =
more current), magnets N and S, the 3 hall sensors in the air gap (lit = high level read by the firmware; hall
builds only), the wheel mark, the number of turns and the speed in rpm.

**Polar** turns the view into a polar plot over one wheel turn (cursor = wheel mark), averaged over the last turns:
rings of the true speed and of the firmware's iq and id. Dashed circle = mean, outward = above it; `±` is the largest
deviation of each ring. Red dots: stalls. **Reset** clears the averages.

### Real-time monitor

The graph of the signals ticked on the right, with their present value. Wide pale curves are the **true** values of
the model, thin curves what the **firmware** computes:

| Signal | Meaning |
|---|---|
| Target | `motor.target` |
| Vq, Vd | voltages applied in the d/q frame |
| Cq, Cd | currents measured by the firmware (d/q) |
| Vel, Angle | shaft velocity and angle seen by the firmware |
| Ia | phase A current measured by the firmware |
| true Cq, true Vel, true Ia | the same quantities in the model |
| Vbus − supply | bus voltage above the supply setting (rises when braking on a lab supply) |
| I supply | current delivered by the supply |
| Halls | hall code read by the firmware, drawn as three logic lanes (hall builds) |

| Button | What it does |
|---|---|
| **Stop / Start** | Stops the simulation (the motor stops in time) / starts it again. |
| **Pause / Resume** | Freezes the graph while the simulation runs on. |
| **View all** | Shows the whole recorded history instead of the window. |
| **Window 1 s, 4 s, 10 s, 30 s** | Width of the graph. |
| **Sim speed ×1, ×0.25, ×0.05** | Slow motion: simulated time runs slower than real time. |

### Vectors

![Vectors](img/view_vec.jpg)

The electrical frame (one turn = 1 / pole pairs of a wheel turn): rotor (N, S), the axes of coils A, B and C, the
current vector (true value), the voltage vector and the angle the firmware believes (red mark). Under the drawing:
firmware angle − true angle, i.e. the angle error of the sensor or the observer. **Polar** shows the same rings as
in the cross-section over one electrical turn (cursor = rotor d axis).

### Half-bridges

![Half-bridges](img/view_hb.jpg)

One PWM period of the model, the latest, renewed twice a second like a triggered oscilloscope.

- Right: for each phase, when the high side (blue) and the low side (green) are on, the dead time (pink) and the
  node voltage (black), with the duty cycle. **ADC**: the instant at which the current is sampled. Under it: the
  period and the effective dead time (set value + switching delay).
- Left: the three half-bridges at the instant of the cursor (which sweeps the period slowly), with the path of the
  current (moving dashes, width = current), the phase currents and the bus current, and the state of the bridge
  (active vector, zero vector, dead time).
- **Freeze / Live**: keeps one period while the simulation runs on.

## Bottom row

![Bottom row](img/bottom.jpg)

### Configuration

Tabs of firmware values (PID, Device) and of simulation parameters (the others). A ↻ after a name: the value is a
firmware setting, applied at the next start-up (the firmware restarts). A • : the value differs from the preset.
Under the tabs: the number of changed parameters, **Copy link** (the whole configuration in a URL, to share or
bookmark), **Reset all** (back to the presets), **Show help / Hide help** (one line of help under every parameter).

| Tab | Content |
|---|---|
| **PID** | **Select PID** (Velocity, Angle, Current q, Current d), then its proportional, integral and derivative gains, output ramp, output limit and low pass filter time constant (`MVP`, `MVI`, `MQI`, …). |
| **Device** | Motion downsample (`MCD`), current, velocity and voltage limits (`MLC`, `MLV`, `MLU`), overspeed and overcurrent cuts (`XS`, `XI`, 0 = off; both off at the start-up of the page), modulation (`MWT`), feed-forward inputs of SimpleFOC dev (velocity `XW`, q current `XQ`, q voltage `XU`) and the bench's friction feed-forward (`XF`), current PI auto-tuning: a bandwidth in Hz then Enter (`MFC`, also in the Tuning pop-up). |
| **Real motor** | The simulated motor: R, Ld, Lq, KV, pole pairs, saturation, eddy currents, 5th / 7th back-EMF harmonics, and Firmware R (what the firmware is told). The firmware starts with these values; a change afterwards changes the motor only (the firmware then has wrong motor data) until **Copy to the firmware** (`MR`, `MID`, `MIQ`, `MK`) or the next start-up. **Defaults**: the preset values. |
| **Mechanics** | Load torque, inertia, dry and viscous friction, cogging. |
| **Sensor** | Hall builds: common offset, placement error and duty error of each hall, hysteresis, edge jitter. Encoder: lines per turn. Magnetic: magnet zero on the rotor, magnet eccentricity, sensor mounted reversed; I2C: chip and bus clock; analog: ADC resolution, noise and conversion time; PWM: output frequency, clock error of the chip, read by interrupt or by `pulseIn()`. The time of an I2C, analog or `pulseIn()` reading lengthens the firmware loop (loop rate in the header). **Lose one reading / pulse** and **Unplug the sensor** (I2C, PWM) show what the library does with a missing reading. Sensorless: nothing. |
| **Supply** | **Power source**: Lab power supply (absorbs no current: braking charges the bus), Battery (absorbs it), Custom (source voltage, resistance, current it can absorb, current limit). |
| **Power stage** | Firmware supply voltage, bus capacitance, R_ds_on, firmware align voltage and current bandwidth, body diode drop. |
| **PWM** | PWM frequency and dead zone (firmware), switching delay, node capacitance, extra dead time and edge shift of each leg (half-bridges that do not switch alike), loop time, loop jitter, loop time with the observer. |
| **Current sense** | Read across the MOSFETs or a shunt, sense resistance, amplifier gain, measured phases (2 or 3), offsets with the driver on, settling time, reading with the MOSFETs off, noise, offset and gain errors of phases A and B (appear after the start-up calibration). |

Each parameter has its unit and a short explanation (Show help, or hover its name).

### General controls

| Button | What it does |
|---|---|
| **Enable device / Disable device** | `ME1` / `ME0`. The firmware starts disabled; in open loop a current flows even at target 0. |
| **Sensor zero** | Makes the present shaft angle the zero (`MSM`: `motor.sensor_offset`). |
| **Zero target** | Target 0 (`M0`). |

### Command line interface

The firmware's serial output, and a command line: any Commander or bench command
([firmware.md](firmware.md)). **Send**, **Clear** (the output), **List commands** (`?`).

### Custom commands

Buttons that send a command or a sequence (as in SimpleFOC Studio). Several commands are separated by `;`, and
`@<ms>` waits that much simulated time. **×** removes a button; **Name**, **Command**, **Add** create one. The list
is kept in the browser. Built in:

| Button | Command | What it does |
|---|---|---|
| Calibrate dead time | `DC1.5` | measures the voltage lost in the dead time at up to 1.5 A (the official library has no dead-time compensation: the value is printed only) |
| Dead-time settings | `D` | prints the open loop settings below |
| Equal amplitude in open loop | `DE1` | open loop voltage lowered to keep the same fundamental |
| Open loop voltage | `DB*` | open loop voltage amplitude [V] (`*` asks for the value) |
| Observer on / off | `DO1` / `DO0` | MXLEMMING flux observer running beside the sensor (its angle error in the dbg values) |
| Safety status | `X` | safety settings and last fault |
| Clear fault | `XC` | |
| Align sensor | `ME0;SA` | hall builds: runs the hall alignment again (the motor moves) |
| Re-centre current offsets | `ME0;…;XO;…` | measures the current sense offsets at standstill and 0 V, then restores the control |

## Phone

![Phone](img/phone.jpg)

Under 700 px wide the page becomes one column: the supply, the Board / Motor / Sensor menus (each with a ⚙ that
opens its tabs), the control loop and torque menus, **Limits**, **PID**, the Enable button with the target and the
jog buttons, then the motor card (**Motor**, **Graph**, **Vectors**, **PWM** = half-bridges, **⋯** graph controls,
**Load**, sound). The firmware output is under the motor card and scrolls (new lines wait while you read higher up); the command line at the bottom opens the console.
