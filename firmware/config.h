#pragma once
// ---------------------------------------------------------------------------
// Test bench configuration - adapt to your motor and power supply
// ---------------------------------------------------------------------------

// Board: power stage, pins, current sense, communication, recorder size (selected by the PlatformIO env)
#include "board_sim.h"
// Simulation: the firmware talks over its serial port
#undef BENCH_USE_RTT
#ifndef BENCH_SERIAL_BAUD
#define BENCH_SERIAL_BAUD   115200
#endif

// Motor (hoverboard motor, values from the MXLEMMING observer README example) - no position sensor
#ifndef POLE_PAIRS
#define POLE_PAIRS          15
#endif
#define PHASE_RESISTANCE    0.1664f      // [Ohm] phase resistance
#define KV_RATING           17.0f        // [rpm/V]
#define PHASE_INDUCTANCE    0.00036858f  // [H]

// Limits - the phase resistance is very low: I ~ U / R, 1 V is already ~6 A !
#ifndef ALIGN_VOLTAGE            // the board file can raise it (large dead time)
#define ALIGN_VOLTAGE       0.5f    // [V] rotor alignment before the dead-time calibration (~3 A)
#endif
#define OPENLOOP_VOLTAGE    0.3f    // [V] voltage amplitude in open loop (~1.8 A at standstill)
// In open loop voltage mode the amplitude must exceed the back-EMF: ~0.32 V per rad/s with KV 17 and
// 15 pole pairs, so 0.3 V is only enough up to ~0.5 rad/s. Use the current mode (MT2) for higher speeds.
#ifndef FOC_VOLTAGE_LIMIT  // an env can override it (dt_f103_6427_cal_fast)
#define FOC_VOLTAGE_LIMIT   4.0f    // [V] voltage limit of the current controllers
#endif
#ifndef CURRENT_LIMIT  // the board file can lower it (calibrated current sense: same real current)
#define CURRENT_LIMIT       2.0f    // [A] also the current amplitude in open loop with foc_current
#endif
#ifndef VELOCITY_LIMIT  // an env can override it (dt_f103_6427_cal_fast)
#define VELOCITY_LIMIT      10.0f   // [rad/s]
#endif

// Controllers
#ifndef CURRENT_BANDWIDTH        // the board file can lower it (slow loop)
#define CURRENT_BANDWIDTH   300.0f  // [Hz] current PI tuned from R and L (tuneCurrentController)
#endif
#ifndef OBSERVER_DEFAULT_ON      // MXLEMMING observer in parallel at start-up (DO0/DO1 commands)
#define OBSERVER_DEFAULT_ON 1
#endif
#define CURRENT_LPF_TF      0.002f  // [s] current low pass filter

// Dead-time compensation defaults (disabled at start-up)
#define DEADTIME_COMP       0.0f    // [V]
#define DEADTIME_THRESHOLD  0.2f    // [A]
#ifndef CALIB_MAX_CURRENT  // the board file can lower it (calibrated current sense: same real current)
#define CALIB_MAX_CURRENT   1.5f    // [A] default max current for the dead-time calibration
#endif

// Safety
#define RUN_TIMEOUT_S         30      // [s] the motor is disabled after this time enabled (0 = no timeout)
#ifndef OVERCURRENT_A  // the board file can lower it (calibrated current sense: same real current)
#define OVERCURRENT_A         4.0f    // [A] any phase above this for OVERCURRENT_SAMPLES consecutive loops -> disable
#endif
#define OVERCURRENT_SAMPLES   10
#ifndef OVERSPEED_RAD_S
#define OVERSPEED_RAD_S       15.0f   // [rad/s] closed loop: |shaft velocity| above this for OVERSPEED_MS -> disable (0 = off)
#endif
#define OVERSPEED_MS          100     //   (above VELOCITY_LIMIT: angle mode on halls overshoots it)
#define WRONGDIR_RAD_S        2.0f    // [rad/s] closed loop: shaft velocity this much against / above the velocity target, or
#define WRONGDIR_MS           500     //   away from the angle target (error > 1 rad), without slowing down by WRONGDIR_DECEL
#define WRONGDIR_DECEL        0.5f    //   [rad/s] over WRONGDIR_MS -> disable (positive feedback, e.g. sensor offset > 90 deg
                                      //   el., or a frozen controller)
#define HEARTBEAT_TIMEOUT_MS  2000    // [ms] when the heartbeat is on (XH1), disable if no command received for this time
#ifndef CALIB_MAX_CURRENT_LIMIT  // the board file can lower it (calibrated current sense: same real current)
#define CALIB_MAX_CURRENT_LIMIT 2.0f  // [A] the calibration current is clamped to this value
#endif
