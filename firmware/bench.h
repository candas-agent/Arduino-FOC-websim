#pragma once
/**
 * Bench firmware core (main.cpp): SimpleFOC BLDCMotor + 6PWM driver + low side current sense, one position
 * sensor chosen at build time (board_sim.h), commands on the serial port.
 * Safety: run timeout, overcurrent cut, optional heartbeat (see config.h).
 */
#include <Arduino.h>
#include <SimpleFOC.h>
#include "config.h"
#include "encoders/MXLEMMING_observer/MXLEMMINGObserverSensor.h"
#ifdef HALL_A_PIN
#include "encoders/smoothing/SmoothingSensor.h"
// hall edge log (bench.cpp hallLog): 8 bytes per edge, 1024 edges (8 KB) on the F103 (48 KB RAM). Off on the
// GD32F130 (8 KB RAM, ~97 % used with even 128 edges): define HALL_EDGE_N to enable it on another board.
// The PC must read faster than the buffer fills (1024 edges = 3.6 s at 20 rad/s).
#endif

// SIM_STEPPER (virtual bench): a two phase stepper motor on two H-bridges (StepperDriver4PWM) with inline current
// sense on both coils, instead of the three phase motor on the 6PWM inverter with low side current sense.
// SIM_HYBRID (with SIM_STEPPER): the same stepper motor on a three phase driver (HybridStepperMotor, BLDCDriver3PWM):
// coil A between legs A and C, coil B between legs B and C, inline current sense on the legs
#if defined(SIM_HYBRID)
typedef HybridStepperMotor BenchMotor;
typedef BLDCDriver3PWM BenchDriver;
typedef InlineCurrentSense BenchCurrentSense;
#elif defined(SIM_STEPPER)
typedef StepperMotor BenchMotor;
typedef StepperDriver4PWM BenchDriver;
typedef InlineCurrentSense BenchCurrentSense;
#else
typedef BLDCMotor BenchMotor;
typedef BLDCDriver6PWM BenchDriver;
typedef LowsideCurrentSense BenchCurrentSense;
#endif
extern BenchMotor motor;
extern BenchDriver driver;
extern BenchCurrentSense currentSense;
extern Commander command;
// commands and messages: Serial
extern Stream& bench_io;
// MXLEMMING sensorless observer, NOT linked to the motor: runs in parallel to the open loop
extern MXLEMMINGObserverSensor observer;

// Variables read by the simulation and the page (global, volatile so they are never optimised away)
#define DBG_MAGIC 0xF0CDB007u
struct DebugVars {
  uint32_t magic;                // DBG_MAGIC
  uint32_t seq_head;             // update counter, written when the update ends (seq_tail when it starts): a probe
                                 // read (low address first) with seq_head != seq_tail overlapped an update (torn)
  float ia, ib, ic;              // measured phase currents [A]
  float comp_a, comp_b, comp_c;  // dead-time compensation added on each phase [V]
  float iq, id;                  // filtered dq currents [A] (foc_current mode)
  float uq, ud;                  // dq voltages [V]
  float electrical_angle;        // [rad]
  float velocity;                // [rad/s]
  float loop_us;                 // loopFOC period [us]
  float obs_angle;               // observer electrical angle [rad]
  float angle_err;               // observer angle - open loop angle, wrapped to [-pi, pi] [rad]
  uint32_t fault;                // last safety fault (0 none, 1 timeout, 2 overcurrent, 3 heartbeat)
  uint32_t enabled;              // motor enabled
  float vbus;                    // bus voltage measured at start-up [V], NAN if the board has no measurement
  uint32_t hall;                 // hall sensor state (0..7), 0 if the board has no hall sensors
  float sensor_angle;            // electrical angle from the sensor (0 if none) [rad]
  int32_t hall_count;            // hall sectors counted since boot (electric_rotations*6 + sector): position mod 6*pp
  uint32_t seq_tail;             // update counter, written when the update starts
};
extern volatile DebugVars dbg;
// snapshot on request (probe reads are slower than a loop and overlap updates): the probe writes dbg_snap_req = 1,
// the next updateDebug copies dbg into dbg_snap at once and clears dbg_snap_req; dbg_snap then stays still
extern volatile DebugVars dbg_snap;
extern volatile uint32_t dbg_snap_req;

// test bench state
extern float openloop_voltage;   // open loop voltage amplitude [V]
extern int equal_amplitude;      // 1: open loop voltage lowered by 4/pi*compensation
extern int observer_on;          // MXLEMMING observer updated every loop (DO0/DO1)
extern int sensor_aligned;       // 1 once the hall sensors are linked and aligned (SA): closed loop allowed

// --- main functions ---
void bench_setup();              // hardware init, motor DISABLED at the end
void bench_step();               // loopFOC + move + safety + debug + recorder (no serial commands)
void bench_loop();               // bench_step + serial commands
void bench_disable(const __FlashStringHelper* reason = nullptr);

// --- dead-time compensation ---
// compensation actually applied on each phase, same formula as BLDCMotor::setPhaseVoltage
void computeCompensation(float& ca, float& cb, float& cc);
// runs motor.calibrateDeadtimeCompensation, returns NOT_SET on failure
float bench_calibrate(float max_current);

// --- safety ---
extern uint32_t run_timeout_s;   // 0 = no timeout
extern float overcurrent_a;
extern int heartbeat_on;
extern volatile int fault;       // last fault: 0 none, 1 timeout, 2 overcurrent, 3 heartbeat

// --- recorder ---
// The layout is mirrored in tools/board_mem.py: update both together.
struct Sample {
  uint32_t t_us;     // time since the start of the recording
  float ia;          // measured phase A current [A]
  float comp_a;      // compensation added on phase A [V]
  float angle_err;   // observer angle error [rad]
  float iq;          // filtered q current motor.current.q [A]
  float en;          // motor enabled (1) or not (0)
};
// recorder state, C linkage so tools/board_mem.py finds the symbols in the ELF
extern "C" {
extern Sample rec_buf[RECORD_SAMPLES];
extern volatile int32_t rec_n;
extern volatile int32_t rec_running;
}
void rec_start(uint32_t period_us, bool auto_dump);
bool rec_done();
int rec_count();
const Sample* rec_data();
void rec_dump(Print& out);

// share of the samples where |ia| < 10% of the peak (peak estimated as sqrt(2)*rms, robust to noise)
// a pure sine gives ~0.064, the dead-time plateau around zero makes it larger
float zero_crossing_flatness(const Sample* s, int n);

// ripple (standard deviation) of the observer angle error [rad], around its circular mean
float angle_error_ripple(const Sample* s, int n);

#ifdef ENCODER_A_PIN
// The index search of initFOC is a loop without delay(): each turn of it takes INDEX_LOOP_US here, or the simulated time
// would stand still. A search that never ends blocks a board for good: after INDEX_SEARCH_S (the search is 1.5 turns at
// 1 rad/s, 9.4 s) the loop is left so that the page goes on, with the firmware shown as blocked (sim_fw_blocked).
#define INDEX_LOOP_US 100
#define INDEX_SEARCH_S 12
class BenchEncoder : public Encoder {
 public:
  using Encoder::Encoder;
  int needsSearch() override {
    if (!Encoder::needsSearch()) return 0;
    if (sim_fw_blocked) return 1;
    delayMicroseconds(INDEX_LOOP_US);
    if (!t0) t0 = millis();
    if (millis() - t0 < INDEX_SEARCH_S * 1000UL) return 1;
    bench_io.println(F("SIMULATOR: the index search does not end, the firmware is blocked in initFOC() (Restart to leave)"));
    sim_fw_blocked = true;
    return 0;
  }
 private:
  unsigned long t0 = 0;
};
extern BenchEncoder encoder;
#endif
