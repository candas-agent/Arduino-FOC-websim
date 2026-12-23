#include <string.h>
#include "bench.h"

Stream& bench_io = Serial;

// Ld must be given: with 4 arguments only Lq is set, Ld stays NOT_SET (-12345) and tuneCurrentController()
// then computes PID_current_d.P = -12345 * 2*pi*BW (positive feedback, instant overcurrent in foc_current)
BenchMotor motor = BenchMotor(POLE_PAIRS, PHASE_RESISTANCE, KV_RATING, PHASE_INDUCTANCE, PHASE_INDUCTANCE);
BenchDriver driver = BenchDriver(DRIVER_PINS);
BenchCurrentSense currentSense = BenchCurrentSense(CS_SHUNT, CS_GAIN, CS_PINS);
Commander command = Commander(bench_io);
MXLEMMINGObserverSensor observer = MXLEMMINGObserverSensor(motor);  // after motor: reads its KV and pole pairs
#ifdef HALL_A_PIN
static HallSensor hall = HallSensor(HALL_A_PIN, HALL_B_PIN, HALL_C_PIN, POLE_PAIRS);
// interpolates between the 6 hall states per electrical revolution (sets its own phase correction)
static SmoothingSensor smooth = SmoothingSensor(hall, motor);
// 0 SmoothingSensor, 1 measured table, 2 ideal grid (same class as 1), 5 HallSensor alone (60 deg steps)
static int hall_mode = 0;
// Hall edge log: every sector change timestamped in the interrupt (micros()), read by pyOCD (tools/board_mem.py
// read_hall_edges). Exact edge times, independent of how fast the PC polls dbg (~370 reads/s through the ST-Link).
// Ring buffer: entry k is in hall_edges[k % HALL_EDGE_N], hall_edge_n counts all edges since boot.
static inline void hallLog() {}
// SP1: HallSensor polled (use_interrupt 0: update() reads the pins once per loopFOC, edge times at the loop that sees
// them), SP0: interrupts (default, edge times exact). The interrupts stay attached and are ignored while polled.
static bool hall_poll = false;
static void hallA() { if (!hall_poll) { hall.handleA(); hallLog(); } }
static void hallB() { if (!hall_poll) { hall.handleB(); hallLog(); } }
static void hallC() { if (!hall_poll) { hall.handleC(); hallLog(); } }
#endif
int sensor_aligned = 0;
#ifdef MAGNETIC_SPI_CS_PIN
#include <SPI.h>
#include "sensors/MagneticSensorSPI.h"
#include "sensors/MagneticSensorI2C.h"
#include "sensors/MagneticSensorAnalog.h"
#include "sensors/MagneticSensorPWM.h"
// magnetic angle sensor (simulated board only): one of the four interfaces is linked at the start-up (sim_mag_if)
MagneticSensorSPI magnetic = MagneticSensorSPI(AS5047_SPI, MAGNETIC_SPI_CS_PIN);
static MagneticSensorI2C magnetic_i2c = MagneticSensorI2C(AS5600_I2C);
static MagneticSensorAnalog magnetic_analog = MagneticSensorAnalog(MAGNETIC_ANALOG_PIN, 14, 1020);
static MagneticSensorPWM magnetic_pwm = MagneticSensorPWM(MAGNETIC_PWM_PIN, 920, 4351, 128, 4223);
static void magneticPWM() { magnetic_pwm.handlePWM(); }
static void initMagnetic() {
  switch (sim_mag_if) {
    case 1:
      magnetic_i2c = MagneticSensorI2C(sim_i2c_chip == 2 ? AS5048_I2C : sim_i2c_chip == 3 ? MT6701_I2C : AS5600_I2C);
      magnetic_i2c.init();
      Wire.setClock(sim_i2c_hz);
      motor.linkSensor(&magnetic_i2c);
      break;
    case 2:
      magnetic_analog = MagneticSensorAnalog(MAGNETIC_ANALOG_PIN, sim_an_min, sim_an_max);
      magnetic_analog.init();
      motor.linkSensor(&magnetic_analog);
      break;
    case 3:  // PWM output of an AS5600: periods of 4351 clocks, pulses of 128 to 4223
      magnetic_pwm = MagneticSensorPWM(MAGNETIC_PWM_PIN, sim_mag_pwm_hz, 4351, 128, 4223);
      magnetic_pwm.init();
      if (sim_mag_pwm_irq) magnetic_pwm.enableInterrupt(magneticPWM);
      motor.linkSensor(&magnetic_pwm);
      break;
    default:
      magnetic.init();
      motor.linkSensor(&magnetic);
  }
}
#endif
#ifdef ENCODER_A_PIN
// incremental encoder (simulated board only): global so that the simulation can set its resolution before setup()
BenchEncoder encoder = BenchEncoder(ENCODER_A_PIN, ENCODER_B_PIN, ENCODER_PPR);
static void encA() { encoder.handleA(); }
static void encB() { encoder.handleB(); }
static void encI() { encoder.handleIndex(); }
#endif
#ifdef HALL_A_PIN
// XG<state>[,<loops>]: invalid hall state injected for some loops (hall_glitch.cpp, see docs/equiv-tests.md)
void hall_glitch_set(HallSensor& h, int state);
void hall_glitch_restore(HallSensor& h);
static volatile int glitch_pending = 0, glitch_state = 0, glitch_loops = 1, glitch_left = 0;
#endif
#if defined(BENCH_SIMULATOR) && defined(HALL_A_PIN)
// virtual bench only (simfw "turns <n>", motor disabled): as if the wheel had already turned <n> mechanical
// revolutions. Adds them to the hall counter (HallSensor::electric_rotations, as its interrupts would have) and to
// shaft_angle (what the open loop modes use, the closed loop modes read it again from the sensor).
void bench_sim_add_turns(long n) {
  hall.electric_rotations += n * (long)motor.pole_pairs;
  hall.update();
  motor.shaft_angle = (float)((double)motor.shaft_angle + (double)motor.sensor_direction * (double)n * 2.0 * M_PI);
}
#endif

volatile DebugVars dbg;
volatile DebugVars dbg_snap;
volatile uint32_t dbg_snap_req = 0;
float openloop_voltage = OPENLOOP_VOLTAGE;
int equal_amplitude = 0;
int observer_on = OBSERVER_DEFAULT_ON;

uint32_t run_timeout_s = RUN_TIMEOUT_S;
float overcurrent_a = OVERCURRENT_A;
float overspeed_rad_s = OVERSPEED_RAD_S;
int heartbeat_on = 0;
volatile int fault = 0;

static uint32_t enable_ms = 0;
static int8_t was_enabled = 0;
// XJ<A>: d axis current target in closed loop foc_current (feed_forward_current.d), reset when the motor is
// disabled. tools/charac_run.py: coasts at iq = 0 with +-id (no torque) for the flux and the inductance
static float id_target_a = 0;
static int overcurrent_cnt = 0;
static uint32_t last_rx_ms = 0;
static uint32_t overspeed_ms = 0, wrongdir_ms = 0;  // start of the current overspeed / wrong direction episode (0 = none)
static float wrongdir_v = 0;                         // |shaft velocity| at the start of the wrong direction window

// ---------------------------------------------------------------------------
// Dead-time compensation
// ---------------------------------------------------------------------------
// BENCH_NO_DEADTIME: plain SimpleFOC (master/dev) without the dead-time compensation API,
// e.g. to measure a library change on its own. The D commands then only print/set the bench settings.
void computeCompensation(float& ca, float& cb, float& cc) {
  ca = cb = cc = 0;
}

static bool isOpenLoop() {
  return motor.controller == MotionControlType::velocity_openloop || motor.controller == MotionControlType::angle_openloop;
}

// In open loop (voltage mode) the voltage amplitude is the voltage limit: it is set from openloop_voltage,
// optionally lowered to keep the same fundamental amplitude with and without compensation.
// In the other modes the voltage limit is foc_voltage_limit (FOC_VOLTAGE_LIMIT, settable with MLU in the simulator).
// XR1: plain SimpleFOC behaviour for bug reproduction (docs/equiv-tests.md): the bench no longer sets the voltage
// limit every loop nor forces foc_current in closed loop. XR0 (default) restores the bench behaviour.
static int raw_simplefoc = 0;
// XK<n>: voltage feed-forward in foc_current, computed before each loopFOC (feed_forward_voltage, SimpleFOC dev):
// 0 off, 1 back-EMF (estimateBEMF, from KV), 2 + R * current setpoint, 3 + dq decoupling (L * electrical speed)
static int ff_mode = 0;

// Voltage limit of the current controllers in closed loop. On the board it is the constant FOC_VOLTAGE_LIMIT (never
// raised without asking: ~0.17 Ohm). BENCH_SIMULATOR (virtual bench builds, test_native/benchfw): MLU sets it, so the
// page can go past the speed where the back-EMF reaches 4 V (~10 rad/s with KV 17, 15 pole pairs).
static float foc_voltage_limit = FOC_VOLTAGE_LIMIT;

static void updateVoltageLimit() {
  if (raw_simplefoc) return;
  if (isOpenLoop() && motor.torque_controller == TorqueControlType::voltage) {
    float u = openloop_voltage;
    motor.updateVoltageLimit(u > 0 ? u : 0);
  } else {
    // updateVoltageLimit() and not voltage_limit = : the current PI limits must follow. SimpleFOC copies
    // voltage_limit into them on every motion/torque mode change (MC/MT commands), so after a voltage mode
    // run they kept the small open loop voltage and capped the current controllers.
    motor.updateVoltageLimit(foc_voltage_limit);
  }
}

float bench_calibrate(float max_current) {
  (void)max_current;
  bench_io.println(F("No dead-time compensation in this build"));
  return NOT_SET;
}

// ---------------------------------------------------------------------------
// Recorder
// ---------------------------------------------------------------------------
extern "C" {
Sample rec_buf[RECORD_SAMPLES];
volatile int32_t rec_n = 0;
volatile int32_t rec_running = 0;
}

static bool rec_auto_dump = false;
static uint32_t rec_period_us = 0, rec_t0 = 0, rec_last = 0;

void rec_start(uint32_t period_us, bool auto_dump) {
  rec_period_us = period_us;
  rec_auto_dump = auto_dump;
  rec_n = 0;
  rec_t0 = rec_last = _micros();
  rec_running = 1;
}
bool rec_done() { return !rec_running && rec_n > 0; }
int rec_count() { return rec_n; }
const Sample* rec_data() { return rec_buf; }

void rec_dump(Print& out) {
  out.println(F("REC_BEGIN"));
  out.println(F("t_us,ia,comp_a,angle_err"));
  for (int k = 0; k < rec_n; k++) {
    out.print(rec_buf[k].t_us);
    out.print(',');
    out.print(rec_buf[k].ia, 4);
    out.print(',');
    out.print(rec_buf[k].comp_a, 4);
    out.print(',');
    out.println(rec_buf[k].angle_err, 4);
  }
  out.println(F("REC_END"));
}

static void rec_update() {
  if (!rec_running) return;
  uint32_t now = _micros();
  if (rec_n > 0 && now - rec_last < rec_period_us) return;
  rec_last = now;
  rec_buf[rec_n].t_us = now - rec_t0;
  rec_buf[rec_n].ia = dbg.ia;
#if defined(BENCH_NO_DEADTIME) && defined(HALL_A_PIN)
  rec_buf[rec_n].comp_a = (float)hall.hall_state;   // no compensation in this build: the hall state instead (XG tests)
#else
  rec_buf[rec_n].comp_a = dbg.comp_a;
#endif
  rec_buf[rec_n].angle_err = observer_on ? dbg.angle_err : motor.current_sp;  // observer off: current setpoint
  rec_buf[rec_n].iq = motor.current.q;
  rec_buf[rec_n].en = motor.enabled ? 1.0f : 0.0f;
  if (++rec_n >= RECORD_SAMPLES) {
    rec_running = 0;
    if (rec_auto_dump) {
      // dumping blocks the loop: stop the motor first (open loop would stall)
      bench_disable(F("recording done"));
      rec_dump(bench_io);
    }
  }
}

float zero_crossing_flatness(const Sample* s, int n) {
  if (n < 10) return NAN;
  float mean = 0;
  for (int k = 0; k < n; k++) mean += s[k].ia;
  mean /= n;
  float sq = 0;
  for (int k = 0; k < n; k++) sq += (s[k].ia - mean) * (s[k].ia - mean);
  float peak = sqrtf(2.0f * sq / n);
  if (peak <= 0) return NAN;
  int small = 0;
  for (int k = 0; k < n; k++) if (fabsf(s[k].ia - mean) < 0.1f * peak) small++;
  return (float)small / n;
}

float angle_error_ripple(const Sample* s, int n) {
  if (n < 10) return NAN;
  float sc = 0, cc = 0;
  for (int k = 0; k < n; k++) { sc += sinf(s[k].angle_err); cc += cosf(s[k].angle_err); }
  float mean = atan2f(sc, cc);
  float sq = 0;
  for (int k = 0; k < n; k++) {
    float d = s[k].angle_err - mean;
    while (d > _PI) d -= _2PI;
    while (d < -_PI) d += _2PI;
    sq += d * d;
  }
  return sqrtf(sq / n);
}

// ---------------------------------------------------------------------------
// Safety and debug
// ---------------------------------------------------------------------------
void bench_disable(const __FlashStringHelper* reason) {
  motor.disable();
  was_enabled = 0;
  if (reason) {
    bench_io.print(F("MOTOR DISABLED: "));
    bench_io.println(reason);
  }
}

static void safety() {
  if (motor.enabled && !was_enabled) enable_ms = millis();
  was_enabled = motor.enabled;
  if (!motor.enabled) { overcurrent_cnt = 0; overspeed_ms = wrongdir_ms = 0; id_target_a = 0; return; }

  if (run_timeout_s && millis() - enable_ms > run_timeout_s * 1000UL) {
    fault = 1;
    bench_disable(F("run timeout"));
    return;
  }
  float imax = max(fabsf(dbg.ia), max(fabsf(dbg.ib), fabsf(dbg.ic)));
  // virtual bench only: XI0 turns the cut off (on the board 0 A would cut at once)
  overcurrent_cnt = (overcurrent_a > 0 && imax > overcurrent_a) ? overcurrent_cnt + 1 : 0;
  if (overcurrent_cnt > OVERCURRENT_SAMPLES) {
    fault = 2;
    bench_disable(F("overcurrent"));
    return;
  }
  // Runaway: a sensor-to-rotor error beyond ~90 deg el. turns the feedback positive, the motor runs backwards at the
  // speed where back-EMF meets the current limit while the current stays below the overcurrent threshold.
  // Not in open loop (no feedback, shaft_velocity is the target there).
  if (!isOpenLoop() && overspeed_rad_s > 0) {
    float v = motor.shaft_velocity;
    uint32_t now = millis() | 1;  // 0 means "no episode"
    if (fabsf(v) > overspeed_rad_s || v != v) { if (!overspeed_ms) overspeed_ms = now; }
    else overspeed_ms = 0;
    // Wrong direction: moving against the velocity target or faster than it (velocity mode), or away from the angle
    // target (angle mode), by more than WRONGDIR_RAD_S, without slowing down over a WRONGDIR_MS window. A normal
    // reversal or overshoot decelerates, a runaway keeps its speed or accelerates.
    float t = motor.target;
    bool wrong = false;
    if (motor.controller == MotionControlType::velocity)
      wrong = (v * t < 0 && fabsf(v) > WRONGDIR_RAD_S) || fabsf(v) > fabsf(t) + WRONGDIR_RAD_S;
    else if (motor.controller == MotionControlType::angle && fabsf(t - motor.shaft_angle) > 1.0f)
      wrong = v * (t - motor.shaft_angle) < 0 && fabsf(v) > WRONGDIR_RAD_S;
    if (!wrong) wrongdir_ms = 0;
    else if (!wrongdir_ms) { wrongdir_ms = now; wrongdir_v = fabsf(v); }
    else if (now - wrongdir_ms > WRONGDIR_MS) {
      if (fabsf(v) > wrongdir_v - WRONGDIR_DECEL) {
        fault = 5;
        bench_disable(F("wrong direction"));
        return;
      }
      wrongdir_ms = now; wrongdir_v = fabsf(v);  // slowing down: new window
    }
    if (overspeed_ms && now - overspeed_ms > OVERSPEED_MS) {
      fault = 4;
      bench_disable(F("overspeed"));
      return;
    }
  } else overspeed_ms = wrongdir_ms = 0;
  if (heartbeat_on && millis() - last_rx_ms > HEARTBEAT_TIMEOUT_MS) {
    fault = 3;
    bench_disable(F("heartbeat lost"));
  }
}

static void updateDebug() {
  static uint32_t seq = 0;
  // seqlock in two words: seq_tail (last address, read last by the probe) when an update starts, seq_head (first
  // address, read first) when it ends. A probe read that overlaps any update sees seq_head != seq_tail.
  dbg.seq_tail = ++seq;
  PhaseCurrent_s i = currentSense.getPhaseCurrents();
  dbg.ia = i.a;
  dbg.ib = i.b;
  dbg.ic = i.c;
  float ca, cb, cc;
  computeCompensation(ca, cb, cc);
  dbg.comp_a = ca;
  dbg.comp_b = cb;
  dbg.comp_c = cc;
  dbg.iq = motor.current.q;
  dbg.id = motor.current.d;
  dbg.uq = motor.voltage.q;
  dbg.ud = motor.voltage.d;
  dbg.electrical_angle = motor.electrical_angle;
  dbg.velocity = motor.shaft_velocity;
  dbg.loop_us = (float)motor.loopfoc_time_us;
  float e = 0;
  dbg.obs_angle = observer_on ? observer.electrical_angle : 0;
  if (observer_on) e = observer.electrical_angle - _normalizeAngle(motor.electrical_angle);
  if (e > _PI) e -= _2PI;
  if (e < -_PI) e += _2PI;
  dbg.angle_err = e;
  dbg.fault = (uint32_t)fault;
  dbg.enabled = (uint32_t)motor.enabled;
#ifdef HALL_A_PIN
  dbg.hall = (uint32_t)hall.hall_state;
  // sensor electrical angle (with the alignment), also in open loop where motor.electrical_angle is the open loop angle
  dbg.sensor_angle = sensor_aligned ? motor.electricalAngle() : 0;
  dbg.hall_count = (int32_t)(hall.electric_rotations * 6 + hall.electric_sector);
#else
  dbg.hall = 0;
#if defined(ENCODER_A_PIN) || defined(MAGNETIC_SPI_CS_PIN) || defined(OBSERVER_LINKED)
  dbg.sensor_angle = sensor_aligned ? motor.electricalAngle() : 0;
#else
  dbg.sensor_angle = 0;
#endif
  dbg.hall_count = 0;
#endif
  dbg.seq_head = seq;
  if (dbg_snap_req) {   // one consistent copy for the probe (bench.h)
    memcpy((void*)&dbg_snap, (const void*)&dbg, sizeof dbg);
    dbg_snap_req = 0;
  }
}

// ---------------------------------------------------------------------------
// Serial commands
// ---------------------------------------------------------------------------
static bool hasArg(const char* p) { return *p != '\0' && *p != '\n' && *p != '\r'; }

static void printDeadtime() {
  bench_io.print(F("equal ampl.: "));    bench_io.println(equal_amplitude);
  bench_io.print(F("observer: "));       bench_io.println(observer_on);
  bench_io.print(F("openloop U [V]: ")); bench_io.println(openloop_voltage, 4);
  bench_io.print(F("expected Vbus*dead_zone [V]: ")); bench_io.println(SUPPLY_VOLTAGE * DEAD_ZONE, 4);
}

static void doDeadtime(char* cmd) {
  switch (cmd[0]) {
    case '\0': case '\n': case '\r':
      printDeadtime();
      break;
    case 'E':  // equal amplitude in open loop
      if (hasArg(cmd + 1)) equal_amplitude = atoi(cmd + 1) ? 1 : 0;
      bench_io.println(equal_amplitude);
      break;
    case 'B':  // open loop voltage amplitude
      command.scalar(&openloop_voltage, cmd + 1);
      break;
    case 'O':  // MXLEMMING observer on/off (heavy on MCUs without FPU)
#ifndef OBSERVER_LINKED  // linked: it is the motor's sensor, always on
      if (hasArg(cmd + 1)) observer_on = atoi(cmd + 1) ? 1 : 0;
#endif
      bench_io.println(observer_on);
      break;
    case 'C':  // calibration
      bench_calibrate((float)atof(cmd + 1));
      break;
    default:   // compensation value
      printDeadtime();
      break;
  }
}

static void doMotor(char* cmd) {
  command.motor(&motor, cmd);
  if (cmd[0] == 'L' && cmd[1] == 'U' && hasArg(cmd + 2)) {  // MLU<V>: closed loop voltage limit (virtual bench only)
    float u = motor.voltage_limit;
    if (u < 0) u = 0;
    if (u > driver.voltage_limit) u = driver.voltage_limit;
    foc_voltage_limit = u;
    updateVoltageLimit();
  }
  if (!isOpenLoop()) {
    if (!sensor_aligned) {
      // no aligned position sensor: only the open loop motion controls are possible
      motor.controller = MotionControlType::velocity_openloop;
      bench_io.println(F("No aligned sensor: only open loop allowed (MC3 velocity, MC4 angle), back to velocity open loop"));
    }
    // virtual bench: voltage and DC current torque control allowed in closed loop (normal SimpleFOC modes); the
    // limits follow the mode (velocity PI limit in volts in voltage mode: foc_voltage_limit, MLU)
    else if (motor.torque_controller != TorqueControlType::foc_current) {
      motor.updateTorqueControlType(motor.torque_controller);
      updateVoltageLimit();
    }
  }
}

#ifdef HALL_A_PIN
static void printSensor() {
  bench_io.print(F("hall state: "));      bench_io.println(hall.hall_state);
  bench_io.print(F("hall sector: "));     bench_io.println(hall.electric_sector);
  bench_io.print(F("aligned: "));         bench_io.println(sensor_aligned);
  bench_io.print(F("zero el. angle: "));  bench_io.println(motor.zero_electric_angle, 4);
  bench_io.print(F("direction: "));       bench_io.println((int)motor.sensor_direction);
  bench_io.print(F("hall mode: "));       bench_io.println(hall_mode);
}

// S: sensor state, SA: link the hall sensors and run the alignment (THE MOTOR MOVES, motor disabled after)
static void doSensor(char* cmd) {
#ifdef HALL_A_PIN
  if (cmd[0] == 'P') {  // SP0 interrupts, SP1 polling (HallSensor; the SmoothingSensor wraps it)
    if (hasArg(cmd + 1)) { hall_poll = atoi(cmd + 1) != 0; hall.use_interrupt = hall_poll ? 0 : 1; }
    bench_io.print(F("hall polling: ")); bench_io.println(hall_poll);
    return;
  }
#endif
  if (cmd[0] == 'A') {
    if (motor.enabled) { bench_io.println(F("Disable the motor first (ME0)")); return; }
    bench_io.println(F("Automatic sensor alignment, the motor moves..."));
    motor.zero_electric_angle = NOT_SET;
    motor.sensor_direction = Direction::UNKNOWN;
    motor.enable();
    motor.updateVoltageLimit(FOC_VOLTAGE_LIMIT);
    int ok = motor.initFOC();
    motor.disable();
    sensor_aligned = ok ? 1 : 0;
    updateVoltageLimit();
    bench_io.println(ok ? F("Alignment done") : F("ALIGNMENT FAILED"));
  }
  // ST0 SmoothingSensor, ST5 HallSensor alone (angle in 60 deg electrical steps, plain SimpleFOC): both with the known
  // alignment; ST1..ST4 hall table (boards with a measured table)
  if (cmd[0] == 'T' && hasArg(cmd + 1)) {
    if (motor.enabled) { bench_io.println(F("Disable the motor first (ME0)")); return; }
    int m = atoi(cmd + 1);
    if (m == 5) {
      hall.update();
      motor.linkSensor(&hall);
      motor.zero_electric_angle = SENSOR_ZERO_ANGLE;
      motor.sensor_direction = SENSOR_DIRECTION;
      hall_mode = 5;
    } else {
      smooth.update();
      motor.linkSensor(&smooth);
      motor.zero_electric_angle = SENSOR_ZERO_ANGLE;
      motor.sensor_direction = SENSOR_DIRECTION;
      hall_mode = 0;
    }
  }
  printSensor();
}
#endif


float friction_ff_a = 0;  // [A] friction feed-forward in velocity mode (XF command)
// SimpleFOC feed-forward inputs set by hand (virtual bench): XW velocity [rad/s] (motor.feed_forward_velocity, used by
// the angle cascade), XQ q current [A] and XU q voltage [V] (motor.feed_forward_current.q / feed_forward_voltage.q,
// added to what the bench computes: friction feed-forward XF, voltage feed-forward XK). 0: off.
float ff_vel_user = 0, ff_iq_user = 0, ff_uq_user = 0;

// XD<wc>,<wo>,<b0>: linear ADRC velocity control (virtual bench only, board firmware unchanged). Plant seen as
// dw/dt = b0 iq + f, f the total disturbance (friction, load, model errors). Third order extended state observer
// on the shaft angle (angle, velocity, f), bandwidth wo [rad/s]; control iq = (wc (target - w_est) - f_est) / b0,
// within the current limit; b0 = Kt / J [rad/s^2/A]. Velocity mode with foc_current only: it replaces the velocity
// PI output (PI integrator held at 0). XD0: off, XD: print.
static float adrc_wc = 0, adrc_wo = 0, adrc_b0 = 0;
static float adrc_z1 = 0, adrc_z2 = 0, adrc_z3 = 0, adrc_u = 0;
static uint32_t adrc_us = 0;
static bool adrc_run = false;
static void adrcUpdate() {
  bool on = adrc_wc > 0 && adrc_wo > 0 && adrc_b0 > 0 && motor.enabled && motor.controller == MotionControlType::velocity
            && motor.torque_controller == TorqueControlType::foc_current;
  uint32_t now = micros();
  if (!on) { adrc_run = false; return; }
  if (!adrc_run) {  // (re)start: observer on the present state, no disturbance estimate yet
    adrc_z1 = motor.shaft_angle; adrc_z2 = motor.shaft_velocity; adrc_z3 = 0; adrc_u = 0;
    adrc_us = now; adrc_run = true;
  }
  float dt = (now - adrc_us) * 1e-6f;
  adrc_us = now;
  if (dt > 0 && dt < 0.01f) {
    float e = motor.shaft_angle - adrc_z1, wo = adrc_wo;
    adrc_z1 += dt * (adrc_z2 + 3 * wo * e);
    adrc_z2 += dt * (adrc_z3 + 3 * wo * wo * e + adrc_b0 * adrc_u);
    adrc_z3 += dt * (wo * wo * wo * e);
  }
  float u = (adrc_wc * (motor.target - adrc_z2) - adrc_z3) / adrc_b0;
  adrc_u = _constrain(u, -motor.current_limit, motor.current_limit);
  motor.current_sp = adrc_u;  // used by the next loopFOC
  motor.PID_velocity.reset();
}
static void adrcPrint() {
  bench_io.print(F("ADRC wc ")); bench_io.print(adrc_wc, 2); bench_io.print(F(" wo ")); bench_io.print(adrc_wo, 2);
  bench_io.print(F(" b0 ")); bench_io.print(adrc_b0, 2); bench_io.print(F(" | w_est ")); bench_io.print(adrc_z2, 3);
  bench_io.print(F(" f_est ")); bench_io.print(adrc_z3, 3); bench_io.print(F(" iq* ")); bench_io.println(adrc_u, 3);
}
// Velocity through a position ramp (V command): angle mode, target advanced by ramp_v * dt each loop, ramp_v also
// given as velocity feed-forward. The angle loop catches up what is lost while the wheel sticks.
static int8_t ramp_on = 0;
static float ramp_v = 0;
static uint32_t ramp_us = 0;
static void doRamp(char* cmd) {
  if (cmd[0] == 'O' || !hasArg(cmd)) {  // VO: stop, back to velocity mode at 0
    ramp_on = 0;
    motor.feed_forward_velocity = 0;
    motor.target = 0;
    motor.controller = MotionControlType::velocity;
  } else {
    ramp_v = (float)atof(cmd);
    if (!ramp_on) motor.target = motor.shaft_angle;
    motor.controller = MotionControlType::angle;
    ramp_on = 1;
    ramp_us = micros();
  }
  bench_io.print(F("ramp: ")); bench_io.print(ramp_on); bench_io.print(' '); bench_io.println(ramp_v, 3);
}

static void printSafety() {
  bench_io.print(F("timeout [s]: "));     bench_io.println(run_timeout_s);
  bench_io.print(F("overcurrent [A]: ")); bench_io.println(overcurrent_a, 2);
  bench_io.print(F("overspeed [rad/s]: ")); bench_io.println(overspeed_rad_s, 2);
  bench_io.print(F("heartbeat: "));       bench_io.println(heartbeat_on);
  bench_io.print(F("last fault: "));      bench_io.println(fault);
  bench_io.print(F("Vbus at start-up [V]: "));
  if (isnan(dbg.vbus)) bench_io.println(F("not read")); else bench_io.println(dbg.vbus, 2);
  bench_io.print(F("friction ff [A]: ")); bench_io.println(friction_ff_a, 3);
}

// bus voltage, measured once before the current sense takes the ADC
static void measureVbus() {
#if defined(VBUS_PIN) && !defined(BENCH_NO_VBUS_STARTUP)
  pinMode(VBUS_PIN, INPUT_ANALOG);
  float sum = 0;
  const int n = 16;
  for (int k = 0; k < n; k++) sum += analogRead(VBUS_PIN);
  // Arduino analogRead: 10 bit by default
  dbg.vbus = sum / n / 1023.0f * 3.3f * VBUS_GAIN;
  bench_io.print(F("Vbus measured [V]: "));
  bench_io.println(dbg.vbus, 2);
  if (fabsf(dbg.vbus - SUPPLY_VOLTAGE) > VBUS_TOLERANCE * SUPPLY_VOLTAGE) {
    bench_io.print(F("WARNING: Vbus differs from SUPPLY_VOLTAGE = "));
    bench_io.println(SUPPLY_VOLTAGE, 1);
  }
#else
  dbg.vbus = NAN;
#endif
}

// XA<s>: running offset tracking (test). A current sense offset (da, db) is a vector fixed in the stator: the
// current loop puts it, opposite, into the real current, which makes a torque ripple at the electrical frequency
// (the real iq ripples by the offset projected on the q axis). The velocity PI fights that ripple, so its current
// setpoint correlates with sin / cos of the electrical angle. Hall angle errors only change the torque at second
// order. A slow integrator moves the offsets until the correlation is zero. Closed loop velocity / angle only,
// above 5 rad/s electrical (the filter spans several periods).
static float offtrack_tau = 0;            // integrator time constant [s], 0 = off
static int offtrack_src = 0;              // correlated signal: 0 velocity PI current setpoint, 1 SV5 observer disturbance
static uint32_t offtrack_nsec = 0;
static float offtrack_s = 0, offtrack_c = 0, offtrack_da = 0, offtrack_db = 0;  // correlations [A], total shift [A]
static float offtrack_pa = 0, offtrack_pb = 0, offtrack_ua = 0, offtrack_ub = 0;  // + mean phase voltages [V]
static uint32_t offtrack_us = 0;
static const float OFFTRACK_FILTER_S = 2.0f;
static const float OFFTRACK_MAX_A = 0.1f;  // [A] limit of the total shift
#ifndef OFFTRACK_SIGN
#define OFFTRACK_SIGN 1.0f
#endif
static void offsetTracking() {
#ifdef SIM_STEPPER
  return;  // XA: three phase low side sense only
#endif
  uint32_t now = micros();
  float dt = (now - offtrack_us) * 1e-6f;
  offtrack_us = now;
  if (!motor.enabled || isOpenLoop() || motor.controller == MotionControlType::torque || dt <= 0 || dt > 0.01f) return;
  if (fabsf(motor.shaft_velocity * motor.pole_pairs) < 5.0f) return;
  float sn, cs;
  _sincos(motor.electrical_angle, &sn, &cs);
  float k = dt / OFFTRACK_FILTER_S;
  {
    offtrack_s += (2.0f * motor.current_sp * sn - offtrack_s) * k;
    offtrack_c += (2.0f * motor.current_sp * cs - offtrack_c) * k;
  }
#ifndef SIM_STEPPER
  float cm = (motor.Ua + motor.Ub + motor.Uc) / 3.0f;
  offtrack_ua += (motor.Ua - cm - offtrack_ua) * k;
  offtrack_ub += (motor.Ub - cm - offtrack_ub) * k;
#endif
  if (offtrack_tau <= 0) return;
  // setpoint ripple = projection on the q axis (-sin, cos) of the stator vector to remove: alpha s, beta c ... signs
  // checked on the virtual bench (test_native/benchfw), mapped to the measured phases a, b (c = -a - b)
  // source 1 (true disturbance: deficit d = -sin(th) da_alpha + cos(th) da_beta, so da_alpha = -2<d sin>,
  // da_beta = 2<d cos>) has the opposite sign of source 0: the soft velocity PI answers the ripple ~180 deg late
  float sg = (offtrack_src == 1) ? -OFFTRACK_SIGN : OFFTRACK_SIGN;
  float dal = sg * offtrack_s * dt / offtrack_tau, dbe = -sg * offtrack_c * dt / offtrack_tau;
  offtrack_pa += dal; offtrack_pb += -0.5f * dal + _SQRT3_2 * dbe;  // measured - real [A], not applied yet
  // the offsets are ADC volts (~1.65 V): per-loop steps are below the float resolution, apply them by 0.1 mA steps
  // never more than OFFTRACK_MAX_A in total (a wrong correlation phase, e.g. other velocity gains, would drift away)
  if (fabsf(offtrack_da - offtrack_pa) > OFFTRACK_MAX_A || fabsf(offtrack_db - offtrack_pb) > OFFTRACK_MAX_A) {
    offtrack_pa = offtrack_pb = 0;
    return;
  }
  if (fabsf(offtrack_pa) > 1e-4f || fabsf(offtrack_pb) > 1e-4f) {
    currentSense.offset_ia += offtrack_pa / currentSense.gain_a;
    currentSense.offset_ib += offtrack_pb / currentSense.gain_b;
    offtrack_da -= offtrack_pa; offtrack_db -= offtrack_pb;
    offtrack_pa = offtrack_pb = 0;
  }
}

// XO: re-centre the current sense offsets while the motor is enabled in open loop at 0 V (DB0, MC4, MT0, ME1):
// the real current is 0 there, so the mean measured current is the offset error (drift since start-up).
static void trimOffsets() {
  if (!(motor.enabled && isOpenLoop() && motor.voltage_limit <= 0.0f)) {
    bench_io.println(F("XO: enable the motor in open loop at 0 V first (DB0, MC4, MT0, ME1)"));
    return;
  }
  const int n = 2000;
  float sa = 0, sb = 0;
  for (int k = 0; k < n; k++) {
    PhaseCurrent_s c = currentSense.getPhaseCurrents();
    sa += c.a; sb += c.b;
    delayMicroseconds(100);
  }
  sa /= n; sb /= n;
  currentSense.offset_ia += sa / currentSense.gain_a;
  currentSense.offset_ib += sb / currentSense.gain_b;
  bench_io.print(F("offset error removed [A]: a ")); bench_io.print(sa, 4);
  bench_io.print(F(" b ")); bench_io.println(sb, 4);
}

// XZ: replay the library start-up calibration (LowsideCurrentSense::calibrateOffsets, private, copied here) with the
// motor disabled: driver enabled, all phases at 50 %, 2000 reads 1 ms apart, then driver disabled again. Tells
// whether the offset error seen at 0 V just after start-up comes from the method or from the start-up moment.
// XZ1: the same, after the ADC self-calibration of the library start-up (HAL_ADCEx_Calibration_Start, timers paused,
// injected conversions restarted as _driverSyncLowSide does). XZR: MCU reset (motor disabled, all STM32), for recal_test.py.
static void replayCalibration(const char* arg) {
  if (motor.enabled) {
    bench_io.println(F("XZ: disable the motor first (ME0)"));
    return;
  }
  if (arg[0] == 'R') {
    bench_io.println(F("XZR: not in this build"));
    return;
  }
  if (arg[0] == '1') {
    bench_io.println(F("XZ1: no ADC self-calibration in this build, offsets only"));
  }
#ifdef SIM_STEPPER
  bench_io.println(F("XZ: not in the stepper build (inline current sense)"));
#else
  const float oa = currentSense.offset_ia, ob = currentSense.offset_ib;
  driver.enable();
  driver.setPwm(driver.voltage_limit / 2, driver.voltage_limit / 2, driver.voltage_limit / 2);
  const int n = 2000;
  float sa = 0, sb = 0;
  // as the library since simplefoc/Arduino-FOC PR 604: wait for the first conversion with the driver enabled (before it, the first reading is
  // the last conversion with the MOSFETs off; seen on the virtual bench with BENCH_CALIB_SAMPLES: 1 reading at +7 A,
  // +3.7 mA on the mean)
  _delay(10);
  for (int k = 0; k < n; k++) {
    _startADC3PinConversionLowSide();
    const float va = _readADCVoltageLowSide(currentSense.pinA, currentSense.params);
    const float vb = _readADCVoltageLowSide(currentSense.pinB, currentSense.params);
    sa += va;
    sb += vb;
    _delay(1);
  }
  driver.setPwm(0, 0, 0);
  driver.disable();
  currentSense.offset_ia = sa / n;
  currentSense.offset_ib = sb / n;
  // i = (v - offset) * gain: the measured currents move by -(new - old) * gain
  bench_io.print(F("XZ: offsets recalibrated, measured currents shifted [A]: a "));
  bench_io.print(-(currentSense.offset_ia - oa) * currentSense.gain_a, 4);
  bench_io.print(F(" b ")); bench_io.println(-(currentSense.offset_ib - ob) * currentSense.gain_b, 4);
#endif
}


// Voltage given to the observer (XV<Ud>,<i0>, board and virtual bench): the commanded Ualpha/Ubeta plus the dead-time
// compensation the library added minus the commutation loss of the inverter (physical shape, as measured by
// tools/charac_run.py: Ud (1 - i0 / (2|i|)) above i0, Ud |i| / (2 i0) below), per phase from the current setpoint.
// The flux observer integrates u - R i: at low speed the back-EMF (0.324 V per rad/s) is smaller than the dead-time
// error, which sets its speed floor. foc_current only, observer in parallel (not linked).
static float obsv_ud = 0, obsv_i0 = 0.09f;
static void observerUpdate() {
  if (obsv_ud <= 0 || motor.torque_controller != TorqueControlType::foc_current) { observer.update(); return; }
  float s, c;
  _sincos(motor.electrical_angle, &s, &c);  // angle of the last setPhaseVoltage (loopFOC runs after)
  // current setpoint of the last loopFOC (the library's deadtime_comp_current is only updated with the compensation on)
  DQCurrent_s q; q.d = 0; q.q = motor.current_sp;
  float i[3];
  i[0] = c * q.d - s * q.q;
  const float ib = s * q.d + c * q.q;
  i[1] = -0.5f * i[0] + _SQRT3_2 * ib;
  i[2] = -i[0] - i[1];
  float dv[3];
  for (int x = 0; x < 3; x++) {
    const float a = fabsf(i[x]);
    const float loss = obsv_ud * (a > obsv_i0 ? 1.0f - obsv_i0 / (2.0f * a) : a / (2.0f * obsv_i0));
    dv[x] = i[x] >= 0 ? -loss : loss;
  }
  const float ua = motor.Ualpha, ub = motor.Ubeta;
  motor.Ualpha = ua + (2 * dv[0] - dv[1] - dv[2]) / 3.0f;
  motor.Ubeta = ub + (dv[1] - dv[2]) * _1_SQRT3;
  observer.update();
  motor.Ualpha = ua; motor.Ubeta = ub;
}


static void doSafety(char* cmd) {
  switch (cmd[0]) {
    case 'T': if (hasArg(cmd + 1)) run_timeout_s = (uint32_t)atol(cmd + 1); break;
    case 'I': if (hasArg(cmd + 1)) overcurrent_a = (float)atof(cmd + 1); break;
    case 'S': if (hasArg(cmd + 1)) overspeed_rad_s = (float)atof(cmd + 1); break;  // XS8: overspeed cut [rad/s], 0 = off
    case 'H': if (hasArg(cmd + 1)) heartbeat_on = atoi(cmd + 1) ? 1 : 0; break;
    case 'C': fault = 0; break;
    case 'F': if (hasArg(cmd + 1)) friction_ff_a = (float)atof(cmd + 1); break;  // XF0.3: friction feed-forward [A]
    case 'W': if (hasArg(cmd + 1)) ff_vel_user = (float)atof(cmd + 1);  // XW2: velocity feed-forward [rad/s]
      bench_io.print(F("velocity feed-forward [rad/s]: ")); bench_io.println(ff_vel_user, 3);
      return;
    case 'Q': if (hasArg(cmd + 1)) ff_iq_user = (float)atof(cmd + 1);  // XQ0.2: q current feed-forward [A]
      bench_io.print(F("q current feed-forward [A]: ")); bench_io.println(ff_iq_user, 3);
      return;
    case 'U': if (hasArg(cmd + 1)) ff_uq_user = (float)atof(cmd + 1);  // XU0.5: q voltage feed-forward [V]
      bench_io.print(F("q voltage feed-forward [V]: ")); bench_io.println(ff_uq_user, 3);
      return;
    case 'J':  // XJ0.5: d axis current target [A] in closed loop foc_current, within the current limit (0 when disabled)
      if (hasArg(cmd + 1)) id_target_a = _constrain((float)atof(cmd + 1), -motor.current_limit, motor.current_limit);
      bench_io.print(F("id target [A]: ")); bench_io.println(id_target_a, 3);
      return;
    case 'M': {  // XM<volt>[,<comp V>]: characteriseMotor(volt) as the SimpleFOC command MFP, optionally with the
                 // dead-time compensation forced along +d (the measurement only applies positive d voltages; loopFOC,
                 // which normally gives the current direction, does not run during the measurement)
      float v = hasArg(cmd + 1) ? (float)atof(cmd + 1) : 0.8f;
      const char* c2 = strchr(cmd + 1, ',');
      float comp = c2 ? (float)atof(c2 + 1) : 0.0f;
      if (comp != 0.0f) bench_io.println(F("no dead-time compensation in this build: measured without"));
      int res = motor.characteriseMotor(v);   // BLDCMotor: correction factor 1.5, as MFP
      bench_io.print(F("characterise: result ")); bench_io.print(res);
      bench_io.print(F(", R [Ohm] ")); bench_io.print(motor.phase_resistance, 4);
      bench_io.print(F(", Ld [mH] ")); bench_io.print(motor.axis_inductance.d * 1000.0f, 4);
      bench_io.print(F(", Lq [mH] ")); bench_io.println(motor.axis_inductance.q * 1000.0f, 4);
      return;
    }
    case 'V':  // XV<Ud>,<i0>: observer voltage with the dead-time loss (virtual bench), XV0 off, XV print
      if (hasArg(cmd + 1)) {
        obsv_ud = (float)atof(cmd + 1);
        const char* c2 = strchr(cmd + 1, ',');
        if (c2) obsv_i0 = (float)atof(c2 + 1);
      }
      bench_io.print(F("observer dead-time loss Ud ")); bench_io.print(obsv_ud, 3);
      bench_io.print(F(" V, i0 ")); bench_io.print(obsv_i0, 3); bench_io.println(F(" A"));
      return;
    case 'D':  // XD<wc>,<wo>,<b0>: ADRC velocity control (virtual bench), XD0 off, XD print
      if (hasArg(cmd + 1)) {
        adrc_wc = (float)atof(cmd + 1);
        const char* c2 = strchr(cmd + 1, ',');
        if (c2) { adrc_wo = (float)atof(c2 + 1); const char* c3 = strchr(c2 + 1, ','); if (c3) adrc_b0 = (float)atof(c3 + 1); }
        adrc_run = false;
      }
      adrcPrint();
      return;
    case 'L':  // XL<Tf>: current low pass filter time constant [s] (virtual bench, default CURRENT_LPF_TF), XL print
      if (hasArg(cmd + 1)) motor.LPF_current_q.Tf = motor.LPF_current_d.Tf = (float)atof(cmd + 1);
      bench_io.print(F("current LPF Tf ")); bench_io.println(motor.LPF_current_q.Tf, 5);
      return;
    case 'K':  // XK0..XK3: voltage feed-forward mode (see ff_mode)
      if (hasArg(cmd + 1)) ff_mode = atoi(cmd + 1);
      if (ff_mode < 0 || ff_mode > 3) ff_mode = 0;
      if (ff_mode == 0) motor.feed_forward_voltage = {0.0f, 0.0f};
      bench_io.print(F("voltage feed-forward mode: ")); bench_io.println(ff_mode);
      return;
    case 'R':  // XR1 / XR0: plain SimpleFOC limits and torque modes (bug reproduction) / bench behaviour
      if (hasArg(cmd + 1)) raw_simplefoc = atoi(cmd + 1) ? 1 : 0;
      bench_io.print(F("plain SimpleFOC mode: ")); bench_io.println(raw_simplefoc);
      return;
#ifdef HALL_A_PIN
    case 'G': {  // XG0 / XG7[,loops]: invalid hall state 000 / 111 for 1 (or <loops>) control loops
      int st = hasArg(cmd + 1) ? atoi(cmd + 1) : 0;
      const char* c2 = strchr(cmd + 1, ',');
      int n = c2 ? atoi(c2 + 1) : 1;
      if (st != 0 && st != 7) st = 0;
      glitch_state = st; glitch_loops = n < 1 ? 1 : (n > 100 ? 100 : n); glitch_pending = 1;
      bench_io.print(F("hall glitch: state ")); bench_io.print(st); bench_io.print(F(", loops ")); bench_io.println(glitch_loops);
      return;
    }
#endif
    case 'A':  // XA<s>[,<src>]: running offset tracking time constant (0 = off), source (0 PI setpoint, 1 SV5 observer); XA: print
      if (hasArg(cmd + 1)) {
        offtrack_tau = (float)atof(cmd + 1);
        const char* c2 = strchr(cmd + 1, ',');
        if (c2) { offtrack_src = atoi(c2 + 1) ? 1 : 0; offtrack_s = offtrack_c = 0; }
      }
      bench_io.print(F("offset tracking tau [s]: ")); bench_io.print(offtrack_tau, 1);
      bench_io.print(F(", source ")); bench_io.print(offtrack_src);
      bench_io.print(F(", measured currents shifted so far [A]: a ")); bench_io.print(offtrack_da, 4);
      bench_io.print(F(" b ")); bench_io.print(offtrack_db, 4);
      bench_io.print(F(", correlation [A]: sin ")); bench_io.print(offtrack_s, 4);
      bench_io.print(F(" cos ")); bench_io.print(offtrack_c, 4);
      bench_io.print(F(", mean voltage [V]: a ")); bench_io.print(offtrack_ua, 4);
      bench_io.print(F(" b ")); bench_io.println(offtrack_ub, 4);
      return;
    case 'O':  // XO: re-centre the offsets (open loop, 0 V, enabled); XO<da>,<db>: shift the measured ia, ib by da, db [A]
      if (hasArg(cmd + 1)) {
        float da = (float)atof(cmd + 1);
        const char* c2 = strchr(cmd + 1, ',');
        float db = c2 ? (float)atof(c2 + 1) : 0.0f;
        currentSense.offset_ia -= da / currentSense.gain_a;  // i = (v - offset) * gain
        currentSense.offset_ib -= db / currentSense.gain_b;
        bench_io.print(F("measured currents shifted [A]: a ")); bench_io.print(da, 4);
        bench_io.print(F(" b ")); bench_io.println(db, 4);
      } else {
        trimOffsets();
      }
      return;
    case 'Z': replayCalibration(cmd + 1); return;  // XZ / XZ1 / XZR: replay the start-up offset calibration (motor disabled)
    default: break;
  }
  printSafety();
}

static void doPing(char*) {}  // heartbeat, silent

static void doRecord(char* cmd) {
  if (cmd[0] == 'D') { rec_dump(bench_io); return; }  // RD: dump the last recording
  bool dump = true;
  if (cmd[0] == 'N') { dump = false; cmd++; }       // RN: no serial dump (read with pyOCD)
  uint32_t period = hasArg(cmd) ? (uint32_t)atol(cmd) : 1000;
  bench_io.print(F("Recording, period [us]: "));
  bench_io.println(period);
  rec_start(period, dump);
}

// ---------------------------------------------------------------------------


void bench_setup() {
#if defined(BOARD_SIM) && defined(HALL_A_PIN)
  hall.cpr = POLE_PAIRS * 6;  // simulated board: pole pairs set by the simulation after the static construction
#endif
  Serial.begin(BENCH_SERIAL_BAUD);
  SimpleFOCDebug::enable(&bench_io);
  _delay(1000);
  bench_io.println(F("FOC test bench, board: " BENCH_BOARD_NAME));
  measureVbus();

  // no position sensor linked: open loop only

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.pwm_frequency = BENCH_PWM_FREQUENCY;
#ifndef SIM_STEPPER
  driver.dead_zone = DEAD_ZONE;
#endif
#ifdef DRIVER_VOLTAGE_LIMIT_RATIO
  driver.voltage_limit = SUPPLY_VOLTAGE * DRIVER_VOLTAGE_LIMIT_RATIO;
#endif
  driver.init();
  motor.linkDriver(&driver);

  // current sense: the phases are wired to known pins, the alignment of initFOC is optional (parameter fw_csalign)
  currentSense.linkDriver(&driver);
#ifdef CS_CALIBRATE_DRIVER_ENABLED
#ifndef CS_CALIBRATE_DRIVER_ON
#define CS_CALIBRATE_DRIVER_ON true  // simulated board: a parameter (include/board_sim.h)
#endif
  // offsets measured with the low side MOSFETs switching (current sense init sets all phases to 50 %: 0 V)
  if (CS_CALIBRATE_DRIVER_ON) driver.enable();
#endif
  currentSense.init();
#ifdef CS_CALIBRATE_DRIVER_ENABLED
  if (CS_CALIBRATE_DRIVER_ON) driver.disable();
#endif
  currentSense.skip_align = !sim_cs_align;
  motor.linkCurrentSense(&currentSense);

  motor.voltage_sensor_align = ALIGN_VOLTAGE;  // used by the dead-time calibration to align the rotor
  motor.voltage_limit = FOC_VOLTAGE_LIMIT;     // used for the current PI limits in init()
  motor.current_limit = CURRENT_LIMIT;
  motor.velocity_limit = VELOCITY_LIMIT;

  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::velocity_openloop;
#ifdef MOTION_DOWNSAMPLE
  // move() (angle/velocity reading, outer loops) only every MOTION_DOWNSAMPLE+1 loopFOC
  motor.motion_downsample = MOTION_DOWNSAMPLE;
#endif
  motor.LPF_current_q.Tf = CURRENT_LPF_TF;
  motor.LPF_current_d.Tf = CURRENT_LPF_TF;


  dbg.magic = DBG_MAGIC;
  // observer in parallel (not linked): no alignment needed, angle of the flux = rotor d axis
  observer.init();
#ifdef HALL_A_PIN
  // hall sensors linked at start-up with the known alignment: initFOC does not move the motor
  hall.init();
  hall.enableInterrupts(hallA, hallB, hallC);
  motor.linkSensor(&smooth);
  motor.zero_electric_angle = SENSOR_ZERO_ANGLE;
  motor.sensor_direction = SENSOR_DIRECTION;
#endif
#ifdef OBSERVER_LINKED
  // sensorless (simulated board): the observer drives the FOC from the start, as in the MXLEMMING example
  motor.linkSensor(&observer);
  motor.sensor_direction = Direction::CW;
  motor.zero_electric_angle = 0;
#endif
#ifdef ENCODER_A_PIN
  // initFOC looks for the index if there is one, then aligns the encoder (THE MOTOR MOVES at ALIGN_VOLTAGE during the start-up)
  encoder.quadrature = Quadrature::ON;
  encoder.pullup = Pullup::USE_EXTERN;
  encoder.index_pin = sim_enc_index ? ENCODER_INDEX_PIN : 0;
  encoder.init();
  encoder.enableInterrupts(encA, encB, encI);
  motor.linkSensor(&encoder);
#endif
#ifdef MAGNETIC_SPI_CS_PIN
  // absolute angle, direction and zero found by initFOC (THE MOTOR MOVES at ALIGN_VOLTAGE during the start-up)
  initMagnetic();
#endif

  motor.useMonitoring(bench_io);
  motor.monitor_variables = 0;  // nothing streamed by default, read dbg with pyOCD

  motor.init();
  motor.tuneCurrentController(CURRENT_BANDWIDTH);
  // sensor alignment known (hall board) or no sensor, current sense alignment skipped: the motor does not move here
  motor.initFOC();
#if defined(HALL_A_PIN) || defined(ENCODER_A_PIN) || defined(MAGNETIC_SPI_CS_PIN) || defined(OBSERVER_LINKED)
  sensor_aligned = motor.motor_status == FOCMotorStatus::motor_ready ? 1 : 0;
#endif

  motor.target = 0;
  updateVoltageLimit();
  // start disabled: in open loop the voltage/current is applied even at target 0 (heating)
  motor.disable();
  was_enabled = 0;

  command.add('M', doMotor, "motor");
  command.add('D', doDeadtime, "deadtime comp");
  command.add('X', doSafety, "safety");
  command.add('R', doRecord, "record");
  command.add('P', doPing, "ping");
#ifdef HALL_A_PIN
  command.add('S', doSensor, "sensor");
  command.add('V', doRamp, "velocity by position ramp");
#endif
  command.verbose = VerboseMode::user_friendly;
  last_rx_ms = millis();
}

// the profiled loop is bench_loop, bench_step alone (pio tests) is not profiled
static void bench_step_impl(bool profiled);
void bench_step() { bench_step_impl(false); }

static void bench_step_impl(bool profiled) {
#define LAP(part)
  updateVoltageLimit();
  // observer before loopFOC: it integrates the voltage applied during the last period (motor.Ualpha/Ubeta)
#ifndef OBSERVER_LINKED  // linked: loopFOC updates it
  if (observer_on) observerUpdate();
#endif
  LAP(P_OBS);
#ifdef HALL_A_PIN
  if (!sensor_aligned) hall.update();  // not linked to the motor yet: update it here for the S command and dbg
#endif
  // friction feed-forward in velocity mode: friction_ff_a with the sign of the velocity target (linear below
  // 0.5 rad/s so that it goes smoothly to 0 at standstill); the velocity PI only handles what is left
  if (ramp_on) {
    uint32_t now = micros();
    if (motor.enabled) {
      motor.target += ramp_v * (now - ramp_us) * 1e-6f;
      motor.feed_forward_velocity = ramp_v + ff_vel_user;
    } else {
      motor.target = motor.shaft_angle;  // keep in step while disabled: no jump when enabled again
    }
    ramp_us = now;
  } else {
    motor.feed_forward_velocity = ff_vel_user;
  }
  motor.feed_forward_current.q = ff_iq_user + ((motor.controller == MotionControlType::velocity)
      ? friction_ff_a * _constrain(motor.target / 0.5f, -1.0f, 1.0f) : 0.0f);
  motor.feed_forward_current.d = (motor.enabled && !isOpenLoop() && motor.torque_controller == TorqueControlType::foc_current)
      ? id_target_a : 0.0f;
  if (ff_mode && motor.torque_controller == TorqueControlType::foc_current && !isOpenLoop()) {
    float w = motor.shaft_velocity;
    float uq = motor.estimateBEMF(w);
    float ud = 0.0f;
    if (ff_mode >= 2) uq += motor.phase_resistance * motor.current_sp;
    if (ff_mode >= 3) {
      float we_l = w * motor.pole_pairs * PHASE_INDUCTANCE;
      ud = -we_l * motor.current.q;
      uq += we_l * motor.current.d;
    }
    motor.feed_forward_voltage.q = uq + ff_uq_user;
    motor.feed_forward_voltage.d = ud;
  } else {
    motor.feed_forward_voltage.q = ff_uq_user;
    motor.feed_forward_voltage.d = 0;
  }
#ifdef HALL_A_PIN
  if (glitch_pending) { hall_glitch_set(hall, glitch_state); glitch_left = glitch_loops; glitch_pending = 0; }
  else if (glitch_left && --glitch_left == 0) hall_glitch_restore(hall);
#endif
  motor.loopFOC();
  offsetTracking();
  LAP(P_FOC);
  motor.move();
  adrcUpdate();
  LAP(P_MOVE);
  updateDebug();
  LAP(P_DBG);
  safety();
  LAP(P_SAFETY);
  rec_update();
  LAP(P_REC);
#undef LAP
}


void bench_loop() {
  bench_step_impl(true);
  if (bench_io.available()) last_rx_ms = millis();
  command.run();
}
