// Simulated MCU: the bench firmware (firmware/) and SimpleFOC compiled for the PC or the browser, the hardware
// replaced at the lowest SimpleFOC level (hardware_api: 6PWM, low side ADC), the Arduino pins and the SPI bus by the
// model of the power stage + motor (Arduino-FOC-sim, sim/model/plant.cpp). The simulated board
// (firmware/board_sim.h) sets the firmware side; the parameters below set the model side. Commands come from a
// script, the keyboard or the web page (sim_* functions). See README.md.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <map>
#include <string>
#include <random>
#include <iostream>
#include <chrono>
#include <thread>
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#endif
#include "plant.h"
#include "vscope.h"
#ifdef SIM_STEPPER
#include "stepper.h"
// Stepper build (SIM_STEPPER): the two phase stepper model of Arduino-FOC-sim (sim/model/stepper.cpp: two coils on
// two ideal H-bridges, no switching, no dead time) behind the names of the three phase Plant that the rest of this
// file and the page use: "phases" A, B, C are coil A, coil B and 0 (SIM_HYBRID: the return leg); th is the electrical angle; the bus is ideal
// (vb = vbus, the supply current is the power the bridges take divided by vbus).
class SimPlant {
 public:
  StepperPlant s;
  StepperParams& P;
  double w = 0, th = 0, iq = 0, id = 0, vb = 0, isup = 0, iq_acc = 0, i2_acc = 0, isup_acc = 0;
  long nconv = 0;
  bool scope_req = false, scope_ready = false;
  explicit SimPlant(const StepperParams& p) : s(p), P(s.P) { sync(); }
  double time() const { return s.time(); }
  // in pieces of at most one PWM period, for the time integrals (loop averages of the page)
  void advance(double dt) {
    const double end = s.time() + dt;
    while (end - s.time() > 1e-12) {
      const double h = std::min(end - s.time(), 1.0 / P.fpwm);
      s.advance(h);
      sync();
      double a, b; s.coilCurrents(a, b);
      iq_acc += iq * h; i2_acc += (a * a + b * b) * h; isup_acc += isup * h;
    }
  }
  void sync() {
    w = s.w; th = s.elAngle(); iq = s.iq(); id = s.id(); vb = P.vbus;
    double a, b; s.coilCurrents(a, b);
    isup = s.enabled() ? (s.duty(0) * a + s.duty(1) * b) : 0;  // [A] from the bus: duty x coil current per bridge
  }
  double mechAngle() const { return s.mechAngle(); }
  void phaseCurrents(double& a, double& b, double& c) const {
    s.coilCurrents(a, b);
#ifdef SIM_HYBRID
    c = -(a + b);  // three phase driver: leg C carries both coil currents back
#else
    c = 0;
#endif
  }
  int hallCode() const { return 0; }
  int encA() const { return s.encA(); }
  int encB() const { return s.encB(); }
  long encCount() const { return s.enc_count; }
};
#else
struct SimPlant : Plant {
  using Plant::Plant;
  long encCount() const { return enc_count; }
};
#endif
#include "bench.h"
#include <SPI.h>
#include <Wire.h>
#include "drivers/hardware_api.h"
#include "current_sense/hardware_api.h"
void bench_sim_add_turns(long n);  // bench.cpp (BENCH_SIMULATOR, hall builds)
#include <deque>
#undef min
#undef max

void setup();
void loop();

// ---------------------------------------------------------------- configuration
// Board profile: what the firmware headers do not say (loop time, switching delays, sensing noise, real Vbus).
// GD32F130 split board (also the defaults of the simulated board, whose power stage values are parameters): loop measured 2026-11-18 (219 us observer off, 286 on); R_ds_on sensing on 2 phases,
// noisy (+-0.8 A), reads ~0.2 V high with the MOSFETs off; effective dead time 1.75 x the programmed one (tsw fitted)
#define SIM_BOARD "sim"
#define SIM_LOOP_US 219
#define SIM_LOOP_OBS_US 286
#define SIM_TSW 0.75e-6
#define SIM_COSS 5e-9
#define SIM_VBUS 25.8
#define SIM_NOISE 0.20  // fitted: residual rms in open loop 1.8 V as on the bench (noise_check.py)
#define SIM_ADC_OFF_SHIFT 0.2
#define SIM_RDS_SENSE 1  // current sensed across the low side MOSFETs: R_ds_on = the sense resistance
#define SIM_RDS 0.008   // = CS_SHUNT of the board file
// bus capacitance: estimate (hoverboard boards: large electrolytics), not measured
#define SIM_CBUS 1000e-6

#ifndef SIM_R
#define SIM_R 0.48  // fitted on the GD32F130 bench (calibration ~0.50)
#endif
#ifndef SIM_KV
#define SIM_KV 17
#endif
#ifndef SIM_LD
#define SIM_LD 0.36858e-3
#endif
#ifndef SIM_LQ
#define SIM_LQ 0.36858e-3
#endif
#ifndef SIM_HALL_ERR
#define SIM_HALL_ERR 0, 0, 0, 0, 0, 0, 0
#endif
static const double sim_hall_err[7] = {SIM_HALL_ERR};
#ifndef SIM_MECH
#define SIM_MECH 0.01, 0.05, 0.002  // estimates, not measured (GD32F130 board, ESC1)
#endif
#ifndef SIM_OFFS
#define SIM_OFFS 0, 0
#endif
#ifndef SIM_COG
#define SIM_COG 0, 270  // cogging amplitude [Nm] and periods per turn (27 slots / 30 poles), none by default
#endif
#ifndef SIM_HJIT
#define SIM_HJIT 0
#endif
#ifndef SIM_GAINS
#define SIM_GAINS 0, 0
#endif
#ifndef SIM_VBUS_READ
#define SIM_VBUS_READ 1, 0
#endif
#ifndef SIM_ADC_EMPTY
#define SIM_ADC_EMPTY 0  // web page (plain dev library, without the fix of simplefoc/Arduino-FOC PR 604): previous behaviour kept
#endif
static const double sim_mech[3] = {SIM_MECH}, sim_offs[2] = {SIM_OFFS}, sim_cog[2] = {SIM_COG}, sim_gains[2] = {SIM_GAINS}, sim_vbus_read[2] = {SIM_VBUS_READ};
#ifndef SIM_LOOP_COMP_US
#define SIM_LOOP_COMP_US 0
#endif
typedef std::map<std::string, double> Cfg;
static Cfg cfg = {
    // firmware loop period [us] (board profile), duration of `@` steps
    {"loop_us", SIM_LOOP_US}, {"loop_obs_us", SIM_LOOP_OBS_US}, {"loop_comp_us", SIM_LOOP_COMP_US},
    // loop time jitter: each loop lasts loop_us x (1 + u), u uniform in +-loop_jit (0: exactly periodic; a loop time
    // that is a multiple of the PWM period then samples the same point of the period every loop, which no MCU does)
    {"loop_jit", 0}, {"us_call", 0}, {"us0", 0},
    // R_ds_on boards (current read across the low side MOSFETs): 1 = the MOSFET resistance is the sense resistance of
    // the firmware, one value (board files: rds = CS_SHUNT; simulated board: the firmware is given rds); 0 = a shunt
    {"rds_sense", SIM_RDS_SENSE},
    // plant (same keys as plant.h)
    {"R", SIM_R}, {"Ld", SIM_LD}, {"Lq", SIM_LQ}, {"kv", SIM_KV}, {"pp", 15}, {"rds", SIM_RDS}, {"tsw", SIM_TSW}, {"coss", SIM_COSS}, {"vf", 0.8}, {"vbus", SIM_VBUS}, {"noise", SIM_NOISE}, {"seed", 12345},
    // bus: capacitance, supply + leads resistance, current the supply absorbs (lab supply: 0), supply current limit
    {"cbus", SIM_CBUS}, {"rsup", 0.1}, {"isink", 0}, {"isrc", 0},
    // saturation (L drop at isat), back-EMF harmonics 5 and 7, current sense settling time constant [s]
    // stepper build (SIM_STEPPER): coil inductance [H], torque constant [N m/A], detent torque [N m]
    {"L", 3.0e-3}, {"kt", 0.209}, {"det", 0.02},
    {"lsat", 0}, {"isat", 10}, {"h5", 0}, {"h7", 0}, {"tset", 0},
    // per leg (half-bridge A, B, C) differences of the gate drive (plant.h): extra dead time [s] and edge shift [s]
    {"dta", 0}, {"dtb", 0}, {"dtc", 0}, {"dsa", 0}, {"dsb", 0}, {"dsc", 0},
    // ADC sampling (plant.h): sampling point (fraction of the period, 1 = top of the carrier), sampling window [s],
    // delay between conversions [s], sample-and-hold time constant [s], switching transient [A] and its decay [s]
    {"adc_sp", 1}, {"adc_tsamp", 0}, {"adc_tconv", 0}, {"adc_tau", 0}, {"adc_ring", 0}, {"adc_ring_t", 1e-6},
    // amplifier rail read by a window past the compare edge [A]: 0 = from adc_mid, CS_SHUNT, CS_GAIN; < 0 flips the sign
    {"adc_rail", 0},
    {"J", sim_mech[0]}, {"B", sim_mech[2]}, {"tc", sim_mech[1]}, {"ts", 0}, {"vs", 0.05}, {"tl", 0}, {"tload", 0}, {"cog", sim_cog[0]}, {"ncog", sim_cog[1]}, {"cogph", 0},
    {"hoff", sim_hall_err[0]}, {"hea", sim_hall_err[1]}, {"heb", sim_hall_err[2]}, {"hec", sim_hall_err[3]},
    {"hda", sim_hall_err[4]}, {"hdb", sim_hall_err[5]}, {"hdc", sim_hall_err[6]}, {"hhyst", 0}, {"hjit", SIM_HJIT}, {"th0", 20},
    // current sense: offset / gain errors appearing after the start-up offset calibration [A], [-]
    {"offa", sim_offs[0]}, {"offb", sim_offs[1]}, {"gaina", sim_gains[0]}, {"gainb", sim_gains[1]},
    // run time bus voltage read: true = vbus_k x read + vbus_off (board divider and input diode; 1, 0 = exact)
    {"vbus_k", sim_vbus_read[0]}, {"vbus_off", sim_vbus_read[1]},
    // firmware side of the simulated board (include/board_sim.h), applied at the start-up: supply voltage the
    // firmware assumes, PWM frequency, dead zone (fraction of the period), sense resistor, amplifier gain
    // (inverting), measured phases (2 or 3), encoder lines
    {"fw_vsup", 26}, {"pwm", 16000}, {"dz", 0.01335}, {"shunt", 0.008}, {"csgain", 2.5}, {"csn", 2}, {"ppr", 1024},
    // encoder with an index (0: none) and its place, turns after the power-up position; current sense alignment by initFOC
    {"enc_index_on", 0}, {"enc_index", 0.3}, {"fw_csalign", 0},
    // current amplifier of phase C wired the wrong way round (three measured phases)
    {"csc_rev", 0},
    // magnetic sensor (sim/magnetic.h of Arduino-FOC-sim), interface of the magnetic builds: 0 SPI (AS5047), 1 I2C,
    // 2 analog output, 3 PWM output. I2C: chip 1 AS5600, 2 AS5048B, 3 MT6701, bus clock [Hz]. Analog: ADC bits, noise of
    // one reading [counts sd], time of one analogRead() [us]. PWM (AS5600): nominal frequency, the one the library is
    // given [Hz], error of the chip's clock [-] (exactly nominal: a library defect, 0.1 rad/s off), read by interrupt (1)
    // or by pulseIn() (0). The time of a reading adds to the loop time (loop_us).
    {"mag_if", 0}, {"i2c_chip", 1}, {"i2c_hz", 100000}, {"an_bits", 10}, {"an_noise", 0}, {"an_us", 20},
    {"mag_pwm_hz", 920}, {"mag_pwm_err", -0.0005}, {"mag_pwm_irq", 1}, {"sensor_rev", 0},
    // eddy currents (plant.h): fraction of Ld / Lq that vanishes at high frequency, corner frequency [Hz]
    {"ed", 0}, {"eq", 0}, {"fe", 3000},
    // magnetic sensor: where its zero is on the rotor [turns], once-per-turn error of an off-centre magnet
    // [rad el. of the shaft angle] and its phase [rad]
    {"mag_offset", 0.1}, {"mag_ecc", 0}, {"mag_ecc_ph", 0},
    // board header constants: ALIGN_VOLTAGE [V], CURRENT_BANDWIDTH [Hz] (GD32F130 1.5 / 100, F103 0.8 / 100, ESC1 0.5 / 300)
    {"fw_align", 1.5}, {"fw_cbw", 100},
    // phase resistance the firmware is given at the start-up [Ohm], 0: the model's R (the bench boards: config.h 0.1664)
    {"fw_R", 0},
    // current sense offsets measured with the driver enabled (R_ds_on boards: 1, ESC1 shunts: 0)
    {"fw_csdrv", 1},
    // ADC: mid-scale voltage, low side off shift (R_ds_on sense reads ~0.2 V high with the MOSFETs off), 12 bit
    {"adc_mid", 1.65}, {"adc_off_shift", SIM_ADC_OFF_SHIFT}, {"adc_empty", SIM_ADC_EMPTY}, {"cs_sgna", 0}, {"cs_sgnb", 0}, {"adc_bits", 12},
    // console: time stamps on the firmware output, echo of the script commands
    {"stamp", 1}, {"echo", 1},
    // serve=<TCP port>: real time server for the Python tools (BENCH_SIM=127.0.0.1:<port>), speed = sim / wall time
    {"serve", 0}, {"speed", 1},
    // scpi=<TCP port> (with serve): virtual Rigol scope, phases to ground (vscope.h); its noise [V rms], the star
    // point of the floating motor [V] (< 0: half the bus)
    {"scpi", 0}, {"scope_noise", 0.01}, {"scope_vn", -1}};

static SimPlant* g_plant = nullptr;
int sim_pole_pairs = 15;
float sim_supply_voltage = 26, sim_dead_zone = 0.01335f, sim_cs_shunt = 0.008f, sim_cs_gain = -2.5f, sim_encoder_ppr = 1024;
float sim_align_voltage = 1.5f, sim_current_bandwidth = 100.0f;
bool sim_cs_cal_driver = true, sim_enc_index = false, sim_cs_align = false, sim_fw_blocked = false;
long sim_pwm_frequency = 16000;
int sim_cs_pin_c = _NC;
int sim_mag_if = 0, sim_i2c_chip = 1, sim_an_min = 14, sim_an_max = 1020, sim_mag_pwm_hz = 920;
long sim_i2c_hz = 100000;
bool sim_mag_pwm_irq = true;
extern BenchCurrentSense currentSense;
double simNow() { return g_plant ? g_plant->time() : 0; }

// ---------------------------------------------------------------- magnetic angle sensors
// The model of Arduino-FOC-sim (sim/magnetic.h, shared with it): AS5047 on SPI, AS5600 / AS5048B / MT6701 on I2C, analog
// and PWM outputs. It reads its parameters with C() and P() (cfg above; pins: magneticPins()) and the true mechanical
// angle through g_m, and lets time pass with advance().
struct MagModel {
  double time() const { return g_plant->time(); }
  double angle() const { return g_plant->mechAngle(); }
};
static MagModel g_mag_model;
static MagModel* g_m = nullptr;  // set with the motor model
static double C(const char* k, double d) { auto it = cfg.find(k); return it == cfg.end() ? d : it->second; }
static int P(const char* k) { return (int)C(k, -1000); }  // pin number, -1000: not wired
static std::map<int, void (*)()> g_isr;
static std::map<int, int> g_out;
static bool g_in_isr = false;
static void advance(double s);
SPIClass SPI;
TwoWire Wire;
#include "magnetic.h"
static void pinEdge(int pin) {  // interrupt at the edge time
  auto it = g_isr.find(pin);
  g_in_isr = true;
  if (it != g_isr.end() && it->second) it->second();
  g_in_isr = false;
}
// every simulated second goes through here: the model runs on, stopped at each edge of the sensor's PWM output
static void advance(double s) {
  if (!g_plant) return;
  const double end = g_plant->time() + s;
  while (magNext() < end) {
    const double left = magNext() - g_plant->time();
    if (left > 0) g_plant->advance(left);
    while (g_plant->time() >= magNext() - 1e-12) magEvent();
    s = end - g_plant->time();
  }
  if (s > 0) g_plant->advance(s);
}
// interface chosen at the start-up (mag_if): only its pin is wired; the firmware side of it
static void magneticSetup() {
  sim_mag_if = (int)cfg["mag_if"];
#ifdef MAGNETIC_ANALOG_PIN
  if (sim_mag_if == 2) cfg["pin_mag_analog"] = MAGNETIC_ANALOG_PIN;
  if (sim_mag_if == 3) cfg["pin_mag_pwm"] = MAGNETIC_PWM_PIN;
#endif
  sim_i2c_chip = (int)cfg["i2c_chip"]; sim_i2c_hz = (long)cfg["i2c_hz"];
  // output from 14 to 1020 counts of a 10 bit ADC (the values of the library examples), the same voltages on 12 bits
  const int k = 1 << std::max(0, (int)cfg["an_bits"] - 10);
  sim_an_min = 14 * k; sim_an_max = 1020 * k;
  cfg["an_lo"] = sim_an_min; cfg["an_hi"] = sim_an_max;
  sim_mag_pwm_hz = (int)cfg["mag_pwm_hz"]; sim_mag_pwm_irq = cfg["mag_pwm_irq"] != 0;
  cfg["mp_freq"] = cfg["mag_pwm_hz"] * (1 + cfg["mag_pwm_err"]);
}

// ---------------------------------------------------------------- Arduino core
// Serial port of every board (built with BENCH_FORCE_SERIAL: no RTT in the simulation): input from the script /
// the server / the page, output to the console with the sim time
class SimSerial : public Stream {
 public:
  static inline std::deque<char> in;   // commands typed / read from the script
  static inline std::string out_log;   // everything the firmware printed
  static inline bool show = true, stamp = true, line_start = true;
  void out(const char* x) override {
    if (sim_fw_blocked) return;
    out_log += x;
    if (!show) return;
    for (const char* c = x; *c; c++) {
      if (line_start && stamp) printf("[%9.4f] ", simNow());
      putchar(*c);
      line_start = *c == '\n';
    }
    fflush(stdout);
  }
  int available() override { return (int)in.size(); }
  int read() override { if (in.empty()) return -1; char c = in.front(); in.pop_front(); return (unsigned char)c; }
  int peek() override { return in.empty() ? -1 : (unsigned char)in.front(); }
};
static SimSerial serial_;
Stream& Serial = serial_;
// time inside a loop (cfg us_call > 0): each micros() call made by loop() advances the model by us_call, so that the
// hall interrupts can fire between two reads of the clock of the same loop, as on the MCU (where loopFOC takes
// hundreds of us); step() then advances what is left of the loop time. 0: the whole loop runs at one instant.
static double g_us_call = 0, g_loop_used = 0;
static bool g_in_loop = false;
unsigned long micros() {
  if (!g_plant) return 0;
  if (g_in_loop && !g_in_isr && g_us_call > 0) { advance(g_us_call * 1e-6); g_loop_used += g_us_call; }
  // us0: clock at model time 0, to cross the MCU clock wraps quickly (us0=2147000000: 2^31 us after 8 min,
  // 4294000000: 2^32 after 16 min); the clock is 32 bits as on the MCU (unsigned long is 32 bits in ARCH=-m32 builds)
  static double& us0 = cfg["us0"];
  return (unsigned long)(uint32_t)(uint64_t)(g_plant->time() * 1e6 + us0);
}
unsigned long millis() { return micros() / 1000; }
#ifdef __EMSCRIPTEN__
static void blockingAdvance(double s);  // page: the time a blocking command waits is recorded too (sim_run)
#define SIM_ADVANCE(s) blockingAdvance(s)
#else
#define SIM_ADVANCE(s) advance(s)
#endif
void delay(unsigned long ms) { if (g_plant) SIM_ADVANCE(ms * 1e-3); }
void delayMicroseconds(unsigned int us) { if (g_plant) SIM_ADVANCE(us * 1e-6); }
static int self_hold = -1;
void pinMode(int, int) {}
#ifdef SIM_STEPPER
static int g_coil_en[2] = {0, 0};  // enable pins of the bridges of coils A and B
static void stepperEnable();
#endif
void digitalWrite(int pin, int v) {
  if (sim_fw_blocked) return;
#ifdef SIM_STEPPER
  if (pin == SIM_STEPPER_EN_A || pin == SIM_STEPPER_EN_B) {
    if (pin == SIM_STEPPER_EN_A) g_coil_en[0] = v != 0;
    if (pin == SIM_STEPPER_EN_B) g_coil_en[1] = v != 0;  // hybrid: the same pin
    stepperEnable();
  }
#endif
  (void)pin; (void)v;
}
// the pins the motor's hall wires are on: BENCH_SWAP_HALL_AB only swaps the firmware's inputs, not the wires
#ifdef BENCH_SWAP_HALL_AB
#define SIM_HALL_PIN_A HALL_B_PIN
#define SIM_HALL_PIN_B HALL_A_PIN
#else
#define SIM_HALL_PIN_A HALL_A_PIN
#define SIM_HALL_PIN_B HALL_B_PIN
#endif
static int g_index = 0;  // encoder index level
int digitalRead(int pin) {
#ifdef HALL_A_PIN
  if (!g_plant) return 0;
  int c = g_plant->hallCode();
  if (pin == SIM_HALL_PIN_A) return c >> 2 & 1;  // the motor's hall A / B / C wires (board pins)
  if (pin == SIM_HALL_PIN_B) return c >> 1 & 1;
  if (pin == HALL_C_PIN) return c & 1;
#endif
#ifdef ENCODER_A_PIN
  if (!g_plant) return 0;
  if (pin == ENCODER_A_PIN) return g_plant->encA();
  if (pin == ENCODER_B_PIN) return g_plant->encB();
  if (pin == ENCODER_INDEX_PIN) return g_index;
#endif
  int line;
  if (i2cPin(pin, line)) return line;
  return pin == P("pin_mag_pwm") && g_mp.level;
}
unsigned long pulseIn(int pin, int state, unsigned long timeout) {
  return g_m && pin == P("pin_mag_pwm") ? magPulseIn(state, timeout) : 0;
}
static std::mt19937 adc_rng(1);
int analogRead(int pin) {  // 10 bit as the Arduino default
#ifdef VBUS_PIN
  if (pin == VBUS_PIN && g_plant) {
    double v = g_plant->vb / VBUS_GAIN / 3.3 * 1023 + std::normal_distribution<double>(0, 0.5)(adc_rng);
    return std::max(0, std::min(1023, (int)std::lround(v)));
  }
#endif
  return g_m && pin == P("pin_mag_analog") ? magAnalog() : 0;
}
void attachInterrupt(int irq, void (*isr)(), int) { g_isr[irq] = isr; }
static void hallEdge(int k) {
#ifdef HALL_A_PIN
  const int pins[3] = {SIM_HALL_PIN_A, SIM_HALL_PIN_B, HALL_C_PIN};
  pinEdge(pins[k]);
#endif
  (void)k;
}

static void encEdge(int k) {
#ifdef ENCODER_A_PIN
  pinEdge(k == 0 ? ENCODER_A_PIN : ENCODER_B_PIN);
  // index: high during one line per mechanical turn (as sim/hal.cpp of Arduino-FOC-sim)
  const long cpr = (long)(4 * cfg["ppr"]);
  if (sim_enc_index && cpr > 0) {
    const long at = (long)(cfg["enc_index"] * cpr);
    const int idx = (((g_plant->encCount() - at) % cpr) + cpr) % cpr < 4;
    if (idx != g_index) { g_index = idx; pinEdge(ENCODER_INDEX_PIN); }
  }
#endif
  (void)k;
}

#ifndef SIM_STEPPER
// ---------------------------------------------------------------- SimpleFOC hardware_api
struct SimPwm { long freq; float dead_zone; };
static SimPwm g_pwm;
void* _configure6PWM(long pwm_frequency, float dead_zone, const int, const int, const int, const int, const int, const int) {
  if (!pwm_frequency || pwm_frequency == NOT_SET) pwm_frequency = BENCH_PWM_FREQUENCY;
  g_pwm = {pwm_frequency, dead_zone};
  // dead_zone: fraction of the PWM period (GD32 driver: dead_zone * timer clock / pwm frequency cycles, STM32
  // driver: dead_zone / pwm frequency in ns)
  g_plant->configure((double)pwm_frequency, dead_zone / (double)pwm_frequency);
  return &g_pwm;
}
// SIM_SWAP_PHASE_AB: motor phase wires A and B swapped at the board (board channel A drives motor phase B and its
// shunt reads motor phase B), to try a rewiring before doing it on a board
#ifdef SIM_SWAP_PHASE_AB
static const int sim_ph[3] = {1, 0, 2};
#else
static const int sim_ph[3] = {0, 1, 2};
#endif
void _writeDutyCycle6PWM(float dc_a, float dc_b, float dc_c, PhaseState* ps, void*) {
  if (sim_fw_blocked) return;
  float dc[3];
  dc[sim_ph[0]] = dc_a; dc[sim_ph[1]] = dc_b; dc[sim_ph[2]] = dc_c;
  g_plant->setDuty(dc[0], dc[1], dc[2]);
  int hi = 0, lo = 0;  // MOSFETs that switch: both, one side only, or none
  for (int x = 0; x < 3; x++) {
    if (ps[x] == PhaseState::PHASE_ON || ps[x] == PhaseState::PHASE_HI) hi |= 1 << sim_ph[x];
    if (ps[x] == PhaseState::PHASE_ON || ps[x] == PhaseState::PHASE_LO) lo |= 1 << sim_ph[x];
  }
  g_plant->setGates(hi, lo);
}
struct SimAdc { int pinA, pinB, pinC; long nconv0; };
static SimAdc g_adc;
void* _configureADCLowSide(const void*, const int pinA, const int pinB, const int pinC) {
  g_adc = {pinA, pinB, pinC, g_plant->nconv};
  return &g_adc;
}
void* _driverSyncLowSide(void*, void* cs_params) { return cs_params; }
void _startADC3PinConversionLowSide() {}
// ADC voltage of the last sample (top of the carrier, or the adc_* window of the plant): mid-scale + current * CS_SHUNT * gain,
// +adc_off_shift on a phase whose MOSFETs are off (driver disabled), quantised.
// adc_empty 1: 0 V until the ADC has made its first conversion after _configureADCLowSide, as the data register of the
// boards (STM32F1 / G4 injected conversions, measured: the library's first calibrateOffsets read was 0, simplefoc/Arduino-FOC PR 604); without
// it the first read returned the last sample, taken while the driver was still disabled (+adc_off_shift)
float _readADCVoltageLowSide(const int pin, const void*) {
  if (cfg["adc_empty"] != 0 && g_plant->nconv == g_adc.nconv0) return 0;
  double i = 0;
  int x = -1;
  if (pin == g_adc.pinA) x = sim_ph[0];
  else if (pin == g_adc.pinB) x = sim_ph[1];
  else if (pin == g_adc.pinC && _isset(pin)) x = sim_ph[2];
  if (x >= 0) i = x == 0 ? g_plant->adc_a : x == 1 ? g_plant->adc_b : g_plant->adc_c;
  // cs_sgna / cs_sgnb [A]: reading error that follows the sign of the current on board channel A / B (an offset seen
  // only while current flows, zero at the offset calibration), smoothed over +-30 mA
  if (pin == g_adc.pinA) i += cfg["cs_sgna"] * std::tanh(i / 0.03);
  else if (pin == g_adc.pinB) i += cfg["cs_sgnb"] * std::tanh(i / 0.03);
#ifndef SIM_CS_SHUNT_ADC
#define SIM_CS_SHUNT_ADC CS_SHUNT
#endif
  if (pin == g_adc.pinC && cfg["csc_rev"] != 0) i = -i;
  double v = cfg["adc_mid"] + i * SIM_CS_SHUNT_ADC * CS_GAIN;
  if (x >= 0 && !g_plant->phaseEnabled(x)) v += cfg["adc_off_shift"];
  double q = 3.3 / std::pow(2.0, cfg["adc_bits"]);
  v = std::max(0.0, std::min(3.3, std::round(v / q) * q));
  return (float)v;
}

#else
// ---------------------------------------------------------------- SimpleFOC hardware_api: stepper (SIM_STEPPER)
// StepperDriver4PWM: coil A between PWM 1A and 1B, coil B between 2A and 2B, coil voltage (duty 1B - duty 1A) x bus
// (the library drives 1B for a positive voltage, as Arduino-FOC-sim sim/hal.cpp); each bridge switches while its
// enable pin is high (SIM_STEPPER_EN_A / _B), otherwise the coil only conducts through the body diodes.
struct SimPwm { long freq; };
static SimPwm g_pwm;
static void stepperEnable() { if (g_plant) g_plant->s.setCoilEnable((g_coil_en[0] ? 1 : 0) | (g_coil_en[1] ? 2 : 0)); }
#ifdef SIM_HYBRID
// BLDCDriver3PWM: coil A between legs A and C, coil B between legs B and C (HybridStepperMotor)
void* _configure3PWM(long pwm_frequency, const int, const int, const int) {
  if (!pwm_frequency || pwm_frequency == NOT_SET) pwm_frequency = BENCH_PWM_FREQUENCY;
  g_pwm = {pwm_frequency};
  g_plant->s.configure((double)pwm_frequency);
  return &g_pwm;
}
void _writeDutyCycle3PWM(float a, float b, float c, void*) {
  if (sim_fw_blocked) return;
  g_plant->s.setCoils(a - c, b - c);
  stepperEnable();
}
#else
void* _configure4PWM(long pwm_frequency, const int, const int, const int, const int) {
  if (!pwm_frequency || pwm_frequency == NOT_SET) pwm_frequency = BENCH_PWM_FREQUENCY;
  g_pwm = {pwm_frequency};
  g_plant->s.configure((double)pwm_frequency);
  return &g_pwm;
}
void _writeDutyCycle4PWM(float a1, float b1, float a2, float b2, void*) {
  if (sim_fw_blocked) return;
  g_plant->s.setCoils(b1 - a1, b2 - a2);
  stepperEnable();
}
#endif
// inline current sense on both coils (hybrid: on the legs, 2 or 3 of them): mid-scale + current x shunt x gain (not inverting), the sense noise of the
// board profile (noise [A] rms), quantised on 12 bits
struct SimAdc { int pinA, pinB, pinC; };
static SimAdc g_adc;
void* _configureADCInline(const void*, const int pinA, const int pinB, const int pinC) {
  g_adc = {pinA, pinB, pinC};
  return &g_adc;
}
static std::mt19937 cs_rng(3);
float _readADCVoltageInline(const int pin, const void*) {
  double a, b, c;
  g_plant->phaseCurrents(a, b, c);
  double i = pin == g_adc.pinA ? a : pin == g_adc.pinB ? b : pin == g_adc.pinC && _isset(pin) ? c : 0;
  if (cfg["noise"] > 0) i += std::normal_distribution<double>(0, cfg["noise"])(cs_rng);
  double v = cfg["adc_mid"] + i * (double)CS_SHUNT * (double)CS_GAIN;
  double q = 3.3 / std::pow(2.0, cfg["adc_bits"]);
  v = std::max(0.0, std::min(3.3, std::round(v / q) * q));
  return (float)v;
}
#endif

// ---------------------------------------------------------------- simulation
static FILE* g_trace = nullptr;
static double g_trace_dt = 0, g_trace_next = 0;

static void traceRow() {
  double ia, ib, ic;
  g_plant->phaseCurrents(ia, ib, ic);
  fprintf(g_trace, "%.5f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.9g,%.9g\n",
          g_plant->time(), (int)dbg.enabled, (int)dbg.fault, dbg.ia, dbg.ib, dbg.ic, dbg.iq, dbg.id, dbg.uq, dbg.ud,
          dbg.electrical_angle, dbg.velocity, dbg.sensor_angle, (unsigned)dbg.hall, ia, ib, g_plant->id, g_plant->iq,
          g_plant->w, std::fmod(g_plant->th, 2 * M_PI), dbg.obs_angle,
          motor.shaft_angle, motor.target);
}

// one firmware loop: loop() then the time it takes on the MCU
static VScope* g_vscope = nullptr;  // serve mode with scpi=<port>

static void step() {
  g_us_call = cfg["us_call"]; g_loop_used = 0; g_in_loop = true;
  if (!sim_fw_blocked) loop();
  g_in_loop = false;
  double us = observer_on ? cfg["loop_obs_us"] : cfg["loop_us"];
  if (cfg["loop_jit"] > 0) {
    static std::mt19937 jit_rng(7);
    us *= 1 + cfg["loop_jit"] * std::uniform_real_distribution<double>(-1, 1)(jit_rng);
  }
  us -= g_loop_used;                            // time already spent inside the loop (us_call)
  if (us > 0) advance(us * 1e-6);
#ifndef SIM_STEPPER
  if (g_vscope) g_vscope->record(*g_plant);
#endif
  if (g_trace && g_plant->time() >= g_trace_next) { traceRow(); g_trace_next += g_trace_dt; }
}

static void runFor(double s) {
  const double end = g_plant->time() + s;
  while (g_plant->time() < end) step();
}

static void printState() {
  double ia, ib, ic;
  g_plant->phaseCurrents(ia, ib, ic);
  printf("[%9.4f] # enabled %d fault %d | dbg ia %.3f ib %.3f iq %.3f id %.3f uq %.3f ud %.3f vel %.3f hall %u | "
         "true ia %.3f ib %.3f iq %.3f id %.3f w %.3f rad/s, angle %.1f deg el. | bus %.2f V supply %.3f A\n",
         g_plant->time(), (int)dbg.enabled, (int)dbg.fault, dbg.ia, dbg.ib, dbg.iq, dbg.id, dbg.uq, dbg.ud,
         dbg.velocity, (unsigned)dbg.hall, ia, ib, g_plant->iq, g_plant->id, g_plant->w,
         std::fmod(g_plant->th, 2 * M_PI) * 180 / M_PI, g_plant->vb, g_plant->isup);
}

// plant parameters that can change while running (`set key=value`, page sliders)
#ifdef SIM_STEPPER
// stepper build: the parameters of the stepper model (stepper.h); kt torque constant [N m/A] (= back-EMF constant
// [V s/rad]), det detent torque [N m], L coil inductance [H]. The other keys of cfg (three phase model, inverter)
// do not exist for the page (sim_get NaN: not shown).
static double* plantParam(const std::string& k) {
  if (!g_plant) return nullptr;
  StepperParams& P = g_plant->P;
  std::map<std::string, double*> m = {{"R", &P.R}, {"L", &P.L}, {"kt", &P.kt}, {"det", &P.det}, {"vbus", &P.vbus},
      {"J", &P.J}, {"B", &P.B}, {"tc", &P.tc}, {"tl", &P.tl}};
  auto it = m.find(k);
  return it == m.end() ? nullptr : it->second;
}
static const char* const STEPPER_CFG[] = {"loop_us", "loop_jit", "us_call", "us0", "pp", "noise", "seed", "th0",
    "tload", "fw_vsup", "pwm", "shunt",
#ifdef SIM_HYBRID
    "csn",
#endif
    "mag_if", "i2c_chip", "i2c_hz", "an_bits", "an_noise", "an_us", "mag_pwm_hz", "mag_pwm_err", "mag_pwm_irq", "sensor_rev", "csgain", "ppr", "enc_index_on", "enc_index", "mag_offset", "mag_ecc", "mag_ecc_ph", "fw_align", "fw_cbw",
    "fw_R", "adc_mid", "adc_bits", "stamp", "echo", "serve", "speed", "R", "L", "kt", "det", "vbus", "J", "B", "tc", "tl"};
static bool stepperKey(const std::string& k) { for (const char* x : STEPPER_CFG) if (k == x) return true; return false; }
static bool setPlant(const std::string& k, double v) {
  if (sim_magnetic_fault(k.c_str(), v)) return true;  // i2c_lost, i2c_stuck, pwm_lost, pwm_late (magnetic.h)
  if (double* p = plantParam(k)) {
    *p = v;
    if (cfg.count(k)) cfg[k] = v;
    return true;
  }
  if (stepperKey(k) && cfg.count(k)) { cfg[k] = v; return true; }
  return false;
}
static bool getParam(const std::string& k, double& v) {
  if (double* p = plantParam(k)) { v = *p; return true; }
  if (stepperKey(k) && cfg.count(k)) { v = cfg[k]; return true; }
  return false;
}
// firmware KV that gives the model's back-EMF: StepperMotor::estimateBEMF = vel / (KV sqrt 2) / (2 pi / 60)
static double stepperKV(double kt) { return 60.0 / (2 * M_PI * kt * std::sqrt(2.0)); }
static void startFirmware() {
  StepperParams sp;
  sp.vbus = cfg["vbus"]; sp.fpwm = cfg["pwm"]; sp.pp = (int)cfg["pp"]; sp.R = cfg["R"]; sp.L = cfg["L"];
  sp.kt = cfg["kt"]; sp.det = cfg["det"]; sp.J = cfg["J"]; sp.B = cfg["B"]; sp.tc = cfg["tc"]; sp.tl = cfg["tl"];
  sp.tload = cfg["tload"]; sp.th0 = cfg["th0"] * M_PI / 180;
  sim_supply_voltage = (float)cfg["fw_vsup"]; sim_pwm_frequency = (long)cfg["pwm"];
  sim_cs_shunt = (float)cfg["shunt"]; sim_cs_gain = (float)cfg["csgain"];  // inline amplifier, not inverting
  sim_encoder_ppr = (float)cfg["ppr"]; sim_enc_index = cfg["enc_index_on"] != 0;
  magneticSetup();
  sim_align_voltage = (float)cfg["fw_align"]; sim_current_bandwidth = (float)cfg["fw_cbw"];
  sim_cs_pin_c = cfg["csn"] >= 3 ? PA5 : _NC;  // hybrid only
  currentSense = InlineCurrentSense(CS_SHUNT, CS_GAIN, CS_PINS);  // constructed before these values were known
  motor.phase_resistance = (float)(cfg["fw_R"] > 0 ? cfg["fw_R"] : cfg["R"]);
  motor.axis_inductance = {(float)cfg["L"], (float)cfg["L"]};
  motor.phase_inductance = (float)cfg["L"];
  motor.KV_rating = (float)stepperKV(cfg["kt"]);
  sim_pole_pairs = (int)cfg["pp"];
  motor.pole_pairs = sim_pole_pairs;
  observer.flux_linkage = 60 / (_SQRT3 * _PI * motor.KV_rating * motor.pole_pairs * 2);  // as its constructor
#ifdef ENCODER_A_PIN
  encoder.cpr = ENCODER_PPR;
  sp.ppr = ENCODER_PPR;
#endif
  g_plant = new SimPlant(sp);
  g_m = &g_mag_model;
  g_plant->s.onEnc = encEdge;
  SimSerial::stamp = cfg["stamp"] != 0;
  setup();
}
#else
static double* plantParam(const std::string& k) {
  if (!g_plant) return nullptr;  // before the start-up: the cfg values (board profile)
  PlantParams& P = g_plant->P;
  std::map<std::string, double*> m = {{"R", &P.R}, {"Ld", &P.Ld}, {"Lq", &P.Lq}, {"kv", &P.kv}, {"rds", &P.rds},
      {"tsw", &P.tsw}, {"dta", &P.dta}, {"dtb", &P.dtb}, {"dtc", &P.dtc}, {"dsa", &P.dsa}, {"dsb", &P.dsb}, {"dsc", &P.dsc}, {"coss", &P.coss}, {"vf", &P.vf}, {"vbus", &P.vbus}, {"noise", &P.noise}, {"J", &P.J},
      {"B", &P.B}, {"tc", &P.tc}, {"ts", &P.ts}, {"vs", &P.vs}, {"tl", &P.tl}, {"cog", &P.cog}, {"ncog", &P.ncog}, {"cogph", &P.cogph},
      {"offa", &P.offa}, {"offb", &P.offb}, {"gaina", &P.gaina}, {"gainb", &P.gainb}, {"hoff", &P.hoff},
      {"hea", &P.hea}, {"heb", &P.heb}, {"hec", &P.hec}, {"hda", &P.hda}, {"hdb", &P.hdb}, {"hdc", &P.hdc}, {"hhyst", &P.hhyst}, {"hjit", &P.hjit}, {"cbus", &P.cbus}, {"rsup", &P.rsup},
      {"isink", &P.isink}, {"isrc", &P.isrc}, {"lsat", &P.lsat}, {"isat", &P.isat}, {"h5", &P.h5}, {"h7", &P.h7},
      {"ed", &P.ed}, {"eq", &P.eq}, {"fe", &P.fe},
      {"tset", &P.tset}, {"adc_sp", &P.adc_sp}, {"adc_tsamp", &P.adc_tsamp}, {"adc_tconv", &P.adc_tconv},
      {"adc_tau", &P.adc_tau}, {"adc_ring", &P.adc_ring}, {"adc_ring_t", &P.adc_ring_t}, {"adc_rail", &P.adc_rail}};
  auto it = m.find(k);
  return it == m.end() ? nullptr : it->second;
}
static bool setPlant(const std::string& k, double v) {
  if (sim_magnetic_fault(k.c_str(), v)) return true;  // i2c_lost, i2c_stuck, pwm_lost, pwm_late (magnetic.h)
  if (double* p = plantParam(k)) {
    *p = v;
    if (k == "tsw") g_plant->retime();
    if (cfg.count(k)) cfg[k] = v;  // kept for a restart
    return true;
  }
  PlantParams& P = g_plant->P;
  if (k == "brake") { P.brake = v != 0; return true; }
  if (k == "locked") { P.locked = v != 0; if (P.locked) g_plant->w = 0; return true; }
  if (cfg.count(k)) { cfg[k] = v; return true; }  // loop_us, adc_*, ...
  return false;
}
static bool getParam(const std::string& k, double& v) {
  if (double* p = plantParam(k)) { v = *p; return true; }
  if (k == "L" || k == "kt" || k == "det") return false;  // stepper model only
  if (cfg.count(k)) { v = cfg[k]; return true; }
  return false;
}

// model from cfg, then the firmware start-up (setup(): ~4 s of sim time)
static void startFirmware() {
  PlantParams pp;
  pp.R = cfg["R"]; pp.Ld = cfg["Ld"]; pp.Lq = cfg["Lq"]; pp.kv = cfg["kv"]; pp.rds = cfg["rds"]; pp.tsw = cfg["tsw"]; pp.coss = cfg["coss"]; pp.vf = cfg["vf"]; pp.vbus = cfg["vbus"];
  pp.cbus = cfg["cbus"]; pp.rsup = cfg["rsup"]; pp.isink = cfg["isink"]; pp.isrc = cfg["isrc"];
  pp.dta = cfg["dta"]; pp.dtb = cfg["dtb"]; pp.dtc = cfg["dtc"]; pp.dsa = cfg["dsa"]; pp.dsb = cfg["dsb"]; pp.dsc = cfg["dsc"];
  pp.lsat = cfg["lsat"]; pp.isat = cfg["isat"]; pp.h5 = cfg["h5"]; pp.h7 = cfg["h7"]; pp.ed = cfg["ed"]; pp.eq = cfg["eq"]; pp.fe = cfg["fe"]; pp.tset = cfg["tset"];
  pp.adc_sp = cfg["adc_sp"]; pp.adc_tsamp = cfg["adc_tsamp"]; pp.adc_tconv = cfg["adc_tconv"]; pp.adc_tau = cfg["adc_tau"];
  pp.adc_ring = cfg["adc_ring"]; pp.adc_ring_t = cfg["adc_ring_t"];
  pp.noise = cfg["noise"]; pp.seed = (uint32_t)cfg["seed"]; pp.J = cfg["J"]; pp.B = cfg["B"]; pp.tc = cfg["tc"]; pp.ts = cfg["ts"]; pp.vs = cfg["vs"];
  pp.tl = cfg["tl"]; pp.tload = cfg["tload"]; pp.cog = cfg["cog"]; pp.ncog = cfg["ncog"]; pp.cogph = cfg["cogph"];
  pp.hoff = cfg["hoff"]; pp.hea = cfg["hea"]; pp.heb = cfg["heb"]; pp.hec = cfg["hec"]; pp.hhyst = cfg["hhyst"]; pp.hjit = cfg["hjit"];
  pp.hda = cfg["hda"]; pp.hdb = cfg["hdb"]; pp.hdc = cfg["hdc"];
  pp.th0 = cfg["th0"] * M_PI / 180;
  pp.pp = (int)cfg["pp"];
  sim_supply_voltage = (float)cfg["fw_vsup"]; sim_pwm_frequency = (long)cfg["pwm"]; sim_dead_zone = (float)cfg["dz"];
  sim_cs_shunt = (float)(cfg["rds_sense"] > 0 ? cfg["rds"] : cfg["shunt"]);  // across the MOSFETs: their R_ds_on
  sim_cs_gain = -(float)cfg["csgain"]; sim_cs_pin_c = cfg["csn"] >= 3 ? PA5 : _NC;
  sim_encoder_ppr = (float)cfg["ppr"]; sim_enc_index = cfg["enc_index_on"] != 0;
  magneticSetup();
  sim_align_voltage = (float)cfg["fw_align"]; sim_current_bandwidth = (float)cfg["fw_cbw"];
  sim_cs_cal_driver = cfg["fw_csdrv"] != 0; sim_cs_align = cfg["fw_csalign"] != 0;
  currentSense = LowsideCurrentSense(CS_SHUNT, CS_GAIN, CS_PINS);  // constructed before these values were known
  // the firmware knows the motor: R, Ld, Lq, KV of the model at the start-up (changed later in the page: model only,
  // a wrong motor data set for the firmware, until "Copy to the firmware" or the next start-up)
  motor.phase_resistance = (float)(cfg["fw_R"] > 0 ? cfg["fw_R"] : cfg["R"]);
  motor.axis_inductance = {(float)cfg["Ld"], (float)cfg["Lq"]};
  motor.phase_inductance = (float)cfg["Lq"];
  motor.KV_rating = (float)cfg["kv"];
  sim_pole_pairs = (int)cfg["pp"];  // hall cpr: bench_setup()
  motor.pole_pairs = sim_pole_pairs;
  observer.flux_linkage = 60 / (_SQRT3 * _PI * motor.KV_rating * motor.pole_pairs * 2);  // as its constructor
  if (cfg["rds_sense"] > 0) pp.rds = SIM_CS_SHUNT_ADC;  // R_ds_on boards: the same resistance as the current reading
#ifdef ENCODER_A_PIN
  encoder.cpr = ENCODER_PPR;  // lines: init() multiplies by 4 (quadrature)
  pp.ppr = ENCODER_PPR;
#endif
  { const int cs[3] = {CS_PINS}; pp.adc3 = _isset(cs[2]); }  // 3 measured phases (shunt boards)
  pp.adc_rail = cfg["adc_rail"] != 0 ? cfg["adc_rail"] : cfg["adc_mid"] / std::fabs((double)SIM_CS_SHUNT_ADC * (double)CS_GAIN);
  g_plant = new SimPlant(pp);
  g_m = &g_mag_model;
  g_plant->onHall = hallEdge;
  g_plant->onEnc = encEdge;
  SimSerial::stamp = cfg["stamp"] != 0;
  setup();
  // offset / gain errors that appear after the start-up calibration (e.g. drift of the R_ds_on sensing)
  Plant& plant = *g_plant;
  plant.P.offa = cfg["offa"]; plant.P.offb = cfg["offb"]; plant.P.gaina = cfg["gaina"]; plant.P.gainb = cfg["gainb"];
}
#endif  // SIM_STEPPER

#ifndef __EMSCRIPTEN__
// ---------------------------------------------------------------- server for the Python tools (tools/board_mem.py)
// One client at a time, text protocol, one request line -> one reply line:
//   S                      symbols: "name size ..." (dbg, rec_buf, rec_n, rec_running, hall_edges, hall_edge_n,
//                          obs_log, obs_log_n, cal_buf, cal_n, cal_seq, cal_t_us, cal_info)
//   M <name> <off> <size>  memory of a firmware variable, hex
//   W <hex>                bytes to the serial input (commands)          -> "ok"
//   O                      serial output since the last O, hex
//   T                      sim time [s]
extern "C" { extern Sample rec_buf[RECORD_SAMPLES]; extern volatile int32_t rec_n; extern volatile int32_t rec_running; }
struct Sym { const char* name; const volatile void* addr; size_t size; };
static std::vector<Sym> symbols() {
  std::vector<Sym> v = {{"dbg", &dbg, sizeof dbg}, {"dbg_snap", &dbg_snap, sizeof dbg_snap},
                        {"dbg_snap_req", &dbg_snap_req, sizeof dbg_snap_req}, {"rec_buf", rec_buf, sizeof rec_buf},
                        {"rec_n", &rec_n, sizeof rec_n}, {"rec_running", &rec_running, sizeof rec_running}};
  return v;
}
static std::string hexOf(const volatile void* p, size_t n) {
  static const char* d = "0123456789abcdef";
  std::string h;
  const volatile uint8_t* b = (const volatile uint8_t*)p;
  for (size_t i = 0; i < n; i++) { h += d[b[i] >> 4]; h += d[b[i] & 15]; }
  return h;
}
static std::string handle(const std::string& l, size_t& out_pos) {
  char c = l.empty() ? ' ' : l[0];
  if (c == 'S') { std::string r; for (auto& y : symbols()) r += std::string(y.name) + " " + std::to_string(y.size) + " "; return r; }
  if (c == 'M') {
    char name[64]; size_t off = 0, n = 0;
    if (sscanf(l.c_str(), "M %63s %zu %zu", name, &off, &n) == 3)
      for (auto& y : symbols()) if (!strcmp(y.name, name) && off + n <= y.size) return hexOf((const volatile uint8_t*)y.addr + off, n);
    return "error";
  }
  if (c == 'P') {   // P <symbol> <offset> <hex bytes>: probe write to the firmware memory
    char name[64], hex[256]; size_t off = 0;
    if (sscanf(l.c_str(), "P %63s %zu %255s", name, &off, hex) == 3) {
      size_t n = strlen(hex) / 2;
      for (auto& y : symbols()) if (!strcmp(y.name, name) && off + n <= y.size) {
        for (size_t i = 0; i < n; i++) ((volatile uint8_t*)y.addr)[off + i] = (uint8_t)strtol(std::string(hex + 2 * i, 2).c_str(), nullptr, 16);
        return "ok";
      }
    }
    return "error";
  }
  if (c == 'W') {
    for (size_t i = 2; i + 1 < l.size(); i += 2) SimSerial::in.push_back((char)strtol(l.substr(i, 2).c_str(), nullptr, 16));
    return "ok";
  }
  if (c == 'O') { std::string& o = SimSerial::out_log; std::string r = hexOf(o.data() + out_pos, o.size() - out_pos); out_pos = o.size(); return r; }
  if (c == 'T') { char b[32]; snprintf(b, 32, "%.6f", g_plant->time()); return b; }
  return "error";
}
static int serve(int port) {
  int ls = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a{};
  a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(ls, (sockaddr*)&a, sizeof a) || listen(ls, 1)) { perror("bind"); return 1; }
  fcntl(ls, F_SETFL, O_NONBLOCK);
  printf("# serving on 127.0.0.1:%d (BENCH_SIM=127.0.0.1:%d), Ctrl-C to stop\n", port, port);
  // virtual scope (vscope.h): its own port, one client, SCPI lines
  int sls = -1, scl = -1;
  std::string srx;
#ifndef SIM_STEPPER
  if (cfg["scpi"] > 0) {
#else
  if (false) {
#endif
    static VScope vs(cfg["scope_noise"], cfg["scope_vn"]);
    g_vscope = &vs;
    sls = socket(AF_INET, SOCK_STREAM, 0);
    setsockopt(sls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in sa{};
    sa.sin_family = AF_INET; sa.sin_port = htons((int)cfg["scpi"]); sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(sls, (sockaddr*)&sa, sizeof sa) || listen(sls, 1)) { perror("bind scpi"); return 1; }
    fcntl(sls, F_SETFL, O_NONBLOCK);
    printf("# virtual scope on 127.0.0.1:%d (--ip 127.0.0.1 --scope-port %d)\n", (int)cfg["scpi"], (int)cfg["scpi"]);
  }
  fflush(stdout);
  int cl = -1;
  std::string rx;
  size_t out_pos = SimSerial::out_log.size();
  const double speed = cfg["speed"];
  auto w0 = std::chrono::steady_clock::now();
  const double s0 = g_plant->time();
  for (;;) {
    // real time: the sim waits for the wall clock (tools measure durations with time.time())
    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count() * speed;
    if (g_plant->time() - s0 > wall) std::this_thread::sleep_for(std::chrono::microseconds(200));
    else step();
    if (sls >= 0) {
      if (scl < 0) { scl = accept(sls, nullptr, nullptr); if (scl >= 0) { fcntl(scl, F_SETFL, O_NONBLOCK); srx.clear(); } }
      else {
        char sb[4096];
        ssize_t n = recv(scl, sb, sizeof sb, 0);
        if (n == 0) { close(scl); scl = -1; }
        else if (n > 0) srx.append(sb, n);
        size_t k;
        while (scl >= 0 && (k = srx.find('\n')) != std::string::npos) {
          std::string r = g_vscope->handle(srx.substr(0, k), g_plant->time());
          srx.erase(0, k + 1);
          for (size_t sent = 0; sent < r.size();) {
            ssize_t m = send(scl, r.data() + sent, r.size() - sent, MSG_NOSIGNAL);
            if (m > 0) sent += m;
            else if (m < 0 && errno != EAGAIN) break;
          }
        }
      }
    }
    if (cl < 0) {
      cl = accept(ls, nullptr, nullptr);
      if (cl >= 0) { fcntl(cl, F_SETFL, O_NONBLOCK); rx.clear(); out_pos = SimSerial::out_log.size(); printf("# client connected\n"); fflush(stdout); }
      continue;
    }
    char buf[4096];
    ssize_t n = recv(cl, buf, sizeof buf, 0);
    if (n == 0) { close(cl); cl = -1; printf("# client disconnected\n"); fflush(stdout); continue; }
    if (n > 0) rx.append(buf, n);
    size_t k;
    while ((k = rx.find('\n')) != std::string::npos) {
      std::string l = rx.substr(0, k);
      rx.erase(0, k + 1);
      std::string r = handle(l, out_pos) + "\n";
      for (size_t sent = 0; sent < r.size();) {
        ssize_t m = send(cl, r.data() + sent, r.size() - sent, MSG_NOSIGNAL);
        if (m > 0) sent += m;
        else if (m < 0 && errno != EAGAIN) break;
      }
    }
  }
}

static void usage() {
  fputs("script lines (stdin or script=<file>):\n"
        "  <command>             firmware command (ME1, MC3, MT2, D0.6, V2, ...), sent to the serial input\n"
        "  @<seconds>            run the firmware for this sim time\n"
        "  ?                     state: dbg variables and true motor state\n"
        "  set <key>=<value>     change a model parameter while running (tl, offa, J, vbus, locked, ...)\n"
        "  turns <n>             motor disabled: as if the wheel had already turned <n> revolutions (large angles)\n"
        "  trace <file> <ms>     CSV of dbg + true state every <ms> (trace off: stop)\n"
        "  # ...                 comment;   quit: stop\n", stdout);
}

int main(int argc, char** argv) {
  const char* script = nullptr;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "-h" || a == "help") { usage(); return 0; }
    auto e = a.find('=');
    if (e == std::string::npos) { fprintf(stderr, "argument key=value expected: %s\n", argv[i]); return 2; }
    std::string k = a.substr(0, e);
    if (k == "script") { script = argv[i] + e + 1; continue; }
    if (!cfg.count(k)) { fprintf(stderr, "unknown key %s\n", k.c_str()); return 2; }
    cfg[k] = strtod(a.c_str() + e + 1, nullptr);
  }
  startFirmware();
  SimPlant& plant = *g_plant;

  if (cfg["serve"] > 0) return serve((int)cfg["serve"]);
  FILE* in = script ? fopen(script, "r") : stdin;
  if (!in) { perror(script); return 2; }
  char buf[512];
  while (fgets(buf, sizeof buf, in)) {
    std::string l = buf;
    while (!l.empty() && (l.back() == '\n' || l.back() == '\r' || l.back() == ' ')) l.pop_back();
    size_t b = l.find_first_not_of(" \t");
    if (b == std::string::npos) continue;
    l = l.substr(b);
    if (l[0] == '#') continue;
    if (l == "quit" || l == "exit") break;
    if (l[0] == '@') { runFor(atof(l.c_str() + 1)); continue; }
    if (l == "?") { printState(); continue; }
    if (l.rfind("turns ", 0) == 0) {
#ifdef HALL_A_PIN
      bench_sim_add_turns(atol(l.c_str() + 6));
#else
      printf("# turns: hall builds only\n");
#endif
      continue;
    }
    if (l.rfind("set ", 0) == 0) {
      std::string kv = l.substr(4);
      auto e = kv.find('=');
      if (e == std::string::npos || !setPlant(kv.substr(0, e), atof(kv.c_str() + e + 1))) printf("# unknown: %s\n", l.c_str());
      continue;
    }
    if (l.rfind("trace", 0) == 0) {
      if (g_trace) { fclose(g_trace); g_trace = nullptr; }
      char f[256]; double ms = 1;
      if (sscanf(l.c_str(), "trace %255s %lf", f, &ms) >= 1 && strcmp(f, "off") != 0) {
        g_trace = fopen(f, "w");
        if (!g_trace) { perror(f); continue; }
        fputs("t,enabled,fault,ia,ib,ic,iq,id,uq,ud,angle,velocity,sensor_angle,hall,true_ia,true_ib,true_id,true_iq,true_w,true_angle,obs_angle,shaft_angle,target\n", g_trace);
        g_trace_dt = ms * 1e-3; g_trace_next = plant.time();
      }
      continue;
    }
    // firmware command: through the serial input, processed by the next loop(s)
    if (cfg["echo"] != 0) printf("[%9.4f] > %s\n", plant.time(), l.c_str());
    for (char c : l) SimSerial::in.push_back(c);
    SimSerial::in.push_back('\n');
    do step(); while (!SimSerial::in.empty());
  }
  if (g_trace) fclose(g_trace);
  return 0;
}
#endif  // !__EMSCRIPTEN__

#ifdef __EMSCRIPTEN__
// ---------------------------------------------------------------- browser API (web/index.html)
// One sample per firmware loop, read by the page from the wasm memory after each sim_run().
enum { S_T, S_IA, S_IB, S_IC, S_MIA, S_MIB, S_ID, S_IQ, S_MID, S_MIQ, S_UD, S_UQ, S_W, S_WEST, S_TH, S_THFOC,
       S_HALL, S_EN, S_TARGET, S_SP, S_THM, S_ANG, S_IQA, S_I2A, S_VB, S_ISUP, S_N };
static std::vector<float> g_buf;
static bool g_rec = false;  // inside sim_run: samples recorded
static bool g_rec_init = false;  // inside sim_init with a start-up worth showing: one sample per 0.5 ms
static size_t g_out_pos = 0;
static float g_status[12];
extern "C" {
EMSCRIPTEN_KEEPALIVE int sim_init(const char* kv) {  // "key=value key=value", then start-up
  std::string a = kv ? kv : "";
  size_t p = 0;
  while (p < a.size()) {
    size_t e = a.find(' ', p);
    std::string t = a.substr(p, e == std::string::npos ? std::string::npos : e - p);
    auto q = t.find('=');
    if (q != std::string::npos && cfg.count(t.substr(0, q))) cfg[t.substr(0, q)] = atof(t.c_str() + q + 1);
    if (e == std::string::npos) break;
    p = e + 1;
  }
  cfg["stamp"] = 0;
  SimSerial::show = false;
  // index search or current sense alignment: the start-up moves the motor in a way worth seeing, the page replays it
  g_rec_init = cfg["enc_index_on"] != 0 || cfg["fw_csalign"] != 0;
  startFirmware();
  g_rec_init = false;
  return (int)(g_buf.size() / S_N);
}
EMSCRIPTEN_KEEPALIVE void sim_cmd(const char* c) {
  for (const char* x = c; *x; x++) SimSerial::in.push_back(*x);
  SimSerial::in.push_back('\n');
}
}  // extern "C"
// one sample: the model and the firmware after a step from (t0, accumulators q0 e0 s0)
static void pushSample(double t0, double q0, double e0, double s0) {
    const double dt = std::max(1e-9, g_plant->time() - t0);  // loop averages: no PWM ripple folded into the sound
    double ia, ib, ic;
    g_plant->phaseCurrents(ia, ib, ic);
    float r[S_N] = {(float)g_plant->time(), (float)ia, (float)ib, (float)ic, dbg.ia, dbg.ib, (float)g_plant->id,
                    (float)g_plant->iq, dbg.id, dbg.iq, dbg.ud, dbg.uq, (float)g_plant->w, dbg.velocity,
                    (float)std::fmod(g_plant->th, 2 * M_PI), dbg.electrical_angle, (float)dbg.hall, (float)dbg.enabled,
                    motor.target, motor.current_sp,
                    (float)std::fmod(std::fmod(g_plant->th / g_plant->P.pp, 2 * M_PI) + 2 * M_PI, 2 * M_PI),
                    motor.shaft_angle, (float)((g_plant->iq_acc - q0) / dt), (float)((g_plant->i2_acc - e0) / dt),
                    (float)(g_plant->vb - g_plant->P.vbus), (float)((g_plant->isup_acc - s0) / dt)};  // bus - supply
    g_buf.insert(g_buf.end(), r, r + S_N);
}
// a command that blocks the firmware (delay() in SA / initFOC, DC, XM...): the model runs on, one sample per loop
// time, so that the page shows the motor move (it replays the samples in real time)
static void blockingAdvance(double s) {
  if (g_rec_init) {
    static double t0 = 0, q0 = 0, e0 = 0, s0 = 0;
    while (s > 1e-12) {
      const double d = std::min(s, 5e-4);
      advance(d); s -= d;
      if (g_plant->time() - t0 < 4.9e-4) continue;
      pushSample(t0, q0, e0, s0);
      t0 = g_plant->time(); q0 = g_plant->iq_acc; e0 = g_plant->i2_acc; s0 = g_plant->isup_acc;
    }
    return;
  }
  if (!g_rec) { advance(s); return; }
  const double h = cfg["loop_us"] * 1e-6;
  while (s > 1e-12) {
    const double d = std::min(s, h), t0 = g_plant->time(), q0 = g_plant->iq_acc, e0 = g_plant->i2_acc, s0 = g_plant->isup_acc;
    advance(d); s -= d;
    if (d >= 0.5 * h) pushSample(t0, q0, e0, s0);
  }
}
extern "C" {
// runs the firmware for s seconds of sim time, one sample per loop; returns the number of samples
EMSCRIPTEN_KEEPALIVE int sim_run(double s) {
  g_buf.clear(); g_rec = true;
  const double end = g_plant->time() + s;
  while (g_plant->time() < end) {
    const double t0 = g_plant->time(), q0 = g_plant->iq_acc, e0 = g_plant->i2_acc, s0 = g_plant->isup_acc;
    step();
    pushSample(t0, q0, e0, s0);
  }
  g_rec = false;
  return (int)(g_buf.size() / S_N);
}
EMSCRIPTEN_KEEPALIVE float* sim_samples() { return g_buf.data(); }
EMSCRIPTEN_KEEPALIVE int sim_stride() { return S_N; }
// firmware text printed since the last call
EMSCRIPTEN_KEEPALIVE const char* sim_output() {
  static std::string o;
  o = SimSerial::out_log.substr(g_out_pos);
  g_out_pos = SimSerial::out_log.size();
  return o.c_str();
}
// plain SimpleFOC (BENCH_NO_DEADTIME): no dead-time compensation, NaN for the page (fields hidden)
#define DT_COMP ((float)NAN)
#define DT_THR ((float)NAN)
// controller, torque mode, target, compensation, voltage limit, fault, observer, sensor aligned, sim time, vbus
EMSCRIPTEN_KEEPALIVE float* sim_status() {
  float v[12] = {(float)motor.controller, (float)motor.torque_controller, motor.target, DT_COMP,
                 motor.voltage_limit, (float)dbg.fault, (float)observer_on, (float)sensor_aligned,
                 (float)g_plant->time(), (float)g_plant->vb, (float)g_plant->P.tl, (float)dbg.enabled};
  memcpy(g_status, v, sizeof v);
  return g_status;
}
EMSCRIPTEN_KEEPALIVE int sim_set(const char* k, double v) { return setPlant(k, v) ? 1 : 0; }
// half-bridge view: record the next whole PWM period, then read it: [n, Ts, dead time (programmed + switching delay)
// / Ts, programmed / Ts, bus V, duty a b c, enable mask, ADC samples, their times a b c], then n x (t, node V a b c,
// current a b c, state a b c: 1 high side on, 0 low side on, 2 both off); 0 until the period is complete
#ifdef SIM_STEPPER
EMSCRIPTEN_KEEPALIVE void sim_scope_req() {}
EMSCRIPTEN_KEEPALIVE float* sim_scope() { return nullptr; }  // ideal H-bridges: no switching to show
#else
EMSCRIPTEN_KEEPALIVE void sim_scope_req() { if (g_plant) { g_plant->scope_req = true; g_plant->scope_ready = false; } }
EMSCRIPTEN_KEEPALIVE float* sim_scope() {
  static std::vector<float> o;
  if (!g_plant || !g_plant->scope_ready) return nullptr;
  const Plant& p = *g_plant;
  o.assign({(float)p.scope.size(), (float)p.scope_Ts, (float)p.scope_tdf, (float)(p.P.td / p.scope_Ts), (float)p.scope_vb,
            (float)p.scope_D[0], (float)p.scope_D[1], (float)p.scope_D[2], (float)p.scope_en, (float)p.scope_nadc,
            (float)p.scope_adc[0], (float)p.scope_adc[1], (float)p.scope_adc[2]});
  for (const auto& q : p.scope) o.insert(o.end(), {q.t, q.v[0], q.v[1], q.v[2], q.i[0], q.i[1], q.i[2], (float)q.st[0], (float)q.st[1], (float)q.st[2]});
  g_plant->scope_ready = false;
  return o.data();
}
#endif
// firmware state and parameters, read from the motor object (the page's Studio view shows them as a device would
// answer its commands): see the PARAMS list in web/index.html for the order
static float g_params[64];
extern float overspeed_rad_s, friction_ff_a, ff_vel_user, ff_iq_user, ff_uq_user;  // bench.cpp
EMSCRIPTEN_KEEPALIVE float* sim_params() {
  auto pid = [](float* o, PIDController& c, LowPassFilter& f) { o[0] = c.P; o[1] = c.I; o[2] = c.D; o[3] = c.output_ramp; o[4] = c.limit; o[5] = f.Tf; };
  float* o = g_params;
  o[0] = (float)motor.controller; o[1] = (float)motor.torque_controller; o[2] = motor.target; o[3] = (float)motor.enabled;
  pid(o + 4, motor.PID_velocity, motor.LPF_velocity);
  pid(o + 10, motor.P_angle, motor.LPF_angle);
  pid(o + 16, motor.PID_current_q, motor.LPF_current_q);
  pid(o + 22, motor.PID_current_d, motor.LPF_current_d);
  o[28] = (float)motor.motion_downsample; o[29] = motor.current_limit; o[30] = motor.velocity_limit; o[31] = motor.voltage_limit;
  o[32] = motor.shaft_angle; o[33] = motor.shaft_velocity; o[34] = motor.current.q; o[35] = motor.sensor_offset;
  o[36] = motor.zero_electric_angle; o[37] = motor.phase_resistance; o[38] = motor.axis_inductance.d;
  o[39] = motor.axis_inductance.q; o[40] = motor.KV_rating; o[41] = DT_COMP;
  o[42] = DT_THR; o[43] = (float)motor.foc_modulation; o[44] = motor.voltage.q; o[45] = motor.voltage.d;
  o[46] = overspeed_rad_s;  // bench safety: overspeed cut [rad/s], 0 = off (XS)
  o[47] = overcurrent_a;    // bench safety: overcurrent cut [A], 0 = off in the simulator (XI)
  o[48] = openloop_voltage; // open loop voltage amplitude [V] (DB)
  // feed-forward set by hand (XW, XQ, XU, XF) and what the library uses this loop
  o[49] = ff_vel_user; o[50] = ff_iq_user; o[51] = ff_uq_user; o[52] = friction_ff_a;
  o[53] = motor.feed_forward_velocity; o[54] = motor.feed_forward_current.q; o[55] = motor.feed_forward_voltage.q;
  return g_params;
}
// current value of a model / simulation parameter (board profile defaults included), NaN if unknown
EMSCRIPTEN_KEEPALIVE double sim_get(const char* k) { double v; return getParam(k, v) ? v : NAN; }
}
#endif
