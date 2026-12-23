#pragma once
// ---------------------------------------------------------------------------
// Simulated board (virtual bench): no real hardware. The power stage values are
// variables set by the simulation before setup() (page parameters), the defaults are those of the GD32F130 split
// board. Sensor chosen at build time: SIM_SENSOR_HALL, SIM_SENSOR_ENCODER, SIM_SENSOR_MAGNETIC or none (sensorless).
// ---------------------------------------------------------------------------
#define BENCH_BOARD_NAME          "simulated board"

extern float sim_supply_voltage, sim_dead_zone, sim_cs_shunt, sim_cs_gain, sim_encoder_ppr, sim_align_voltage,
    sim_current_bandwidth;
extern bool sim_cs_cal_driver, sim_enc_index, sim_cs_align;
extern bool sim_fw_blocked;  // firmware stuck in an endless loop: the simulator keeps its last outputs
extern long sim_pwm_frequency;
extern int sim_cs_pin_c, sim_pole_pairs;
// magnetic sensor: interface (0 SPI, 1 I2C, 2 analog, 3 PWM), I2C chip (1 AS5600, 2 AS5048B, 3 MT6701) and clock [Hz],
// ADC counts at the two ends of the turn, PWM frequency given to the library [Hz], PWM read by interrupt or pulseIn()
extern int sim_mag_if, sim_i2c_chip, sim_an_min, sim_an_max, sim_mag_pwm_hz;
extern long sim_i2c_hz;
extern bool sim_mag_pwm_irq;

// Motor: pole pairs of the simulated motor (the other data: config.h, replaced by the model's at the start-up)
#define POLE_PAIRS          sim_pole_pairs

// Power stage (simulation parameters)
#define SUPPLY_VOLTAGE      sim_supply_voltage   // [V] what the firmware assumes (the real bus is the model's)
#define BENCH_PWM_FREQUENCY sim_pwm_frequency    // [Hz]
#define DEAD_ZONE           sim_dead_zone        // fraction of the PWM period
#ifdef SIM_HYBRID
// hybrid stepper (SIM_HYBRID): the three PWM inputs of a three phase driver and its enable pin
#define DRIVER_PINS         PA8, PA9, PA10,   PB14
#define SIM_STEPPER_EN_A    PB14
#define SIM_STEPPER_EN_B    PB14
#elif defined(SIM_STEPPER)
// stepper (SIM_STEPPER): two H-bridges, PWM inputs 1A 1B 2A 2B, then the enable pin of each bridge
#define DRIVER_PINS         PA8, PA9, PA10, PA11,   PB14, PB15
#define SIM_STEPPER_EN_A    PB14
#define SIM_STEPPER_EN_B    PB15
#else
#define DRIVER_PINS         PA10, PB15,   PA9, PB14,    PA8, PB13
#endif

// Low side current sense: shunt (or R_ds_on) and amplifier gain, 2 or 3 measured phases (simulation parameters)
#define CS_SHUNT            sim_cs_shunt
#define CS_GAIN             sim_cs_gain
#ifdef SIM_HYBRID
// hybrid stepper: inline shunts on legs A and B, and C when 3 are measured (leg C carries both coil currents back)
#define CS_PINS             PB1, PB0, sim_cs_pin_c
#elif defined(SIM_STEPPER)
// stepper: inline shunts in series with coils A and B (amplifier not inverting: CS_GAIN > 0)
#define CS_PINS             PB1, PB0
#else
#define CS_PINS             PB1, PB0, sim_cs_pin_c
#define CS_CALIBRATE_DRIVER_ENABLED  // offsets measured with the driver enabled (needed for R_ds_on sensing)
#define CS_CALIBRATE_DRIVER_ON sim_cs_cal_driver  // parameter fw_csdrv (ESC1 shunts: off)
#endif

// Bus voltage read once at start-up
#define VBUS_PIN            PA4
#define VBUS_GAIN           31.0f
#define VBUS_TOLERANCE      0.15f

#define CURRENT_BANDWIDTH   sim_current_bandwidth  // [Hz] (simulation parameter: board header value)
#define ALIGN_VOLTAGE       sim_align_voltage  // [V] (simulation parameter: board header value)
#define DRIVER_VOLTAGE_LIMIT_RATIO 0.95f
// no TORQUE_TARGET_MAX: the torque target is limited by the current limit only (MLC), the model has no hardware to protect
#define RECORD_SAMPLES      800

#if defined(SIM_SENSOR_HALL)
// hall sensors with the known alignment of the model (same as the GD32 board)
#define HALL_A_PIN          PB11
#define HALL_B_PIN          PF1
#define HALL_C_PIN          PC14
#define SENSOR_ZERO_ANGLE   2.09f
#define SENSOR_DIRECTION    Direction::CCW
#define OBSERVER_DEFAULT_ON 0
#elif defined(SIM_SENSOR_ENCODER)
// incremental encoder (A/B quadrature): counts from the power-up position, aligned by initFOC; with an index
// (parameter enc_index_on), initFOC first turns the motor to find it
#define ENCODER_A_PIN       PB6
#define ENCODER_B_PIN       PB7
#define ENCODER_INDEX_PIN   PB8
#define ENCODER_PPR         sim_encoder_ppr
#define OBSERVER_DEFAULT_ON 0
#elif defined(SIM_SENSOR_MAGNETIC)
// magnetic angle sensor, absolute, aligned by initFOC: AS5047 on SPI, a chip on I2C (bus Wire), an analog output or a
// PWM output (sim_mag_if)
#define MAGNETIC_SPI_CS_PIN PA15
#define MAGNETIC_ANALOG_PIN PA0
#define MAGNETIC_PWM_PIN    PA1
#define OBSERVER_DEFAULT_ON 0
#else
// sensorless: the MXLEMMING observer is the motor's sensor (no alignment, no open loop start)
#define OBSERVER_LINKED
#define OBSERVER_DEFAULT_ON 1
#endif
