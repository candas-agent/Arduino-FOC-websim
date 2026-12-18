#pragma once
/*
 * Test of a calibrated hall table (bench only, not a library change).
 *
 * Wraps a HallSensor and gives the rotor angle from the measured edges of each hall state (tools/hall_calib.py):
 *  - standstill: middle of the sector
 *  - moving: the transition happened on the entry edge (lower edge forward, upper edge backward), then advance with
 *    velocity * time since the transition, limited to the measured sector width.
 * The table is in the ROTOR frame (SimpleFOC convention), so use motor.zero_electric_angle = 0 and
 * motor.sensor_direction = Direction::CW with this sensor. hall_dir = the direction found by the alignment of the
 * plain hall sensor (its sector count runs this way relative to the rotor).
 */
#include <SimpleFOC.h>

// HallSensor keeps the transition timestamp protected (only SmoothingSensor is a friend): expose it for the test
class HallSensorTs : public HallSensor {
  public:
    using HallSensor::HallSensor;
    long lastTransitionUs() { return angle_prev_ts; }  // set to the last transition time by HallSensor::update()
};

// one SV5 edge update (observe()), for a log kept by the caller (bench.cpp obs_log, read by tools/board_mem.py)
struct ObsEdge {
  uint32_t t_us;     // micros() in observe() at the edge
  uint32_t edge_us;  // transition time used (HallSensor timestamp)
  float T;           // [s] duration of the sector just left (0: none, the observer restarted)
  float meas;        // [rad/s el.] measured mean velocity of that sector (width / T)
  float pred;        // [rad/s el.] predicted mean velocity over it (integral / time)
  float int_t;       // [s] time the prediction was integrated over that sector
  float d;           // [A] disturbance after the update
  float w;           // [rad/s el.] velocity estimate after the update
  float u;           // [A] current setpoint
  int32_t state;     // new state | previous state << 8
};

class HallTableSensor : public Sensor {
  public:
    // lower_edge / width: rotor electrical angle [deg] of the lower edge and width of each hall state, index 1..6
    HallTableSensor(HallSensorTs& hall, const FOCMotor& motor, int8_t hall_dir);
    void setTable(const float lower_edge_deg[8], const float width_deg[8]);
    void update() override;
    float getVelocity() override;
    int needsSearch() override { return 0; }
    void init() override {}             // the hall sensor is initialised by the bench
    float last_el = 0;                  // last electrical angle given [rad] (debug)
    // velocity estimate: 0 HallSensor, 1 HallSensor at the edge + decay, 2 last sector (measured width) + decay,
    // 3 last 6 sectors + decay, 4 = 3 below 2.5 rad/s blended to 0 above 4 rad/s. Decay: never above the current
    // sector width / time since the last edge (instead of holding the value then dropping to 0)
    // 5: observer (velocity, disturbance), see observe(): predicted from the current setpoint between edges,
    // corrected at each edge from the measured mean velocity over the sector
    // 6: Kalman filter on (velocity, disturbance) updated at the edges, see kalman()
    uint8_t vel_mode = 0;
    float kf_sth = 0.035f;             // [rad el.] edge angle error (sd)
    float kf_sa = 20.0f;               // [rad/s^1.5 el.] acceleration noise density
    float kf_sd = 0.3f;                // [A/s^0.5] disturbance random walk
    float kf_k1 = 0, kf_k2 = 0;        // last gains (debug)
    float obs_J = 0.004f;              // [kg m^2] rotor inertia used by the observer
    float obs_kt = 0.486f;             // [Nm/A] torque constant
    float obs_l1 = 0, obs_l2 = 1.0f, obs_l3 = 0.6f;  // corrections: angle integral [1/s^2], velocity, disturbance
    float obs_tmax = 0.15f;            // [s] longest time scale of the border correction
    float obs_th = 0, obs_w = 0, obs_d = 0, obs_vb = 0;  // estimates: electrical angle [rad] (integrated), el. velocity [rad/s], disturbance [A]
    uint32_t obs_edges = 0, obs_clamps = 0;  // debug counters
    void (*onObsEdge)(const ObsEdge&) = nullptr;  // called at each SV5 edge update (debug log), nullptr: none
    // last per-sector disturbance sample (SV5): the d that fits the sector just left [A], the electrical angle of
    // the middle of that sector [rad, rotor frame], its duration [s]; obs_nsec counts the samples
    float obs_dsec = 0, obs_dsec_el = 0, obs_dsec_t = 0;
    uint32_t obs_nsec = 0;
  protected:
    void observe(bool edge, float th_edge, float t_since_edge, float t_prev_sector);
    void kalman(bool edge, float t_prev_sector);
    float _kf_w = 0, _kf_d = 0, _kf_u1 = 0, _kf_u2 = 0, _kf_t = 0, _kf_p11 = 1e4f, _kf_p12 = 0, _kf_p22 = 1.0f, _kf_int = 0, _kf_wout = 0;
    long _obs_us = 0, _obs_start_us = 0;
    float _obs_out = 0;               // output (electrical rad/s)
    float _obs_int = 0, _obs_int_t = 0;  // integral of the predicted velocity and time since the last edge
    float getSensorAngle() override { return angle_prev; }
    HallSensorTs& _hall;
    const FOCMotor& _motor;
    int8_t _hall_dir;
    float _lower[8] = {0}, _width[8] = {0};  // [rad]
    int8_t _last_state = -1, _prev_state = -1;
    float _lower_cont = 0;             // continuous electrical angle of the lower edge of the current state
    long _prev_edge_us = 0;            // time of the previous transition
    float _v1 = 0, _v6 = 0, _vh_edge = 0;  // electrical rad/s, rotor frame
    float decay(float v_el);
    float _ring_w[6] = {0};            // signed widths [rad] and durations [s] of the last 6 sectors left
    float _ring_t[6] = {0};
    uint8_t _ring_i = 0, _ring_n = 0;
};
