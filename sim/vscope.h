// Virtual oscilloscope for simfw serve mode (scpi=<port>): the SCPI subset of the Rigol DS1000Z that
// tools/bemf_capture.py and tools/bemf_coast.py use, over a raw TCP socket like the scope's port 5555.
//
// What it shows: CH1, CH2, CH3 = phases A, B, C against the supply minus (probe grounds on the board ground, as on
// the bench while the board drives); CH4: 0 V.
//   - Driver disabled and the three phase currents at zero (phases floating, the coast after ME0): star point + the
//     back-EMF of the model, e_x = we psi g_x (fundamental + h5 + h7, as plant.cpp), from the electrical angle and
//     speed recorded every loop (interpolated: the back-EMF is smooth while floating). The star point of a floating
//     motor is set by the board's leakage paths, unknown: scope_vn [V] (default: half the bus).
//   - Driver enabled: centre-aligned PWM of the duties of the loop (node high while |2u - 1| < D, u = position in
//     the PWM period), no dead time, no ringing: the edges are what matters (bemf_coast.py finds the end of the drive
//     from them).
//   - Driver disabled with a current still flowing: the node clamped by a body diode (-vf for i > 0, bus + vf for
//     i < 0), a phase at zero current at the star point + its back-EMF.
// Acquisition: :SING arms, the trigger is the source channel rising through the level (checked once per loop; CH4
// never triggers: use it to wait for :TFOR), :TFOR forces it; the window is 12 divisions with the trigger at
// the screen centre minus :TIM:MAIN:OFFS (positive offset: more after the trigger, -6 div: all before). :TRIG:STAT?
// reads WAIT, TD (window not complete) then STOP. :STOP while running freezes the last 12 divisions. Data:
// :WAV:DATA? in BYTE format, 25 levels per division, 8 bit (clipped as on the scope), gaussian noise scope_noise
// [V rms] per point. Unknown commands are accepted silently (coupling, display, slope, sweep, waveform mode / format).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <random>
#include <string>
#include "plant.h"

class VScope {
 public:
  VScope(double noise, double vn) : noise_(noise), vn_(vn) {}

  // once per loop: record the state needed to rebuild the terminal voltages
  void record(const Plant& p) {
    double ia, ib, ic;
    p.phaseCurrents(ia, ib, ic);
    Pt q;
    q.t = p.time(); q.th = p.th; q.we = p.w * p.P.pp;
    q.en = p.enabled(); q.flt = !q.en && ia == 0 && ib == 0 && ic == 0;
    q.vb = p.vb; q.i[0] = ia; q.i[1] = ib; q.i[2] = ic;
    for (int x = 0; x < 3; x++) q.D[x] = p.duty(x);
    pts_.push_back(q);
    while (pts_.size() > 2 && pts_.front().t < q.t - 30) pts_.pop_front();
    psi_ = 1 / (p.P.kv * std::sqrt(3.0) * 0.104719755) / p.P.pp; h5_ = p.P.h5; h7_ = p.P.h7;
    Ts_ = 1 / p.P.fpwm; vf_ = p.P.vf;
    if (state_ == WAIT && pts_.size() > 1 && tsrc_ < 3) {  // trigger on the PWM-free value at the loop times
      const Pt& o = pts_[pts_.size() - 2];
      const double v0 = o.en ? o.D[tsrc_] * o.vb : node(o, o.t, tsrc_), v1 = q.en ? q.D[tsrc_] * q.vb : node(q, q.t, tsrc_);
      if (pts_[pts_.size() - 2].t >= arm_t_ && v0 < level_ && v1 >= level_) {
        const double f = (level_ - v0) / (v1 - v0);
        trig_t_ = pts_[pts_.size() - 2].t + f * (q.t - pts_[pts_.size() - 2].t);
        state_ = TD;
      }
    }
    if (state_ == TD && q.t >= trig_t_ + toffs_ + 6 * tdiv_) state_ = STOP;
    if (state_ == RUN) trig_t_ = q.t - toffs_ - 6 * tdiv_;  // free running: window ends now
  }

  // one SCPI line; returns the reply bytes (empty: no reply)
  std::string handle(std::string l, double now) {
    while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
    std::string u = l;
    for (auto& c : u) c = (char)toupper((unsigned char)c);
    auto num = [&](size_t from) { return std::strtod(l.c_str() + from, nullptr); };
    auto arg = [&]() { size_t s = l.find(' '); return s == std::string::npos ? 0.0 : num(s + 1); };
    char b[256];
    if (u == "*IDN?") return "RIGOL TECHNOLOGIES,DS1104Z-VIRTUAL,SIMFW,00.04.05\n";
    int ch = 0;
    if (sscanf(u.c_str(), ":CHAN%d:", &ch) == 1 && ch >= 1 && ch <= 4) {
      if (u.find(":DISP ") != std::string::npos) disp_[ch - 1] = u.find(" ON") != std::string::npos || u.find(" 1") != std::string::npos;
      else if (u.find(":SCAL ") != std::string::npos) vdiv_[ch - 1] = arg();
      else if (u.find(":OFFS ") != std::string::npos) offs_[ch - 1] = arg();
      else if (u.find(":PROB?") != std::string::npos) return "10\n";
      else if (u.find(":SCAL?") != std::string::npos) { snprintf(b, sizeof b, "%g\n", vdiv_[ch - 1]); return b; }
      return "";
    }
    if (u.rfind(":TIM:MAIN:SCAL ", 0) == 0) { tdiv_ = arg(); return ""; }
    if (u.rfind(":TIM:MAIN:OFFS ", 0) == 0) { toffs_ = arg(); return ""; }
    if (u.rfind(":TIM:MAIN:OFFS?", 0) == 0) { snprintf(b, sizeof b, "%g\n", toffs_); return b; }
    if (u.rfind(":ACQ:MDEP ", 0) == 0) { mdep_ = (long)arg(); return ""; }
    if (u == ":ACQ:MDEP?") { snprintf(b, sizeof b, "%ld\n", mdep_); return b; }
    if (u.rfind(":TRIG:EDG:LEV ", 0) == 0) { level_ = arg(); return ""; }
    if (u == ":TRIG:STAT?") { const char* s[] = {"RUN", "WAIT", "TD", "STOP"}; return std::string(s[state_]) + "\n"; }
    if (u == ":SING") { state_ = WAIT; arm_t_ = now; return ""; }
    if (u == ":TFOR") { if (state_ == WAIT) { trig_t_ = now; state_ = TD; } return ""; }
    if (u.rfind(":TRIG:EDG:SOUR CHAN", 0) == 0) { const int c = (int)num(19) - 1; if (c >= 0 && c < 4 && disp_[c]) tsrc_ = c; return ""; }
    if (u == ":TRIG:EDG:SOUR?") { snprintf(b, sizeof b, "CHAN%d\n", tsrc_ + 1); return b; }
    if (u == ":RUN") { state_ = RUN; return ""; }
    if (u == ":STOP") { if (state_ != STOP) { state_ = STOP; if (trig_t_ > now - toffs_ - 6 * tdiv_ || trig_t_ < 0) trig_t_ = now - toffs_ - 6 * tdiv_; } return ""; }
    if (u.rfind(":WAV:SOUR CHAN", 0) == 0) { src_ = (int)num(14) - 1; return ""; }
    if (u.rfind(":WAV:STAR ", 0) == 0) { start_ = (long)arg(); return ""; }
    if (u.rfind(":WAV:STOP ", 0) == 0) { stop_ = (long)arg(); return ""; }
    if (u == ":WAV:PRE?") {
      const double yinc = vdiv_[src_] / 25;
      snprintf(b, sizeof b, "0,2,%ld,1,%.9g,%.9g,0,%.9g,%d,127\n", mdep_, xinc(), xorig(), yinc,
               (int)std::lround(offs_[src_] / yinc));
      return b;
    }
    if (u == ":WAV:DATA?") {
      std::string d;
      const double yinc = vdiv_[src_] / 25, t0 = trig_t_ + xorig();
      const long yorig = std::lround(offs_[src_] / yinc);
      size_t k = 0;
      for (long n = std::max(1L, start_); n <= std::min(stop_, mdep_); n++) {
        const double t = t0 + (n - 1) * xinc();
        while (k + 1 < pts_.size() && pts_[k + 1].t <= t) k++;
        double v = 0;
        if (!pts_.empty() && k + 1 < pts_.size() && pts_[k].t <= t) v = phase(pts_[k], pts_[k + 1], t, src_ < 3 ? src_ : 0);
        v = src_ < 3 ? v + noise_ * gauss_(rng_) : 0;
        d += (char)(uint8_t)std::max(0L, std::min(255L, std::lround(v / yinc) + yorig + 127));
      }
      snprintf(b, sizeof b, "#9%09zu", d.size());
      return b + d + "\n";
    }
    return "";  // other settings (coupling, display, trigger source / slope / sweep, waveform mode / format): accepted
  }

 private:
  struct Pt { double t, th, we, vb, D[3], i[3]; bool en, flt; };
  enum State { RUN, WAIT, TD, STOP };
  double emf(double th, double we, int x) const {  // phase x back-EMF (plant.cpp sub(): e = we psi g)
    const double a = th - x * 2 * M_PI / 3;
    return -we * psi_ * (std::sin(a) + h5_ * std::sin(5 * a) + h7_ * std::sin(7 * a));
  }
  // node voltage of phase x at time t, state of the loop q (driven or clamped, not floating)
  double node(const Pt& q, double t, int x) const {
    if (q.en) { const double u = std::fmod(t, Ts_) / Ts_; return std::fabs(2 * u - 1) < q.D[x] ? q.vb : 0; }
    if (q.i[x] > 0) return -vf_;
    if (q.i[x] < 0) return q.vb + vf_;
    return star(q.vb) + emf(q.th, q.we, x);
  }
  double star(double vb) const { return vn_ >= 0 ? vn_ : vb / 2; }
  // phase x to ground at time t between the loops a and b
  double phase(const Pt& a, const Pt& b, double t, int x) const {
    if (a.flt && b.flt) {
      const double f = (t - a.t) / (b.t - a.t), th = a.th + f * (b.th - a.th), we = a.we + f * (b.we - a.we);
      return star(a.vb) + emf(th, we, x);
    }
    return node(a, t, x);
  }
  double xinc() const { return 12 * tdiv_ / mdep_; }
  double xorig() const { return toffs_ - 6 * tdiv_; }  // first point, from the trigger
  std::deque<Pt> pts_;
  double psi_ = 0, h5_ = 0, h7_ = 0, Ts_ = 1.0 / 16000, vf_ = 0.8, noise_, vn_;
  double vdiv_[4] = {1, 1, 1, 1}, offs_[4] = {0, 0, 0, 0}, tdiv_ = 1e-3, toffs_ = 0, level_ = 0;
  double arm_t_ = 0, trig_t_ = -1;
  long mdep_ = 600000, start_ = 1, stop_ = 600000;
  int src_ = 0, tsrc_ = 0;
  bool disp_[4] = {true, false, false, false};  // a hidden channel is refused as the trigger source (as the DS1104Z)
  State state_ = RUN;
  std::mt19937 rng_{99};
  std::normal_distribution<double> gauss_{0, 1};
};
