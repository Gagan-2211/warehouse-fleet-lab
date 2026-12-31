// Everything around the steering law that is the same for all four controllers: progress along the path, speed profile, turning on the spot,
// reversing, looking ahead for obstacles, arriving, braking and the speed and acceleration limits. No ROS in here, so bench.cpp tests exactly this code.
#pragma once
#include <chrono>
#include <utility>

#include "fleet_control/laws.hpp"

namespace fleet
{
struct Shared             // identical for every controller
{
  double turn_from = .6, turn_to = .03, turn_speed = .7;   // turn on the spot above 0.6 rad, as in Phase 2, until the robot points along the path
  double creep = .05;                                      // slowest speed while there is still way to go
  double near = .008;                                      // m before the end: stop now
  double ok_m = .08, ok_rad = .08;                         // Phase 2's goal tolerance
  double body = .283, margin = .05, look = 1.2, standoff = .25;   // looks for lidar returns on the next 1.2 m of the path; stops this far before touching the margin,
                                                           // so the centre stays about 0.58 m from an unexpected obstacle (limit 0.45 m)
  double delay = .06;                                      // s between a position and the wheels acting on it, used to brake in time
};

struct Report
{
  const char * mode = "idle"; Ref ref{0, 0, 0, 0, 0}; double s = 0, ey = 0, eth = 0, vref = 0, v = 0, w = 0, us = 0, clear = -1; int iters = 0, status = 0;
  bool done = false, missed = false, stopped = false;      // goal reached; at the end of the path but outside the tolerance; came to rest after halt()
};

// The simulated lidar now and then returns the robot's own wheel face (0.222 m) in the two beams parallel to the axle, and a robot that brakes for it may stand still for good.
// This near, half a degree is 3 mm: anything real also shows in the beam next to it.
inline bool lone(const std::vector<float> & r, size_t i)
{
  const auto apart = [&](size_t j) {return j >= r.size() || !(std::abs(r[j] - r[i]) < .1);}; return r[i] < .35 && apart(i + 1) && apart(i - 1);      // i - 1 of 0 is past the end
}

class Driver
{
public:
  using Points = std::vector<std::pair<double, double>>;
  Limits lim; Shared par;

  explicit Driver(std::unique_ptr<Law> law) : law_(std::move(law)), back_(Params{{"q_y", 8}, {"q_th", 2}, {"r", 1}, {"preview", 0}}) {}

  void follow(Path p) {path_ = std::move(p); fresh_ = true; if (mode_ != TURN || path_.back) {mode_ = path_.back ? BACK : TRACK;}}      // replaces a running goal without stopping
  void halt() {if (mode_ != IDLE) {mode_ = HALT;}}
  bool active() const {return mode_ != IDLE;}
  double v() const {return v_;}

  Report step(double x, double y, double yaw, double dt, const Points & seen, bool hold = false)      // hold: brake and wait, keep the goal
  {
    Report r; dt = clamp(dt, .005, .1); double v = 0, w = 0;
    if (!hold && (mode_ == TRACK || mode_ == BACK || mode_ == TURN || mode_ == ARRIVE)) {
      s_ = fresh_ ? path_.project(x, y, 0, 1.0) : path_.project(x, y, s_ - .1, s_ + .5); fresh_ = false;
      r.s = s_; r.ref = path_.at(s_); r.ey = -std::sin(r.ref.th) * (x - r.ref.x) + std::cos(r.ref.th) * (y - r.ref.y); r.eth = wrap(yaw + (path_.back ? M_PI : 0) - r.ref.th);
      const double left = path_.end() - s_; r.clear = clear(x, y, seen); const double stop = r.clear < 0 ? path_.end() : std::min(path_.end(), s_ + std::max(0.0, r.clear - par.standoff));
      if ((mode_ == TRACK || mode_ == BACK) && left < par.near + std::abs(v_) * par.delay) {mode_ = ARRIVE;}
      if (mode_ == TRACK && std::abs(r.eth) > par.turn_from) {mode_ = TURN;}
      if (mode_ == TURN) {
        if (std::abs(r.eth) < par.turn_to) {mode_ = TRACK;} else if (std::abs(v_) < .01) {w = spin(r.eth);}
      }
      if (mode_ == ARRIVE && std::abs(v_) < .01) {
        const double e = wrap(yaw - path_.yaw_end); if (!path_.back && std::abs(e) > par.turn_to) {w = spin(e);} else if (std::abs(w_) < .01) {
          const double d = std::hypot(x - path_.x.back(), y - path_.y.back()); r.done = d <= par.ok_m && (path_.back || std::abs(e) <= par.ok_rad); r.missed = !r.done; mode_ = IDLE;
        }
      }
      r.mode = NAME[mode_];
      if (mode_ == TRACK || mode_ == BACK) {
        const double now = std::abs(v_), at = s_ + now * par.delay, top = std::min(path_.speed(at), std::sqrt(2 * lim.a_plan * std::max(0.0, stop - at)));
        r.vref = clamp(stop - s_ > par.near ? std::max(top, par.creep) : 0, now - lim.a * dt, now + lim.a * dt);
        const double m = path_.back ? yaw + M_PI : yaw; const Input in{x, y, m, s_, r.ey, wrap(m - path_.heading(s_)), now, w_, std::max(0.0, r.vref), stop, dt};
        const auto t = std::chrono::steady_clock::now(); const Output o = path_.back ? back_.step(in, path_) : law_->step(in, path_); r.us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t).count();
        r.iters = o.iters; r.status = o.status; v = o.v; w = o.w; if (stop - s_ > par.near && o.status < 2) {v = std::max(v, std::min(par.creep, now + lim.a * dt));}
        if (!std::isfinite(v) || !std::isfinite(w)) {v = w = 0; r.status = 2;}
        if (path_.back) {v = -v;}
      }
    }
    v_ = clamp(clamp(v, v_ - lim.a * dt, v_ + lim.a * dt), -lim.v_back, lim.v); w_ = clamp(clamp(w, w_ - lim.alpha * dt, w_ + lim.alpha * dt), -lim.w, lim.w);
    if (hold || mode_ == HALT) {r.mode = NAME[HALT];}
    if (mode_ == HALT && v_ == 0 && w_ == 0) {r.stopped = true; mode_ = IDLE;}
    if (mode_ == IDLE) {law_->reset();}
    r.v = v_; r.w = w_; return r;
  }

  const Path & path() const {return path_;}

private:
  enum Mode {IDLE, TURN, TRACK, BACK, ARRIVE, HALT};
  static constexpr const char * NAME[] = {"idle", "turn", "track", "back", "arrive", "halt"};
  std::unique_ptr<Law> law_; Lqr back_; Path path_; Mode mode_ = IDLE; bool fresh_ = true; double s_ = 0, v_ = 0, w_ = 0;

  double spin(double e) const {return -std::copysign(clamp(std::sqrt(2 * lim.alpha_plan * std::max(0.0, std::abs(e) - std::abs(w_) * par.delay)), .08, par.turn_speed), e);}

  // Free path ahead in metres, -1 = nothing in the way. A return counts if the body would come within the margin of it and closer to it than now.
  double clear(double x, double y, const Points & seen) const
  {
    const Ref a = path_.at(s_); const double ox = x - a.x, oy = y - a.y, reach = (par.body + par.margin) * (par.body + par.margin);
    for (double q = .05; q <= par.look && s_ + q <= path_.end() + .025; q += .05) {
      const Ref r = path_.at(s_ + q); const double k = std::max(0.0, 1 - q), cx = r.x + k * ox, cy = r.y + k * oy;
      for (const auto & p : seen) {
        const double d = (p.first - cx) * (p.first - cx) + (p.second - cy) * (p.second - cy);
        if (d < reach && std::sqrt(d) < std::hypot(p.first - x, p.second - y) - .01) {return q;}
      }
    }
    return -1;
  }
};
}  // namespace fleet
