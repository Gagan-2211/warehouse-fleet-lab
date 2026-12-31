// Reference path and speed profile, shared by all controllers. No ROS in here.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace fleet
{
inline double wrap(double a) {return std::remainder(a, 2 * M_PI);}
inline double clamp(double x, double lo, double hi) {return std::min(std::max(x, lo), hi);}

struct Limits             // identical for every controller
{
  double v = 0.6;         // lane speed, m/s
  double v_back = 0.2;    // reversing, m/s
  double a = 0.5;         // PAL's published PMB-2 limits: m/s2, rad/s, rad/s2
  double w = 1.05;
  double alpha = 1.05;
  double a_plan = 0.4, w_plan = 0.85, alpha_plan = 0.8;  // what the speed profile uses, so that steering keeps something in reserve
  double r_slow = 1.2, v_slow = 0.25;                    // Phase 2's corner rule: slow down in proportion below 1.2 m radius, but not below 0.25 m/s
};

struct Ref {double x, y, th, kappa, cap;};

class Path
{
public:
  std::vector<double> x, y, s, cap;
  double yaw_end = 0;     // heading of the robot at the end, not of the path
  bool back = false;      // driven in reverse; th is the direction of motion

  Path() = default;
  Path(const std::vector<std::array<double, 3>> & poses, bool reverse, const Limits & lim)
  : yaw_end(poses.back()[2]), back(reverse)
  {
    for (const auto & p : poses) {
      const double d = x.empty() ? 0 : std::hypot(p[0] - x.back(), p[1] - y.back());
      if (!x.empty() && d < 1e-4) {continue;}
      s.push_back(x.empty() ? 0 : s.back() + d); x.push_back(p[0]); y.push_back(p[1]);
    }
    if (x.size() < 2) {   // a goal at the place where the robot already stands
      const double m = poses.back()[2] + (back ? M_PI : 0);
      x.push_back(x[0] + 1e-3 * std::cos(m)); y.push_back(y[0] + 1e-3 * std::sin(m)); s.push_back(1e-3);
    }
    for (size_t i = 0; i + 1 < x.size(); ++i) {
      const double a = std::atan2(y[i + 1] - y[i], x[i + 1] - x[i]);
      mid_.push_back((s[i] + s[i + 1]) / 2); th_.push_back(i ? th_.back() + wrap(a - th_.back()) : a);
    }
    const double top = back ? lim.v_back : lim.v; cap.assign(x.size(), top);
    std::vector<double> up(x.size(), lim.a_plan), down = up;      // speeding up and braking change the turning rate too, d|kappa v|/dt = |kappa|' v^2 + |kappa| a, and both together have to stay within alpha_plan
    for (size_t i = 0; i < x.size(); ++i) {
      const double k0 = kappa(s[i] - .1), k1 = kappa(s[i] + .1), k = std::abs(kappa(s[i])), dk = std::abs(k1 - k0) / .2;
      if (k * lim.r_slow > 1) {cap[i] = std::max(std::min(lim.v_slow, top), top / (k * lim.r_slow));}
      if (k > 1e-6) {cap[i] = std::min(cap[i], lim.w_plan / k);}
      if (dk > 1e-6) {cap[i] = std::min(cap[i], std::max(.15, std::sqrt(lim.alpha_plan / dk)));}
      if (k > 1e-6) {const double g = (std::abs(k1) - std::abs(k0)) / .2 * cap[i] * cap[i]; up[i] = clamp((lim.alpha_plan - g) / k, .05, lim.a_plan); down[i] = clamp((lim.alpha_plan + g) / k, .05, lim.a_plan);}
    }
    cap.back() = 0;
    for (size_t i = x.size() - 1; i-- > 0; ) {cap[i] = std::min(cap[i], std::sqrt(cap[i + 1] * cap[i + 1] + 2 * down[i] * (s[i + 1] - s[i])));}
    for (size_t i = 0; i + 1 < x.size(); ++i) {cap[i + 1] = std::min(cap[i + 1], std::sqrt(cap[i] * cap[i] + 2 * up[i] * (s[i + 1] - s[i])));}
    a_plan_ = lim.a_plan;
  }

  bool empty() const {return x.empty();}
  double end() const {return s.back();}
  double theta(double q) const {return lerp(mid_, th_, q);}
  double kappa(double q) const           // direction change over 0.3 m: turns the jump where an arc starts into a ramp
  {
    const double a = std::max(q - W, mid_.front()), b = std::min(q + W, mid_.back()); return b - a < .04 ? 0 : (theta(b) - theta(a)) / (b - a);
  }

  double heading(double q) const         // direction averaged over the same window, for laws that steer by curvature: the two then agree where a right bend meets a left bend
  {
    const double a = std::max(q - W, mid_.front()), b = std::min(q + W, mid_.back()), h = (b - a) / 4; if (h < .01) {return theta(q);}
    return (theta(a) + 2 * (theta(a + h) + theta(a + 2 * h) + theta(a + 3 * h)) + theta(b)) / 8 + kappa(q) * (q - (a + b) / 2);
  }

  Ref at(double q) const                 // beyond the end the path goes straight on
  {
    const double c = clamp(q, 0, end()), th = theta(c); double px = lerp(s, x, c), py = lerp(s, y, c);
    if (q > c) {px += (q - c) * std::cos(th); py += (q - c) * std::sin(th);}
    return {px, py, th, q > c ? 0 : kappa(c), speed(q)};
  }

  double speed(double q) const           // speed allowed here; brakes to zero exactly at the end
  {
    if (q >= end()) {return 0;}
    const size_t i = seg(s, q); const double f = (q - s[i]) / (s[i + 1] - s[i]);
    return std::min(std::sqrt((1 - f) * cap[i] * cap[i] + f * cap[i + 1] * cap[i + 1]), std::sqrt(2 * a_plan_ * (end() - q)));
  }

  double project(double px, double py, double from, double to) const      // path coordinate of the nearest point within a window
  {
    double best = 1e18, out = clamp(from, 0, end()); from = clamp(from, 0, end()); to = clamp(to, from, end());
    for (size_t i = seg(s, from); i + 1 < x.size() && s[i] <= to; ++i) {
      const double dx = x[i + 1] - x[i], dy = y[i + 1] - y[i], l = s[i + 1] - s[i];
      const double q = clamp(s[i] + ((px - x[i]) * dx + (py - y[i]) * dy) / l, std::max(from, s[i]), std::min(to, s[i + 1])), f = (q - s[i]) / l;
      const double d = std::hypot(px - x[i] - f * dx, py - y[i] - f * dy);
      if (d < best) {best = d; out = q;}
    }
    return out;
  }

private:
  static constexpr double W = .15;
  std::vector<double> mid_, th_;
  double a_plan_ = .4;
  static size_t seg(const std::vector<double> & v, double q)
  {
    return size_t(clamp(double(std::upper_bound(v.begin(), v.end(), q) - v.begin()) - 1, 0, double(v.size()) - 2));
  }
  static double lerp(const std::vector<double> & v, const std::vector<double> & f, double q)
  {
    if (v.size() < 2 || q <= v.front()) {return f.front();}
    if (q >= v.back()) {return f.back();}
    const size_t i = seg(v, q); return f[i] + (f[i + 1] - f[i]) * (q - v[i]) / (v[i + 1] - v[i]);
  }
};
}  // namespace fleet
