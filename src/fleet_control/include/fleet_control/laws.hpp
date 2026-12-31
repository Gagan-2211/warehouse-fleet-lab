// The four steering laws. Each gets the same estimated state, the same path and the same speed profile. No ROS in here.
// Signs: ey > 0 means the robot is left of the path, eth > 0 means it points too far left, w > 0 turns left.
#pragma once
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>

#include "fleet_control/path.hpp"

namespace fleet
{
using Params = std::map<std::string, double>;

struct Input
{
  double x, y, yaw;       // estimated pose
  double s, ey, eth;      // place along the path, lateral error, heading error
  double v, w;            // last command; the base follows it within one or two control cycles
  double vref;            // speed for this cycle: the profile at the robot, stops included, within reach of the acceleration limit
  double stop;            // path coordinate at which the robot has to stand
  double dt;              // control period
};

struct Output {double v, w; int iters = 0; int status = 0;};      // status: 0 fine, 1 solver missed its limit and the previous plan is used, 2 no plan left, brake

struct Law
{
  virtual ~Law() = default;
  virtual Output step(const Input & in, const Path & path) = 0;
  virtual void reset() {}
};

inline double get(const Params & p, const std::string & k)
{
  const auto i = p.find(k); if (i == p.end()) {throw std::invalid_argument("missing controller parameter " + k);} return i->second;
}

// 1. Pure Pursuit: drive the circle that touches the robot's heading and passes through a point on the path one look-ahead away.
//    w = v * 2 y / L^2, with y the sideways offset of that point in the robot's frame and L = clamp(t_look * v, l_min, l_max).
class PurePursuit : public Law
{
  double t_, lo_, hi_;

public:
  explicit PurePursuit(const Params & p) : t_(get(p, "t_look")), lo_(get(p, "l_min")), hi_(get(p, "l_max")) {}
  Output step(const Input & in, const Path & path) override
  {
    const double L = clamp(t_ * in.v, lo_, hi_); double q = in.s + std::max(0.0, L - std::abs(in.ey) - .05); Ref r = path.at(q);
    while (std::hypot(r.x - in.x, r.y - in.y) < L && q < in.s + 3 * hi_) {q += .01; r = path.at(q);}
    const double dx = r.x - in.x, dy = r.y - in.y, y = -std::sin(in.yaw) * dx + std::cos(in.yaw) * dy, d2 = dx * dx + dy * dy;
    return {in.vref, in.vref * 2 * y / d2};
  }
};

// 2. Stanley (Hoffmann et al. 2007), adapted to a differential drive. The law steers a front wheel, which this base does not have.
//    A virtual front axle sits a distance b ahead of the wheel axle; errors are taken there, the law gives a steering angle, and the
//    bicycle relation turns it into a yaw rate:  delta = -eth_f - atan(k ey_f / (k_soft + v)) - k_yaw (w - kappa v),  w = v tan(delta) / b
class Stanley : public Law
{
  double k_, soft_, b_, damp_;

public:
  explicit Stanley(const Params & p) : k_(get(p, "k")), soft_(get(p, "k_soft")), b_(get(p, "axle")), damp_(get(p, "k_yaw")) {}
  Output step(const Input & in, const Path & path) override
  {
    const double fx = in.x + b_ * std::cos(in.yaw), fy = in.y + b_ * std::sin(in.yaw); double q = path.project(fx, fy, in.s, in.s + 2 * b_ + .2);
    if (q >= path.end() - 1e-6) {q = path.end() + std::max(0.0, (fx - path.x.back()) * std::cos(path.theta(q)) + (fy - path.y.back()) * std::sin(path.theta(q)));}
    const Ref r = path.at(q); const double ey = -std::sin(r.th) * (fx - r.x) + std::cos(r.th) * (fy - r.y), eth = wrap(in.yaw - r.th);
    const double delta = clamp(-eth - std::atan(k_ * ey / (soft_ + in.v)) - damp_ * (in.w - r.kappa * in.v), -1.2, 1.2);
    return {in.vref, in.vref * std::tan(delta) / b_};
  }
};

// 3. LQR on the linearised error dynamics of a differential drive that follows a path at speed v:
//      d/dt [ey, eth] = [[0, v], [0, 0]] [ey, eth] + [0, 1] u,   u = w - kappa v
//    sampled at the control period; the gain K(v) solves the discrete Riccati equation for Q = diag(q_y, q_th), R = r. w = kappa v - K [ey, eth]
class Lqr : public Law
{
  static constexpr double V0 = .05, DV = .01; static constexpr int N = 66;
  double qy_, qth_, r_, preview_, dt_ = 0; std::vector<Eigen::RowVector2d> K_;
  void table(double dt) {dt_ = dt; K_.clear(); for (int i = 0; i < N; ++i) {K_.push_back(gain(V0 + i * DV, dt_, qy_, qth_, r_));}}

public:
  explicit Lqr(const Params & p) : qy_(get(p, "q_y")), qth_(get(p, "q_th")), r_(get(p, "r")), preview_(get(p, "preview")) {table(1 / 30.);}

  static Eigen::RowVector2d gain(double v, double dt, double qy, double qth, double r, double * residual = nullptr)
  {
    Eigen::Matrix2d A, Q; Eigen::Vector2d B; A << 1, v * dt, 0, 1; B << v * dt * dt / 2, dt; Q << qy, 0, 0, qth; Q *= dt; const double R = r * dt; Eigen::Matrix2d P = Q; Eigen::RowVector2d K;
    for (int i = 0; i < 20000; ++i) {
      K = (B.transpose() * P * A) / (R + B.dot(P * B)); const Eigen::Matrix2d next = Q + A.transpose() * P * (A - B * K); const double d = (next - P).cwiseAbs().maxCoeff() / P.cwiseAbs().maxCoeff(); P = next; if (d < 1e-12) {break;}
    }
    K = (B.transpose() * P * A) / (R + B.dot(P * B));
    if (residual) {*residual = (Q + A.transpose() * P * (A - B * K) - P).cwiseAbs().maxCoeff() / P.cwiseAbs().maxCoeff();}
    return K;
  }
  Output step(const Input & in, const Path & path) override
  {
    if (std::abs(in.dt - dt_) > 5e-3) {table(in.dt);}
    const double f = clamp((std::max(in.v, .1) - V0) / DV, 0, N - 1.001); const int i = int(f); const Eigen::RowVector2d K = K_[i] + (f - i) * (K_[i + 1] - K_[i]);
    return {in.vref, path.at(in.s + preview_ * in.v).kappa * in.vref - K[0] * in.ey - K[1] * in.eth};
  }
};

// 4. MPC: every cycle solves a quadratic programme over the next N steps of dt seconds, then applies only the first step.
//    State [ey, eth, v, w], input [a, alpha] (accelerations). Linearised along the predicted progress s_k with speeds v_k:
//      ey+ = ey + dt v_k eth,   eth+ = eth + dt (w - kappa_k v),   v+ = v + dt a,   w+ = w + dt alpha
//    minimise  sum q_y ey^2 + q_th eth^2 + q_v (v - vref_k)^2 + q_w (w - kappa_k vref_k)^2 + r_a a^2 + r_al alpha^2   (last step: q_y, q_th times q_end)
//    subject to |a| <= a_max, |alpha| <= alpha_max, 0 <= v_k <= cap_k, |w_k| <= w_max.
//    cap_k is the speed profile, so the plan can never run past the end of the reserved floor.
//    Solver: dual active-set method (Goldfarb and Idnani 1983). It starts from the unconstrained optimum and adds one violated limit at a time, so the result is exact;
//    it is stopped after max_iter steps at the latest. The problem always has a solution, because braking with a_max never breaks a speed limit.
class Mpc : public Law
{
public:
  static constexpr int N = 20, NZ = 2 * N, NC = 4 * N;
  using MatZ = Eigen::Matrix<double, NZ, NZ>; using VecZ = Eigen::Matrix<double, NZ, 1>; using MatC = Eigen::Matrix<double, NC, NZ>; using VecC = Eigen::Matrix<double, NC, 1>;

  explicit Mpc(const Params & p);
  void reset() override {z_.setZero(); age_ = 99;}
  void cut(int max_iter) {max_iter_ = max_iter;}      // for failure tests

  // min 1/2 z'Hz + g'z  s.t.  l <= Az <= u. Returns the number of steps, or -1 if there is no solution after max_iter steps. y: multipliers, H z + g + A'y = 0.
  int solve(const MatZ & H, const VecZ & g, const VecC & l, const VecC & u, VecZ & z, VecC & y) const;
  void build(const Input & in, const Path & path, MatZ & H, VecZ & g, VecC & l, VecC & u) const;
  Output step(const Input & in, const Path & path) override;
  static constexpr double DT = .1;
  const MatC & constraints() const {return A_;}

private:
  double qy_, qth_, qv_, qw_, ra_, ral_, qend_; int max_iter_, age_ = 99; Limits lim_; MatC A_; VecZ z_;
};

inline std::unique_ptr<Law> make_law(const std::string & name, const Params & p)
{
  if (name == "pure_pursuit") {return std::make_unique<PurePursuit>(p);}
  if (name == "stanley") {return std::make_unique<Stanley>(p);}
  if (name == "lqr") {return std::make_unique<Lqr>(p);}
  if (name == "mpc") {return std::make_unique<Mpc>(p);}
  throw std::invalid_argument("unknown controller " + name);
}
}  // namespace fleet
