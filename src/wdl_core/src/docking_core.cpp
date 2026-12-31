#include "wdl_core/docking_core.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace wdl
{
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.yaw + b.yaw)};
}

Pose2 between(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw), dx = b.x - a.x, dy = b.y - a.y;
  return {c * dx + s * dy, -s * dx + c * dy, wrap(b.yaw - a.yaw)};
}

static bool finite(const Pose2 & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}

Reject check(const Observation & o, double now, const Config & c)
{
  if (!std::isfinite(o.stamp)) {return Reject::NotFinite;}
  if (o.stamp > now + c.max_future) {return Reject::Future;}
  if (now - o.stamp > c.max_age) {return Reject::Stale;}                 // before the transform: old data also ages out of TF
  if (!o.transform_ok) {return Reject::NoTransform;}
  if (!finite(o.tote) || !std::isfinite(o.confidence)) {return Reject::NotFinite;}
  if (!std::isfinite(o.depth) || o.depth < c.min_depth || o.depth > c.max_depth) {return Reject::BadDepth;}
  if (o.confidence < c.min_confidence) {return Reject::LowConfidence;}
  return Reject::None;
}

const char * to_string(Reject r)
{
  switch (r) {
    case Reject::None: return "none";
    case Reject::NotFinite: return "not_finite";
    case Reject::Stale: return "stale";
    case Reject::Future: return "future_stamp";
    case Reject::NoTransform: return "no_transform";
    case Reject::BadDepth: return "bad_depth";
    case Reject::LowConfidence: return "low_confidence";
  }
  return "?";
}

const char * to_string(State s)
{
  switch (s) {
    case State::Idle: return "IDLE";
    case State::Navigate: return "NAVIGATE";
    case State::Acquire: return "ACQUIRE";
    case State::Validate: return "VALIDATE";
    case State::Align: return "ALIGN";
    case State::Verify: return "VERIFY";
    case State::Recover: return "RECOVER";
    case State::Success: return "SUCCESS";
    case State::Aborted: return "ABORTED";
    case State::Canceled: return "CANCELED";
  }
  return "?";
}

bool is_terminal(State s)
{
  return s == State::Success || s == State::Aborted || s == State::Canceled;
}

Twist2 align_control(const Pose2 & g, const Config & c)
{
  const double r = std::hypot(g.x, g.y);
  Twist2 t;
  if (r < c.pos_tol) {
    // Position reached: only turn. A real base has static friction, so never command a rate too small to move it.
    if (std::abs(g.yaw) > 0.8 * c.yaw_tol) {
      t.w = std::copysign(std::clamp(1.2 * std::abs(g.yaw), c.min_turn, c.max_w), g.yaw);
    }
    return t;
  }
  // Last stretch: follow the straight line into the dock, so heading is corrected while still rolling and the
  // curvature stays bounded near the goal (the pose law below divides by the distance).
  const double line = g.y * std::cos(g.yaw) - g.x * std::sin(g.yaw);
  if (g.x > 0 && g.x < 0.30 && std::abs(line) < 0.05 && std::abs(g.yaw) < 0.4) {
    t.v = std::clamp(0.6 * g.x, 0.03, c.max_v);
    t.w = std::clamp(t.v * (20 * g.yaw + 100 * line), -c.max_w, c.max_w);
    return t;
  }
  // Slightly past the goal but laterally fine: creep straight back instead of circling.
  if (g.x < 0 && std::abs(g.y) < c.pos_tol && std::abs(g.yaw) < 0.3) {
    t.v = -std::clamp(0.6 * std::abs(g.x), 0.02, c.max_reverse);
    t.w = std::clamp(0.8 * g.yaw, -c.max_w, c.max_w);
    return t;
  }
  const double los = std::atan2(g.y, g.x);
  const double delta = wrap(-los);                      // heading relative to the line of sight
  const double theta = wrap(g.yaw - los);               // goal heading relative to the line of sight
  const double k1 = 1.5, k2 = 3.0;
  const double kappa =
    -(k2 * (delta - std::atan(-k1 * theta)) + (1 + k1 / (1 + k1 * k1 * theta * theta)) * std::sin(delta)) / r;
  double v = std::min(c.max_v / (1 + 0.4 * std::abs(kappa)), 0.6 * r);
  v = std::max(v, 0.02);
  if (std::abs(delta) > 1.0) {v = 0;}                   // facing away: turn in place first
  t.v = v;
  t.w = v > 0 ? v * kappa : std::copysign(c.max_w, los);
  if (std::abs(t.w) > c.max_w) {
    t.v *= c.max_w / std::abs(t.w);
    t.w = std::copysign(c.max_w, t.w);
  }
  return t;
}

DockingCore::DockingCore(Config c)
: cfg_(c) {}

void DockingCore::enter(State s, double now)
{
  state_ = s;
  entered_ = now;
  settled_since_.reset();
  if (s == State::Acquire || s == State::Validate) {window_.clear();}
  if (s == State::Acquire) {target_.reset();}
}

void DockingCore::start(double now, bool skip_navigation)
{
  recoveries_ = 0;
  reason_.clear();
  nav_requested_ = nav_seen_running_ = false;
  last_stamp_ = -1;
  last_reject_ = Reject::None;
  recover_from_.reset();
  align_from_.reset();
  enter(skip_navigation ? State::Acquire : State::Navigate, now);
}

void DockingCore::abort(const std::string & why, double now)
{
  reason_ = why;
  enter(State::Aborted, now);
}

void DockingCore::fail_or_recover(const std::string & why, const Input & in, Output & out)
{
  reason_ = why;
  if (recoveries_ >= cfg_.max_recoveries) {
    abort(why + " (recoveries exhausted)", in.now);
  } else {
    ++recoveries_;
    // The LiDAR does not see behind the robot, so reverse only over ground covered in this approach.
    reverse_limit_ = align_from_ && in.odom ?
      std::min(cfg_.recovery_distance, std::hypot(in.odom->x - align_from_->x, in.odom->y - align_from_->y)) : 0;
    recover_from_ = in.odom;
    align_from_.reset();
    enter(reverse_limit_ > 0.05 ? State::Recover : State::Acquire, in.now);
  }
  out.cmd = {};
}

// Returns true only for a new observation that passed every check.
bool DockingCore::accept(const Input & in)
{
  if (!in.obs) {return false;}
  const Reject r = check(*in.obs, in.now, cfg_);
  last_reject_ = r;
  if (r != Reject::None || in.obs->stamp <= last_stamp_) {return false;}
  last_stamp_ = in.obs->stamp;
  return true;
}

Output DockingCore::tick(const Input & in)
{
  Output out;
  const auto finish = [&]() {
      out.state = state_;
      out.reason = reason_;
      out.owns_velocity = state_ == State::Align || state_ == State::Verify || state_ == State::Recover;
      if (!out.owns_velocity) {out.cmd = {};}
      return out;
    };
  if (state_ == State::Idle || is_terminal(state_)) {return finish();}
  if (in.cancel) {
    out.cancel_nav = state_ == State::Navigate;
    reason_ = "cancel requested";
    enter(State::Canceled, in.now);
    return finish();
  }
  const double elapsed = in.now - entered_;
  if (elapsed < 0) {
    out.cancel_nav = state_ == State::Navigate;
    abort("clock moved backwards", in.now);
    return finish();
  }

  if (in.contact) {
    out.cancel_nav = state_ == State::Navigate;
    abort("contact detected", in.now);
    return finish();
  }

  if (state_ == State::Navigate) {
    if (!nav_requested_) {out.request_nav = nav_requested_ = true; return finish();}
    if (in.nav == NavStatus::Running) {nav_seen_running_ = true;}
    if (in.nav == NavStatus::Succeeded && nav_seen_running_) {
      enter(State::Acquire, in.now);
    } else if (in.nav == NavStatus::Failed) {
      abort("navigation failed", in.now);
    } else if (elapsed > cfg_.navigate_timeout) {
      out.cancel_nav = true;
      abort("navigation timeout", in.now);
    }
    return finish();
  }

  // Every later state may move the base, so it needs live odometry and a live scan.
  if (!in.odom || !finite(*in.odom) || in.now - in.odom_stamp > cfg_.max_age) {
    abort("odometry missing or stale", in.now); return finish();
  }
  if (!in.clearance || !std::isfinite(*in.clearance)) {abort("scan missing or stale", in.now); return finish();}

  if (accept(in)) {
    window_.push_back(*in.obs);
    while (static_cast<int>(window_.size()) > cfg_.validate_count) {window_.pop_front();}
    // ALIGN and VERIFY use the newest estimate; jumps are rejected against the current target.
    if (state_ == State::Align || state_ == State::Verify) {
      const Pose2 d = between(target_->tote, in.obs->tote);
      if (std::hypot(d.x, d.y) < 0.15 && std::abs(d.yaw) < 0.35) {
        const double a = 0.3;
        target_->tote.x += a * (in.obs->tote.x - target_->tote.x);
        target_->tote.y += a * (in.obs->tote.y - target_->tote.y);
        target_->tote.yaw = wrap(target_->tote.yaw + a * wrap(in.obs->tote.yaw - target_->tote.yaw));
        target_->stamp = in.obs->stamp;
      }
    }
  }
  if (target_) {
    const Pose2 dock = compose(target_->tote, {-cfg_.standoff, 0, 0});
    out.error = between(*in.odom, dock);
    out.error_valid = true;
  }
  const double pos_err = std::hypot(out.error.x, out.error.y), yaw_err = std::abs(out.error.yaw);

  switch (state_) {
    case State::Acquire:
      if (!window_.empty()) {
        const Observation first = window_.back();
        enter(State::Validate, in.now);
        window_.push_back(first);
      } else if (elapsed > cfg_.acquire_timeout) {
        abort(std::string("target not acquired, last rejection: ") + to_string(last_reject_), in.now);
      }
      break;

    case State::Validate: {
        if (static_cast<int>(window_.size()) >= cfg_.validate_count) {
          Pose2 m;
          double sx = 0, sy = 0;
          for (const auto & o : window_) {
            m.x += o.tote.x / window_.size(); m.y += o.tote.y / window_.size();
            sx += std::cos(o.tote.yaw); sy += std::sin(o.tote.yaw);
          }
          m.yaw = std::atan2(sy, sx);
          bool ok = true;
          for (const auto & o : window_) {
            ok = ok && std::hypot(o.tote.x - m.x, o.tote.y - m.y) < cfg_.validate_pos_spread &&
              std::abs(wrap(o.tote.yaw - m.yaw)) < cfg_.validate_yaw_spread;
          }
          if (ok) {
            target_ = window_.back();
            target_->tote = m;
            align_from_ = in.odom;
            enter(State::Align, in.now);
            break;
          }
        }
        if (elapsed > cfg_.validate_timeout) {
          fail_or_recover("target estimate not stable", in, out);
        }
        break;
      }

    case State::Align: {
        if (*in.clearance < cfg_.min_clearance) {abort("obstacle inside clearance", in.now); break;}
        if (pos_err > cfg_.max_workspace) {abort("dock pose outside workspace", in.now); break;}
        const double age = in.now - target_->stamp;
        if (age > cfg_.max_age + cfg_.loss_grace) {fail_or_recover("target lost", in, out); break;}
        if (elapsed > cfg_.align_timeout) {fail_or_recover("alignment timeout", in, out); break;}
        if (age > cfg_.max_age) {break;}                 // hold still during the grace period
        if (pos_err < cfg_.pos_tol && yaw_err < cfg_.yaw_tol) {enter(State::Verify, in.now); break;}
        Twist2 t = controller_ ? controller_(out.error, cfg_, ctx_) : align_control(out.error, cfg_);
        if (!std::isfinite(t.v) || !std::isfinite(t.w)) {abort("controller output not finite", in.now); break;}
        out.cmd = {std::clamp(t.v, -cfg_.max_reverse, cfg_.max_v), std::clamp(t.w, -cfg_.max_w, cfg_.max_w)};
        break;
      }

    case State::Verify: {
        const bool fresh = in.now - target_->stamp <= cfg_.max_age;
        const bool still = std::abs(in.measured.v) < cfg_.still_v && std::abs(in.measured.w) < cfg_.still_w;
        if (fresh && still && pos_err < cfg_.verify_pos_tol && yaw_err < cfg_.verify_yaw_tol) {
          if (!settled_since_) {settled_since_ = in.now;}
          if (in.now - *settled_since_ >= cfg_.verify_hold) {reason_.clear(); enter(State::Success, in.now);}
        } else {
          settled_since_.reset();
          if (elapsed > cfg_.verify_timeout) {fail_or_recover("alignment not stable in verify", in, out);}
        }
        break;
      }

    case State::Recover: {
        // Back straight up to regain view and room, then look for the target again.
        const double moved = recover_from_ ?
          std::hypot(in.odom->x - recover_from_->x, in.odom->y - recover_from_->y) : 0;
        if (moved >= reverse_limit_) {enter(State::Acquire, in.now); break;}
        if (elapsed > cfg_.recovery_timeout) {abort("recovery timeout after: " + reason_, in.now); break;}
        if (*in.clearance < cfg_.min_clearance) {abort("obstacle inside clearance", in.now); break;}
        out.cmd.v = -cfg_.max_reverse;
        break;
      }
    default: break;
  }
  if (is_terminal(state_) || state_ == State::Verify || state_ == State::Acquire) {out.cmd = {};}
  return finish();
}
}  // namespace wdl
