#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <random>

#include "wdl_core/docking_core.hpp"

using namespace wdl;

// Kinematic robot + synthetic target: a labelled fixture, not a perception or simulator result.
struct Sim
{
  Config cfg;
  DockingCore core;
  double t{0}, dt{0.05};
  Pose2 robot;
  Pose2 tote{2.0, 0.2, 0.15};
  Twist2 last;
  double conf{0.9}, depth{1.2}, clearance{1.0}, pos_noise{0}, obs_lag{0.05};
  double stiction_w{0};
  bool visible{true}, tf_ok{true}, odom_ok{true}, scan_ok{true}, contact{false}, cancel{false};
  NavStatus nav{NavStatus::None};
  std::mt19937 rng{7};
  double max_v{0}, max_w{0};

  explicit Sim(Config c = {})
  : cfg(c), core(c) {}

  Output step()
  {
    t += dt;
    Input in;
    in.now = t; in.nav = nav; in.contact = contact; in.cancel = cancel; in.measured = last;
    if (odom_ok) {in.odom = robot; in.odom_stamp = t;}
    if (scan_ok) {in.clearance = clearance;}
    if (visible) {
      std::normal_distribution<double> n(0, 1);
      in.obs = Observation{t - obs_lag,
        {tote.x + pos_noise * n(rng), tote.y + pos_noise * n(rng), tote.yaw}, conf, depth, tf_ok};
    }
    Output o = core.tick(in);
    if (std::abs(o.cmd.v) < 0.01 && std::abs(o.cmd.w) < stiction_w) {o.cmd.w = 0;}
    last = o.cmd;
    robot = compose(robot, {o.cmd.v * dt, 0, 0});
    robot.yaw = wrap(robot.yaw + o.cmd.w * dt);
    max_v = std::max(max_v, std::abs(o.cmd.v)); max_w = std::max(max_w, std::abs(o.cmd.w));
    return o;
  }
  Output until(State s, double limit)
  {
    Output o;
    for (const double end = t + limit; t < end; ) {
      o = step();
      if (o.state == s || is_terminal(o.state)) {break;}
    }
    return o;
  }
  Pose2 dock_error() const {return between(robot, compose(tote, {-cfg.standoff, 0, 0}));}
};

TEST(Geometry, ComposeAndBetweenAreInverse)
{
  const Pose2 a{1, -2, 0.7}, b{-0.3, 0.4, -2.9};
  const Pose2 r = between(a, compose(a, b));
  EXPECT_NEAR(r.x, b.x, 1e-12); EXPECT_NEAR(r.y, b.y, 1e-12); EXPECT_NEAR(wrap(r.yaw - b.yaw), 0, 1e-12);
}

TEST(Check, RejectsEachBadObservation)
{
  const Config c;
  const Observation good{10.0, {1, 0, 0}, 0.9, 1.0, true};
  const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(check(good, 10.1, c), Reject::None);
  EXPECT_EQ(check(good, 10.0 + c.max_age + 0.01, c), Reject::Stale);
  EXPECT_EQ(check(good, 10.0 - c.max_future - 0.01, c), Reject::Future);
  auto o = good; o.transform_ok = false; EXPECT_EQ(check(o, 20.0, c), Reject::Stale); EXPECT_EQ(check(o, 10.1, c), Reject::NoTransform);
  o = good; o.tote.x = nan; EXPECT_EQ(check(o, 10.1, c), Reject::NotFinite);
  o = good; o.confidence = nan; EXPECT_EQ(check(o, 10.1, c), Reject::NotFinite);
  for (double d : {0.0, -1.0, 99.0, nan, inf}) {
    o = good; o.depth = d; EXPECT_EQ(check(o, 10.1, c), Reject::BadDepth) << d;
  }
  o = good; o.confidence = 0.1; EXPECT_EQ(check(o, 10.1, c), Reject::LowConfidence);
}

TEST(Mission, FixtureSuccessVisitsEveryStateInOrder)
{
  Sim s; s.core.start(0, false);
  EXPECT_TRUE(s.step().request_nav);
  s.nav = NavStatus::Running; EXPECT_EQ(s.step().state, State::Navigate);
  s.nav = NavStatus::Succeeded;
  EXPECT_EQ(s.step().state, State::Acquire);
  EXPECT_EQ(s.until(State::Validate, 5).state, State::Validate);
  EXPECT_EQ(s.until(State::Align, 5).state, State::Align);
  EXPECT_EQ(s.until(State::Verify, 60).state, State::Verify);
  const double entered = s.t;
  EXPECT_EQ(s.until(State::Success, 10).state, State::Success);
  EXPECT_GE(s.t - entered, s.cfg.verify_hold);
  const Pose2 e = s.dock_error();
  EXPECT_LT(std::hypot(e.x, e.y), 0.05); EXPECT_LT(std::abs(e.yaw), 0.0873);
  EXPECT_EQ(s.core.recoveries(), 0);
}

TEST(Mission, StaleNavSuccessFromEarlierGoalIsIgnored)
{
  Sim s; s.core.start(0, false); s.nav = NavStatus::Succeeded;
  s.step(); EXPECT_EQ(s.step().state, State::Navigate);
}

TEST(Mission, NavigationFailureAndTimeoutAbort)
{
  Sim a; a.core.start(0, false); a.step(); a.nav = NavStatus::Failed;
  EXPECT_EQ(a.step().state, State::Aborted);
  Config c; c.navigate_timeout = 1; Sim b(c); b.core.start(0, false); b.step(); b.nav = NavStatus::Running;
  const Output o = b.until(State::Success, 5);
  EXPECT_EQ(o.state, State::Aborted); EXPECT_TRUE(o.cancel_nav); EXPECT_EQ(o.reason, "navigation timeout");
}

TEST(Mission, NoVelocityAuthorityBeforeAlign)
{
  Sim s; s.core.start(0, false); Output o = s.step();
  EXPECT_FALSE(o.owns_velocity); s.nav = NavStatus::Running; EXPECT_FALSE(s.step().owns_velocity);
  s.nav = NavStatus::Succeeded; o = s.step();
  while (o.state == State::Acquire || o.state == State::Validate) {
    EXPECT_FALSE(o.owns_velocity); EXPECT_EQ(o.cmd.v, 0); o = s.step();
  }
  EXPECT_EQ(o.state, State::Align); EXPECT_TRUE(o.owns_velocity);
}

TEST(Mission, CancelStopsInEveryActiveState)
{
  for (State target : {State::Navigate, State::Acquire, State::Validate, State::Align, State::Verify}) {
    Sim s; s.core.start(0, target != State::Navigate); Output o;
    if (target == State::Acquire) {s.visible = false;}
    for (int i = 0; i < 4000 && s.core.state() != target; ++i) {s.step();}
    ASSERT_EQ(s.core.state(), target);
    s.cancel = true; o = s.step();
    EXPECT_EQ(o.state, State::Canceled); EXPECT_EQ(o.cmd.v, 0); EXPECT_EQ(o.cmd.w, 0);
    EXPECT_FALSE(o.owns_velocity); EXPECT_EQ(o.cancel_nav, target == State::Navigate);
  }
}

TEST(Mission, NeverAcquiredReportsWhy)
{
  Sim s; s.core.start(0, true); s.tf_ok = false; const Output o = s.until(State::Success, 30);
  EXPECT_EQ(o.state, State::Aborted); EXPECT_NE(o.reason.find("no_transform"), std::string::npos);
  EXPECT_EQ(s.max_v, 0);
}

TEST(Mission, StaleFramesNeverStartMotion)
{
  Sim s; s.obs_lag = 0.8; s.core.start(0, true); const Output o = s.until(State::Success, 30);
  EXPECT_EQ(o.state, State::Aborted); EXPECT_NE(o.reason.find("stale"), std::string::npos); EXPECT_EQ(s.max_v, 0);
}

TEST(Mission, UnstableEstimateRecoversABoundedNumberOfTimes)
{
  Sim s; s.pos_noise = 0.25; s.core.start(0, true); const Output o = s.until(State::Success, 200);
  EXPECT_EQ(o.state, State::Aborted); EXPECT_EQ(s.core.recoveries(), s.cfg.max_recoveries);
  EXPECT_NE(o.reason.find("recoveries exhausted"), std::string::npos);
}

TEST(Mission, TargetLossStopsBeforeRecovering)
{
  Sim s; s.core.start(0, true); s.until(State::Align, 10); for (int i = 0; i < 20; ++i) {s.step();}
  s.visible = false; const double lost = s.t; Output o; bool stopped = false;
  while (s.core.state() == State::Align && s.t < lost + 5) {
    o = s.step();
    if (s.t - lost > s.cfg.max_age + 0.1 && s.core.state() == State::Align) {
      EXPECT_EQ(o.cmd.v, 0); EXPECT_EQ(o.cmd.w, 0); stopped = true;
    }
  }
  EXPECT_TRUE(stopped); EXPECT_EQ(o.state, State::Recover); EXPECT_EQ(o.reason, "target lost");
}

TEST(Mission, SafetyInputsAbortAlignment)
{
  struct Case {const char * why; void (* breakit)(Sim &);};
  for (const Case & c : {Case{"contact detected", [](Sim & s) {s.contact = true;}},
      Case{"odometry missing or stale", [](Sim & s) {s.odom_ok = false;}},
      Case{"scan missing or stale", [](Sim & s) {s.scan_ok = false;}},
      Case{"obstacle inside clearance", [](Sim & s) {s.clearance = 0.2;}}})
  {
    Sim s; s.core.start(0, true); ASSERT_EQ(s.until(State::Align, 10).state, State::Align);
    c.breakit(s); const Output o = s.step();
    EXPECT_EQ(o.state, State::Aborted) << c.why; EXPECT_EQ(o.reason, c.why); EXPECT_EQ(o.cmd.v, 0);
  }
}

TEST(Mission, ContactDuringNavigationAbortsAndCancelsNav)
{
  Sim s; s.core.start(0, false); s.step(); s.nav = NavStatus::Running; s.step(); s.contact = true;
  const Output o = s.step();
  EXPECT_EQ(o.state, State::Aborted); EXPECT_TRUE(o.cancel_nav); EXPECT_EQ(o.reason, "contact detected");
}

TEST(Mission, RecoveryNeverReversesPastTheApproachStart)
{
  Sim s; s.core.start(0, true); s.until(State::Align, 10); const double x0 = s.robot.x;
  for (int i = 0; i < 60; ++i) {s.step();}
  ASSERT_GT(s.robot.x, x0 + 0.1); s.visible = false;
  double lowest = s.robot.x;
  while (!is_terminal(s.step().state)) {lowest = std::min(lowest, s.robot.x);}
  EXPECT_GE(lowest, x0 - 0.02);
}

TEST(Mission, AlignTimeoutIsBounded)
{
  Config c; c.align_timeout = 1; c.max_recoveries = 1; Sim s(c); s.core.start(0, true);
  const Output o = s.until(State::Success, 100);
  EXPECT_EQ(o.state, State::Aborted); EXPECT_NE(o.reason.find("alignment timeout"), std::string::npos);
}

TEST(Mission, VerifyFailsWhenRobotKeepsMoving)
{
  Sim s; s.core.start(0, true); ASSERT_EQ(s.until(State::Verify, 60).state, State::Verify);
  s.robot.x -= 0.10; const Output o = s.until(State::Recover, 20);
  EXPECT_EQ(o.state, State::Recover); EXPECT_EQ(o.reason, "alignment not stable in verify");
}

TEST(Mission, ClockJumpBackAborts)
{
  Sim s; s.core.start(0, true); s.until(State::Align, 10); s.t = 0.0;
  EXPECT_EQ(s.step().state, State::Aborted);
}

TEST(Controller, ConvergesWithinLimitsFromManyStarts)
{
  int ok = 0, n = 0;
  for (double y : {-0.35, -0.15, 0.0, 0.15, 0.35}) {
    for (double yaw : {-0.35, 0.0, 0.35}) {
      for (double x : {-0.3, 0.0, 0.3}) {
        Sim s; s.tote = {2.0, 0, 0}; s.robot = {x, y, yaw}; s.core.start(0, true); ++n;
        const Output o = s.until(State::Success, 200); const Pose2 e = s.dock_error();
        ok += o.state == State::Success && std::hypot(e.x, e.y) < 0.05 && std::abs(e.yaw) < 0.0873;
        EXPECT_LE(s.max_v, s.cfg.max_v + 1e-9); EXPECT_LE(s.max_w, s.cfg.max_w + 1e-9);
      }
    }
  }
  EXPECT_EQ(ok, n);
}

TEST(Controller, FinishesDespiteStaticFriction)
{
  // Regression for Gazebo run devB_dev_00: drive/turn chatter at the stop radius plus a base that ignores slow turns.
  for (int seed = 0; seed < 60; ++seed) {
    Sim s; s.rng.seed(seed); s.stiction_w = 0.18; s.pos_noise = 0.003;
    std::uniform_real_distribution<double> u(-1, 1);
    s.robot = {0.25 * u(s.rng), 0.3 * u(s.rng), 0.3 * u(s.rng)}; s.tote = {2.0, 0, 0.1 * u(s.rng)};
    s.core.start(0, true); const Output o = s.until(State::Success, 60);
    EXPECT_EQ(o.state, State::Success) << "seed " << seed << " " << o.reason; EXPECT_EQ(s.core.recoveries(), 0) << seed;
  }
}

TEST(Controller, NonFiniteReplacementPolicyAborts)
{
  Sim s; s.core.set_controller([](const Pose2 &, const Config &, void *) {return Twist2{NAN, 0};}, nullptr);
  s.core.start(0, true); const Output o = s.until(State::Success, 20);
  EXPECT_EQ(o.state, State::Aborted); EXPECT_EQ(o.reason, "controller output not finite");
}

TEST(Policy, LoadsRunsAndRejectsMalformedFiles)
{
  const std::string path = testing::TempDir() + "wdl_policy.txt";
  const auto write = [&](const std::string & t) {std::ofstream(path) << t;};
  MlpPolicy p;
  EXPECT_FALSE(p.load("/nonexistent"));
  write("wdl_mlp 1 1 2 4 1 0 0 0 0 1 0 0 0 0");
  ASSERT_TRUE(p.load(path));
  const Config c; const Twist2 t = p({0.5, 0.1, 0}, c);
  EXPECT_NEAR(t.v, std::tanh(0.5) * c.max_v, 1e-12); EXPECT_NEAR(t.w, std::tanh(0.4) * c.max_w, 1e-12);
  for (const char * bad : {"", "other 1 1 2 4", "wdl_mlp 1 1 2 3 1 1 1 1 1 1 0 0", "wdl_mlp 1 1 2 4 1 0 0", "wdl_mlp 1 1 2 4 nan 0 0 0 0 1 0 0 0 0"}) {
    write(bad); EXPECT_FALSE(p.load(path)) << bad; EXPECT_FALSE(p.loaded());
  }
  std::remove(path.c_str());
}
