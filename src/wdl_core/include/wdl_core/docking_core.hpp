#pragma once
// Docking logic with no ROS or simulator types. Units: metres, radians, seconds (simulation time).
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace wdl
{
struct Pose2 { double x{0}, y{0}, yaw{0}; };
struct Twist2 { double v{0}, w{0}; };

double wrap(double a);
Pose2 compose(const Pose2 & a, const Pose2 & b);   // a * b
Pose2 between(const Pose2 & a, const Pose2 & b);   // a^-1 * b

struct Config
{
  // observation checks
  double max_age{0.5}, max_future{0.05}, min_confidence{0.5}, min_depth{0.4}, max_depth{4.0};
  // VALIDATE: consecutive good observations that must agree
  int validate_count{5};
  double validate_pos_spread{0.04}, validate_yaw_spread{0.10};
  // alignment
  double standoff{0.90};               // base origin to tote origin, along the tote x axis on the floor
  double max_v{0.15}, max_w{0.35}, max_reverse{0.08};
  double min_turn{0.20};               // slowest useful in-place turn rate
  double max_workspace{3.0};           // abort if the dock pose is farther than this in ALIGN
  double pos_tol{0.015}, yaw_tol{0.03};    // stop limits, tighter than the verify limits below
  double verify_pos_tol{0.05}, verify_yaw_tol{0.0873};
  double verify_hold{1.0}, still_v{0.01}, still_w{0.02};
  double min_clearance{0.32};          // LiDAR range measured from the base origin
  // time limits
  double navigate_timeout{180}, acquire_timeout{15}, validate_timeout{10}, align_timeout{60}, verify_timeout{8};
  double loss_grace{1.0};              // ALIGN: hold still this long before treating the target as lost
  int max_recoveries{2};
  double recovery_distance{0.40}, recovery_timeout{12};
};

// A target estimate already expressed in the odometry frame and projected to the floor.
struct Observation
{
  double stamp{0};
  Pose2 tote;             // tote origin; yaw is the direction the robot must face
  double confidence{0};
  double depth{0};        // median measured depth of the target, metres
  bool transform_ok{false};
};

enum class Reject { None, NotFinite, Stale, Future, NoTransform, BadDepth, LowConfidence };
Reject check(const Observation & o, double now, const Config & c);
const char * to_string(Reject r);

enum class State { Idle, Navigate, Acquire, Validate, Align, Verify, Recover, Success, Aborted, Canceled };
const char * to_string(State s);
bool is_terminal(State s);

enum class NavStatus { None, Running, Succeeded, Failed };

struct Input
{
  double now{0};
  NavStatus nav{NavStatus::None};
  std::optional<Pose2> odom;          // newest odometry pose
  double odom_stamp{0};
  Twist2 measured;
  std::optional<Observation> obs;     // newest observation, may repeat between ticks
  std::optional<double> clearance;    // nearest LiDAR return, empty if the scan is missing or stale
  bool contact{false};
  bool cancel{false};
};

struct Output
{
  State state{State::Idle};
  Twist2 cmd;
  bool owns_velocity{false};          // true only while the docking controller may command the base
  bool request_nav{false}, cancel_nav{false};
  std::string reason;                 // failure or recovery reason
  Pose2 error;                        // dock pose in the robot frame, when known
  bool error_valid{false};
};

// Smooth differential-drive approach (Park & Kuipers style) to a goal given in the robot frame.
Twist2 align_control(const Pose2 & goal_in_robot, const Config & c);

// Behaviour-cloned alternative to align_control. Same observation: the dock pose in the robot frame.
class MlpPolicy
{
public:
  // Text file: "wdl_mlp 1", layer count, then per layer "rows cols" + weights (row-major) + biases. False if malformed.
  bool load(const std::string & path);
  bool loaded() const {return !layers_.empty();}
  Twist2 operator()(const Pose2 & goal_in_robot, const Config & c) const;

private:
  struct Layer {int rows, cols; std::vector<double> w, b;};
  std::vector<Layer> layers_;
};

class DockingCore
{
public:
  explicit DockingCore(Config c);
  void start(double now, bool skip_navigation);
  Output tick(const Input & in);
  State state() const {return state_;}
  int recoveries() const {return recoveries_;}
  const Config & config() const {return cfg_;}
  // Lets another policy replace align_control while every safety check stays in this class.
  using Controller = Twist2 (*)(const Pose2 &, const Config &, void *);
  void set_controller(Controller f, void * ctx) {controller_ = f; ctx_ = ctx;}

private:
  void enter(State s, double now);
  void fail_or_recover(const std::string & why, const Input & in, Output & out);
  void abort(const std::string & why, double now);
  bool accept(const Input & in);

  Config cfg_;
  State state_{State::Idle};
  double entered_{0};
  bool nav_requested_{false}, nav_seen_running_{false};
  int recoveries_{0};
  std::string reason_;
  std::deque<Observation> window_;
  std::optional<Observation> target_;
  double last_stamp_{-1};
  Reject last_reject_{Reject::None};
  std::optional<double> settled_since_;
  std::optional<Pose2> recover_from_, align_from_;
  double reverse_limit_{0};
  Controller controller_{nullptr};
  void * ctx_{nullptr};
};
}  // namespace wdl
