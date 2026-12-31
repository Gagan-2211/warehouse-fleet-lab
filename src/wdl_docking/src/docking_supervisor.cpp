// ROS 2 action server around wdl::DockingCore. It never reads simulator ground truth.
// Velocity authority: publishes only on `docking_vel` (a prioritised twist_mux input), and only while the core owns it.
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "wdl_core/docking_core.hpp"
#include "wdl_msgs/action/dock_tote.hpp"
#include "wdl_msgs/msg/docking_status.hpp"
#include "wdl_msgs/msg/target_pose.hpp"

using Dock = wdl_msgs::action::DockTote;
using Nav = nav2_msgs::action::NavigateToPose;
using namespace std::chrono_literals;

class Supervisor : public rclcpp::Node
{
  using Goal = rclcpp_action::ServerGoalHandle<Dock>;
  using NavGoal = rclcpp_action::ClientGoalHandle<Nav>;

public:
  Supervisor()
  : Node("docking_supervisor"), core_(load()), tf_(get_clock()), listener_(tf_)
  {
    odom_frame_ = declare_parameter("odom_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    const std::string policy = declare_parameter("policy_file", "");
    if (!policy.empty()) {
      if (!policy_.load(policy)) {throw std::runtime_error("cannot load policy_file: " + policy);}
      controller_ = "learned";
    }
    core_.set_controller([](const wdl::Pose2 & e, const wdl::Config & c, void * self) {
        return static_cast<Supervisor *>(self)->control(e, c);
      }, this);
    const auto sensor = rclcpp::SensorDataQoS();
    target_sub_ = create_subscription<wdl_msgs::msg::TargetPose>("target_pose", 10,
        [this](wdl_msgs::msg::TargetPose::ConstSharedPtr m) {target_ = m;});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", sensor,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {odom_ = m;});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", sensor,
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(*m);});
    // Optional robot-side bumper. TIAGo has none, so by default this topic is silent and LiDAR clearance is the guard.
    bumper_sub_ = create_subscription<std_msgs::msg::Bool>("bumper", 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {contact_ = contact_ || m->data;});
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("docking_vel", 1);
    status_pub_ = create_publisher<wdl_msgs::msg::DockingStatus>("docking_status", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    nav_ = rclcpp_action::create_client<Nav>(this, "navigate_to_pose");
    server_ = rclcpp_action::create_server<Dock>(this, "dock_tote",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Dock::Goal> g) {return on_goal(*g);},
        [](std::shared_ptr<Goal>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [this](std::shared_ptr<Goal> g) {begin(g);});
    // Wall timer on purpose: it keeps firing, and can stop the robot, even if simulation time stalls.
    timer_ = create_wall_timer(50ms, [this] {tick();});
  }

  void stop() {cmd_pub_->publish(geometry_msgs::msg::Twist());}

private:
  wdl::Config load()
  {
    wdl::Config c;
    const auto p = [this](const char * n, double & v) {v = declare_parameter(n, v);};
    p("max_age", c.max_age); p("min_confidence", c.min_confidence);
    p("min_depth", c.min_depth); p("max_depth", c.max_depth);
    p("standoff", c.standoff); p("max_v", c.max_v); p("max_w", c.max_w); p("max_reverse", c.max_reverse);
    p("pos_tol", c.pos_tol); p("yaw_tol", c.yaw_tol); p("verify_hold", c.verify_hold);
    p("min_clearance", c.min_clearance); p("max_workspace", c.max_workspace);
    p("navigate_timeout", c.navigate_timeout); p("acquire_timeout", c.acquire_timeout);
    p("validate_timeout", c.validate_timeout); p("align_timeout", c.align_timeout);
    p("verify_timeout", c.verify_timeout); p("recovery_distance", c.recovery_distance);
    c.max_recoveries = static_cast<int>(declare_parameter("max_recoveries", c.max_recoveries));
    return c;
  }

  wdl::Twist2 control(const wdl::Pose2 & e, const wdl::Config & c)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const wdl::Twist2 t = policy_.loaded() ? policy_(e, c) : wdl::align_control(e, c);
    inference_us_ += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    ++control_ticks_;
    limited_ticks_ += t.v < -c.max_reverse || t.v > c.max_v || std::abs(t.w) > c.max_w;
    return t;
  }

  static double yaw(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }
  double now_s() {return now().seconds();}

  rclcpp_action::GoalResponse on_goal(const Dock::Goal & g)
  {
    const auto & q = g.staging_pose.pose;
    const bool pose_ok = !g.staging_pose.header.frame_id.empty() && std::isfinite(q.position.x) &&
      std::isfinite(q.position.y) && std::abs(std::hypot(q.orientation.z, q.orientation.w) - 1) < 0.01;
    if (goal_ || (!g.skip_navigation && !pose_ok)) {
      RCLCPP_WARN(get_logger(), "goal rejected: %s", goal_ ? "a mission is active" : "invalid staging pose");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void begin(std::shared_ptr<Goal> g)
  {
    goal_ = g;
    ++mission_; control_ticks_ = limited_ticks_ = 0; inference_us_ = 0;
    nav_goal_.reset(); nav_status_ = wdl::NavStatus::None; nav_busy_ = false; cancel_sent_ = finishing_ = false;
    contact_ = false; target_.reset(); method_.clear(); last_state_ = wdl::State::Idle;
    started_ = now_s(); clock_seen_ = started_; clock_wall_ = std::chrono::steady_clock::now();
    core_.start(started_, g->get_goal()->skip_navigation);
  }

  void on_scan(const sensor_msgs::msg::LaserScan & s)
  {
    try {
      const auto t = tf_.lookupTransform(base_frame_, s.header.frame_id, tf2::TimePointZero).transform;
      const double th = yaw(t.rotation);
      double best = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < s.ranges.size(); ++i) {
        const double r = s.ranges[i];
        if (!std::isfinite(r) || r < s.range_min || r > s.range_max) {continue;}
        const double a = th + s.angle_min + i * s.angle_increment;
        best = std::min(best, std::hypot(t.translation.x + r * std::cos(a), t.translation.y + r * std::sin(a)));
      }
      // No return at all inside range means free space out to range_max.
      clearance_ = std::isfinite(best) ? best : s.range_max;
      scan_stamp_ = rclcpp::Time(s.header.stamp).seconds();
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "scan transform: %s", e.what());
    }
  }

  // The camera moves with the robot, so the pose is transformed at the image time, not at the latest time.
  std::optional<wdl::Observation> observation()
  {
    if (!target_) {return std::nullopt;}
    wdl::Observation o;
    o.stamp = rclcpp::Time(target_->header.stamp).seconds();
    o.confidence = target_->confidence;
    o.depth = target_->median_depth;
    try {
      const auto t = tf_.lookupTransform(odom_frame_, target_->header.frame_id, tf2_ros::fromMsg(target_->header.stamp));
      geometry_msgs::msg::Pose p;
      tf2::doTransform(target_->pose, p, t);
      const auto & q = p.orientation;
      // Heading is the tote x axis projected on the floor, which stays meaningful when the tote is tilted.
      o.tote = {p.position.x, p.position.y,
        std::atan2(2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y * q.y + q.z * q.z))};
      o.transform_ok = true;
    } catch (const tf2::TransformException &) {
      o.transform_ok = false;
    }
    return o;
  }

  void send_nav()
  {
    if (!nav_->action_server_is_ready()) {nav_status_ = wdl::NavStatus::Failed; return;}
    Nav::Goal g;
    g.pose = goal_->get_goal()->staging_pose;
    g.pose.header.stamp = now();
    rclcpp_action::Client<Nav>::SendGoalOptions o;
    const int id = mission_;
    nav_busy_ = true;
    o.goal_response_callback = [this, id](NavGoal::SharedPtr h) {
        if (id != mission_) {if (h) {nav_->async_cancel_goal(h);} return;}
        nav_goal_ = h;
        nav_status_ = h ? wdl::NavStatus::Running : wdl::NavStatus::Failed;
        nav_busy_ = static_cast<bool>(h);
      };
    o.result_callback = [this, id](const NavGoal::WrappedResult & r) {
        if (id != mission_) {return;}
        nav_status_ = r.code == rclcpp_action::ResultCode::SUCCEEDED ?
          wdl::NavStatus::Succeeded : wdl::NavStatus::Failed;
        nav_busy_ = false;
      };
    nav_->async_send_goal(g, o);
  }

  void tick()
  {
    if (!goal_) {return;}
    const double t = now_s();
    const auto wall = std::chrono::steady_clock::now();
    if (t != clock_seen_) {clock_seen_ = t; clock_wall_ = wall;}

    wdl::Input in;
    in.now = t;
    in.nav = nav_status_;
    if (odom_) {
      const auto & p = odom_->pose.pose;
      in.odom = wdl::Pose2{p.position.x, p.position.y, yaw(p.orientation)};
      in.odom_stamp = rclcpp::Time(odom_->header.stamp).seconds();
      in.measured = {odom_->twist.twist.linear.x, odom_->twist.twist.angular.z};
    }
    in.obs = observation();
    if (t - scan_stamp_ <= core_.config().max_age) {in.clearance = clearance_;}
    in.contact = contact_;
    const bool stalled = wall - clock_wall_ > 2s;
    in.cancel = goal_->is_canceling() || stalled || !rclcpp::ok();
    const wdl::Output out = core_.tick(in);

    if (out.request_nav) {send_nav();}
    if (out.cancel_nav) {want_nav_cancel_ = true;}
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = out.cmd.v; cmd.angular.z = out.cmd.w;
    // One explicit zero on release, so the last command can never be a moving one.
    if (out.owns_velocity || owned_) {cmd_pub_->publish(cmd);}
    owned_ = out.owns_velocity;
    if (out.error_valid) {error_ = out.error;}
    if (target_) {method_ = target_->method;}
    if (out.state != last_state_) {
      RCLCPP_INFO(get_logger(), "%.2f %s -> %s %s", t, wdl::to_string(last_state_), wdl::to_string(out.state),
        out.reason.c_str());
      last_state_ = out.state;
    }
    report(out, in, stalled);
    if (wdl::is_terminal(out.state)) {finish(out, stalled, wall);}
  }

  void finish(const wdl::Output & out, bool stalled, std::chrono::steady_clock::time_point wall)
  {
    stop();
    // Nav2 must confirm that it stopped before the mission result is reported.
    if (want_nav_cancel_ && nav_busy_) {
      if (!finishing_) {finishing_ = true; cancel_wall_ = wall;}
      if (!cancel_sent_ && nav_goal_) {nav_->async_cancel_goal(nav_goal_); cancel_sent_ = true;}
      if (wall - cancel_wall_ < 5s) {return;}
      RCLCPP_ERROR(get_logger(), "Nav2 did not confirm the cancel within 5 s");
    }
    want_nav_cancel_ = false;
    auto r = std::make_shared<Dock::Result>();
    r->success = out.state == wdl::State::Success;
    r->final_state = wdl::to_string(out.state);
    r->reason = stalled ? "clock stalled" : out.reason;
    r->recoveries = core_.recoveries();
    r->elapsed = static_cast<float>(now_s() - started_);
    r->position_error = static_cast<float>(std::hypot(error_.x, error_.y));
    r->heading_error = static_cast<float>(std::abs(error_.yaw));
    r->target_method = method_; r->controller = controller_;
    r->control_ticks = control_ticks_; r->limited_ticks = limited_ticks_;
    r->mean_inference_us = control_ticks_ ? inference_us_ / control_ticks_ : 0;
    const auto g = goal_;
    goal_.reset();
    if (r->success) {g->succeed(r);} else if (g->is_canceling()) {g->canceled(r);} else {g->abort(r);}
  }

  void report(const wdl::Output & out, const wdl::Input & in, bool stalled)
  {
    wdl_msgs::msg::DockingStatus s;
    s.header.stamp = now(); s.header.frame_id = base_frame_;
    s.state = wdl::to_string(out.state); s.reason = out.reason; s.owns_velocity = out.owns_velocity;
    s.error_valid = out.error_valid;
    s.error_x = out.error.x; s.error_y = out.error.y; s.error_yaw = out.error.yaw;
    s.cmd_v = out.cmd.v; s.cmd_w = out.cmd.w;
    s.clearance = in.clearance.value_or(std::numeric_limits<double>::quiet_NaN());
    s.recoveries = core_.recoveries(); s.target_method = method_; s.controller = controller_;
    status_pub_->publish(s);
    auto fb = std::make_shared<Dock::Feedback>();
    fb->state = s.state;
    fb->position_error = std::hypot(s.error_x, s.error_y); fb->heading_error = std::abs(s.error_yaw);
    goal_->publish_feedback(fb);
    if (++diag_count_ % 20) {return;}
    diagnostic_msgs::msg::DiagnosticStatus d;
    d.name = "docking_supervisor"; d.hardware_id = "wdl"; d.message = s.state + (s.reason.empty() ? "" : ": " + s.reason);
    d.level = out.state == wdl::State::Aborted || stalled ? d.ERROR : in.clearance ? d.OK : d.WARN;
    const auto kv = [&d](const char * k, const std::string & v) {
        d.values.emplace_back(); d.values.back().key = k; d.values.back().value = v;
      };
    kv("target_age", in.obs ? std::to_string(in.now - in.obs->stamp) : "none");
    kv("target_check", in.obs ? wdl::to_string(wdl::check(*in.obs, in.now, core_.config())) : "none");
    kv("clearance", in.clearance ? std::to_string(*in.clearance) : "none");
    kv("recoveries", std::to_string(core_.recoveries()));
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = s.header.stamp; a.status.push_back(d);
    diag_pub_->publish(a);
  }

  wdl::DockingCore core_;
  wdl::MlpPolicy policy_;
  std::string controller_{"classical"};
  uint32_t control_ticks_{0}, limited_ticks_{0};
  double inference_us_{0};
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  std::string odom_frame_, base_frame_, method_;
  rclcpp::Subscription<wdl_msgs::msg::TargetPose>::SharedPtr target_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr bumper_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<wdl_msgs::msg::DockingStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp_action::Server<Dock>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<Goal> goal_;
  NavGoal::SharedPtr nav_goal_;
  wdl_msgs::msg::TargetPose::ConstSharedPtr target_;
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  wdl::NavStatus nav_status_{wdl::NavStatus::None};
  wdl::State last_state_{wdl::State::Idle};
  wdl::Pose2 error_;
  double clearance_{0}, scan_stamp_{-1e9}, started_{0}, clock_seen_{0};
  std::chrono::steady_clock::time_point clock_wall_, cancel_wall_;
  bool contact_{false}, owned_{false}, nav_busy_{false}, want_nav_cancel_{false}, cancel_sent_{false}, finishing_{false};
  int mission_{0};
  unsigned diag_count_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Supervisor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
}
