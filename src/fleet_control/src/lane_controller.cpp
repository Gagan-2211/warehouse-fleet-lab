// One robot's lane controller: a FollowPath action server around fleet::Driver, in place of Nav2's controller server and velocity smoother.
// It runs once per wheel odometry message, so its rate (30 Hz) is tied to simulated time and does not depend on how fast the simulation runs.
// Position: the robot's own localisation (map -> odom from AMCL) and wheel odometry. It never sees the simulator's true pose.
#include <unistd.h>

#include <deque>
#include <fstream>
#include <iomanip>

#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "fleet_control/driver.hpp"

using FollowPath = nav2_msgs::action::FollowPath; using Goal = rclcpp_action::ServerGoalHandle<FollowPath>;
struct Pose {double t, x, y, yaw;};
template<class Q> double yaw_of(const Q & q) {return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));}
Pose join(const Pose & a, const Pose & b) {return {b.t, a.x + std::cos(a.yaw) * b.x - std::sin(a.yaw) * b.y, a.y + std::sin(a.yaw) * b.x + std::cos(a.yaw) * b.y, a.yaw + b.yaw};}

class LaneController : public rclcpp::Node
{
  std::string law_; std::unique_ptr<fleet::Driver> driver_; std::shared_ptr<Goal> goal_; int goals_ = 0; bool cancel_ = false, waiting_ = true; Pose drift_{-1, 0, 0, 0}; double fine_at_ = -1, driven_ = 0, fail_at_ = 1e9; fleet::Mpc * mpc_ = nullptr; std::deque<Pose> odom_; fleet::Driver::Points seen_; double seen_at_ = -1; std::ofstream log_;
  rclcpp_action::Server<FollowPath>::SharedPtr server_; rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_; std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  static constexpr double LIDAR_X = .202;

  void end(bool ok) {auto r = std::make_shared<FollowPath::Result>(); if (goal_ && goal_->is_active()) {cancel_ ? goal_->canceled(r) : ok ? goal_->succeed(r) : goal_->abort(r);} goal_.reset(); cancel_ = false;}

  rclcpp_action::GoalResponse asked(const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal> g)
  {
    bool ok = !g->path.poses.empty() && g->path.header.frame_id == "map" && (g->controller_id == "FollowLane" || g->controller_id == "BackOut" || g->controller_id == "TowLane");
    for (const auto & p : g->path.poses) {ok = ok && std::isfinite(p.pose.position.x + p.pose.position.y + p.pose.orientation.z + p.pose.orientation.w);}
    if (!ok) {RCLCPP_ERROR(get_logger(), "goal rejected: empty or broken path, or unknown controller '%s'", g->controller_id.c_str());} return ok ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
  }

  static fleet::Limits tow()
  {
    fleet::Limits l; l.v = l.v_back = .2; l.a = .15; l.a_plan = .12; l.w = .5; l.w_plan = .4; l.alpha = .5; l.alpha_plan = .4; return l;
  }

  void start(std::shared_ptr<Goal> h)
  {
    if (goal_ && goal_->is_active()) {goal_->abort(std::make_shared<FollowPath::Result>());}       // replaced by a newer goal
    std::vector<std::array<double, 3>> p; for (const auto & q : h->get_goal()->path.poses) {p.push_back({q.pose.position.x, q.pose.position.y, yaw_of(q.pose.orientation)});}
    goal_ = h; cancel_ = false; ++goals_; driver_->lim = h->get_goal()->controller_id == "TowLane" ? tow() : fleet::Limits{};      // same steering law; with another robot behind it only slower and gentler
    driver_->follow(fleet::Path(p, h->get_goal()->controller_id == "BackOut", driver_->lim));
  }

  void scan(const sensor_msgs::msg::LaserScan & m)
  {
    const double t = rclcpp::Time(m.header.stamp).seconds(); if (odom_.empty() || drift_.t < 0) {return;}
    const Pose * o = &odom_.back(); for (const auto & q : odom_) {if (std::abs(q.t - t) < std::abs(o->t - t)) {o = &q;}}
    const Pose p = join(drift_, *o); const double lx = p.x + LIDAR_X * std::cos(p.yaw), ly = p.y + LIDAR_X * std::sin(p.yaw); seen_.clear(); seen_at_ = t;
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      if (m.ranges[i] > m.range_min && m.ranges[i] < 2.5 && !fleet::lone(m.ranges, i)) {const double a = p.yaw + m.angle_min + i * m.angle_increment; seen_.push_back({lx + m.ranges[i] * std::cos(a), ly + m.ranges[i] * std::sin(a)});}
    }
  }

  void step(const nav_msgs::msg::Odometry & m)
  {
    const auto wall = std::chrono::steady_clock::now(); const Pose o{rclcpp::Time(m.header.stamp).seconds(), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)};
    const double dt = odom_.empty() ? .033 : o.t - odom_.back().t; if (dt <= 0) {return;} odom_.push_back(o); if (odom_.size() > 12) {odom_.pop_front();}
    if (!driver_->active() && !goal_) {fine_at_ = -1; return;}
    if (goal_ && goal_->is_canceling() && !cancel_) {cancel_ = true; driver_->halt();}
    const bool blind = drift_.t < 0 || o.t - drift_.t > 1.0 || o.t - seen_at_ > 1.0;                // no fresh localisation or lidar: brake and wait, after 2 s give the goal back
    if (!blind || fine_at_ < 0) {fine_at_ = o.t;} else if (o.t - fine_at_ > 2) {RCLCPP_ERROR(get_logger(), "no fresh localisation or lidar for more than 2 s: goal given up"); driver_->halt(); fine_at_ = -1;}
    driven_ += std::abs(m.twist.twist.linear.x) * dt; if (mpc_ && driven_ > fail_at_) {mpc_->cut(0);}      // failure test only: from here on the solver gives up at once
    const Pose p = join(drift_, o); const auto r = driver_->step(p.x, p.y, p.yaw, dt, seen_, blind);
    geometry_msgs::msg::Twist c; c.linear.x = r.v; c.angular.z = r.w; cmd_->publish(c);
    log_ << o.t << ',' << goals_ << ',' << r.mode << ',' << r.s << ',' << r.ref.x << ',' << r.ref.y << ',' << r.ref.th << ',' << r.ref.kappa << ',' << r.vref << ',' << p.x << ',' << p.y << ',' << fleet::wrap(p.yaw) << ',' << r.ey << ',' << r.eth << ',' << r.v << ',' << r.w << ','
         << m.twist.twist.linear.x << ',' << m.twist.twist.angular.z << ',' << r.us << ',' << std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - wall).count() << ',' << r.iters << ',' << r.status << ',' << r.clear << '\n';
    if (r.status == 2) {RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "%s gave no usable command: braking", law_.c_str());}
    if (r.missed) {RCLCPP_WARN(get_logger(), "end of path missed: %.3f m, %.3f rad", std::hypot(p.x - driver_->path().x.back(), p.y - driver_->path().y.back()), fleet::wrap(p.yaw - driver_->path().yaw_end));}
    if (r.done || r.missed || r.stopped) {end(r.done); log_.flush();}
  }

public:
  void close() {log_.close();}

  LaneController() : Node("lane_controller", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    law_ = get_parameter("controller").as_string(); std::map<std::string, rclcpp::Parameter> p; get_parameters("law", p); fleet::Params q; std::string text;
    for (const auto & [k, v] : p) {q[k] = v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? double(v.as_int()) : v.as_double(); text += (text.empty() ? "" : ", ") + k + "=" + v.value_to_string();}
    auto law = fleet::make_law(law_, q); mpc_ = dynamic_cast<fleet::Mpc *>(law.get()); fail_at_ = get_parameter_or("test_solver_fails_after_m", 1e9); driver_ = std::make_unique<fleet::Driver>(std::move(law)); log_.open(get_parameter("log").as_string()); if (!log_) {throw std::runtime_error("cannot write the control log");}
    log_ << "t,goal,mode,s,ref_x,ref_y,ref_th,ref_kappa,ref_v,x,y,yaw,ey,eth,cmd_v,cmd_w,odom_v,odom_w,law_us,cycle_us,iters,status,clear\n" << std::setprecision(6) << std::defaultfloat; log_.precision(8);
    cmd_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1); const auto best = rclcpp::SensorDataQoS().keep_last(2);
    subs_.push_back(create_subscription<tf2_msgs::msg::TFMessage>("tf", 20, [this](const tf2_msgs::msg::TFMessage & m) {
        for (const auto & t : m.transforms) {if (t.header.frame_id == "map") {drift_ = {rclcpp::Time(t.header.stamp).seconds(), t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)};}}}));
    subs_.push_back(create_subscription<sensor_msgs::msg::LaserScan>("scan", best, [this](const sensor_msgs::msg::LaserScan & m) {scan(m);}));
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>("odom", best, [this](const nav_msgs::msg::Odometry & m) {step(m);}));
    server_ = rclcpp_action::create_server<FollowPath>(this, "follow_path", [this](const auto & id, auto g) {return asked(id, g);}, [](auto) {return rclcpp_action::CancelResponse::ACCEPT;}, [this](auto h) {start(h);});
    RCLCPP_INFO(get_logger(), "ACTIVE CONTROLLER %s with %s", law_.c_str(), text.c_str());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv); auto node = std::make_shared<LaneController>(); rclcpp::spin(node);      // one thread: a goal, a cancel and a control step can never overlap
  node->close(); rclcpp::shutdown();                                                                // waits for the signal thread and closes ROS's own log
  // Ends here, without taking the DDS readers apart. When a whole fleet closes at once, Fast DDS 2.6 may still be handling "the other controller has gone" in its receive thread while a reader is being destroyed, and crashes
  // (StatefulReader::matched_writer_remove, 6 of 3,200 stops, results/shutdown/). An exception in the constructor still ends the process with an error as before.
  std::fflush(nullptr); _exit(0);
}
