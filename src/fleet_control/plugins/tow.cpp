// Drawbar between two robots for Gazebo Classic. A pin (ODE ball joint) is created between the two bodies exactly where they stand, so nothing is moved into place;
// from then on the tower's wheel torque has to pull the other robot through the physics engine. This plugin never sets a pose or a velocity of a robot.
// /R0x/hitch        std_msgs/String  "couple R05" or "release": the robot in front asks for its own drawbar
// /R0x/neutral      std_msgs/Bool    true: this robot's wheel motors let go and only bearing friction is left; false: motors back
// /R0x/cmd_vel      geometry_msgs/Twist  read only: a robot whose motors were off once gets its wheel speeds from here (see `Bot::own`)
// /R0x/hitch_state  std_msgs/String  JSON answer of the drawbar's own sensors: state, hinge force, distance, angle
// Since Phase 6.1 a robot can be pulled at its front or at its back (it has a hitch point at both ends), and the pin takes hold at any angle up to TURN, because a broken robot does not always stand in line.
// Refuses to couple unless hitch points, heading and speeds fit; opens by itself above break_N. Writes everything to tow.csv.
#include <algorithm>
#include <cmath>
#include <chrono>
#include "drive_lease.hpp"
#include "stop_isolation.hpp"
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <vector>

#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

namespace gazebo
{
using ignition::math::Vector3d;
constexpr double ARM = .35, HIGH = .15;                                    // hitch points: this far behind the tower's and ahead of the towed robot's axle, this high
constexpr double REACH = .08, TURN = .873, SLOW = .03;                     // couples only within 8 cm, 50 degrees (then the bodies are still 6 cm apart) and 3 cm/s
constexpr double BEARING = .2;                                             // Nm, wheel bearing friction of the robot model once the motor lets go

class Tow : public WorldPlugin
{
  struct Bot {physics::ModelPtr model; physics::LinkPtr base; physics::JointPtr wheel[2]; double motor = 0; bool neutral = false;
    // gazebo_ros_diff_drive adds up "wanted minus real wheel speed" without a limit. A towed robot's wheels turn although it wants to stand, so that sum runs away, and with the motors back the robot
    // would race off at full torque. After its first tow this plugin therefore sets the wheel speeds itself: same torque, acceleration, wheel size and track as in the robot's own drive.
    bool own = false; double want[2] = {0, 0}, set[2] = {0, 0}, radius = 0, track = 0, accel = 0, sum = 0; rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state;
    DriveLease lease; StopIsolation isolation; rclcpp::Publisher<std_msgs::msg::String>::SharedPtr isolated; bool guard_stopping=false; double last_zero=-9; unsigned suppressed=0; rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd;};
  struct Bar {std::string to; bool back = false; physics::JointPtr pin; double force = 0; Vector3d a, b;};      // a, b: where the pin sits in the two bodies
  physics::WorldPtr world_; gazebo_ros::Node::SharedPtr node_; std::map<std::string, Bot> bots_; std::map<std::string, Bar> bars_; std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_; std::vector<std::pair<std::string, std::string>> todo_;
  std::mutex lock_; event::ConnectionPtr tick_, motors_; std::ofstream log_, guard_log_; bool drive_guard_=false; double break_ = 400, last_ = 0; transport::NodePtr gz_; transport::PublisherPtr look_;

  static double wall_now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  void guard_note(const std::string & k,const Bot & b,double t,const char * state)
  {
    guard_log_<<t<<','<<k<<','<<state<<','<<b.lease.stamp<<','<<b.lease.cmd_sim<<','<<b.own<<','<<b.neutral<<','<<b.suppressed<<'\n';guard_log_.flush();
  }

  void isolation_note(const std::string & k,Bot & b,double t)
  {
    if(!b.isolation.latched)return;
    double wheel=0.,target=0.;if(!std::isfinite(b.radius)||b.radius<=0)return;for(int i=0;i<2;++i){const double ws=std::abs(b.wheel[i]->GetVelocity(0))*b.radius,ts=std::abs(b.wheel[i]->GetParam("vel",0))*b.radius;if(!std::isfinite(ws)||!std::isfinite(ts)){b.isolation.observe(t,b.neutral,NAN,NAN);return;}wheel=std::max(wheel,ws);target=std::max(target,ts);}
    if(!b.isolation.observe(t,b.neutral,wheel,target))return;
    std_msgs::msg::String m;std::ostringstream o;o.precision(12);o<<"{\"robot\":\""<<k<<"\",\"stamp\":"<<t<<",\"last_lease\":"<<b.isolation.last_lease<<",\"request_stamp\":"<<b.isolation.request_stamp<<",\"stationary_s\":"<<(t-b.isolation.still_since)<<",\"wheel_speed_mps\":"<<wheel<<",\"target_speed_mps\":"<<target<<",\"latched\":true,\"matched\":true,\"neutral\":false,\"stopped\":true}";m.data=o.str();b.isolated->publish(m);
  }

  static double turn(const Bot & a, const Bot & b) {return std::remainder(a.base->WorldPose().Rot().Yaw() - b.base->WorldPose().Rot().Yaw(), 2 * M_PI);}
  static double speed(const Bot & a) {const auto v = a.base->WorldLinearVel(); return std::hypot(v.X(), v.Y());}

  void say(const std::string & k, const std::string & state, const std::string & to, const std::string & why, double force = 0)
  {
    const double t = world_->SimTime().Double(); std::ostringstream s; double d = 0, w = 0, vt = speed(bots_[k]), vv = 0, slip = 0;
    if (bots_.count(to)) {
      const Bot & a = bots_[k], & b = bots_[to]; const auto q = a.base->WorldPose().Pos() - b.base->WorldPose().Pos(); d = std::hypot(q.X(), q.Y()); w = turn(a, b); if (bars_.count(k) && bars_[k].back) {w = std::remainder(w - M_PI, 2 * M_PI);} vv = speed(b);
      if (bars_.count(k)) {slip = (a.base->WorldPose().CoordPositionAdd(bars_[k].a) - b.base->WorldPose().CoordPositionAdd(bars_[k].b)).Length();}
    }
    s.precision(4); s << "{\"t\": " << std::fixed << t << ", \"state\": \"" << state << "\", \"with\": \"" << to << "\", \"why\": \"" << why << "\", \"force_N\": " << force << ", \"distance_m\": " << d << ", \"angle_deg\": " << w * 180 / M_PI << "}";
    std_msgs::msg::String m; m.data = s.str(); bots_[k].state->publish(m);
    log_ << std::fixed << t << ',' << k << ',' << to << ',' << state << ',' << force << ',' << d << ',' << w * 180 / M_PI << ',' << slip << ',' << vt << ',' << vv << ',' << why << '\n'; log_.flush();
  }

  void show(const std::string & k, bool on)                                // the drawbar is folded away until it is used
  {
    msgs::Visual m; m.set_name(k + "::base::drawbar"); m.set_parent_name(k + "::base"); m.set_visible(on); if (look_) {look_->Publish(m);}
  }

  void couple(const std::string & k, const std::string & to)
  {
    if (!bots_.count(to) || to == k || bars_.count(k)) {return say(k, "refused", to, bars_.count(k) ? "drawbar in use" : "no such robot");}
    Bot & a = bots_[k], & b = bots_[to]; const auto pa = a.base->WorldPose(), pb = b.base->WorldPose(); const Vector3d ha = pa.CoordPositionAdd(Vector3d(-ARM, 0, HIGH)), front = pb.CoordPositionAdd(Vector3d(ARM, 0, HIGH)), rear = pb.CoordPositionAdd(Vector3d(-ARM, 0, HIGH)); const bool back = (ha - rear).Length() < (ha - front).Length(); const Vector3d hb = back ? rear : front;
    const double off = (ha - hb).Length(), w = std::abs(std::remainder(turn(a, b) - (back ? M_PI : 0), 2 * M_PI)); std::ostringstream why; why.precision(3);
    if (off > REACH) {why << "hitch points " << off << " m apart";} else if (w > TURN) {why << "headings differ by " << w * 180 / M_PI << " degrees";} else if (speed(a) > SLOW || speed(b) > SLOW) {why << "still moving";} else if (!b.neutral) {why << to << " has not released its wheels";}
    if (!why.str().empty()) {return say(k, "refused", to, why.str());}
    const Vector3d at = (ha + hb) / 2; Bar bar; bar.to = to; bar.back = back; bar.a = pa.Rot().RotateVectorReverse(at - pa.Pos()); bar.b = pb.Rot().RotateVectorReverse(at - pb.Pos());
    bar.pin = world_->Physics()->CreateJoint("ball", a.model); bar.pin->SetName("drawbar_" + k + "_" + to); bar.pin->SetProvideFeedback(true); bar.pin->Attach(a.base, b.base); bar.pin->Load(a.base, b.base, ignition::math::Pose3d(bar.b, ignition::math::Quaterniond::Identity));
    bar.pin->SetModel(a.model); bar.pin->Init(); bar.pin->SetAnchor(0, at); bars_[k] = bar; show(k, true); why << "hitch points were " << off << " m apart, " << (back ? "at its back" : "at its front") << ", " << w * 180 / M_PI << " degrees"; say(k, "coupled", to, why.str());
  }

  void open(const std::string & k, const std::string & state, const std::string & why)
  {
    const auto i = bars_.find(k); if (i == bars_.end()) {return say(k, "open", "", "nothing coupled");}
    const std::string to = i->second.to; const double f = i->second.force; i->second.pin->Detach(); i->second.pin->Fini(); show(k, false); say(k, state, to, why, f); bars_.erase(i);
  }

  void step()
  {
    if (bots_.empty()) {
      std::lock_guard<std::mutex> g(lock_);
      for (const auto & m : world_->Models()) {
        if (m->GetJoint("wheel_left_joint") && m->GetLink("base")) {
          const std::string k = m->GetName(); Bot & b = bots_[k]; b.model = m; b.base = m->GetLink("base"); b.wheel[0] = m->GetJoint("wheel_left_joint"); b.wheel[1] = m->GetJoint("wheel_right_joint"); b.motor = b.wheel[0]->GetParam("fmax", 0);
          for (auto p = m->GetSDF()->GetElement("plugin"); p; p = p->GetNextElement("plugin")) {if (p->Get<std::string>("name") == "drive") {b.radius = p->Get<double>("wheel_diameter") / 2; b.track = p->Get<double>("wheel_separation"); b.accel = p->Get<double>("max_wheel_acceleration");}}
          if (drive_guard_) {
            b.cmd=node_->create_publisher<geometry_msgs::msg::Twist>("/"+k+"/cmd_vel",1);
            b.isolated=node_->create_publisher<std_msgs::msg::String>("/"+k+"/drive_isolated",10);
            subs_.push_back(node_->create_subscription<std_msgs::msg::Header>("/"+k+"/drive_isolate",10,[this,k](const std_msgs::msg::Header & h){
              std::lock_guard<std::mutex> g(lock_);if(h.frame_id!=k)return;Bot & r=bots_[k];
              r.isolation.request(h.stamp.sec+1e-9*h.stamp.nanosec,world_->SimTime().Double(),wall_now(),r.lease);
            }));
            subs_.push_back(node_->create_subscription<std_msgs::msg::Header>("/"+k+"/drive_lease",10,[this,k](const std_msgs::msg::Header & h){
              std::lock_guard<std::mutex> g(lock_); if(h.frame_id!=k)return;
              if(bots_[k].isolation.allows_agent())bots_[k].lease.update(h.stamp.sec+1e-9*h.stamp.nanosec,world_->SimTime().Double(),wall_now());
            }));
          }
          subs_.push_back(node_->create_subscription<geometry_msgs::msg::Twist>("/"+k+(drive_guard_?"/cmd_vel_request":"/cmd_vel"),1,[this,k](const geometry_msgs::msg::Twist & c){
            std::lock_guard<std::mutex> g(lock_); Bot & r=bots_[k];
            if(drive_guard_) {
              const bool moving=std::abs(c.linear.x)>1e-8||std::abs(c.angular.z)>1e-8;
              if(!r.isolation.allows_agent()||!std::isfinite(c.linear.x)||!std::isfinite(c.angular.z)||!r.lease.command(world_->SimTime().Double(),wall_now(),moving)){++r.suppressed;return;}
              // Healthy Twist is byte-for-byte unchanged. No pending queue or replay.
              r.cmd->publish(c);
            }
            const double d=c.angular.z*r.track/2; r.want[0]=(c.linear.x-d)/r.radius;r.want[1]=(c.linear.x+d)/r.radius;
          }));
          b.state = node_->create_publisher<std_msgs::msg::String>("/" + k + "/hitch_state", 10); show(k, false);
          subs_.push_back(node_->create_subscription<std_msgs::msg::String>("/" + k + "/hitch", 10, [this, k](const std_msgs::msg::String & m) {std::lock_guard<std::mutex> g(lock_); todo_.push_back({k, m.data});}));
          subs_.push_back(node_->create_subscription<std_msgs::msg::Bool>("/" + k + "/neutral", 10, [this, k](const std_msgs::msg::Bool & m) {std::lock_guard<std::mutex> g(lock_); todo_.push_back({k, m.data ? "neutral" : "motors"});}));
        }
      }
      return;
    }
    std::vector<std::pair<std::string, std::string>> now; {std::lock_guard<std::mutex> g(lock_); now.swap(todo_);}
    for (const auto & [k, what] : now) {
      Bot & b = bots_[k];
      std::lock_guard<std::mutex> g(lock_);if(b.isolation.latched)continue; // serialized against isolation request, no stale neutral/coupling command
      if (what == "neutral") {if (b.motor <= 0) {b.motor = b.wheel[0]->GetParam("fmax", 0);} b.neutral = true; say(k, "neutral", "", "wheel motors let go");}
      else if (what == "motors") {if (b.neutral) {b.neutral = false; b.own = true; for (int i : {0, 1}) {b.set[i] = b.wheel[i]->GetVelocity(0);} std::ostringstream w; w.precision(1); w << "wheel motors back; the drive plugin alone would now ask for " << std::fixed << b.sum * b.radius << " m/s"; say(k, "motors", "", w.str());}}
      else if (what == "release") {open(k, "open", "released");}
      else if (what.rfind("couple ", 0) == 0) {couple(k, what.substr(7));}
    }
    const double t = world_->SimTime().Double(); std::vector<std::string> torn;
    for (auto & [k, bar] : bars_) {const auto w = bar.pin->GetForceTorque(0u); const double f = w.body1Force.Length(); bar.force += (f - bar.force) * .05; if (bar.force > break_) {torn.push_back(k);}}      // smoothed over about 20 physics steps
    for (const auto & k : torn) {open(k, "broken", "hinge force above the limit");}
    if (t - last_ >= .05) {last_ = t; for (const auto & [k, bar] : bars_) {say(k, "coupled", bar.to, "", bar.force);}}
  }

  void wheels(double dt)                                                   // after every other plugin and right before the physics step, so that these are the values that count
  {
    std::lock_guard<std::mutex> g(lock_);
    for (auto & [k, b] : bots_) {
      if(drive_guard_) {
        const double t=world_->SimTime().Double();const bool valid=b.isolation.allows_agent()&&b.lease.permitted(t,wall_now());
        if(!valid) {
          if(!b.guard_stopping) {
            b.guard_stopping=true;
            // Directly supervise the final physical motor target, since the Gazebo
            // differential-drive plugin has no command timeout. Not a pose or actual
            // wheel-velocity setter: reuse the existing finite torque/accel path.
            if(!b.neutral&&(b.lease.nonzero||std::abs(b.wheel[0]->GetVelocity(0))>.02||std::abs(b.wheel[1]->GetVelocity(0))>.02)) {
              b.own=true;for(int i=0;i<2;++i)b.set[i]=b.wheel[i]->GetVelocity(0);
            }
            guard_note(k,b,t,b.lease.alive(t,wall_now())?"command_expired_or_missing":"agent_expired_or_missing");
          }
          b.lease.clear();b.want[0]=b.want[1]=0.;
          if(t-b.last_zero>=.05){b.last_zero=t;b.cmd->publish(geometry_msgs::msg::Twist());}
          // Startup or stationary idle: hold an actual zero motor target until
          // an initial fresh lease AND new request. Preserve neutral tow bearing.
          if(!b.neutral&&!b.own){for(int i=0;i<2;++i){b.wheel[i]->SetParam("vel",0,0.);b.wheel[i]->SetParam("fmax",0,b.motor);}isolation_note(k,b,t);continue;}
        } else if(b.guard_stopping) {
          b.guard_stopping=false;guard_note(k,b,t,"fresh_command");
        }
      }
      if (!b.neutral && !b.own) {continue;}
      const double v = b.wheel[0]->GetParam("vel", 0); if (b.neutral && v != 0) {b.sum = v;}      // what the drive plugin has just asked for, for the log
      for (int i : {0, 1}) {
        const double most = b.accel / b.radius * dt; b.set[i] += std::max(-most, std::min(most, b.want[i] - b.set[i]));
        b.wheel[i]->SetParam("vel", 0, b.neutral ? 0.0 : b.set[i]); b.wheel[i]->SetParam("fmax", 0, b.neutral ? BEARING : b.motor);
      }
      if(drive_guard_)isolation_note(k,b,world_->SimTime().Double());
    }
  }

public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world; node_ = gazebo_ros::Node::Get(sdf); if (sdf->HasElement("break_N")) {break_ = sdf->Get<double>("break_N");}
    if(sdf->HasElement("drive_guard"))drive_guard_=sdf->Get<bool>("drive_guard");
    if(drive_guard_){guard_log_.open(sdf->Get<std::string>("drive_guard_log"));guard_log_.precision(8);guard_log_<<"t,robot,state,agent_stamp,command_stamp,own_motor,neutral,suppressed_requests\n";}
    log_.open(sdf->Get<std::string>("log")); log_.precision(4); log_ << "t,tower,towed,state,force_N,distance_m,angle_deg,pin_offset_m,tower_speed,towed_speed,why\n";
    gz_ = transport::NodePtr(new transport::Node()); gz_->Init(world->Name()); look_ = gz_->Advertise<msgs::Visual>("~/visual", 20); tick_ = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &) {step();});
    motors_ = event::Events::ConnectBeforePhysicsUpdate([this](const common::UpdateInfo &) {wheels(world_->Physics()->GetMaxStepSize());});
  }
};
GZ_REGISTER_WORLD_PLUGIN(Tow)
}  // namespace gazebo
