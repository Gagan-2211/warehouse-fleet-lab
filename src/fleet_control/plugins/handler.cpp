// Drives and sensors of the telescopic fork on one robot, and the "occupied" switches of the rails at every place, for Gazebo Classic. New in Phase 8.
// The load is a free rigid body. It is lifted, carried and set down by contact, weight and friction alone: this plugin never creates a joint, never sets a pose or a velocity, and applies forces only to the fork's own
// joints, like motors. One exception, made for a single test: "shove" pushes the load from the side, as if somebody had bumped into it, to see whether the robot notices that it has lost it.
// /R01/fork/goal     std_msgs/String  "SLIDE LIFT" in metres, repeated about ten times a second; "hold". Without an order for 1 s the fork holds still where it is
// /R01/fork/state    std_msgs/String  JSON, 20 Hz: slide, lift, load_N (weight on the fork, from the force of the lift drive), left, right (switches of the deck)
// /rails/PLACE       std_msgs/String  JSON, 10 Hz: left, right (switches of the place), seen by the robot on the pad
// Log payload.csv, for the scorer only: t,what,load,x,y,z,yaw,tilt_deg,with. what = pose (true place of a load), touch (load or fork against anything but fork, deck and rails), push, fork (x = slide, y = lift, z = load_N)
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <unordered_map>
#include <vector>

#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/string.hpp>
#include "parking.hpp"

namespace gazebo
{
using ignition::math::Vector3d;
constexpr double SILENT = 1.0;                                             // s without an order: hold still
constexpr double STILL = .02;                                              // m/s: a robot that moves faster than this gets no movement of its fork
constexpr double KP = 7500, KD = 550, KP_LIFT = 20000, KD_LIFT = 1000;     // N/m, Ns/m: stiff enough for less than 3 mm of droop under the rated load, damped against overshoot
constexpr double PUSH_N = 60, PUSH_S = .4;                                 // the bump of the one test: about twice what friction holds

// Match payload.rail_topic: only the ROS transport token changes, not logical p.
static std::string rail_topic(std::string place)
{
  std::replace(place.begin(), place.end(), '-', '_');
  return "/rails/" + place;
}

class Handler : public WorldPlugin
{
  enum Kind {OTHER, LOAD, FORK, DECK, RAIL};
  struct Part {Kind kind = OTHER; std::string of; int side = -1;};         // of: load, robot or place; side: 0 left, 1 right rail, -1 neither
  struct Pair {double raw[2] = {0, 0}, force[2] = {0, 0};};                // left and right rail: sum of this step, smoothed
  physics::WorldPtr world_; gazebo_ros::Node::SharedPtr node_; event::ConnectionPtr tick_; std::ofstream log_; std::mutex lock_;
  std::string name_; std::vector<std::string> load_names_, places_; std::map<std::string, physics::ModelPtr> loads_; std::unordered_map<physics::Collision *, Part> parts_;
  physics::ModelPtr robot_; physics::LinkPtr base_; physics::JointPtr lift_; std::vector<physics::JointPtr> stages_;
  std::array<physics::JointPtr,2> wheels_; ParkingBrake park_; std::array<double,2> brake_torque_{};
  std::array<physics::JointPtr,4> shoes_; std::unordered_map<physics::Collision *,unsigned> shoe_parts_;
  std::array<double,4> shoe_raw_{}, shoe_normal_{}, shoe_effort_{};
  bool support_ready_=false, support_stowed_=false, release_latched_=true; double support_since_=-1;
  double shoe_stroke_=.028,shoe_force_=120,shoe_kp_=12000,shoe_kd_=240,shoe_switch_=15,shoe_stow_=.001,shoe_mass_=.35; Pair deck_; std::map<std::string, Pair> rails_; std::map<std::string, double> touched_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr goal_sub_; rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_; std::map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> seen_;
  double slide_mps_ = .15, lift_mps_ = .03, slide_N_ = 80, lift_N_ = 260, switch_N_ = 3, stowed_ = .01, tare_ = 0, jam_out_ = -1, shove_ = -1; bool jam_down_ = false; int left_ = 0;
  double goal_[2] = {0, 0}, set_[2] = {0, 0}, heard_ = -9, load_N_ = 0, slide_ = 0, lift_now_ = 0, told_ = 0, told_rails_ = 0, aboard_ = -1, pushed_ = -1; bool hold_ = true, jam_ = false; Vector3d from_;

  void order(const std::string & text)
  {
    std::lock_guard<std::mutex> g(lock_); std::istringstream s(text); double a, b; if (!(s >> a >> b) || !std::isfinite(a) || !std::isfinite(b)) {hold_ = true; return;}
    const bool out = a > .1 && goal_[0] <= .1, down = b < goal_[1] && slide_ > .1;                                      // a new movement: a planted fault counts once for each
    if (out || down) {jam_ = left_ > 0 && ((out && jam_out_ > 0) || (down && jam_down_ && load_N_ > 6)); left_ -= jam_;}
    goal_[0] = a; goal_[1] = b; hold_ = false; heard_ = world_->SimTime().Double();
  }

  bool find()                                                              // everything has to be in the world before the first step counts
  {
    const auto robot = world_->ModelByName(name_); if (!robot) {return false;}
    std::map<std::string, physics::ModelPtr> loads, stands; for (const auto & n : load_names_) {if (!(loads[n] = world_->ModelByName(n))) {return false;}} for (const auto & p : places_) {if (!(stands[p] = world_->ModelByName("HND-" + p))) {return false;}}
    robot_ = robot; loads_ = loads; base_ = robot_->GetLink("base"); lift_ = robot_->GetJoint("fork_lift"); wheels_ = {robot_->GetJoint("wheel_left_joint"), robot_->GetJoint("wheel_right_joint")}; double kg = robot_->GetLink("fork_carriage")->GetInertial()->Mass();
    for (int i = 1; auto j = robot_->GetJoint("fork_" + std::to_string(i)); ++i) {stages_.push_back(j); const auto k = robot_->GetLink("fork_stage_" + std::to_string(i)); kg += k->GetInertial()->Mass(); for (const auto & c : k->GetCollisions()) {parts_[c.get()] = {FORK, name_, -1};}}
    for (unsigned i=0;i<4;++i) {
      shoes_[i]=robot_->GetJoint("support_joint_"+std::to_string(i)); const auto link=robot_->GetLink("support_"+std::to_string(i));
      if (link) {for (const auto & c : link->GetCollisions()) {shoe_parts_[c.get()]=i;}}
    }
    const auto side = [](const std::string & n) {return n == "rail_l" ? 0 : n == "rail_r" ? 1 : -1;};
    for (const auto & c : base_->GetCollisions()) {const std::string n = c->GetName(); if (side(n) >= 0 || n.rfind("lip_", 0) == 0 || n.rfind("deck_", 0) == 0) {parts_[c.get()] = {DECK, name_, side(n)};}}
    for (const auto & [p, m] : stands) {rails_[p]; for (const auto & k : m->GetLinks()) {for (const auto & c : k->GetCollisions()) {if (side(c->GetName()) >= 0) {parts_[c.get()] = {RAIL, p, side(c->GetName())};}}}}      // its frame is not a rail: touching it counts
    for (const auto & [n, m] : loads_) {for (const auto & k : m->GetLinks()) {for (const auto & c : k->GetCollisions()) {parts_[c.get()] = {LOAD, n, -1};}}}
    tare_ = kg * world_->Gravity().Length(); world_->Physics()->GetContactManager()->SetNeverDropContacts(true);      // without a listener Gazebo would not work out any contact forces
    state_ = node_->create_publisher<std_msgs::msg::String>("/" + name_ + "/fork/state", 10); for (const auto & p : places_) {seen_[p] = node_->create_publisher<std_msgs::msg::String>(rail_topic(p), 10);}
    goal_sub_ = node_->create_subscription<std_msgs::msg::String>("/" + name_ + "/fork/goal", 10, [this](const std_msgs::msg::String & m) {order(m.data);}); from_ = base_->WorldPose().Pos(); return true;
  }

  std::ofstream diag_; double diag_t_ = 0.0; unsigned diag_steps_ = 0;
  std::map<std::pair<std::string, std::string>, Vector3d> diag_forces_;
  std::map<std::pair<std::string, std::string>, unsigned> diag_counts_;

  void diagnostics(double t)
  {
    if (t - diag_t_ < .1) {return;} diag_t_ = t;
    if (diag_steps_) {
      for (const auto & [k, f] : diag_forces_) {
        diag_ << t << ",contact," << k.first << ',' << k.second << ',' << f.X()/diag_steps_ << ',' << f.Y()/diag_steps_ << ',' << f.Z()/diag_steps_ << ',' << static_cast<double>(diag_counts_[k])/diag_steps_ << ",,,,,\n";
      }
    }
    diag_forces_.clear(); diag_counts_.clear(); diag_steps_ = 0;
    const auto body = [this, t](const std::string & tag, const std::string & name, const physics::LinkPtr & link) {
      const auto q = link->WorldPose(); const auto v = link->WorldLinearVel();
      diag_ << t << ',' << tag << ',' << name << ",," << q.Pos().X() << ',' << q.Pos().Y() << ',' << q.Pos().Z() << ',' << q.Rot().Roll() << ',' << q.Rot().Pitch() << ',' << q.Rot().Yaw() << ',' << v.X() << ',' << v.Y() << ',' << v.Z() << '\n';
    };
    for(unsigned i=0;i<4;++i) {if(shoes_[i]){diag_<<t<<",support,"<<i<<",,"<<shoes_[i]->Position(0)<<','<<shoe_normal_[i]<<','<<shoe_effort_[i]<<','<<support_ready_<<','<<support_stowed_<<",,,,\n";}}
    diag_ << t << ",brake,"
 << name_ << ",," << park_.active << ',' << brake_torque_[0] << ',' << brake_torque_[1] << ",,,,,,\n";
    body("base", name_, base_); for (const auto & j : stages_) {const auto link = j->GetChild(); if (link) {body("forkstage", link->GetName(), link);}}
    for (const auto & [k, model] : loads_) {const auto link = model->GetLink("link"); if (link) {body("load", k, link);}} diag_.flush();
  }

  void contacts(double t, double dt)                                       // of the step before: which rails carry something, and does anything touch what it must not?
  {
    shoe_raw_.fill(0.0); for (double & v : deck_.raw) {v = 0;} for (auto & [p, r] : rails_) {for (double & v : r.raw) {v = 0;}}
    ++diag_steps_;
    auto * all = world_->Physics()->GetContactManager();
    for (unsigned i = 0; i < all->GetContactCount(); ++i) {
      const auto * c = all->GetContact(i); if (!c || !c->collision1 || !c->collision2) {continue;}
      // The shoe sensors recognize actual ground contact only. Other contacts are not allowed.
      const auto p1=shoe_parts_.find(c->collision1),p2=shoe_parts_.find(c->collision2);
      if (p1!=shoe_parts_.end() || p2!=shoe_parts_.end()) {
        const bool first=p1!=shoe_parts_.end(); const unsigned i=first?p1->second:p2->second; const auto * other=first?c->collision2:c->collision1;
        if (other->GetScopedName().rfind("FLOOR::",0)==0) {
          for (int k=0;k<c->count;++k) {shoe_raw_[i]+=std::abs((first?c->wrench[k].body1Force:c->wrench[k].body2Force).Z());}
        } else {
          const std::string with=other->GetScopedName(),who=name_+" support"; double & last=touched_.try_emplace(who+' '+with,-9).first->second;
          if(t-last>=.1){last=t;log_<<t<<",touch,"<<who<<",,,,,,"<<with<<'\n';}
        }
      }
      const auto x = parts_.find(c->collision1), y = parts_.find(c->collision2); const Part a = x == parts_.end() ? Part() : x->second, b = y == parts_.end() ? Part() : y->second;
      const bool swap = b.kind == LOAD && a.kind != LOAD; const Part & one = swap ? b : a, & two = swap ? a : b;             // one: the load, if there is one
      const bool fork = one.kind == FORK || two.kind == FORK; if (one.kind != LOAD && !fork) {continue;}
      if (one.kind == LOAD && two.side >= 0) {double f = 0; for (int j = 0; j < c->count; ++j) {f += std::abs(c->wrench[j].body1Force.Z());} (two.kind == DECK ? deck_ : rails_[two.of]).raw[two.side] += f;}
      if (one.kind == LOAD) { // observer: integrated force on this load, by actual counterpart collision
        const auto * other = swap ? c->collision1 : c->collision2; const auto key = std::make_pair(one.of, other->GetScopedName());
        Vector3d sum(0, 0, 0); for (int j = 0; j < c->count; ++j) {sum += swap ? c->wrench[j].body2Force : c->wrench[j].body1Force;}
        diag_forces_.try_emplace(key, Vector3d(0, 0, 0)).first->second += sum; ++diag_counts_[key];
      }
      const bool fine = one.kind == LOAD ? two.kind == FORK || two.kind == DECK || two.kind == RAIL : one.kind == RAIL || two.kind == RAIL; if (fine) {continue;}
      const std::string who = one.kind == LOAD ? one.of : name_ + " fork", with = one.kind == LOAD ? (swap ? c->collision1 : c->collision2)->GetScopedName() : (one.kind == FORK ? c->collision2 : c->collision1)->GetScopedName();
      double & last = touched_.try_emplace(who + ' ' + with, -9).first->second; if (t - last >= .1) {last = t; log_ << t << ",touch," << who << ",,,,,," << with << '\n';}
    }
    const double k = std::min(1.0, dt / .05); for(unsigned i=0;i<4;++i){shoe_normal_[i]+=(shoe_raw_[i]-shoe_normal_[i])*k;} const auto smooth = [k](Pair & r) {for (int s : {0, 1}) {r.force[s] += (r.raw[s] - r.force[s]) * k;}}; smooth(deck_); for (auto & [p, r] : rails_) {smooth(r);}
  }

  void push(double t)                                                      // only in the test "load lost": so long after the robot has left with a load
  {
    if (shove_ < 0 || pushed_ >= 0) {if (pushed_ < 0 || t - pushed_ > PUSH_S) {return;}}
    const bool loaded = deck_.force[0] >= switch_N_ && deck_.force[1] >= switch_N_; const auto here = base_->WorldPose();
    if (slide_ > stowed_) {from_ = here.Pos();}
    if (pushed_ < 0) {aboard_ = loaded && (here.Pos() - from_).Length() > .5 ? (aboard_ < 0 ? t : aboard_) : -1; if (aboard_ < 0 || t - aboard_ < shove_) {return;} pushed_ = t;}
    for (const auto & [n, m] : loads_) {
      const auto p = m->WorldPose(); if ((p.Pos() - here.Pos()).Length() > 1.5) {continue;}
      m->GetLink("link")->AddForceAtWorldPosition(here.Rot().RotateVector(Vector3d(0, PUSH_N, 0)), p.Pos() + Vector3d(0, 0, .1)); if (t == pushed_) {log_ << t << ",push," << n << ",,,,,,\n";}
    }
  }

  void step()
  {
    if (!robot_ && !find()) {return;}
    const double t = world_->SimTime().Double(), dt = world_->Physics()->GetMaxStepSize(); contacts(t, dt); push(t); std::lock_guard<std::mutex> g(lock_); const double n = stages_.size();
    slide_ = 0; for (const auto & j : stages_) {slide_ += j->Position(0);} lift_now_ = lift_->Position(0); const auto v = base_->WorldLinearVel(); double go[2] = {0, 0};
    // Deploy four real force-limited shoes before allowing a non-stowed fork movement.
    // Keep feet down through handling or stale-order hold; retract only once actual fork and valid target are low/in.
    const bool asked = !hold_ && t-heard_ <= SILENT && (goal_[0] > stowed_ || goal_[1] > .006);
    // Do not chatter at the travel threshold: require tighter actual and commanded zero before retracting.
    // Once retraction begins, only a new handling request or genuine out-of-stow excursion redeploys.
    if(asked || slide_>stowed_ || lift_now_>.006){release_latched_=false;}
    else if(std::abs(slide_)<=.003 && std::abs(lift_now_)<=.003 && std::abs(set_[0])<=.003 && std::abs(set_[1])<=.003){release_latched_=true;}
    const bool deploy=!release_latched_;
    const bool finishing_zero = release_latched_ && !hold_ && t-heard_<=SILENT && std::abs(goal_[0])<1e-8 && std::abs(goal_[1])<1e-8;
    bool all_contact=true, all_stowed=true;
    for(unsigned i=0;i<4;++i){
      auto j=shoes_[i]; if(!j){all_contact=all_stowed=false;continue;}
      const double pos=j->Position(0), target=deploy?shoe_stroke_:0.0;
      shoe_effort_[i]=std::clamp(shoe_kp_*(target-pos)-shoe_kd_*j->GetVelocity(0)-shoe_mass_*world_->Gravity().Length(),-shoe_force_,shoe_force_);
      j->SetForce(0,shoe_effort_[i]);all_contact &= shoe_normal_[i]>=shoe_switch_ && pos>.010;all_stowed &= pos<=shoe_stow_ && shoe_normal_[i]<3.;
    }
    support_since_=deploy && all_contact ? (support_since_<0?t:support_since_) : -1;
    support_ready_=support_since_>=0 && t-support_since_>=.15; support_stowed_=!deploy && all_stowed;
    if (!hold_ && t - heard_ <= SILENT && std::hypot(v.X(), v.Y()) <= STILL && (support_ready_ || finishing_zero || (!deploy && support_stowed_))) {
      double want[2] = {goal_[0], goal_[1]}; if (jam_ && jam_out_ > 0) {want[0] = std::min(want[0], jam_out_);} if (jam_ && jam_down_ && slide_ > .1) {want[1] = std::max(want[1], set_[1]);}
      const double now[2] = {slide_, lift_now_}, most[2] = {slide_mps_ * dt, lift_mps_ * dt}, lag[2] = {.03, .01};      // lag: a fork that is held back is not wound up like a spring
      for (int i : {0, 1}) {const double was = set_[i]; set_[i] += std::clamp(want[i] - set_[i], -most[i], most[i]); set_[i] = std::clamp(set_[i], now[i] - lag[i], now[i] + lag[i]); go[i] = std::clamp((set_[i] - was) / dt, -most[i] / dt, most[i] / dt);}
    }
    for (const auto & j : stages_) {j->SetForce(0, std::clamp(KP * (set_[0] / n - j->Position(0)) + KD * (go[0] / n - j->GetVelocity(0)), -slide_N_, slide_N_));}
    const double f = std::clamp(KP_LIFT * (set_[1] - lift_now_) + KD_LIFT * (go[1] - lift_->GetVelocity(0)) + tare_, -lift_N_, lift_N_); lift_->SetForce(0, f); load_N_ += (f - tare_ - load_N_) * std::min(1.0, dt / .1);
    const auto on = [this](const Pair & r, int s) {return r.force[s] >= switch_N_ ? "true" : "false";};
    if (t - told_ >= .05) {
      told_ = t; std::ostringstream s; s.precision(4); s << std::fixed << "{\"t\": " << t << ", \"slide\": " << slide_ << ", \"lift\": " << lift_now_ << ", \"load_N\": " << load_N_ << ", \"left\": " << on(deck_, 0) << ", \"right\": " << on(deck_, 1) << ", \"support_stowed\": " << (support_stowed_?"true":"false") << ", \"support_ready\": " << (support_ready_?"true":"false") << "}";
      std_msgs::msg::String m; m.data = s.str(); state_->publish(m); log_ << t << ",fork," << name_ << ',' << slide_ << ',' << lift_now_ << ',' << load_N_ << ",,,\n";
      for (const auto & [k, model] : loads_) {const auto p = model->WorldPose(); const double tilt = std::acos(std::clamp(p.Rot().RotateVector(Vector3d::UnitZ).Z(), -1.0, 1.0)) * 180 / M_PI; log_ << t << ",pose," << k << ',' << p.Pos().X() << ',' << p.Pos().Y() << ',' << p.Pos().Z() << ',' << p.Rot().Yaw() << ',' << tilt << ",\n";}
    }
    // Parking is a physical finite-torque actuator, not a velocity or world pose setter.
    // Latch the wheel encoder angles at first handling order, release only when completely stowed.
    const bool brake = deploy || !support_stowed_;
    if (wheels_[0] && wheels_[1]) {
      brake_torque_ = park_.update(brake, {wheels_[0]->Position(0),wheels_[1]->Position(0)}, {wheels_[0]->GetVelocity(0),wheels_[1]->GetVelocity(0)});
      if (park_.active) {for (unsigned i=0;i<2;++i) {wheels_[i]->SetForce(0, brake_torque_[i]);}}
    }
    diagnostics(t);
    if (t - told_rails_ >= .1) {told_rails_ = t; for (const auto & [p, r] : rails_) {std_msgs::msg::String m; m.data = std::string("{\"left\": ") + on(r, 0) + ", \"right\": " + on(r, 1) + "}"; seen_[p]->publish(m);} log_.flush();}
  }

public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world; node_ = gazebo_ros::Node::Get(sdf); name_ = sdf->Get<std::string>("robot"); const auto num = [&sdf](const char * k, double & v) {if (sdf->HasElement(k)) {v = sdf->Get<double>(k);}};
    for (const auto & [tag, list] : {std::make_pair("load", &load_names_), std::make_pair("place", &places_)}) {if (sdf->HasElement(tag)) {for (auto e = sdf->GetElement(tag); e; e = e->GetNextElement(tag)) {list->push_back(e->Get<std::string>());}}}
    num("slide_mps", slide_mps_); num("lift_mps", lift_mps_); num("slide_N", slide_N_); num("lift_N", lift_N_); num("switch_N", switch_N_); num("stowed_m", stowed_); num("support_stroke", shoe_stroke_); num("support_force_N", shoe_force_); num("support_kp_N_m", shoe_kp_); num("support_kd_Ns_m", shoe_kd_); num("support_switch_N", shoe_switch_); num("support_stow_m", shoe_stow_); num("support_mass_kg", shoe_mass_); num("torque_Nm", park_.max_torque); num("kp_Nm_rad", park_.kp); num("kd_Nms_rad", park_.kd); num("jam_out", jam_out_); num("shove_s", shove_); double x = 0; num("jam_down", x); jam_down_ = x > 0; x = 1; num("times", x); left_ = static_cast<int>(x);
    log_.open(sdf->Get<std::string>("log")); diag_.open(sdf->Get<std::string>("log") + ".diagnostics.csv"); diag_.precision(6); diag_ << std::fixed << "t,kind,name,other,v1,v2,v3,v4,v5,v6,v7,v8,v9\n"; log_.precision(5); log_ << std::fixed << "t,what,load,x,y,z,yaw,tilt_deg,with\n"; tick_ = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &) {step();});
  }
};
GZ_REGISTER_WORLD_PLUGIN(Handler)
}  // namespace gazebo
