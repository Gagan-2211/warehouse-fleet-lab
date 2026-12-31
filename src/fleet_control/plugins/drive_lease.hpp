#pragma once
#include <cmath>
// Independent local actuator permit. Source time is the robot agent's actual live
// loop stamp, not the hub's observation. Wall freshness covers a stalled clock.
// A command is never cached/replayed through an invalid lease.
struct DriveLease {
  static constexpr double heartbeat_s=.30, command_s=.25, wall_s=.65, future_s=.06;
  double stamp=-1., received=-1., cmd_sim=-1., cmd_wall=-1.;
  bool heard=false, commanded=false, nonzero=false;
  bool update(double source,double sim,double wall) {
    if(!std::isfinite(source)||!std::isfinite(sim)||!std::isfinite(wall)||source<0||source>sim+future_s||sim-source>heartbeat_s||(heard&&source<=stamp)) return false;
    stamp=source;received=wall;heard=true;return true;
  }
  bool alive(double sim,double wall)const {
    return heard&&sim>=stamp-future_s&&sim-stamp<=heartbeat_s&&wall>=received&&wall-received<=wall_s;
  }
  bool command(double sim,double wall,bool moving) {
    if(!alive(sim,wall))return false;
    commanded=true;nonzero=moving;cmd_sim=sim;cmd_wall=wall;return true;
  }
  bool permitted(double sim,double wall)const {
    return alive(sim,wall)&&commanded&&(!nonzero||(sim>=cmd_sim&&sim-cmd_sim<=command_s&&wall>=cmd_wall&&wall-cmd_wall<=wall_s));
  }
  void clear(){commanded=false;nonzero=false;cmd_sim=cmd_wall=-1.;}
};
