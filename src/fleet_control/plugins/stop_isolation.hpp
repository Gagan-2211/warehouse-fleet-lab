#pragma once
#include <cmath>
#include "drive_lease.hpp"
struct StopIsolation {
  bool latched=false, matched=false; double request_stamp=-1., last_lease=-1., still_since=-1., last_report=-9., last_seen=-1.;
  bool request(double source,double sim,double wall,const DriveLease & lease) {
    if(latched||!std::isfinite(source)||!std::isfinite(sim)||!std::isfinite(wall)||source<0||sim-source<DriveLease::heartbeat_s||sim-source>10.)return false;
    latched=true;request_stamp=source;last_lease=lease.stamp;last_seen=sim;
    matched=lease.heard&&std::abs(source-last_lease)<=.03&&!lease.alive(sim,wall);return true;
  }
  bool observe(double sim,bool neutral,double wheel,double target) {
    if(!latched||!matched)return false;
    if(!std::isfinite(sim)||sim<last_seen){matched=false;still_since=-1.;return false;}last_seen=sim;
    if(neutral||!std::isfinite(wheel)||!std::isfinite(target)||wheel<0||target<0||wheel>.02||target>.02||sim<request_stamp){still_since=-1.;return false;}
    if(still_since<0||sim<still_since)still_since=sim;
    if(sim-still_since<.20||sim-last_report<.10)return false;
    last_report=sim;return true;
  }
  bool allows_agent()const{return !latched;}
};
