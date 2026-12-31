#pragma once
#include <algorithm>
#include <array>
#include <cmath>
// Separate simulated finite-torque parking brake, using the two wheel-encoder angles.
// No world position/velocity input, joint locks, pose setting, or extra drive-command authority.
struct ParkingBrake {
  double max_torque=6.0, kp=80.0, kd=4.0;
  bool active=false;
  std::array<double,2> reference{};
  std::array<double,2> update(bool request, const std::array<double,2>& wheel, const std::array<double,2>& speed) {
    if (!request) {active=false; return {0.,0.};}
    if (!active) {reference=wheel;active=true;}
    std::array<double,2> result{};
    for (unsigned i=0;i<2;++i) {
      const auto error=std::remainder(reference[i]-wheel[i], 6.283185307179586);
      result[i]=std::clamp(kp*error-kd*speed[i], -max_torque, max_torque);
    }
    return result;
  }
};
