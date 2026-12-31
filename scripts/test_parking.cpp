#include "../src/fleet_control/plugins/parking.hpp"
#include <cassert>
#include <iostream>
int main() {
 ParkingBrake b;
 auto u=b.update(false,{0,0},{1,1}); assert(!b.active && u[0]==0 && u[1]==0);
 u=b.update(true,{1,-1},{0,0}); assert(b.active && u[0]==0 && u[1]==0);
 u=b.update(true,{1.01,-1.01},{.1,-.1}); assert(u[0]<0 && u[1]>0);
 u=b.update(true,{1.3,-1.3},{2,-2}); assert(u[0]==-6 && u[1]==6);
 u=b.update(false,{1.3,-1.3},{2,-2}); assert(!b.active && u[0]==0 && u[1]==0);
 u=b.update(true,{3.14,-3.14},{0,0}); assert(u[0]==0 && u[1]==0);
 u=b.update(true,{-3.14,3.14},{0,0}); assert(u[0]<0 && u[1]>0 && std::abs(u[0])<1 && std::abs(u[1])<1);
 std::cout<<"PASS bounded parking encoder capture, oppose slip, torque saturation, release and wrap\n";
}
