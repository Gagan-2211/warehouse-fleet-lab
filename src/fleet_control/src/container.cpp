// The same program as ROS's component_container_isolated (same ComponentManagerIsolated class, same executors), except for how it ends.
// Like lane_controller it stops without taking the DDS readers apart: when a fleet closes at once, Fast DDS 2.6 can crash while a reader is destroyed as its peer leaves (27 Dec, R03's container, launcher check).
// An error while running still ends the process with a signal or an error code: only the end after an orderly shutdown is different.
#include <cstdio>
#include <memory>
#include <unistd.h>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/component_manager_isolated.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto node = std::make_shared<rclcpp_components::ComponentManagerIsolated<>>(exec);
  exec->add_node(node); exec->spin(); rclcpp::shutdown();
  std::fflush(nullptr); _exit(0);
}
