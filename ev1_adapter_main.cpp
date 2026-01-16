#include <rmf_fleet_adapter/agv/Adapter.hpp>
#include <rmf_fleet_adapter/agv/parse_graph.hpp>
#include <rmf_traffic/agv/VehicleTraits.hpp>

#include "ev1_robot_command_handle.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto adapter =
    rmf_fleet_adapter::agv::Adapter::make("ev1_adapter_node");

  adapter->start();

  // Vehicle traits
  rmf_traffic::Profile profile =
    rmf_traffic::Profile::make_circle(0.45);

  rmf_traffic::agv::VehicleTraits traits(
    {0.6, 0.3},   // linear, angular limits
    {0.8, 0.4},   // nominal speeds
    profile
  );

  // Parse navigation graph
  auto graph = rmf_fleet_adapter::agv::parse_graph(
    "config/nav_graph.yaml", traits);

  // Add fleet
  auto fleet = adapter->add_fleet(
    "ev1_fleet",
    traits,
    graph,
    "L1"
  );

  // Create robot command handle
  auto command_handle =
    std::make_shared<Ev1RobotCommandHandle>("ev1_001");

  // Add robot
  fleet->add_robot(
    "ev1_001",
    command_handle,
    rmf_traffic::agv::Plan::Start(
      std::chrono::steady_clock::now(),
      0,
      Eigen::Vector3d(0.0, 0.0, 0.0),
      "L1"
    )
  );

  rclcpp::spin(adapter->node());
  rclcpp::shutdown();
}
