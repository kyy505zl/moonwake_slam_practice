#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mvsim/ControllerBase.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
constexpr double pi = 3.14159265358979323846;

class PhysicsRun
{
  mvsim::World world_;

public:
  explicit PhysicsRun(const char * world_path)
  {
    world_.headless(true);
    world_.getTimeLogger().enable(false);
    world_.load_from_XML_file(world_path);
    const auto & vehicles = world_.getListOfVehicles();
    const auto found = vehicles.find("training_bot");
    if (found == vehicles.end()) {
      throw std::runtime_error("the scene has no training_bot vehicle");
    }
    vehicle = found->second;
    // Keep the real vehicle and obstacle fixtures. This test needs no renderer.
    vehicle->getSensors().clear();
  }

  void step()
  {
    world_.run_simulation(0.005);
  }

  void press(char key)
  {
    mvsim::ControllerBaseInterface::TeleopInput input;
    mvsim::ControllerBaseInterface::TeleopOutput output;
    input.keycode = key;
    vehicle->getControllerInterface()->teleop_interface(input, output);
  }

  void advance_one_second()
  {
    for (int i = 0; i < 200; ++i) {
      step();
    }
  }

  mvsim::VehicleBase::Ptr vehicle;
};

struct Approach
{
  const char * obstacle;
  double x;
  double y;
  double heading;
  double expected_travel;
  int seconds;
};

void check_contact(const char * world_path, const Approach & approach)
{
  PhysicsRun run(world_path);
  run.vehicle->setPose({approach.x, approach.y, 0, approach.heading, 0, 0});
  if (!run.vehicle->getControllerInterface()->setTwistCommand({0.4, 0, 0})) {
    throw std::runtime_error("the vehicle rejected its forward velocity command");
  }

  double furthest = 0;
  for (int step = 0; step < approach.seconds * 200; ++step) {
    run.step();
    const auto pose = run.vehicle->getPose();
    const auto travel = (pose.x - approach.x) * std::cos(approach.heading) +
      (pose.y - approach.y) * std::sin(approach.heading);
    furthest = std::max(furthest, travel);
  }
  if (!run.vehicle->hadCollision() || std::abs(furthest - approach.expected_travel) > 0.08) {
    throw std::runtime_error(
            std::string(approach.obstacle) + ": traveled " + std::to_string(furthest) +
            " m, expected contact at " + std::to_string(approach.expected_travel) + " m");
  }
  std::cout << approach.obstacle << ": contact after " << furthest << " m\n";
}

void check_keyboard(const char * world_path)
{
  PhysicsRun run(world_path);
  run.press('w');
  run.press('w');
  run.advance_one_second();
  const auto forward = run.vehicle->getPose();
  if (forward.x <= 0.10) {
    throw std::runtime_error("W did not drive the robot forward");
  }
  run.press(' ');
  run.advance_one_second();
  if (std::abs(run.vehicle->getRefVelocityLocal().vx) > 0.03) {
    throw std::runtime_error("Space did not stop the robot");
  }

  run.press('s');
  run.press('s');
  run.advance_one_second();
  if (run.vehicle->getPose().x >= forward.x - 0.08) {
    throw std::runtime_error("S did not drive the robot backward");
  }
  run.press(' ');
  run.advance_one_second();
  for (int i = 0; i < 6; ++i) {
    run.press('a');
  }
  run.advance_one_second();
  const auto left = run.vehicle->getPose().yaw;
  if (left < 0.12) {
    throw std::runtime_error("A did not turn the robot left");
  }
  run.press(' ');
  run.advance_one_second();
  for (int i = 0; i < 6; ++i) {
    run.press('d');
  }
  run.advance_one_second();
  if (run.vehicle->getPose().yaw > left - 0.12) {
    throw std::runtime_error("D did not turn the robot right");
  }

  run.press(' ');
  run.advance_one_second();
  if (std::abs(run.vehicle->getRefVelocityLocal().omega) > 0.03) {
    throw std::runtime_error("Space did not stop the robot from turning");
  }
  std::cout << "W/A/S/D and Space checked through the MVSim controller\n";
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: check_contacts WORLD_FILE\n";
    return 2;
  }
  try {
    const auto definitions = ament_index_cpp::get_package_share_directory("mvsim") + "/definitions";
    if (setenv("MOONWAKE_MVSIM_DEFINITIONS", definitions.c_str(), 1) != 0) {
      throw std::runtime_error("could not configure the MVSim definitions path");
    }

    const Approach approaches[] = {
      {"south_wall", 2.4, 0, -pi / 2, 1.28, 5},
      {"north_wall", 2.7, 3.2, pi / 2, 1.68, 6},
      {"west_wall", 0, 0, pi, 1.08, 5},
      {"east_wall", 7, 0, 0, 1.08, 5},
      {"partition_west", 1.2, 0, pi / 2, 1.18, 5},
      {"partition_corner", 3, 0.85, 0, 1.28, 5},
      {"partition_east", 6.8, 0, pi / 2, 1.08, 5},
      {"crate", 0, -0.85, 0, 0.80, 3},
      {"pillar", 3.5, 3.5, 0, 0.84, 4},
    };
    for (const auto & approach : approaches) {
      check_contact(argv[1], approach);
    }
    check_keyboard(argv[1]);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
