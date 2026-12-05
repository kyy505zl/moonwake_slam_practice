#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tinyxml2.h>

#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <vector>

namespace
{
using namespace std::chrono_literals;

std::size_t domain_id(std::string_view argument)
{
  std::size_t domain = 0;
  const auto end = argument.data() + argument.size();
  const auto result = std::from_chars(argument.data(), end, domain);
  if (result.ec != std::errc{} || result.ptr != end || domain > 101) {
    throw std::invalid_argument("ROS domain IDs must be integers between 0 and 101");
  }
  return domain;
}

std::vector<geometry_msgs::msg::TransformStamped> load_transforms()
{
  const auto model = std::filesystem::path(
    ament_index_cpp::get_package_share_directory("moonwake_sim")) /
    "models" / "training_diff.vehicle.xml";
  const auto definitions = std::filesystem::path(
    ament_index_cpp::get_package_share_directory("mvsim")) / "definitions";
  tinyxml2::XMLDocument document;
  if (document.LoadFile(model.c_str()) != tinyxml2::XML_SUCCESS || !document.RootElement()) {
    throw std::runtime_error("cannot read sensor extrinsics from " + model.string());
  }

  constexpr auto degrees_to_radians = 3.14159265358979323846 / 180.0;
  constexpr std::array attributes{
    "sensor_x", "sensor_y", "sensor_z", "sensor_yaw", "sensor_pitch", "sensor_roll"};
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  for (const auto & entry : {std::pair{"vlp16", "vlp16_points"}, std::pair{"imu_link", "imu_link"}}) {
    const auto * sensor = document.RootElement()->FirstChildElement("include");
    while (sensor && !sensor->Attribute("sensor_name", entry.first)) {
      sensor = sensor->NextSiblingElement("include");
    }
    if (!sensor || !sensor->Attribute("file")) {
      throw std::runtime_error("missing sensor configuration for " + std::string(entry.first));
    }
    const auto definition = definitions / std::filesystem::path(sensor->Attribute("file")).filename();
    if (!std::filesystem::is_regular_file(definition)) {
      throw std::runtime_error("missing MVSim definition: " + definition.string());
    }

    std::array<double, attributes.size()> pose{};
    for (std::size_t index = 0; index < pose.size(); ++index) {
      if (sensor->QueryDoubleAttribute(attributes[index], &pose[index]) != tinyxml2::XML_SUCCESS ||
        !std::isfinite(pose[index]))
      {
        throw std::runtime_error("invalid extrinsic attribute " + std::string(attributes[index]));
      }
    }

    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "base_link";
    transform.child_frame_id = entry.second;
    transform.transform.translation.x = pose[0];
    transform.transform.translation.y = pose[1];
    transform.transform.translation.z = pose[2];
    tf2::Quaternion rotation;
    rotation.setRPY(
      pose[5] * degrees_to_radians, pose[4] * degrees_to_radians, pose[3] * degrees_to_radians);
    transform.transform.rotation.x = rotation.x();
    transform.transform.rotation.y = rotation.y();
    transform.transform.rotation.z = rotation.z();
    transform.transform.rotation.w = rotation.w();
    transforms.push_back(transform);
  }
  return transforms;
}

template<typename Message>
rclcpp::SubscriptionBase::SharedPtr relay(
  rclcpp::Node & source, rclcpp::Node & destination,
  const char * input, const char * output,
  const rclcpp::QoS & input_qos, const rclcpp::QoS & output_qos)
{
  auto publisher = destination.create_publisher<Message>(output, output_qos);
  return source.create_subscription<Message>(
    input, input_qos, [publisher](const rclcpp::SerializedMessage & message) {
      publisher->publish(message);
    });
}

void run(std::size_t simulator_domain, std::size_t training_domain)
{
  const auto transforms = load_transforms();
  auto sim_context = std::make_shared<rclcpp::Context>();
  auto training_context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions simulator_options;
  simulator_options.set_domain_id(simulator_domain);
  sim_context->init(0, nullptr, simulator_options);
  rclcpp::InitOptions training_options;
  training_options.set_domain_id(training_domain);
  training_context->init(0, nullptr, training_options);

  const auto options = rclcpp::NodeOptions().start_parameter_services(false);
  auto sim = std::make_shared<rclcpp::Node>(
    "sim_relay", rclcpp::NodeOptions(options).context(sim_context));
  auto training = std::make_shared<rclcpp::Node>(
    "training_relay", rclcpp::NodeOptions(options).context(training_context));

  const auto sensor_qos = rclcpp::SensorDataQoS();
  const std::array subscriptions{
    relay<sensor_msgs::msg::PointCloud2>(
      *sim, *training, "/vlp16_points", "/points_raw", sensor_qos, rclcpp::QoS(5)),
    relay<sensor_msgs::msg::Imu>(
      *sim, *training, "/imu_link", "/imu/data", sensor_qos, rclcpp::QoS(10)),
    relay<rosgraph_msgs::msg::Clock>(
      *sim, *training, "/clock", "/clock", rclcpp::ClockQoS(), rclcpp::QoS(1)),
    relay<geometry_msgs::msg::Twist>(
      *training, *sim, "/cmd_vel", "/cmd_vel", rclcpp::QoS(10), rclcpp::QoS(10)),
  };
  tf2_ros::StaticTransformBroadcaster broadcaster(training);
  broadcaster.sendTransform(transforms);

  rclcpp::ExecutorOptions sim_executor_options;
  sim_executor_options.context = sim_context;
  rclcpp::ExecutorOptions training_executor_options;
  training_executor_options.context = training_context;
  rclcpp::executors::SingleThreadedExecutor sim_executor(sim_executor_options);
  rclcpp::executors::SingleThreadedExecutor training_executor(training_executor_options);
  sim_executor.add_node(sim);
  training_executor.add_node(training);
  RCLCPP_INFO(training->get_logger(), "MVSim domain %zu, training domain %zu",
    simulator_domain, training_domain);
  while (sim_context->is_valid() && training_context->is_valid()) {
    sim_executor.spin_once(5ms);
    training_executor.spin_some(2ms);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
    if (arguments.size() == 2 && arguments[1] == "--help") {
      std::cout << "Usage: ros_interface SIM_DOMAIN TRAINING_DOMAIN\n";
      return 0;
    }
    if (arguments.size() != 3) {
      throw std::invalid_argument("usage: ros_interface SIM_DOMAIN TRAINING_DOMAIN");
    }
    const auto sim_domain = domain_id(arguments[1]);
    const auto training_domain = domain_id(arguments[2]);
    if (sim_domain == training_domain) {
      throw std::invalid_argument("simulator and training ROS domains must differ");
    }
    rclcpp::install_signal_handlers();
    run(sim_domain, training_domain);
    rclcpp::uninstall_signal_handlers();
    return 0;
  } catch (const std::exception & error) {
    rclcpp::uninstall_signal_handlers();
    std::cerr << "ros_interface: " << error.what() << '\n';
    return 1;
  }
}
