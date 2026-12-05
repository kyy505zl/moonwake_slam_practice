#include "cloud_report.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unistd.h>
#include <vector>

namespace
{
using nlohmann::json;
using Clock = std::chrono::steady_clock;
using Stamp = std::int64_t;
using namespace std::chrono_literals;

constexpr Stamp nanoseconds_per_second = 1'000'000'000;
const std::set<std::string> training_topics{
  "/points_raw", "/imu/data", "/tf_static", "/clock", "/cmd_vel", "/parameter_events", "/rosout"};

struct Options
{
  bool warehouse = false;
  bool move = false;
  std::string cloud;
  double duration = 60;
  int sim_pid = 0;
  std::string output;
};

void print_usage()
{
  std::cout <<
    "Usage: verify_sensors [--warehouse --cloud TOPIC] [--duration SECONDS]\n"
    "                      [--move] [--sim-pid PID] [--output FILE]\n";
}

Options parse_options(const std::vector<std::string> & arguments)
{
  Options options;
  for (std::size_t i = 1; i < arguments.size(); ++i) {
    const auto & name = arguments[i];
    const auto value = [&]() -> const std::string & {
        if (++i == arguments.size()) {
          throw std::invalid_argument(name + " requires a value");
        }
        return arguments[i];
      };
    if (name == "--warehouse") {
      options.warehouse = true;
    } else if (name == "--move") {
      options.move = true;
    } else if (name == "--cloud") {
      options.cloud = value();
    } else if (name == "--output") {
      options.output = value();
    } else if (name == "--duration") {
      const auto & raw = value();
      std::size_t parsed = 0;
      options.duration = std::stod(raw, &parsed);
      if (parsed != raw.size() || !std::isfinite(options.duration) || options.duration < 4) {
        throw std::invalid_argument("--duration must be finite and at least four seconds");
      }
    } else if (name == "--sim-pid") {
      const auto & raw = value();
      std::size_t parsed = 0;
      options.sim_pid = std::stoi(raw, &parsed);
      if (parsed != raw.size() || options.sim_pid <= 0) {
        throw std::invalid_argument("--sim-pid must be a positive PID");
      }
    } else {
      throw std::invalid_argument("unknown option " + name);
    }
  }
  if (options.warehouse && (options.move || options.cloud.empty())) {
    throw std::invalid_argument("--warehouse requires --cloud and cannot drive the corridor");
  }
  if (options.move && options.duration < 55) {
    throw std::invalid_argument("--move needs at least 55 seconds");
  }
  if (options.cloud.empty()) {
    options.cloud = "/points_raw";
  }
  return options;
}

double seconds(Stamp nanoseconds)
{
  return static_cast<double>(nanoseconds) / nanoseconds_per_second;
}

Stamp stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<Stamp>(stamp.sec) * nanoseconds_per_second + stamp.nanosec;
}

struct Stream
{
  void add(
    const builtin_interfaces::msg::Time & stamp,
    std::optional<std::string_view> frame = std::nullopt)
  {
    last_receipt = Clock::now();
    if (stamps.empty()) {
      first_receipt = last_receipt;
    }
    stamps.push_back(stamp_ns(stamp));
    if (frame) {
      frames.emplace(*frame);
    }
  }

  json summary() const
  {
    json result{{"count", stamps.size()}, {"frames", frames}};
    if (stamps.size() < 2) {
      return result;
    }

    const auto wall_span = std::chrono::duration<double>(last_receipt - first_receipt).count();
    const auto sim_span = seconds(stamps.back() - stamps.front());
    const auto gaps = stamps.size() - 1;
    std::size_t duplicates = 0;
    std::size_t backwards = 0;
    double max_gap = 0;
    for (std::size_t i = 1; i < stamps.size(); ++i) {
      const auto gap = seconds(stamps[i] - stamps[i - 1]);
      duplicates += gap == 0;
      backwards += gap < 0;
      max_gap = std::max(max_gap, gap);
    }
    result.update({
      {"first_stamp_ns", stamps.front()}, {"last_stamp_ns", stamps.back()},
      {"wall_span_s", wall_span}, {"sim_span_s", sim_span},
      {"wall_hz", wall_span > 0 ? json(gaps / wall_span) : json(nullptr)},
      {"sim_hz", sim_span > 0 ? json(gaps / sim_span) : json(nullptr)},
      {"duplicate_stamps", duplicates}, {"backward_stamps", backwards}, {"max_sim_gap_s", max_gap}});
    return result;
  }

  std::vector<Stamp> stamps;
  std::set<std::string> frames;
  Clock::time_point first_receipt;
  Clock::time_point last_receipt;
};

json sensor_sync_ms(const std::vector<Stamp> & cloud, std::vector<Stamp> imu)
{
  if (imu.size() < 2) {
    return nullptr;
  }
  std::sort(imu.begin(), imu.end());
  std::vector<Stamp> matches;
  for (const auto stamp : cloud) {
    if (stamp < imu.front() || stamp > imu.back()) {
      continue;
    }
    const auto next = std::lower_bound(imu.begin() + 1, imu.end(), stamp);
    matches.push_back(std::min(*next - stamp, stamp - *std::prev(next)));
  }
  if (matches.empty()) {
    return nullptr;
  }
  std::sort(matches.begin(), matches.end());
  const auto middle = matches.size() / 2;
  const double median = (0.5 * matches[middle] + 0.5 * matches[(matches.size() - 1) / 2]) / 1e6;
  return {{"count", matches.size()}, {"median", median}, {"max", matches.back() / 1e6}};
}

struct ProcessSamples
{
  void take(int pid)
  {
    const auto path = "/proc/" + std::to_string(pid) + "/";
    std::ifstream stat(path + "stat");
    std::string line;
    if (!std::getline(stat, line)) {
      return;
    }
    const auto end_name = line.rfind(')');
    if (end_name == std::string::npos) {
      return;
    }
    std::istringstream fields(line.substr(end_name + 1));
    std::string unused;
    for (int index = 0; index < 11; ++index) {
      fields >> unused;
    }
    std::int64_t user_ticks;
    std::int64_t system_ticks;
    if (!(fields >> user_ticks >> system_ticks)) {
      return;
    }

    std::ifstream status(path + "status");
    while (std::getline(status, line) && line.compare(0, 6, "VmRSS:") != 0) {}
    std::int64_t rss;
    if (line.compare(0, 6, "VmRSS:") != 0 || !(std::istringstream(line.substr(6)) >> rss)) {
      return;
    }

    const auto now = Clock::now();
    const auto ticks = user_ticks + system_ticks;
    const auto tick_rate = sysconf(_SC_CLK_TCK);
    if (previous && tick_rate > 0 && now > previous->first && ticks >= previous->second) {
      const double elapsed = std::chrono::duration<double>(now - previous->first).count();
      const auto cpu = 100.0 * (ticks - previous->second) / (tick_rate * elapsed);
      peak_cpu = std::max(peak_cpu.value_or(0), cpu);
    }
    previous = std::make_pair(now, ticks);
    peak_rss_kib = std::max(peak_rss_kib, rss);
    ++samples;
  }

  std::optional<std::pair<Clock::time_point, std::int64_t>> previous;
  std::optional<double> peak_cpu;
  std::int64_t peak_rss_kib = 0;
  std::size_t samples = 0;
};

struct Motion
{
  const char * name;
  double speed;
  double yaw;
};

Motion motion(double elapsed)
{
  constexpr std::array phases{
    std::pair{10.0, Motion{"stationary", 0, 0}},
    std::pair{28.0, Motion{"straight", 0.15, 0}},
    std::pair{35.0, Motion{"turn", 0, 0.22}},
    std::pair{47.0, Motion{"straight_after_turn", 0.15, 0}},
  };
  for (const auto & [end_time, phase] : phases) {
    if (elapsed < end_time) {
      return phase;
    }
  }
  return {"stop", 0, 0};
}

using Graph = std::map<std::string, std::set<std::string>>;

void accumulate_graph(
  Graph & graph, const std::map<std::string, std::vector<std::string>> & current)
{
  for (const auto & [name, types] : current) {
    graph[name].insert(types.begin(), types.end());
  }
}

class SensorProbe : public rclcpp::Node
{
public:
  explicit SensorProbe(const Options & options)
  : Node("moonwake_sensor_check", rclcpp::NodeOptions().start_parameter_services(false))
  {
    subscriptions_.push_back(create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(), [this](const rosgraph_msgs::msg::Clock & message) {
        clock.add(message.clock);
      }));
    subscriptions_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
      options.cloud, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::PointCloud2 & message) {
        on_cloud(message);
      }));
    if (!options.warehouse) {
      subscriptions_.push_back(create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu & message) {
          on_imu(message);
        }));
      subscriptions_.push_back(create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(1).transient_local(),
        [this](const tf2_msgs::msg::TFMessage & message) {on_tf(message);}));
    }
    if (options.move) {
      command_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    }
  }

  void inspect_graph()
  {
    accumulate_graph(topics, get_topic_names_and_types());
    accumulate_graph(services, get_service_names_and_types());
  }

  void send_motion()
  {
    if (!command_ || clock.stamps.empty()) {
      return;
    }
    const auto stamp = clock.stamps.back();
    if (!motion_start_ && command_->get_subscription_count() > 0) {
      motion_start_ = stamp;
    }
    if (!motion_start_) {
      return;
    }
    const auto phase = motion(seconds(stamp - *motion_start_));
    phases.insert(phase.name);
    geometry_msgs::msg::Twist command;
    command.linear.x = phase.speed;
    command.angular.z = phase.yaw;
    command_->publish(command);
  }

  void stop()
  {
    if (command_ && rclcpp::ok()) {
      command_->publish(geometry_msgs::msg::Twist{});
    }
  }

  Stream clock;
  Stream cloud;
  Stream imu;
  std::vector<json> cloud_samples;
  std::size_t empty_clouds = 0;
  std::string cloud_parse_error;
  json imu_first_sample = nullptr;
  std::size_t invalid_imu = 0;
  std::map<std::string, std::vector<double>> imu_yaw;
  std::map<std::string, geometry_msgs::msg::TransformStamped> transforms;
  Graph topics;
  Graph services;
  std::set<std::string> phases;

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2 & message)
  {
    cloud.add(message.header.stamp, message.header.frame_id);
    if (message.width == 0 || message.height == 0 || message.data.empty()) {
      ++empty_clouds;
      return;
    }
    const auto now = Clock::now();
    if (now >= next_cloud_sample_) {
      next_cloud_sample_ = now + 1s;
      try {
        cloud_samples.push_back(moonwake::sample_cloud(message));
      } catch (const std::exception & error) {
        cloud_parse_error = error.what();
      }
    }
  }

  void on_imu(const sensor_msgs::msg::Imu & message)
  {
    const auto stamp = message.header.stamp;
    imu.add(stamp, message.header.frame_id);
    const auto & angular = message.angular_velocity;
    const auto & linear = message.linear_acceleration;
    for (const auto value : {angular.x, angular.y, angular.z, linear.x, linear.y, linear.z}) {
      if (!std::isfinite(value)) {
        ++invalid_imu;
        return;
      }
    }
    if (imu_first_sample.is_null()) {
      imu_first_sample = {
        {"first_gyro_rad_s", {angular.x, angular.y, angular.z}},
        {"first_acceleration_m_s2", {linear.x, linear.y, linear.z}},
        {"orientation_covariance", message.orientation_covariance},
        {"gyro_covariance", message.angular_velocity_covariance},
        {"acceleration_covariance", message.linear_acceleration_covariance},
      };
    }
    if (motion_start_) {
      imu_yaw[motion(seconds(stamp_ns(stamp) - *motion_start_)).name].push_back(angular.z);
    }
  }

  void on_tf(const tf2_msgs::msg::TFMessage & message)
  {
    for (const auto & transform : message.transforms) {
      transforms[transform.child_frame_id] = transform;
    }
  }

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_;
  Clock::time_point next_cloud_sample_ = Clock::time_point::min();
  std::optional<Stamp> motion_start_;
};

void check_stream(
  const std::string & topic, const json & stream, const json & clock, double duration,
  std::vector<std::string> & errors)
{
  if (stream.value("count", 0U) < 2 || stream.value("backward_stamps", 0U) ||
    (topic != "/clock" && stream.value("duplicate_stamps", 0U)) ||
    stream.value("sim_span_s", 0.0) <= 0 || stream.value("wall_span_s", 0.0) < duration * 0.5 ||
    stream.value("max_sim_gap_s", 0.0) > 1.0)
  {
    errors.push_back(topic + ": insufficient or discontinuous timestamps");
  }
  if (stream.contains("first_stamp_ns") && clock.contains("first_stamp_ns") &&
    (stream["first_stamp_ns"].get<Stamp>() < clock["first_stamp_ns"].get<Stamp>() - nanoseconds_per_second ||
    stream["last_stamp_ns"].get<Stamp>() > clock["last_stamp_ns"].get<Stamp>() + nanoseconds_per_second))
  {
    errors.push_back(topic + ": stamps are outside the observed clock interval");
  }
}

bool has_extrinsic(
  const SensorProbe & probe, const char * frame, const Stream & stream,
  double expected_x, double expected_z)
{
  const auto found = probe.transforms.find(frame);
  if (stream.frames != std::set<std::string>{frame} || found == probe.transforms.end()) {
    return false;
  }
  const auto & transform = found->second;
  const auto & xyz = transform.transform.translation;
  const auto & xyzw = transform.transform.rotation;
  const auto close = [](double actual, double expected) {
      return std::abs(actual - expected) <= 1e-8 + 1e-5 * std::abs(expected);
    };
  return transform.header.frame_id == "base_link" &&
         close(xyz.x, expected_x) && close(xyz.y, 0) && close(xyz.z, expected_z) &&
         close(xyzw.x, 0) && close(xyzw.y, 0) && close(xyzw.z, 0) && close(xyzw.w, 1);
}

json transform_report(const SensorProbe & probe)
{
  json result = json::object();
  for (const auto & [child, transform] : probe.transforms) {
    const auto & xyz = transform.transform.translation;
    const auto & xyzw = transform.transform.rotation;
    result[child] = {
      {"parent", transform.header.frame_id}, {"xyz", {xyz.x, xyz.y, xyz.z}},
      {"xyzw", {xyzw.x, xyzw.y, xyzw.z, xyzw.w}},
    };
  }
  return result;
}

json publisher_qos(const SensorProbe & probe, const Options & options)
{
  std::vector<std::string> topics{options.cloud, "/clock"};
  if (!options.warehouse) {
    topics.insert(topics.end(), {"/imu/data", "/tf_static"});
  }
  json result = json::object();
  for (const auto & topic : topics) {
    json endpoints = json::array();
    for (const auto & endpoint : probe.get_publishers_info_by_topic(topic)) {
      const auto & qos = endpoint.qos_profile().get_rmw_qos_profile();
      const auto reliability = qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE ?
        "RELIABLE" : qos.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT ?
        "BEST_EFFORT" : "UNKNOWN";
      const auto durability = qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL ?
        "TRANSIENT_LOCAL" : qos.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE ? "VOLATILE" :
        "UNKNOWN";
      endpoints.push_back({
        {"node", endpoint.node_name()}, {"reliability", reliability}, {"durability", durability}});
    }
    result[topic] = endpoints;
  }
  return result;
}

json make_report(const SensorProbe & probe, const Options & options, const ProcessSamples & resources)
{
  const auto clock = probe.clock.summary();
  const auto cloud = probe.cloud.summary();
  const auto imu = probe.imu.summary();
  std::vector<std::string> errors;
  check_stream(options.cloud, cloud, clock, options.duration, errors);
  check_stream("/clock", clock, clock, options.duration, errors);
  if (!options.warehouse) {
    check_stream("/imu/data", imu, clock, options.duration, errors);
  }

  std::set<double> rings;
  std::set<int> elevations;
  bool has_invalid_cloud = false;
  for (const auto & sample : probe.cloud_samples) {
    has_invalid_cloud |= sample["valid_xyz"].get<std::size_t>() == 0;
    if (sample.contains("rings")) {
      const auto values = sample["rings"].get<std::vector<double>>();
      rings.insert(values.begin(), values.end());
    }
    if (sample["elevation_match_fraction"].get<double>() >= 0.9) {
      const auto values = sample["elevation_bins_deg"].get<std::vector<int>>();
      elevations.insert(values.begin(), values.end());
    }
  }
  if (probe.empty_clouds || !probe.cloud_parse_error.empty() || probe.cloud_samples.empty() ||
    has_invalid_cloud)
  {
    errors.push_back("clouds are empty or malformed");
  }

  const auto sync = sensor_sync_ms(probe.cloud.stamps, probe.imu.stamps);
  if (!options.warehouse) {
    const std::set<double> expected_rings{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    if (rings != expected_rings && elevations.size() != 16) {
      errors.push_back("16 channels were not demonstrated by ring IDs or elevation");
    }
    if (!has_extrinsic(probe, "vlp16_points", probe.cloud, 0.04, 0.205)) {
      errors.push_back("vlp16_points: wrong frame or missing/incorrect base_link extrinsic");
    }
    if (!has_extrinsic(probe, "imu_link", probe.imu, 0, 0.10)) {
      errors.push_back("imu_link: wrong frame or missing/incorrect base_link extrinsic");
    }
    if (!probe.services.empty() || std::any_of(
        probe.topics.begin(), probe.topics.end(),
        [](const auto & topic) {return !training_topics.count(topic.first);}))
    {
      errors.push_back("unexpected topic or service discovered in the clean training domain");
    }
    if (probe.invalid_imu || probe.imu_first_sample.is_null()) {
      errors.push_back("invalid or missing IMU values");
    }
    if (sync.is_null()) {
      errors.push_back("no overlap between LiDAR and IMU timestamps");
    }
  }

  json yaw_by_phase = json::object();
  for (const auto & [phase, values] : probe.imu_yaw) {
    yaw_by_phase[phase] = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
  }
  if (options.move && (!probe.phases.count("stop") ||
    std::abs(yaw_by_phase.value("stationary", 1.0)) > 0.05 || yaw_by_phase.value("turn", 0.0) < 0.08))
  {
    errors.push_back("the complete motion sequence or measured yaw response is missing");
  }
  if (options.sim_pid && resources.samples < 2) {
    errors.push_back("insufficient simulator process samples; verify --sim-pid");
  }

  const auto wall_span = clock.value("wall_span_s", 0.0);
  return {
    {"status", errors.empty() ? "pass" : "fail"}, {"errors", errors},
    {"profile", options.warehouse ? "warehouse" : "corridor_a"},
    {"requested_wall_s", options.duration},
    {"realtime_factor", wall_span > 0 ? json(clock["sim_span_s"].get<double>() / wall_span) : json(nullptr)},
    {"clock", clock}, {"cloud", cloud}, {"imu", imu}, {"imu_first_sample", probe.imu_first_sample},
    {"configured_hz", options.warehouse ? json::object() : json{{"cloud", 10}, {"imu", 100}}},
    {"nearest_imu_to_lidar_ms", sync}, {"publisher_qos", publisher_qos(probe, options)},
    {"empty_clouds", probe.empty_clouds},
    {"cloud_parse_error", probe.cloud_parse_error.empty() ? json(nullptr) : json(probe.cloud_parse_error)},
    {"cloud_samples", probe.cloud_samples}, {"observed_rings", rings}, {"observed_elevation_bins_deg", elevations},
    {"transforms", transform_report(probe)}, {"motion_commands", probe.phases},
    {"mean_imu_yaw_rate_rad_s", yaw_by_phase}, {"topics", probe.topics}, {"services", probe.services},
    {"sim_pid", options.sim_pid ? json(options.sim_pid) : json(nullptr)},
    {"sim_cpu_percent_peak", resources.peak_cpu ? json(*resources.peak_cpu) : json(nullptr)},
    {"sim_rss_kib_peak", resources.samples ? json(resources.peak_rss_kib) : json(nullptr)},
    {"process_samples", resources.samples},
  };
}

int run(const Options & options)
{
  auto probe = std::make_shared<SensorProbe>(options);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(probe);
  ProcessSamples process;
  const auto deadline = Clock::now() + std::chrono::duration<double>(options.duration);
  auto inspect_at = Clock::now();
  auto command_at = inspect_at;

  while (rclcpp::ok() && Clock::now() < deadline) {
    executor.spin_once(50ms);
    const auto now = Clock::now();
    if (rclcpp::ok() && now >= command_at) {
      probe->send_motion();
      command_at = now + 50ms;
    }
    if (rclcpp::ok() && now >= inspect_at) {
      probe->inspect_graph();
      if (options.sim_pid) {
        process.take(options.sim_pid);
      }
      inspect_at = now + 1s;
    }
  }
  if (!rclcpp::ok()) {
    return 130;
  }

  probe->stop();
  const auto report = make_report(*probe, options, process);
  if (options.output.empty()) {
    std::cout << report.dump(2) << '\n';
  } else {
    std::ofstream output(options.output);
    output << report.dump(2) << '\n';
    output.close();
    if (!output) {
      throw std::runtime_error("cannot write report to " + options.output);
    }
    std::cout << report["status"].get<std::string>() << ": " << options.output << '\n';
  }
  return report["errors"].empty() ? 0 : 1;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
    if (std::find(arguments.begin() + 1, arguments.end(), "--help") != arguments.end() ||
      std::find(arguments.begin() + 1, arguments.end(), "-h") != arguments.end())
    {
      print_usage();
      return 0;
    }
    const auto options = parse_options(arguments);
    rclcpp::init(argc, argv);
    const int result = run(options);
    rclcpp::shutdown();
    return result;
  } catch (const std::exception & error) {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    std::cerr << "verify_sensors: " << error.what() << '\n';
    return 1;
  }
}
