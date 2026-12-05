#ifndef MOONWAKE_SIM_CLOUD_REPORT_HPP_
#define MOONWAKE_SIM_CLOUD_REPORT_HPP_

#include <nlohmann/json.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace moonwake
{
namespace cloud_detail
{
using sensor_msgs::msg::PointField;

template<typename T>
T load(const std::uint8_t * source, bool big_endian)
{
  const std::uint16_t one = 1;
  const bool host_big_endian = *reinterpret_cast<const unsigned char *>(&one) == 0;
  T value;
  if (host_big_endian == big_endian || sizeof(T) == 1) {
    std::memcpy(&value, source, sizeof(T));
  } else {
    std::reverse_copy(source, source + sizeof(T), reinterpret_cast<unsigned char *>(&value));
  }
  return value;
}

struct ScalarField
{
  using Read = double (*)(const std::uint8_t *, bool);

  template<typename T>
  static double read(const std::uint8_t * source, bool big_endian)
  {
    return static_cast<double>(load<T>(source, big_endian));
  }

  ScalarField(const PointField & field, std::uint32_t point_step)
  : offset(field.offset)
  {
    static const std::map<std::uint8_t, std::pair<std::size_t, Read>> readers{
      {PointField::INT8, {1, read<std::int8_t>}},
      {PointField::UINT8, {1, read<std::uint8_t>}},
      {PointField::INT16, {2, read<std::int16_t>}},
      {PointField::UINT16, {2, read<std::uint16_t>}},
      {PointField::INT32, {4, read<std::int32_t>}},
      {PointField::UINT32, {4, read<std::uint32_t>}},
      {PointField::FLOAT32, {4, read<float>}},
      {PointField::FLOAT64, {8, read<double>}},
    };
    const auto entry = readers.find(field.datatype);
    if (entry == readers.end() || field.count != 1 || offset > point_step ||
      entry->second.first > point_step - offset)
    {
      throw std::runtime_error("invalid scalar field " + field.name);
    }
    reader = entry->second.second;
  }

  double operator()(const std::uint8_t * point, bool big_endian) const
  {
    return reader(point + offset, big_endian);
  }

  std::uint32_t offset;
  Read reader;
};

struct Range
{
  void add(double value)
  {
    if (!std::isfinite(value)) {
      return;
    }
    if (count++ == 0) {
      min = max = value;
    } else {
      min = std::min(min, value);
      max = std::max(max, value);
    }
  }

  nlohmann::json summary() const
  {
    nlohmann::json result{{"finite", count}};
    if (count) {
      result.update({{"min", min}, {"max", max}, {"varies", min != max}});
    }
    return result;
  }

  std::size_t count = 0;
  double min = 0;
  double max = 0;
};
}  // namespace cloud_detail

inline nlohmann::json sample_cloud(const sensor_msgs::msg::PointCloud2 & cloud)
{
  using namespace cloud_detail;
  using nlohmann::json;
  if (static_cast<std::uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
    static_cast<std::uint64_t>(cloud.height) * cloud.row_step > cloud.data.size())
  {
    throw std::runtime_error("invalid PointCloud2 row stride or data size");
  }

  std::map<std::string, const PointField *> fields;
  json field_metadata = json::object();
  for (const auto & field : cloud.fields) {
    fields[field.name] = &field;
    field_metadata[field.name] = {
      {"datatype", field.datatype}, {"count", field.count}, {"offset", field.offset}};
  }
  const auto scalar = [&](const std::string & name) {
      const auto found = fields.find(name);
      if (found == fields.end()) {
        throw std::runtime_error("missing PointCloud2 field " + name);
      }
      return ScalarField(*found->second, cloud.point_step);
    };
  const auto x_field = scalar("x");
  const auto y_field = scalar("y");
  const auto z_field = scalar("z");

  std::map<std::string, std::pair<ScalarField, Range>> measured;
  for (const auto * name : {"intensity", "time", "t", "timestamp", "offset_time"}) {
    if (fields.count(name)) {
      measured.emplace(name, std::make_pair(scalar(name), Range{}));
    }
  }
  const bool has_ring = fields.count("ring");
  const auto ring_field = has_ring ? scalar("ring") : x_field;

  constexpr double radians_to_degrees = 180.0 / 3.14159265358979323846;
  std::set<double> rings;
  std::set<int> angles;
  std::size_t valid_xyz = 0;
  std::size_t elevation_matches = 0;
  for (std::size_t row = 0; row < cloud.height; ++row) {
    for (std::size_t col = 0; col < cloud.width; ++col) {
      const auto * point = cloud.data.data() + row * cloud.row_step + col * cloud.point_step;
      const auto x = x_field(point, cloud.is_bigendian);
      const auto y = y_field(point, cloud.is_bigendian);
      const auto z = z_field(point, cloud.is_bigendian);
      const auto radius = std::hypot(x, y);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || radius <= 0) {
        continue;
      }

      ++valid_xyz;
      const auto elevation = std::atan2(z, radius) * radians_to_degrees;
      const auto channel = std::clamp(static_cast<int>(std::round((elevation + 15) / 2)), 0, 15);
      const auto angle = -15 + 2 * channel;
      if (std::abs(elevation - angle) < 0.45) {
        angles.insert(angle);
        ++elevation_matches;
      }
      if (has_ring) {
        const auto ring = ring_field(point, cloud.is_bigendian);
        if (std::isfinite(ring)) {
          rings.insert(ring);
        }
      }
      for (auto & entry : measured) {
        auto & [field, range] = entry.second;
        range.add(field(point, cloud.is_bigendian));
      }
    }
  }

  json result{
    {"points", static_cast<std::uint64_t>(cloud.width) * cloud.height},
    {"valid_xyz", valid_xyz},
    {"elevation_bins_deg", angles},
    {"elevation_match_fraction",
      valid_xyz ? static_cast<double>(elevation_matches) / valid_xyz : 0.0},
    {"fields", field_metadata},
  };
  if (has_ring) {
    result["rings"] = rings;
  }
  for (const auto & [name, values] : measured) {
    result[name] = values.second.summary();
  }
  return result;
}

}  // namespace moonwake

#endif  // MOONWAKE_SIM_CLOUD_REPORT_HPP_
