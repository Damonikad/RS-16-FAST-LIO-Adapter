#include "rs16_bag_adapter/lidar.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace rs16 {
namespace {
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "IEEE float32 required");
constexpr std::array<std::uint16_t, 16> rings = {14,15,12,13,10,11,8,9,6,7,4,5,2,3,0,1};
constexpr std::int64_t max_stamp = 2147483647999999999LL;

float read_float(const std::uint8_t *p, bool big) {
  std::uint32_t bits = 0;
  for (unsigned i = 0; i < 4; ++i)
    bits |= static_cast<std::uint32_t>(p[i]) << (8 * (big ? 3-i : i));
  float v;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}
void write_float(std::uint8_t *p, float v) {
  std::uint32_t bits;
  std::memcpy(&bits, &v, sizeof(bits));
  for (unsigned i = 0; i < 4; ++i) p[i] = static_cast<std::uint8_t>(bits >> (8*i));
}
std::int64_t stamp_sum(std::int64_t a, std::int64_t b) {
  const __int128 v = static_cast<__int128>(a) + b;
  if (v < 0 || v > max_stamp) throw Error(3, "Output time outside ROS/MCAP range");
  return static_cast<std::int64_t>(v);
}
std::array<std::uint32_t, 4> validate(const sensor_msgs::msg::PointCloud2 &in) {
  if (!in.height || in.width != 16 || !in.point_step ||
      static_cast<std::uint64_t>(in.row_step) < static_cast<std::uint64_t>(in.width)*in.point_step ||
      static_cast<std::uint64_t>(in.height)*in.row_step != in.data.size())
    throw Error(3, "Invalid PointCloud2 dimensions or data length");
  constexpr std::array<const char *, 4> names = {"x", "y", "z", "intensity"};
  std::array<std::uint32_t, 4> offsets{};
  for (std::size_t i = 0; i < names.size(); ++i) {
    unsigned found = 0;
    for (const auto &f : in.fields) {
      if (f.name != names[i]) continue;
      ++found;
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32 || f.count != 1 ||
          static_cast<std::uint64_t>(f.offset)+4 > in.point_step)
        throw Error(3, "Invalid required field: " + f.name);
      offsets[i] = f.offset;
    }
    if (found != 1) throw Error(3, std::string("Missing or duplicate field: ") + names[i]);
  }
  for (std::size_t i = 0; i < offsets.size(); ++i)
    for (std::size_t j = i+1; j < offsets.size(); ++j)
      if (static_cast<std::uint64_t>(offsets[i]) < static_cast<std::uint64_t>(offsets[j])+4 &&
          static_cast<std::uint64_t>(offsets[j]) < static_cast<std::uint64_t>(offsets[i])+4)
        throw Error(3, "Required point fields overlap");
  return offsets;
}
}

ConvertedCloud convert_lidar(const sensor_msgs::msg::PointCloud2 &in, const Options &o) {
  const auto offsets = validate(in);
  if (o.scan_period_ns <= 0 || !std::isfinite(o.rmin) || o.rmin < 0 ||
      !std::isfinite(o.rmin*o.rmin) || o.lidar_frame.empty())
    throw Error(2, "Invalid LiDAR conversion parameters");
  if (in.header.stamp.nanosec >= 1000000000) throw Error(3, "Invalid input nanosec");
  ConvertedCloud result;
  const auto original_ns = static_cast<std::int64_t>(in.header.stamp.sec)*1000000000LL + in.header.stamp.nanosec;
  result.start_ns = stamp_sum(original_ns, o.c0_ns);
  result.end_ns = stamp_sum(result.start_ns, o.scan_period_ns);
  auto &out = result.cloud;
  out.header.frame_id = o.lidar_frame;
  out.header.stamp.sec = static_cast<std::int32_t>(result.start_ns/1000000000LL);
  out.header.stamp.nanosec = static_cast<std::uint32_t>(result.start_ns%1000000000LL);
  out.height = 1;
  out.point_step = 24;
  out.is_bigendian = false;
  out.is_dense = true;
  constexpr std::array<const char *, 6> names = {"x", "y", "z", "intensity", "time", "ring"};
  for (std::size_t i = 0; i < names.size(); ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i]; f.offset = static_cast<std::uint32_t>(4*i); f.count = 1;
    f.datatype = i == 5 ? sensor_msgs::msg::PointField::UINT16 : sensor_msgs::msg::PointField::FLOAT32;
    out.fields.push_back(f);
  }
  auto &counts = result.counts;
  counts.total = static_cast<std::uint64_t>(in.height)*in.width;
  out.data.reserve(static_cast<std::size_t>(std::min<std::uint64_t>(counts.total, 1000000))*24);
  const double period = static_cast<double>(o.scan_period_ns)/1e9;
  const double step = period/static_cast<double>(in.height);
  const double rmin2 = o.rmin*o.rmin;
  float last_time = 0;
  for (std::uint32_t row = 0; row < in.height; ++row) {
    const float time = static_cast<float>(static_cast<double>(row)*step);
    if (!std::isfinite(time) || time < 0 || static_cast<double>(time) >= period)
      throw Error(3, "Point time cannot be represented within the scan period");
    for (std::uint32_t col = 0; col < in.width; ++col) {
      const auto base = static_cast<std::size_t>(row)*in.row_step + static_cast<std::size_t>(col)*in.point_step;
      std::array<float, 4> v{};
      for (std::size_t i = 0; i < v.size(); ++i) v[i] = read_float(in.data.data()+base+offsets[i], in.is_bigendian);
      if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {++counts.nonfinite_xyz; continue;}
      const double x = v[0], y = v[1], z = v[2];
      if (x*x+y*y+z*z <= rmin2) {++counts.near; continue;}
      if (!std::isfinite(v[3])) {++counts.nonfinite_intensity; continue;}
      if (counts.kept >= std::numeric_limits<std::uint32_t>::max()/24)
        throw Error(3, "Output row_step exceeds uint32");
      const auto pos = out.data.size();
      out.data.resize(pos+24, 0);
      for (std::size_t i = 0; i < v.size(); ++i) write_float(out.data.data()+pos+4*i, v[i]);
      write_float(out.data.data()+pos+16, time);
      out.data[pos+20] = static_cast<std::uint8_t>(rings[col]);
      out.data[pos+21] = static_cast<std::uint8_t>(rings[col] >> 8);
      ++counts.kept;
      last_time = time;
    }
  }
  out.width = static_cast<std::uint32_t>(counts.kept);
  out.row_step = out.width*out.point_step;
  result.usable = counts.kept >= 2 && last_time > 0;
  return result;
}
}  // namespace rs16
