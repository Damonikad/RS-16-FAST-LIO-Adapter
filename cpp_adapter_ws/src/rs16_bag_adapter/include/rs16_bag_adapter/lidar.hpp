#pragma once
#include "rs16_bag_adapter/options.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace rs16 {
struct PointCounts {
  std::uint64_t total = 0, nonfinite_xyz = 0, near = 0, nonfinite_intensity = 0, kept = 0;
};
struct ConvertedCloud {
  sensor_msgs::msg::PointCloud2 cloud;
  PointCounts counts;
  std::int64_t start_ns = 0, end_ns = 0;
  bool usable = false;
};
// Transforms a single scan; IMU coverage and bag writing belong to the next stage.
ConvertedCloud convert_lidar(const sensor_msgs::msg::PointCloud2 &input, const Options &options);
}  // namespace rs16
