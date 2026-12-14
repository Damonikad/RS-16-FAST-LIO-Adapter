#pragma once
#include "rs16_bag_adapter/options.hpp"
#include <array>
#include <vector>
#include <sensor_msgs/msg/imu.hpp>

namespace rs16 {
struct ImuSample {
  std::int64_t stamp_ns;
  std::array<double, 6> values;  // acceleration xyz, angular velocity xyz
};
struct ImuTiming {
  std::uint64_t batches = 0, min_batch = 0, max_batch = 0;
  std::int64_t max_gap_ns = 0;
};
std::int64_t header_ns(const builtin_interfaces::msg::Time &stamp);
builtin_interfaces::msg::Time output_stamp(std::int64_t ns);
ImuSample read_imu_sample(const sensor_msgs::msg::Imu &message);
ImuTiming rebuild_imu(std::vector<ImuSample> &samples, std::int64_t shift_ns);
sensor_msgs::msg::Imu imu_message(const ImuSample &sample, const std::string &frame);
bool imu_covers(std::int64_t first, std::int64_t last, std::int64_t start, std::int64_t end);
void convert_bag(const Options &options);
}  // namespace rs16
