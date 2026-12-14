#pragma once
#include <cstdint>
#include <stdexcept>
#include <string>

namespace rs16 {
struct Error : std::runtime_error {
  int code;
  Error(int c, const std::string &message) : std::runtime_error(message), code(c) {}
};
struct Options {
  bool help = false, inspect = false, check_lidar = false;
  std::string input, output;
  std::int64_t c0_ns = 305907676981900000LL;
  std::int64_t shift_ns = 110000000, scan_period_ns = 100000000;
  double rmin = 1.0;
  std::uint64_t max_scans = 0;
  std::string lidar_topic = "/lidar_top/points", imu_topic = "/imu/data";
  std::string out_lidar_topic = "/velodyne_points", out_imu_topic = "/imu_fixed";
  std::string lidar_frame = "lidar_top", imu_frame = "base_imu_link";
};
std::int64_t seconds_to_ns(const std::string &text);
Options parse_options(int argc, char **argv);
void validate_paths(const Options &options);
void print_help();
void inspect_bag(const Options &options);
}  // namespace rs16
