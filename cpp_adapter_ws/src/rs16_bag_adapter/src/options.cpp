#include "rs16_bag_adapter/options.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <set>

namespace rs16 {
namespace {
bool valid_topic(const std::string &name) {
  if(name.empty() || name.front()!='/') return false;
  bool token_start=true;
  for(std::size_t i=1;i<name.size();++i) {
    const char c=name[i];
    if(c=='/') {if(token_start) return false;token_start=true;continue;}
    const bool alpha=(c>='a' && c<='z') || (c>='A' && c<='Z') || c=='_';
    const bool digit=c>='0' && c<='9';
    if(!alpha && !(digit && !token_start)) return false;
    token_start=false;
  }
  return !token_start;
}
std::uint64_t unsigned_integer(const std::string &s, std::uint64_t limit) {
  if (s.empty()) throw Error(2, "Empty integer");
  std::uint64_t v = 0;
  for (char c : s) {
    if (c < '0' || c > '9') throw Error(2, "Invalid integer: " + s);
    auto digit = static_cast<std::uint64_t>(c - '0');
    if (v > (limit - digit) / 10) throw Error(2, "Integer overflow: " + s);
    v = v * 10 + digit;
  }
  return v;
}
}

std::int64_t seconds_to_ns(const std::string &text) {
  std::string s = text;
  bool negative = false;
  if (!s.empty() && (s.front() == '-' || s.front() == '+')) {
    negative = s.front() == '-';
    s.erase(0, 1);
  }
  auto dot = s.find('.');
  std::string whole = s.substr(0, dot);
  std::string fraction = dot == std::string::npos ? "" : s.substr(dot + 1);
  if (dot != std::string::npos && (fraction.empty() || fraction.size() > 9))
    throw Error(2, "Expected decimal seconds with 1..9 fractional digits: " + text);
  auto secs = unsigned_integer(whole, 9223372036ULL);
  std::uint64_t frac = 0;
  if (!fraction.empty()) {
    frac = unsigned_integer(fraction, 999999999ULL);
    for (auto n = fraction.size(); n < 9; ++n) frac *= 10;
  }
  const auto magnitude = secs * 1000000000ULL + frac;
  const auto limit = static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) +
    (negative ? 1ULL : 0ULL);
  if (magnitude > limit) throw Error(2, "Nanosecond overflow: " + text);
  if (negative && magnitude == limit) return std::numeric_limits<std::int64_t>::min();
  const auto value = static_cast<std::int64_t>(magnitude);
  return negative ? -value : value;
}

Options parse_options(int argc, char **argv) {
  Options o;
  std::set<std::string> seen;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (!seen.insert(key).second) throw Error(2, "Repeated option: " + key);
    if (key == "--help") {o.help = true; continue;}
    if (key == "--inspect") {o.inspect = true; continue;}
    if (key == "--check-lidar") {o.check_lidar = true; continue;}
    static const std::set<std::string> keys = {
      "--input", "--output", "--c0", "--shift", "--scan-period", "--rmin", "--max-scans",
      "--lidar-topic", "--imu-topic", "--out-lidar-topic", "--out-imu-topic",
      "--lidar-frame", "--imu-frame"};
    if (!keys.count(key)) throw Error(2, "Unknown argument: " + key);
    if (++i == argc) throw Error(2, "Missing value: " + key);
    const std::string v = argv[i];
    if (v.empty() || v.rfind("--", 0) == 0) throw Error(2, "Missing value: " + key);
    if (key == "--input") o.input = v;
    else if (key == "--output") o.output = v;
    else if (key == "--c0") o.c0_ns = seconds_to_ns(v);
    else if (key == "--shift") o.shift_ns = seconds_to_ns(v);
    else if (key == "--scan-period") o.scan_period_ns = seconds_to_ns(v);
    else if (key == "--max-scans") o.max_scans = unsigned_integer(v, UINT64_MAX);
    else if (key == "--rmin") {
      try {
        std::size_t end = 0;
        o.rmin = std::stod(v, &end);
        if (end != v.size()) throw std::invalid_argument("trailing characters");
      } catch (const std::exception &) {throw Error(2, "Invalid --rmin: " + v);}
    }
    else if (key == "--lidar-topic") o.lidar_topic = v;
    else if (key == "--imu-topic") o.imu_topic = v;
    else if (key == "--out-lidar-topic") o.out_lidar_topic = v;
    else if (key == "--out-imu-topic") o.out_imu_topic = v;
    else if (key == "--lidar-frame") o.lidar_frame = v;
    else if (key == "--imu-frame") o.imu_frame = v;
  }
  if (o.help) return o;
  if (o.input.empty()) throw Error(2, "--input is required");
  if (o.inspect && o.check_lidar) throw Error(2, "Choose --inspect or --check-lidar");
  const bool checking = o.inspect || o.check_lidar;
  if (!checking && o.output.empty()) throw Error(2, "--output is required for conversion");
  if (checking && !o.output.empty()) throw Error(2, "Read-only checks do not accept --output");
  if (checking && o.max_scans != 0) throw Error(2, "Read-only checks read the full file; omit --max-scans");
  if (o.scan_period_ns <= 0) throw Error(2, "--scan-period must be positive");
  if (!std::isfinite(o.rmin) || o.rmin < 0 || !std::isfinite(o.rmin * o.rmin))
    throw Error(2, "--rmin must be finite, nonnegative, with a finite square");
  if (o.lidar_topic == o.imu_topic || o.out_lidar_topic == o.out_imu_topic)
    throw Error(2, "LiDAR and IMU topics must differ");
  for(const auto &topic : {o.lidar_topic,o.imu_topic,o.out_lidar_topic,o.out_imu_topic})
    if(!valid_topic(topic)) throw Error(2,"Expected a valid absolute ROS topic name: "+topic);
  return o;
}

void validate_paths(const Options &o) {
  namespace fs = std::filesystem;
  std::error_code ec;
  if (!fs::is_regular_file(o.input, ec) || ec) throw Error(3, "Input is not a readable regular file: " + o.input);
  if (fs::path(o.input).extension() != ".mcap") throw Error(2, "Version 1 accepts a single .mcap file");
  if (o.output.empty()) return;
  const auto out = fs::symlink_status(o.output, ec);
  if (ec && ec != std::errc::no_such_file_or_directory) throw Error(4, "Cannot inspect output: " + ec.message());
  if (fs::exists(out) || fs::is_symlink(out)) throw Error(2, "Output path already exists; overwrite is forbidden: " + o.output);
  auto parent = fs::path(o.output).parent_path();
  if (parent.empty()) parent = ".";
  if (!fs::is_directory(parent, ec) || ec) throw Error(4, "Output parent must exist: " + parent.string());
}

void print_help() {
  std::cout << "RS-16 adapter 0.1.0 (LiDAR + IMU -> ROS 2 MCAP bag)\n"
    "Usage: adapt_bag_cpp (--inspect | --check-lidar) --input FILE.mcap [options]\n"
    "Conversion: adapt_bag_cpp --input FILE.mcap --output NEW_DIRECTORY\n"
    "Options: --c0 305907676.9819 --shift 0.11 --scan-period 0.1 --rmin 1.0\n"
    "         --max-scans 0 (conversion only)\n"
    "         --lidar-topic /lidar_top/points --imu-topic /imu/data\n"
    "         --out-lidar-topic /velodyne_points --out-imu-topic /imu_fixed\n"
    "         --lidar-frame lidar_top --imu-frame base_imu_link --help\n"
    "Time options: signed decimal seconds, at most 9 fractional digits.\n"
    "--inspect reads both input topics completely, creates no files, applies no conversion.\n"
    "--check-lidar converts all clouds in memory and prints counts; no IMU coverage trimming or bag writing.\n";
}
}  // namespace rs16
