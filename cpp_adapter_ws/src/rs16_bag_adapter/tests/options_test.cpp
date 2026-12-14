#include "rs16_bag_adapter/options.hpp"
#include <iostream>
#include <limits>
#include <vector>

namespace {
void require(bool ok) {if (!ok) throw std::runtime_error("Check failed");}
rs16::Options parse(std::vector<std::string> args) {
  std::vector<char *> argv;
  for (auto &s : args) argv.push_back(s.data());
  return rs16::parse_options(static_cast<int>(argv.size()), argv.data());
}
template<class F> void rejects(F f) {
  bool failed = false;
  try {f();} catch (const rs16::Error &e) {require(e.code == 2); failed = true;}
  require(failed);
}
}
int main() {
  try {
    require(rs16::seconds_to_ns("305907676.9819") == 305907676981900000LL);
    require(rs16::seconds_to_ns("-0.000000001") == -1);
    require(rs16::seconds_to_ns("+0.11") == 110000000);
    require(rs16::seconds_to_ns("9223372036.854775807") == INT64_MAX);
    require(rs16::seconds_to_ns("-9223372036.854775808") == INT64_MIN);
    for (const auto &v : {"9223372036.854775808", "-9223372036.854775809", "99999999999999",
        "0.0000000001", "1e-3", "nan", "", "-", ".1", "1.", "1.2.3", " 1"})
      rejects([&] {rs16::seconds_to_ns(v);});
    require(parse({"adapter", "--help"}).help);
    require(parse({"adapter", "--inspect", "--input", "data.mcap"}).inspect);
    require(parse({"adapter", "--check-lidar", "--input", "data.mcap"}).check_lidar);
    rejects([] {parse({"adapter", "--inspect", "--check-lidar", "--input", "x"});});
    rejects([] {parse({"adapter", "--input", "x"});});
    rejects([] {parse({"adapter", "--inspect", "--input", "x", "--input", "y"});});
    rejects([] {parse({"adapter", "--inspect", "--input", "x", "--scan-period", "0"});});
    rejects([] {parse({"adapter", "--inspect", "--input", "x", "--shift", "--help"});});
    rejects([] {parse({"adapter", "--inspect", "--input", "x", "--rmin", "nan"});});
    rejects([] {parse({"adapter", "--inspect", "--input", "x", "--max-scans", "-1"});});
    rejects([] {parse({"adapter", "--inspect", "--input", "x", "--output", "new"});});
    for (const auto &name : {"relative", "/", "/imu//data", "/imu/", "/2imu", "/imu topic", "/imu/{name}"})
      rejects([&] {parse({"adapter", "--inspect", "--input", "x", "--out-imu-topic", name});});
    require(parse({"adapter", "--inspect", "--input", "x", "--out-imu-topic", "/robot_2/imu"}).out_imu_topic=="/robot_2/imu");
    std::cout << "Options and exact time parsing checks passed\n";
    return 0;
  } catch (const std::exception &e) {std::cerr << e.what() << '\n'; return 1;}
}
