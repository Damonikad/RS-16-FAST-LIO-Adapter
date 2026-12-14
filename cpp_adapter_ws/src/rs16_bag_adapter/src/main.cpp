#include "rs16_bag_adapter/options.hpp"
#include "rs16_bag_adapter/imu.hpp"
#include <iostream>

int main(int argc, char **argv) {
  try {
    const auto options = rs16::parse_options(argc, argv);
    if (options.help) {rs16::print_help(); return 0;}
    rs16::validate_paths(options);
    if (options.inspect || options.check_lidar) rs16::inspect_bag(options);
    else rs16::convert_bag(options);
    return 0;
  } catch (const rs16::Error &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return e.code;
  } catch (const std::exception &e) {
    std::cerr << "Input inspection failed: " << e.what() << '\n';
    return 3;
  }
}
