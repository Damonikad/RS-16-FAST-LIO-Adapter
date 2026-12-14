#include "rs16_bag_adapter/options.hpp"
#include "rs16_bag_adapter/lidar.hpp"
#include <chrono>
#include <cmath>
#include <iostream>
#include <map>
#include <optional>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace rs16 {
namespace {
struct Stats {
  std::uint64_t count = 0;
  std::int64_t first = 0, last = 0;
  void add(const builtin_interfaces::msg::Time &t) {
    if (t.nanosec >= 1000000000) throw Error(3, "Invalid header.stamp.nanosec");
    const auto ns = static_cast<std::int64_t>(t.sec) * 1000000000LL + t.nanosec;
    if (count && ns <= last) throw Error(3, "header.stamp is not strictly increasing");
    if (!count) first = ns;
    last = ns;
    ++count;
  }
};
template<class T> T decode(const rosbag2_storage::SerializedBagMessage &message) {
  if (!message.serialized_data) throw Error(3, "Missing CDR data");
  rclcpp::SerializedMessage bytes(*message.serialized_data);
  rclcpp::Serialization<T> serializer;
  T value;
  serializer.deserialize_message(&bytes, &value);
  return value;
}
}
void inspect_bag(const Options &o) {
  const auto begin = std::chrono::steady_clock::now();
  rosbag2_cpp::Reader reader;
  rosbag2_storage::StorageOptions storage;
  storage.uri = o.input;
  storage.storage_id = "mcap";
  reader.open(storage, {"cdr", "cdr"});
  bool lidar_found = false, imu_found = false;
  for (const auto &topic : reader.get_all_topics_and_types()) {
    if (topic.name != o.lidar_topic && topic.name != o.imu_topic) continue;
    const bool lidar = topic.name == o.lidar_topic;
    const std::string expected = lidar ? "sensor_msgs/msg/PointCloud2" : "sensor_msgs/msg/Imu";
    if (topic.type != expected || topic.serialization_format != "cdr")
      throw Error(3, "Wrong type or serialization: " + topic.name);
    (lidar ? lidar_found : imu_found) = true;
  }
  if (!lidar_found || !imu_found) throw Error(3, "Both input topics are required");
  rosbag2_storage::StorageFilter filter;
  filter.topics = {o.lidar_topic, o.imu_topic};
  reader.set_filter(filter);
  Stats lidar, imu;
  std::map<std::uint32_t, std::uint64_t> heights;
  std::uint64_t points = 0;
  PointCounts converted_counts;
  std::uint64_t usable = 0, insufficient = 0;
  std::optional<std::int64_t> last_log;
  while (reader.has_next()) {
    const auto message = reader.read_next();
    if (!message) throw Error(3, "Reader returned null message");
    const bool is_lidar = message->topic_name == o.lidar_topic;
    const auto index = is_lidar ? lidar.count : imu.count;
    try {
      if (last_log && message->time_stamp < *last_log) throw Error(3, "Decreasing MCAP log_time");
      last_log = message->time_stamp;
      if (is_lidar) {
        const auto cloud = decode<sensor_msgs::msg::PointCloud2>(*message);
        lidar.add(cloud.header.stamp);
        if (!cloud.height || cloud.width != 16 || cloud.point_step == 0 ||
            static_cast<std::uint64_t>(cloud.row_step) < static_cast<std::uint64_t>(cloud.width)*cloud.point_step ||
            cloud.data.size() != static_cast<std::uint64_t>(cloud.height)*cloud.row_step)
          throw Error(3, "Invalid cloud dimensions/byte lengths");
        ++heights[cloud.height];
        points += static_cast<std::uint64_t>(cloud.height)*cloud.width;
        if (o.check_lidar) {
          const auto converted = convert_lidar(cloud, o);
          converted_counts.total += converted.counts.total;
          converted_counts.kept += converted.counts.kept;
          converted_counts.nonfinite_xyz += converted.counts.nonfinite_xyz;
          converted_counts.near += converted.counts.near;
          converted_counts.nonfinite_intensity += converted.counts.nonfinite_intensity;
          converted.usable ? ++usable : ++insufficient;
        }
        if (lidar.count == 1) {
          std::cout << "First cloud: width=" << cloud.width << " point_step=" << cloud.point_step
            << " row_step=" << cloud.row_step << " bigendian=" << cloud.is_bigendian << '\n';
          for (const auto &field : cloud.fields)
            std::cout << "  field=" << field.name << " offset=" << field.offset << " datatype="
              << static_cast<int>(field.datatype) << " count=" << field.count << '\n';
        }
      } else if (message->topic_name == o.imu_topic) {
        const auto m = decode<sensor_msgs::msg::Imu>(*message);
        imu.add(m.header.stamp);
        for (const auto *v : {&m.linear_acceleration, &m.angular_velocity})
          if (!std::isfinite(v->x) || !std::isfinite(v->y) || !std::isfinite(v->z))
            throw Error(3, "Nonfinite IMU measurement");
      } else throw Error(3, "Unexpected topic after filtering");
    } catch (const std::exception &e) {
      throw Error(3, message->topic_name + " message index=" + std::to_string(index) + ": " + e.what());
    }
  }
  reader.close();
  if (!lidar.count || imu.count < 2) throw Error(3, "Need at least one cloud and two IMU messages");
  std::cout << "LiDAR messages=" << lidar.count << " points=" << points << " first_stamp_ns="
    << lidar.first << " last_stamp_ns=" << lidar.last << '\n';
  std::cout << "IMU messages=" << imu.count << " first_stamp_ns=" << imu.first
    << " last_stamp_ns=" << imu.last << '\n';
  for (const auto &entry : heights) std::cout << "height=" << entry.first << " scans=" << entry.second << '\n';
  if (o.check_lidar) {
    std::cout << "LiDAR conversion: kept=" << converted_counts.kept << " nonfinite_xyz="
      << converted_counts.nonfinite_xyz << " range_le_rmin=" << converted_counts.near
      << " nonfinite_intensity=" << converted_counts.nonfinite_intensity << '\n'
      << "usable_scans=" << usable << " insufficient_scans=" << insufficient
      << " (IMU coverage not applied)\n";
  }
  std::cout << "Inspection OK; no files written. elapsed_s="
    << std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count() << '\n';
}
}  // namespace rs16
