#include "rs16_bag_adapter/imu.hpp"
#include <algorithm>
#include <cmath>

namespace rs16 {
std::int64_t header_ns(const builtin_interfaces::msg::Time &stamp) {
  if (stamp.nanosec >= 1000000000) throw Error(3, "Invalid header.stamp.nanosec");
  return static_cast<std::int64_t>(stamp.sec)*1000000000LL + stamp.nanosec;
}
builtin_interfaces::msg::Time output_stamp(std::int64_t ns) {
  if (ns < 0 || ns > 2147483647999999999LL) throw Error(3, "Time outside ROS/MCAP output range");
  builtin_interfaces::msg::Time stamp;
  stamp.sec=static_cast<std::int32_t>(ns/1000000000LL);
  stamp.nanosec=static_cast<std::uint32_t>(ns%1000000000LL);
  return stamp;
}
ImuSample read_imu_sample(const sensor_msgs::msg::Imu &m) {
  ImuSample s{header_ns(m.header.stamp), {m.linear_acceleration.x, m.linear_acceleration.y,
    m.linear_acceleration.z, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z}};
  for (const auto v : s.values) if (!std::isfinite(v)) throw Error(3, "Nonfinite IMU measurement");
  return s;
}
ImuTiming rebuild_imu(std::vector<ImuSample> &samples, std::int64_t shift) {
  if (samples.size()<2) throw Error(3, "At least two IMU messages are required");
  std::vector<std::int64_t> original;
  original.reserve(samples.size());
  for (const auto &s : samples) {
    if (!original.empty() && s.stamp_ns<=original.back()) throw Error(3, "IMU header.stamp is not strictly increasing");
    for (double v : s.values) if (!std::isfinite(v)) throw Error(3, "Nonfinite IMU measurement");
    // Raw ROS headers have int32 seconds; this also makes raw timestamp differences safe.
    if (s.stamp_ns < -2147483648000000000LL || s.stamp_ns > 2147483647999999999LL)
      throw Error(3, "Input IMU timestamp out of range");
    original.push_back(s.stamp_ns);
  }
  ImuTiming stats;
  std::int64_t previous_start=0;
  for (std::size_t a=0; a<samples.size();) {
    std::size_t b=a+1;
    while(b<samples.size() && original[b]-original[b-1]<=5000000) ++b;
    const auto B=original[a];
    const std::int64_t L=a==0 ? 100000000 : std::min<std::int64_t>(B-previous_start,250000000);
    const auto n=b-a;
    ++stats.batches;
    if(stats.batches==1) stats.min_batch=n;
    stats.min_batch=std::min<std::uint64_t>(stats.min_batch,n);
    stats.max_batch=std::max<std::uint64_t>(stats.max_batch,n);
    for(std::size_t j=0;j<n;++j) {
      const __int128 denom=static_cast<__int128>(2)*n;
      const __int128 numerator=(static_cast<__int128>(2)*j+1)*L;
      const __int128 value=static_cast<__int128>(B)-L+(numerator+denom/2)/denom+shift;
      if(value<0 || value>2147483647999999999LL) throw Error(3,"Rebuilt IMU time out of range");
      const auto t=static_cast<std::int64_t>(value);
      if(a+j && t<=samples[a+j-1].stamp_ns) throw Error(3,"Rebuilt IMU time is not strictly increasing");
      if(a+j) stats.max_gap_ns=std::max(stats.max_gap_ns,t-samples[a+j-1].stamp_ns);
      samples[a+j].stamp_ns=t;
    }
    previous_start=B;
    a=b;
  }
  return stats;
}
sensor_msgs::msg::Imu imu_message(const ImuSample &s, const std::string &frame) {
  sensor_msgs::msg::Imu m;
  m.header.stamp=output_stamp(s.stamp_ns);
  m.header.frame_id=frame;
  m.orientation.w=1.0;
  m.orientation_covariance.fill(0); m.orientation_covariance[0]=-1.0;
  m.linear_acceleration_covariance.fill(0);m.angular_velocity_covariance.fill(0);
  m.linear_acceleration.x=s.values[0];m.linear_acceleration.y=s.values[1];m.linear_acceleration.z=s.values[2];
  m.angular_velocity.x=s.values[3];m.angular_velocity.y=s.values[4];m.angular_velocity.z=s.values[5];
  return m;
}
bool imu_covers(std::int64_t first,std::int64_t last,std::int64_t start,std::int64_t end) {
  return first<=start && start<end && end<=last;
}
}  // namespace rs16
