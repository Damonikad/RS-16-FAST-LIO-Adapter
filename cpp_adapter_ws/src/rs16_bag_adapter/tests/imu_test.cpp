#include "rs16_bag_adapter/imu.hpp"
#include <iostream>
#include <limits>

namespace {
void require(bool v,const char *why) {if(!v) throw std::runtime_error(why);}
std::vector<rs16::ImuSample> samples(std::initializer_list<std::int64_t> times) {
  std::vector<rs16::ImuSample> out;
  for(auto t:times) out.push_back({t,{1,2,3,0,0,0}});
  return out;
}
template<class F> void rejects(F f) {
  bool failed=false;try {f();}catch(const rs16::Error &){failed=true;}
  require(failed,"Expected rejection");
}
}
int main() {
  try {
    auto v=samples({1000000000,1001000000,1100000000,1101000000});
    auto stats=rs16::rebuild_imu(v,0);
    require(stats.batches==2 && stats.min_batch==2 && stats.max_batch==2,"Batch counts");
    require(v[0].stamp_ns==925000000 && v[1].stamp_ns==975000000 && v[2].stamp_ns==1025000000 && v[3].stamp_ns==1075000000,"Known window centers");
    require(stats.max_gap_ns==50000000,"Max gap");
    auto shifted=samples({1000000000,1001000000});rs16::rebuild_imu(shifted,-100);
    require(shifted[0].stamp_ns==924999900,"Negative shift");
    shifted=samples({1000000000,1001000000});rs16::rebuild_imu(shifted,100);
    require(shifted[0].stamp_ns==925000100,"Positive shift");
    v=samples({1000000000,1005000000,1010000001});stats=rs16::rebuild_imu(v,0);
    require(stats.batches==2 && v[2].stamp_ns==1005000001,"Strict 5ms gap and round half up");
    v=samples({1000000000,1001000000,2000000000,2001000000});rs16::rebuild_imu(v,0);
    require(v[2].stamp_ns==1812500000 && v[3].stamp_ns==1937500000,"250ms cap");
    v=samples({1000000000,1000000001,1000000002});rs16::rebuild_imu(v,0);
    require(v[0].stamp_ns==916666667 && v[1].stamp_ns==950000000 && v[2].stamp_ns==983333333,"Rational rounding");
    require(rs16::imu_covers(10,30,10,30) && !rs16::imu_covers(10,30,9,20) &&
      !rs16::imu_covers(10,30,20,31),"Inclusive coverage");
    auto message=rs16::imu_message(v[0],"imu_frame");
    require(message.orientation.w==1 && message.orientation_covariance[0]==-1 &&
      message.linear_acceleration.x==1 && message.angular_velocity.x==0 &&
      message.linear_acceleration_covariance[0]==0 && message.header.frame_id=="imu_frame","Output IMU fields");
    require(rs16::header_ns(message.header.stamp)==v[0].stamp_ns,"Time split round trip");
    rejects([]{auto a=samples({1});rs16::rebuild_imu(a,0);});
    rejects([]{auto a=samples({1000000000,1000000000});rs16::rebuild_imu(a,0);});
    rejects([]{auto a=samples({1000000001,1000000000});rs16::rebuild_imu(a,0);});
    rejects([]{auto a=samples({1,2});rs16::rebuild_imu(a,0);});
    rejects([]{auto a=samples({1000000000,1000000001});rs16::rebuild_imu(a,INT64_MAX);});
    rejects([]{auto a=samples({1000000000,1000000001});a[0].values[0]=std::numeric_limits<double>::infinity();rs16::rebuild_imu(a,0);});
    std::cout << "IMU timing and coverage checks passed\n";return 0;
  } catch(const std::exception &e) {std::cerr << e.what() << '\n';return 1;}
}
