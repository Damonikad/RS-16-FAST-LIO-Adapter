#include "rs16_bag_adapter/lidar.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

namespace {
using Cloud = sensor_msgs::msg::PointCloud2;
void require(bool v, const char *why) {if (!v) throw std::runtime_error(why);}
void put(std::uint8_t *p, float value, bool big=false) {
  std::uint32_t bits; std::memcpy(&bits, &value, 4);
  for (unsigned i=0; i<4; ++i) p[i] = static_cast<std::uint8_t>(bits >> (8*(big ? 3-i : i)));
}
float get(const Cloud &c, std::size_t point, unsigned offset) {
  const auto *p = c.data.data()+point*24+offset;
  std::uint32_t bits = static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1])<<8) |
    (static_cast<std::uint32_t>(p[2])<<16) | (static_cast<std::uint32_t>(p[3])<<24);
  float v; std::memcpy(&v, &bits, 4); return v;
}
Cloud fixture(std::uint32_t height=2, bool big=false, bool padded=false) {
  Cloud c;
  c.header.stamp.sec=10; c.header.stamp.nanosec=123;
  c.height=height; c.width=16; c.point_step=padded ? 25 : 16;
  c.row_step=c.width*c.point_step+(padded ? 7 : 0); c.is_bigendian=big;
  const char *names[] = {"x","y","z","intensity"};
  const unsigned shuffled[] = {13,1,18,6};
  for (unsigned i=0;i<4;++i) {
    sensor_msgs::msg::PointField f;
    f.name=names[i]; f.offset=padded ? shuffled[i] : 4*i; f.count=1; f.datatype=7;
    c.fields.push_back(f);
  }
  c.data.resize(static_cast<std::size_t>(height)*c.row_step, 0xAA);
  for (unsigned row=0;row<height;++row) for(unsigned col=0;col<16;++col) {
    float v[] = {2.0f+static_cast<float>(row), -0.0f, 0.25f, static_cast<float>(col)};
    for(unsigned i=0;i<4;++i) put(c.data.data()+row*c.row_step+col*c.point_step+c.fields[i].offset,v[i],big);
  }
  return c;
}
void set(Cloud &c, unsigned row, unsigned col, unsigned field, float value) {
  put(c.data.data()+row*c.row_step+col*c.point_step+c.fields[field].offset,value,c.is_bigendian);
}
template<class F> void rejects(F f) {
  bool rejected=false;
  try {f();} catch(const rs16::Error &) {rejected=true;}
  require(rejected,"Expected rejection");
}
}
int main() {
  try {
    rs16::Options o; o.c0_ns=7; o.scan_period_ns=100000000;
    const auto base=rs16::convert_lidar(fixture(),o);
    require(base.usable && base.cloud.width==32,"Point count");
    require(base.start_ns==10000000130LL && base.end_ns==10100000130LL,"Timestamp precision");
    require(base.cloud.fields.size()==6 && base.cloud.fields[5].datatype==4 &&
      base.cloud.fields[5].offset==20 && base.cloud.fields[4].name=="time", "Output fields");
    require(base.cloud.height==1 && base.cloud.point_step==24 && base.cloud.row_step==768 &&
      !base.cloud.is_bigendian && base.cloud.is_dense && base.cloud.header.frame_id=="lidar_top", "Output structure");
    require(get(base.cloud,0,16)==0 && get(base.cloud,16,16)==0.05f,"Row timing");
    require(std::signbit(get(base.cloud,0,4)),"Preserve negative zero");
    const unsigned ring[]={14,15,12,13,10,11,8,9,6,7,4,5,2,3,0,1};
    for(unsigned i=0;i<32;++i) {
      require(base.cloud.data[i*24+20]==ring[i%16] && base.cloud.data[i*24+21]==0,"Ring order");
      require(base.cloud.data[i*24+22]==0 && base.cloud.data[i*24+23]==0,"Zero padding");
    }
    for (bool big : {false,true}) for (bool padded : {false,true})
      require(rs16::convert_lidar(fixture(2,big,padded),o).cloud.data==base.cloud.data,"Endian/offset/padding equivalence");
    auto c=fixture(3);
    for(unsigned col=0;col<16;++col) {set(c,0,col,0,0);set(c,0,col,2,0);}
    auto filtered=rs16::convert_lidar(c,o);
    require(filtered.counts.near==16 && get(filtered.cloud,0,16)==static_cast<float>(0.1/3),"Time must retain original row");
    c=fixture();
    set(c,0,0,0,std::numeric_limits<float>::quiet_NaN());
    set(c,0,0,3,std::numeric_limits<float>::infinity());
    set(c,0,1,0,1);set(c,0,1,2,0);
    set(c,0,2,3,std::numeric_limits<float>::infinity());
    set(c,0,3,0,std::nextafter(1.0f,2.0f));set(c,0,3,2,0);
    filtered=rs16::convert_lidar(c,o);
    require(filtered.counts.nonfinite_xyz==1 && filtered.counts.near==1 &&
      filtered.counts.nonfinite_intensity==1 && filtered.counts.kept==29,"Exclusive filter reasons/boundary");
    require(get(filtered.cloud,0,0)==std::nextafter(1.0f,2.0f),"Point just outside radius retained");
    c=fixture(); for(unsigned row=0;row<2;++row) for(unsigned col=0;col<16;++col) set(c,row,col,0,INFINITY);
    require(!rs16::convert_lidar(c,o).usable && rs16::convert_lidar(c,o).cloud.width==0,"Empty scan");
    set(c,1,0,0,2); require(!rs16::convert_lidar(c,o).usable,"Single point scan");
    require(!rs16::convert_lidar(fixture(1),o).usable,"Zero duration scan");
    require(rs16::convert_lidar(fixture(1802),o).cloud.width==1802*16,"Variable height");
    c=fixture(); c.fields.push_back(c.fields[0]); rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.fields.pop_back(); rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.fields[1].offset=2; rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.fields[0].offset=UINT32_MAX; rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.fields[0].datatype=8; rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.fields[0].count=2; rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.data.pop_back(); rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.row_step=1; rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.width=15; rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); c.header.stamp.nanosec=1000000000; rejects([&]{rs16::convert_lidar(c,o);});
    c=fixture(); o.c0_ns=INT64_MAX; rejects([&]{rs16::convert_lidar(c,o);});
    o.c0_ns=INT64_MIN; rejects([&]{rs16::convert_lidar(c,o);});
    o.c0_ns=0; c.header.stamp.sec=INT32_MAX; c.header.stamp.nanosec=999999999;
    rejects([&]{rs16::convert_lidar(c,o);});
    // Confirm the output schema can survive ROS 2 CDR serialization.
    rclcpp::Serialization<Cloud> serializer;
    rclcpp::SerializedMessage bytes;
    serializer.serialize_message(&base.cloud,&bytes);
    Cloud roundtrip; serializer.deserialize_message(&bytes,&roundtrip);
    require(roundtrip==base.cloud,"CDR round trip");
    std::cout << "LiDAR conversion checks passed\n";
    return 0;
  } catch(const std::exception &e) {std::cerr << e.what() << '\n';return 1;}
}
