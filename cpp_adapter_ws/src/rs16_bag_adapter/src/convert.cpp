#include "rs16_bag_adapter/imu.hpp"
#include "rs16_bag_adapter/lidar.hpp"
#include <chrono>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <cstdlib>
#include <fcntl.h>
#include <linux/fs.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>

namespace rs16 {
namespace {
namespace fs=std::filesystem;
template<class T> T decode(const rosbag2_storage::SerializedBagMessage &m) {
  if(!m.serialized_data) throw Error(3,"Missing serialized message");
  rclcpp::SerializedMessage bytes(*m.serialized_data);
  rclcpp::Serialization<T> serializer;
  T out;serializer.deserialize_message(&bytes,&out);return out;
}
void open_reader(rosbag2_cpp::Reader &r,const Options &o,const std::string &selected) {
  rosbag2_storage::StorageOptions storage;storage.uri=o.input;storage.storage_id="mcap";
  r.open(storage,{"cdr","cdr"});
  bool lidar=false,imu=false;
  for(const auto &t:r.get_all_topics_and_types()) {
    if(t.name!=o.lidar_topic && t.name!=o.imu_topic) continue;
    const bool is_lidar=t.name==o.lidar_topic;
    if(t.type!=(is_lidar ? "sensor_msgs/msg/PointCloud2" : "sensor_msgs/msg/Imu") || t.serialization_format!="cdr")
      throw Error(3,"Wrong type/serialization: "+t.name);
    (is_lidar ? lidar : imu)=true;
  }
  if(!lidar || !imu) throw Error(3,"Both input topics are required");
  rosbag2_storage::StorageFilter filter;filter.topics={selected};r.set_filter(filter);
}
void check_log(std::optional<std::int64_t> &previous,std::int64_t value) {
  if(previous && value<*previous) throw Error(3,"Decreasing log_time");
  previous=value;
}
std::string json_string(const std::string &s) {
  std::ostringstream out;out << '"';
  for(unsigned char c:s) {
    if(c=='"' || c=='\\') out << '\\' << static_cast<char>(c);
    else if(c<32) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<unsigned>(c) << std::dec;
    else out << static_cast<char>(c);
  }
  out << '"';return out.str();
}
struct Output {
  fs::path partial,bag;
  rosbag2_cpp::Writer writer;
  std::optional<std::int64_t> last;
  bool opened=false;
  explicit Output(const Options &o) {
    const auto destination=fs::absolute(o.output);
    std::string pattern=(destination.parent_path()/(destination.filename().string()+".partial.XXXXXX")).string();
    std::vector<char> chars(pattern.begin(),pattern.end());chars.push_back('\0');
    char *created=mkdtemp(chars.data());
    if(!created) throw Error(4,"Cannot create temporary output: "+std::string(std::strerror(errno)));
    partial=created;bag=partial/"bag";
    try {
      rosbag2_storage::StorageOptions storage;storage.uri=bag.string();storage.storage_id="mcap";
      storage.max_cache_size=0;
      writer.open(storage,{"cdr","cdr"});opened=true;
      writer.create_topic({o.out_lidar_topic,"sensor_msgs/msg/PointCloud2","cdr",""});
      writer.create_topic({o.out_imu_topic,"sensor_msgs/msg/Imu","cdr",""});
    } catch(const std::exception &e) {throw Error(4,"Partial output at "+partial.string()+": "+e.what());}
  }
  template<class T> void write(const T &message,const std::string &topic,std::int64_t time) {
    check_log(last,time);
    try {writer.write(message,topic,rclcpp::Time(time));}
    catch(const std::exception &e) {throw Error(4,std::string("Write failed: ")+e.what());}
  }
  void close() {
    try {writer.close();opened=false;}
    catch(const std::exception &e) {throw Error(4,std::string("Close failed: ")+e.what());}
    std::error_code ec;
    if(!fs::is_regular_file(bag/"metadata.yaml",ec) || ec) throw Error(4,"Writer did not create readable metadata.yaml");
  }
  void commit(const std::string &destination) {
    // Atomic no-replace prevents a race with another conversion to the same output.
    if(syscall(SYS_renameat2,AT_FDCWD,bag.c_str(),AT_FDCWD,destination.c_str(),RENAME_NOREPLACE)!=0) {
      const auto failure=errno;
      if(failure!=EINVAL && failure!=ENOSYS && failure!=EOPNOTSUPP)
        throw Error(4,"Cannot finalize output without replacement: "+std::string(std::strerror(failure)));
      // Docker Desktop Windows bind mounts may reject RENAME_NOREPLACE.
      // Reserve a NEW directory atomically, never overwrite a file, and mark it
      // incomplete until all copies are closed successfully. Source bag stays intact on failure.
      std::error_code ec;
      if(!fs::create_directory(destination,ec))
        throw Error(4,"Cannot reserve output directory: "+(ec ? ec.message() : "path already exists"));
      const auto marker=fs::path(destination)/"INCOMPLETE";
      try {
        std::ofstream status;status.exceptions(std::ios::badbit|std::ios::failbit);
        status.open(marker);status << "Do not use this dataset until this marker is removed. Source: " << partial << '\n';status.close();
        std::vector<fs::path> copied_sources;
        for(const auto &entry:fs::directory_iterator(bag)) {
          if(!entry.is_regular_file()) throw Error(4,"Unexpected non-file in staging bag");
          fs::copy_file(entry.path(),fs::path(destination)/entry.path().filename(),fs::copy_options::none);
          copied_sources.push_back(entry.path());
        }
        if(!fs::remove(marker)) throw Error(4,"Cannot clear INCOMPLETE marker");
        // Only files created by this writer are removed; no recursive cleanup.
        for(const auto &path:copied_sources) {fs::remove(path,ec);if(ec) break;}
        fs::remove(bag,ec);
        std::cout << "Finalized via no-overwrite copy (Windows bind mount)\n";
      } catch(const std::exception &e) {
        throw Error(4,"Finalization failed; output is incomplete at "+destination+"; staging retained: "+e.what());
      }
    }
    std::error_code ec;fs::remove(partial,ec);  // only our now-empty mkdtemp directory
    if(ec) std::cerr << "Empty staging directory remains: " << partial << '\n';
  }
  ~Output() {
    if(opened) {try {writer.close();} catch(...) {}}
  }
};
}

void convert_bag(const Options &o) {
  const auto begin=std::chrono::steady_clock::now();
  std::cout << "Parameters: c0_ns=" << o.c0_ns << " shift_ns=" << o.shift_ns
    << " scan_period_ns=" << o.scan_period_ns << " rmin=" << o.rmin << " max_scans=" << o.max_scans << '\n';
  std::vector<ImuSample> imu;
  {
    rosbag2_cpp::Reader reader;open_reader(reader,o,o.imu_topic);
    std::optional<std::int64_t> previous;
    while(reader.has_next()) {
      try {
        const auto m=reader.read_next();
        if(!m || m->topic_name!=o.imu_topic) throw Error(3,"Unexpected IMU reader result");
        check_log(previous,m->time_stamp);
        auto s=read_imu_sample(decode<sensor_msgs::msg::Imu>(*m));
        if(!imu.empty() && s.stamp_ns<=imu.back().stamp_ns) throw Error(3,"Nonincreasing IMU header");
        imu.push_back(s);
      } catch(const std::exception &e) {throw Error(3,o.imu_topic+" index="+std::to_string(imu.size())+": "+e.what());}
    }
    reader.close();
  }
  const auto timing=rebuild_imu(imu,o.shift_ns);
  std::cout << "IMU: " << imu.size() << " samples, " << timing.batches << " batches\n";
  rosbag2_cpp::Reader reader;open_reader(reader,o,o.lidar_topic);
  std::optional<std::int64_t> previous_log,previous_stamp;
  std::unique_ptr<Output> output;
  std::uint64_t seen=0,written=0,early=0,late=0,insufficient=0,output_points=0;
  PointCounts points;
  std::size_t next_imu=0;
  std::int64_t first_start=0,last_end=0;
  bool limited=false;
  try {
    while(reader.has_next()) {
      ConvertedCloud converted;
      try {
        auto m=reader.read_next();
        if(!m || m->topic_name!=o.lidar_topic) throw Error(3,"Unexpected LiDAR reader result");
        check_log(previous_log,m->time_stamp);
        auto cloud=decode<sensor_msgs::msg::PointCloud2>(*m);
        const auto stamp=header_ns(cloud.header.stamp);
        if(previous_stamp && stamp<=*previous_stamp) throw Error(3,"Nonincreasing LiDAR header");
        previous_stamp=stamp;
        converted=convert_lidar(cloud,o);
      } catch(const std::exception &e) {throw Error(3,o.lidar_topic+" index="+std::to_string(seen)+": "+e.what());}
      ++seen;
      points.total+=converted.counts.total;points.kept+=converted.counts.kept;
      points.near+=converted.counts.near;points.nonfinite_xyz+=converted.counts.nonfinite_xyz;
      points.nonfinite_intensity+=converted.counts.nonfinite_intensity;
      if(!converted.usable) {++insufficient;continue;}
      if(converted.start_ns<imu.front().stamp_ns) {++early;continue;}
      if(converted.end_ns>imu.back().stamp_ns) {++late;continue;}
      if(!imu_covers(imu.front().stamp_ns,imu.back().stamp_ns,converted.start_ns,converted.end_ns))
        throw Error(3,"Invalid coverage interval");
      if(!output) output=std::make_unique<Output>(o);
      while(next_imu<imu.size() && imu[next_imu].stamp_ns<=converted.end_ns) {
        output->write(imu_message(imu[next_imu],o.imu_frame),o.out_imu_topic,imu[next_imu].stamp_ns);++next_imu;
      }
      output->write(converted.cloud,o.out_lidar_topic,converted.end_ns);
      if(!written) first_start=converted.start_ns;
      last_end=converted.end_ns;output_points+=converted.counts.kept;++written;
      if(written%500==0) std::cout << "Written scans: " << written << std::endl;
      if(o.max_scans && written>=o.max_scans) {limited=reader.has_next();break;}
    }
    reader.close();
    if(!written) throw Error(3,"No usable scans with full IMU coverage; no output created");
    if(!next_imu || imu[next_imu-1].stamp_ns<last_end) {
      if(next_imu>=imu.size()) throw Error(3,"Missing boundary IMU");
      output->write(imu_message(imu[next_imu],o.imu_frame),o.out_imu_topic,imu[next_imu].stamp_ns);++next_imu;
    }
    output->close();
    const auto elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
    try {
      std::ofstream report;report.exceptions(std::ios::badbit|std::ios::failbit);
      report.open(output->bag/"conversion_report.json");
      report << std::setprecision(17) << "{\n  \"version\": \"0.1.0\",\n  \"input\": " << json_string(fs::absolute(o.input).string())
        << ",\n  \"parameters\": {\"c0_ns\": " << o.c0_ns << ", \"shift_ns\": " << o.shift_ns
        << ", \"scan_period_ns\": " << o.scan_period_ns << ", \"rmin\": " << o.rmin << ", \"max_scans\": " << o.max_scans
        << ", \"lidar_topic\": " << json_string(o.lidar_topic) << ", \"imu_topic\": " << json_string(o.imu_topic)
        << ", \"out_lidar_topic\": " << json_string(o.out_lidar_topic) << ", \"out_imu_topic\": " << json_string(o.out_imu_topic)
        << ", \"lidar_frame\": " << json_string(o.lidar_frame) << ", \"imu_frame\": " << json_string(o.imu_frame) << "},\n"
        << "  \"lidar_seen\": " << seen << ", \"lidar_written\": " << written
        << ", \"skipped_early\": " << early << ", \"skipped_late\": " << late << ", \"skipped_insufficient\": " << insufficient << ",\n"
        << "  \"points_seen\": " << points.total << ", \"points_kept_in_seen_scans\": " << points.kept
        << ", \"points_nonfinite_xyz\": " << points.nonfinite_xyz << ", \"points_near\": " << points.near
        << ", \"points_nonfinite_intensity\": " << points.nonfinite_intensity << ", \"points_written\": " << output_points << ",\n"
        << "  \"imu_read\": " << imu.size() << ", \"imu_written\": " << next_imu << ", \"imu_batches\": " << timing.batches
        << ", \"imu_min_batch\": " << timing.min_batch << ", \"imu_max_batch\": " << timing.max_batch
        << ", \"imu_max_gap_ns\": " << timing.max_gap_ns << ",\n"
        << "  \"first_scan_start_ns\": " << first_start << ", \"last_scan_end_ns\": " << last_end
        << ", \"imu_first_ns\": " << imu.front().stamp_ns << ", \"imu_last_input_ns\": " << imu.back().stamp_ns
        << ", \"imu_last_output_ns\": " << imu[next_imu-1].stamp_ns << ",\n"
        << "  \"limited\": " << (limited ? "true" : "false") << ", \"elapsed_seconds\": " << elapsed << "\n}\n";
      report.close();
    } catch(const std::exception &e) {throw Error(4,std::string("Report write failed: ")+e.what());}
    output->commit(o.output);
    std::cout << "Completed: scans=" << written << " IMU=" << next_imu << " points=" << output_points
      << " skipped_early=" << early << " skipped_late=" << late << " elapsed_s=" << elapsed
      << "\nOutput: " << o.output << '\n';
    if(o.max_scans && written<o.max_scans) std::cout << "Fewer eligible scans than requested\n";
  } catch(const Error &e) {
    if(output) std::cerr << "Unfinished output retained at: " << output->partial << '\n';
    throw;
  } catch(const std::exception &e) {
    if(output) std::cerr << "Unfinished output retained at: " << output->partial << '\n';
    throw Error(3,e.what());
  }
}
}  // namespace rs16
