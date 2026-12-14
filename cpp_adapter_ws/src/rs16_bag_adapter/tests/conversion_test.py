"""Tiny real MCAP fixtures exercise conversion boundaries and incomplete output."""
import json
import pathlib
import struct
import subprocess
import sys
import tempfile

import rosbag2_py
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import PointCloud2, PointField, Imu

binary = str(pathlib.Path(sys.argv[1]).resolve())


def make_input(root, broken=False, variant="source"):
    path = root / ("broken" if broken else variant)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    for topic, kind in [("/imu/data", "Imu"), ("/lidar_top/points", "PointCloud2")]:
        writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type="sensor_msgs/msg/" + kind,
                                                   serialization_format="cdr"))
    records = []
    for ns in [1000000000, 1001000000, 1100000000, 1101000000]:
        m = Imu()
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 10**9)
        m.linear_acceleration.z = 9.8
        if variant == "duplicate_imu" and ns == 1001000000:
            m.header.stamp.sec, m.header.stamp.nanosec = 1, 0
        if variant == "nonfinite_imu" and ns == 1000000000:
            m.linear_acceleration.z = float("nan")
        records.append((ns, "/imu/data", m))
    scan_times = ([850000000, 900000000, 925000000, 975000000, 1025000000, 1080000000]
                  if variant == "exact" else [850000000, 900000000, 940000000, 990000000, 1020000000, 1080000000])
    for ns in scan_times:
        m = PointCloud2()
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 10**9)
        m.height, m.width, m.point_step, m.row_step = 2, 16, 16, 256
        m.fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
                    for i, name in enumerate(["x", "y", "z", "intensity"])]
        m.data = struct.pack("<ffff", 2., 0., 0., 1.) * 32
        if variant == "lidar_regression" and ns == 990000000:
            m.header.stamp.sec, m.header.stamp.nanosec = 0, 939000000
        if broken and ns == 990000000:
            m.fields.pop()
        records.append((ns, "/lidar_top/points", m))
    for ns, topic, message in sorted(records, key=lambda x: x[0]):
        writer.write(topic, serialize_message(message), ns)
    del writer
    return next(path.glob("*.mcap"))


def run(code, source, output, *extra):
    result = subprocess.run([binary, "--input", str(source), "--output", str(output),
                             "--c0", "0", "--shift", "0", "--scan-period", "0.05", *extra],
                            capture_output=True, text=True)
    assert result.returncode == code, (result.returncode, result.stdout, result.stderr)


def read_output(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: Imu if t.type == "sensor_msgs/msg/Imu" else PointCloud2
             for t in reader.get_all_topics_and_types()}
    result = []
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        result.append((topic, deserialize_message(raw, types[topic]), stamp))
    return result


with tempfile.TemporaryDirectory(prefix="rs16_convert_") as directory:
    root = pathlib.Path(directory)
    source = make_input(root)
    run(0, source, root / "full")
    records = read_output(root / "full")
    assert [t for _, _, t in records] == sorted(t for _, _, t in records)
    assert sum(topic == "/velodyne_points" for topic, _, _ in records) == 3
    assert sum(topic == "/imu_fixed" for topic, _, _ in records) == 4
    assert records[-1][0] == "/imu_fixed" and records[-1][2] == 1075000000
    report = json.loads((root / "full" / "conversion_report.json").read_text())
    assert (report["skipped_early"], report["skipped_late"], report["lidar_written"]) == (2, 1, 3)
    run(2, source, root / "full")  # Existing output is not replaced.
    run(0, source, root / "short", "--max-scans", "1")
    records = read_output(root / "short")
    assert [t for _, _, t in records] == [925000000, 975000000, 990000000, 1025000000]
    report = json.loads((root / "short" / "conversion_report.json").read_text())
    assert report["limited"] and report["lidar_seen"] == 3 and report["imu_written"] == 3
    run(3, source, root / "empty", "--rmin", "3")
    assert not (root / "empty").exists()
    run(3, make_input(root, broken=True), root / "failed")
    assert not (root / "failed").exists()
    assert list(root.glob("failed.partial.*")), "Partial output must remain identifiable"
    assert not list(root.glob("full.partial.*")) and not list(root.glob("short.partial.*"))
    # Exact IMU/scan endpoints: equal-time IMU is written first, no extra tail sample.
    exact = make_input(root, variant="exact")
    run(0, exact, root / "exact_short", "--max-scans", "1")
    records = read_output(root / "exact_short")
    assert [(topic, t) for topic, _, t in records] == [
        ("/imu_fixed", 925000000), ("/imu_fixed", 975000000), ("/velodyne_points", 975000000)]
    run(0, exact, root / "exact_full")
    records = read_output(root / "exact_full")
    assert records[-1][0] == "/velodyne_points" and records[-1][2] == 1075000000
    # Max-scans above available data succeeds with all eligible scans.
    run(0, source, root / "oversized_limit", "--max-scans", "99")
    report = json.loads((root / "oversized_limit" / "conversion_report.json").read_text())
    assert report["lidar_written"] == 3 and not report["limited"]
    # Configurable topics/frames must survive metadata and CDR serialization.
    run(0, source, root / "custom", "--out-lidar-topic", "/robot/cloud", "--out-imu-topic", "/robot/imu",
        "--lidar-frame", "custom_lidar", "--imu-frame", "custom_imu")
    for topic, message, _ in read_output(root / "custom"):
        assert message.header.frame_id == ("custom_imu" if topic == "/robot/imu" else "custom_lidar")
    run(3, source, root / "missing_topic", "--imu-topic", "/absent")
    assert not (root / "missing_topic").exists()
    for variant in ["duplicate_imu", "nonfinite_imu", "lidar_regression"]:
        run(3, make_input(root, variant=variant), root / (variant + "_result"))
        assert not (root / (variant + "_result")).exists()
print("MCAP conversion, coverage, limit, boundary IMU and failure checks passed")
