"""Run unchanged FAST-LIO and rosbag2 playback; save diagnostics and restore legacy logs."""
import argparse
import csv
import json
import math
import os
import pathlib
import shutil
import signal
import subprocess
import time

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile
from sensor_msgs.msg import PointCloud2, Imu

ap = argparse.ArgumentParser()
ap.add_argument("--bag", required=True)
ap.add_argument("--output", required=True)
ap.add_argument("--config", default="/root/data/mapping/config/rs16.yaml")
ap.add_argument("--rate", type=float, default=1.0)
args = ap.parse_args()
assert math.isfinite(args.rate) and args.rate > 0
bag = pathlib.Path(args.bag).resolve()
out = pathlib.Path(args.output).resolve()
out.mkdir(parents=True, exist_ok=False)
metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
expected = {entry["topic_metadata"]["name"]: entry["message_count"] for entry in metadata["topics_with_message_count"]}
config = yaml.safe_load(pathlib.Path(args.config).read_text())
params = config["/**"]["ros__parameters"]
params["map_file_path"] = str(out / "map.pcd")
params["traj_save"]["traj_file_path"] = str(out / "trajectory.txt")
(out / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))

# These paths are hardcoded in the existing binary even when runtime logging is off.
legacy = pathlib.Path("/root/ros2_ws/src/FAST_LIO/Log")
names = ["pos_log.txt", "mat_pre.txt", "mat_out.txt", "dbg.txt", "imu.txt"]
backup = out / "legacy_log_backup"
backup.mkdir()
existing = []
for name in names:
    if (legacy / name).exists():
        shutil.copy2(legacy / name, backup / name)
        existing.append(name)

env = dict(os.environ, ROS_DOMAIN_ID="74", ROS_LOCALHOST_ONLY="1")
os.environ.update(ROS_DOMAIN_ID="74", ROS_LOCALHOST_ONLY="1")
rclpy.init()
node = rclpy.create_node("mapping_run_monitor")
counts = {"lidar": 0, "imu": 0, "odom": 0}
last_odom_stamp = None
nonfinite = 0
peak_rss_kib = 0
odom_file = (out / "odometry.csv").open("w", newline="")
csv_writer = csv.writer(odom_file)
csv_writer.writerow(["stamp_ns", "x", "y", "z", "qx", "qy", "qz", "qw"])


def count_lidar(_):
    counts["lidar"] += 1


def count_imu(_):
    counts["imu"] += 1


def odom(message):
    global last_odom_stamp, nonfinite
    p, q = message.pose.pose.position, message.pose.pose.orientation
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
    if not all(math.isfinite(x) for x in values):
        nonfinite += 1
    last_odom_stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
    csv_writer.writerow([last_odom_stamp, *values])
    counts["odom"] += 1


subscriptions = [node.create_subscription(PointCloud2, "/velodyne_points", count_lidar, QoSProfile(depth=100)),
                 node.create_subscription(Imu, "/imu_fixed", count_imu, QoSProfile(depth=1000)),
                 node.create_subscription(Odometry, "/Odometry", odom, QoSProfile(depth=1000))]
mapping_log = (out / "fastlio.log").open("w")
player_log = (out / "playback.log").open("w")
mapper = player = None
started = time.monotonic()
failure = None


def stop(process, timeout=90):
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise RuntimeError("Process failed to stop and save within timeout")


try:
    mapper = subprocess.Popen(["/root/ros2_ws/install/fast_lio/lib/fast_lio/fastlio_mapping",
                               "--ros-args", "--params-file", str(out / "config.yaml")],
                              env=env, stdout=mapping_log, stderr=subprocess.STDOUT)
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if mapper.poll() is not None:
            raise RuntimeError("FAST-LIO exited during startup")
        if node.count_subscribers("/velodyne_points") >= 2 and node.count_subscribers("/imu_fixed") >= 2:
            break
    else:
        raise RuntimeError("FAST-LIO subscriptions did not appear")
    player = subprocess.Popen(["ros2", "bag", "play", str(bag), "--rate", str(args.rate),
                               "--delay", "1", "--disable-keyboard-controls"],
                              env=env, stdout=player_log, stderr=subprocess.STDOUT)
    timeout = metadata["duration"]["nanoseconds"] / 1e9 / args.rate + 90
    deadline = time.monotonic() + timeout
    next_progress = time.monotonic() + 20
    player_finished = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if mapper.poll() is not None:
            raise RuntimeError("FAST-LIO exited during playback")
        status_path = pathlib.Path(f"/proc/{mapper.pid}/status")
        for line in status_path.read_text().splitlines():
            if line.startswith("VmHWM:"):
                peak_rss_kib = max(peak_rss_kib, int(line.split()[1]))
        if nonfinite:
            raise RuntimeError("Nonfinite odometry")
        if time.monotonic() >= next_progress:
            print(f"Progress: {counts}, FAST-LIO peak RSS={peak_rss_kib/1024:.1f} MiB", flush=True)
            odom_file.flush()
            next_progress = time.monotonic() + 20
        if player.poll() is not None:
            if player.returncode != 0:
                raise RuntimeError("rosbag playback failed")
            if player_finished is None:
                player_finished = time.monotonic()
            # Wall-clock FAST-LIO timer continues draining pending data after playback.
            if time.monotonic() - player_finished > 5:
                break
    else:
        raise RuntimeError("Playback deadline exceeded")
    stop(mapper)
    if mapper.returncode != 0:
        raise RuntimeError(f"FAST-LIO returned {mapper.returncode}")
except Exception as error:
    failure = str(error)
finally:
    for process in (player, mapper):
        try:
            stop(process)
        except Exception as error:
            failure = failure or str(error)
    odom_file.close()
    mapping_log.close()
    player_log.close()
    run_logs = out / "fastlio_internal_logs"
    run_logs.mkdir()
    for name in names:
        if (legacy / name).exists():
            shutil.copy2(legacy / name, run_logs / name)
        if name in existing:
            shutil.copy2(backup / name, legacy / name)
        elif (legacy / name).exists():
            (legacy / name).unlink()
    node.destroy_node()
    rclpy.shutdown()

summary = {"bag": str(bag), "counts": counts, "expected_input_counts": expected,
           "nonfinite_odometry": nonfinite, "last_odometry_stamp_ns": last_odom_stamp,
           "fastlio_peak_rss_kib_sampled": peak_rss_kib, "wall_seconds": time.monotonic()-started,
           "mapper_exit_code": None if mapper is None else mapper.returncode,
           "player_exit_code": None if player is None else player.returncode,
           "error": failure, "map_exists": (out / "map.pcd").exists()}
(out / "run_summary.json").write_text(json.dumps(summary, indent=2))
print(json.dumps(summary), flush=True)
if failure or not summary["map_exists"] or counts["odom"] == 0:
    raise SystemExit(1)
if counts["lidar"] != expected["/velodyne_points"] or counts["imu"] != expected["/imu_fixed"]:
    raise SystemExit("Input monitor did not receive all messages; inspect playback")
