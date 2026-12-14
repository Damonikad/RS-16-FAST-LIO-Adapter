"""Read binary PCD without loading the complete map; plot map and odometry diagnostics."""
import argparse
import json
import pathlib

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ap = argparse.ArgumentParser()
ap.add_argument("directory")
a = ap.parse_args()
root = pathlib.Path(a.directory)
pcd = root / "map.pcd"
header = {}
with pcd.open("rb") as f:
    while True:
        line = f.readline()
        if not line:
            raise RuntimeError("Incomplete PCD header")
        parts = line.decode("ascii").strip().split()
        if not parts or parts[0].startswith("#"):
            continue
        header[parts[0]] = parts[1:]
        if parts[0] == "DATA":
            offset = f.tell()
            break
assert header["DATA"] == ["binary"], "Expected uncompressed PCL binary PCD"
formats = []
for size, kind, count in zip(header["SIZE"], header["TYPE"], header["COUNT"]):
    base = np.dtype("<" + {"F": "f", "I": "i", "U": "u"}[kind] + size)
    formats.append(base if int(count) == 1 else (base, (int(count),)))
dtype = np.dtype({"names": header["FIELDS"], "formats": formats})
n = int(header["POINTS"][0])
assert pcd.stat().st_size == offset + n*dtype.itemsize
data = np.memmap(pcd, mode="r", offset=offset, dtype=dtype, shape=(n,))
nonfinite = 0
mins, maxs = np.full(3, np.inf), np.full(3, -np.inf)
for start in range(0, n, 500000):
    block = np.column_stack([data[name][start:start+500000] for name in ("x", "y", "z")])
    valid = np.isfinite(block).all(axis=1)
    nonfinite += int((~valid).sum())
    if valid.any():
        mins = np.minimum(mins, block[valid].min(0))
        maxs = np.maximum(maxs, block[valid].max(0))
stride = max(1, (n+499999)//500000)
points = np.column_stack([data[name][::stride] for name in ("x", "y", "z")])
points = points[np.isfinite(points).all(axis=1)]
trajectory = np.atleast_2d(np.loadtxt(root / "odometry.csv", delimiter=",", skiprows=1))
times = (trajectory[:, 0]-trajectory[0, 0])/1e9
xyz = trajectory[:, 1:4]
dt = np.diff(times)
assert (dt > 0).all(), "Odometry time is not increasing"
steps = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
speed = steps/dt
metrics = {"pcd_points": n, "pcd_bytes": pcd.stat().st_size,
           "coordinate_frame": "camera_init: initial IMU frame; z is not guaranteed gravity-aligned",
           "nonfinite_map_points": nonfinite, "map_min_xyz": mins.tolist(), "map_max_xyz": maxs.tolist(),
           "odometry_count": len(trajectory), "odometry_duration_s": float(times[-1]),
           "trajectory_length_m": float(steps.sum()), "net_displacement_m": float(np.linalg.norm(xyz[-1]-xyz[0])),
           "trajectory_min_xyz": xyz.min(0).tolist(), "trajectory_max_xyz": xyz.max(0).tolist(),
           "trajectory_end_xyz": xyz[-1].tolist(), "max_position_step_m": float(steps.max()),
           "speed_p50_p95_max_mps": np.percentile(speed, [50, 95, 100]).tolist(),
           "odometry_max_gap_s": float(dt.max())}
(root / "map_metrics.json").write_text(json.dumps(metrics, indent=2))

fig, axes = plt.subplots(2, 2, figsize=(15, 11))
cloud = axes[0, 0].scatter(points[:, 0], points[:, 1], c=np.clip(points[:, 2], -2, 6),
                         s=0.15, cmap="turbo", vmin=-2, vmax=6, rasterized=True)
axes[0, 0].plot(xyz[:, 0], xyz[:, 1], "k-", lw=1, label="FAST-LIO trajectory")
axes[0, 0].scatter(xyz[0, 0], xyz[0, 1], c="lime", s=40, label="start")
axes[0, 0].set(title="Map: XY view (colour = initial-frame z)", xlabel="x, m", ylabel="y, m")
axes[0, 0].set_aspect("equal"); axes[0, 0].legend(fontsize=8)
fig.colorbar(cloud, ax=axes[0, 0], label="z, m")
axes[0, 1].plot(times, xyz[:, 2])
axes[0, 1].set(title="Trajectory z in initial frame (not absolute height)", xlabel="time, s", ylabel="z, m")
local = points[(np.abs(points[:, 0])<20) & (np.abs(points[:, 1])<20)]
axes[1, 0].scatter(local[:, 0], local[:, 1], c=np.clip(local[:, 2], -2, 6), s=0.5, cmap="turbo", vmin=-2, vmax=6)
axes[1, 0].plot(xyz[:, 0], xyz[:, 1], "k-", lw=0.8)
axes[1, 0].set(xlim=(-20,20), ylim=(-20,20), title="Local map near start", xlabel="x, m", ylabel="y, m")
axes[1, 0].set_aspect("equal")
section = local[np.abs(local[:, 1])<3]
axes[1, 1].scatter(section[:, 0], section[:, 2], c="black", s=0.3)
axes[1, 1].set(title="Local side view, |y| < 3 m", xlabel="x, m", ylabel="z, m", ylim=(-3,8))
for ax in axes.flat:
    ax.grid(alpha=0.2)
fig.suptitle("RS-16 + IMU: FAST-LIO baseline (extrinsics not calibrated)")
fig.tight_layout()
fig.savefig(root / "map_preview.png", dpi=160)
try:
    import plotly.graph_objects as go
except ImportError:
    print("Plotly unavailable; saved PNG only")
else:
    interactive_points = points[::max(1, (len(points)+99999)//100000)]
    interactive = go.Figure()
    interactive.add_trace(go.Scatter3d(
        x=interactive_points[:, 0], y=interactive_points[:, 1], z=interactive_points[:, 2],
        mode="markers", name="Карта (выборка)",
        marker=dict(size=1, color=np.clip(interactive_points[:, 2], -2, 6), colorscale="Turbo",
                    cmin=-2, cmax=6, colorbar=dict(title="z, м"), opacity=0.8),
        hovertemplate="x=%{x:.2f} м<br>y=%{y:.2f} м<br>z=%{z:.2f} м<extra></extra>"))
    interactive.add_trace(go.Scatter3d(x=xyz[:, 0], y=xyz[:, 1], z=xyz[:, 2], mode="lines",
                                       name="Траектория", line=dict(color="black", width=5)))
    interactive.update_layout(
        title="RS-16: трёхмерная карта FAST-LIO — выборка точек<br><sup>camera_init; калибровка LiDAR–IMU не подтверждена</sup>",
        scene=dict(aspectmode="data", xaxis_title="x, м", yaxis_title="y, м", zaxis_title="z, м"),
        template="plotly_white", margin=dict(l=0, r=0, b=0, t=80), height=850)
    interactive.write_html(root / "map_interactive.html", include_plotlyjs=True, full_html=True)
print(json.dumps(metrics, indent=2))
