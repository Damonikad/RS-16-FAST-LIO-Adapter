"""Interactive Open3D viewer for a saved FAST-LIO PCD. Never modifies the map."""
import argparse
import math
import pathlib
import sys

import numpy as np
import open3d as o3d


def binary_pcd(path):
    """Memory-map ordinary binary PCD; other PCD encodings use Open3D below."""
    header = {}
    with path.open("rb") as f:
        while f.tell() <= 65536:
            line = f.readline()
            if not line:
                raise ValueError("В PCD отсутствует заголовок DATA")
            parts = line.decode("ascii").strip().split()
            if not parts or parts[0].startswith("#"):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == "DATA":
                offset = f.tell()
                break
        else:
            raise ValueError("Слишком большой заголовок PCD")
    if header["DATA"] != ["binary"]:
        return None
    names = header["FIELDS"]
    sizes, kinds = header["SIZE"], header["TYPE"]
    counts = header.get("COUNT", ["1"] * len(names))
    if not (len(names) == len(sizes) == len(kinds) == len(counts)) or len(set(names)) != len(names):
        raise ValueError("Некорректное описание полей PCD")
    formats = []
    for size, kind, count in zip(sizes, kinds, counts):
        base = np.dtype("<" + {"F": "f", "I": "i", "U": "u"}[kind] + size)
        if int(count) < 1:
            raise ValueError("COUNT должен быть положительным")
        formats.append(base if int(count) == 1 else (base, (int(count),)))
    dtype = np.dtype({"names": names, "formats": formats})
    for name in ("x", "y", "z"):
        if name not in names or dtype[name].subdtype is not None:
            raise ValueError("PCD должен содержать скалярные x, y, z")
    n = int(header["POINTS"][0])
    if n <= 0 or path.stat().st_size != offset + n*dtype.itemsize:
        raise ValueError("Размер бинарного PCD не совпадает с заголовком")
    return np.memmap(path, mode="r", offset=offset, dtype=dtype, shape=(n,))


def load_cloud(path, max_points, voxel, radius):
    data = binary_pcd(path)
    if data is not None:
        total = len(data)
        stride = max(1, math.ceil(total/max_points)) if max_points else 1
        xyz = np.column_stack([data[name][::stride] for name in ("x", "y", "z")]).astype(np.float64)
        del data
    else:
        original = o3d.io.read_point_cloud(str(path))
        total = len(original.points)
        if not total:
            raise ValueError("Open3D не смог прочитать точки PCD")
        stride = max(1, math.ceil(total/max_points)) if max_points else 1
        xyz = np.asarray(original.points)[::stride].copy()
    valid = np.isfinite(xyz).all(axis=1)
    if radius is not None:
        valid &= (np.abs(xyz[:, 0]) < radius) & (np.abs(xyz[:, 1]) < radius)
    xyz = xyz[valid]
    if not len(xyz):
        raise ValueError("В выбранной области нет точек")
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
    if voxel:
        cloud = cloud.voxel_down_sample(voxel)
    print(f"PCD: {total:,} точек; показано: {len(cloud.points):,}; шаг выборки: {stride}; voxel: {voxel:g} м", flush=True)
    return cloud


def z_colors(cloud):
    z = np.asarray(cloud.points)[:, 2]
    low, high = np.percentile(z, [2, 98])
    t = np.clip((z-low)/max(float(high-low), 1e-9), 0, 1)
    return np.column_stack([np.clip(1.5-np.abs(4*t-k), 0, 1) for k in (3, 2, 1)])


def load_trajectory(path, radius):
    rows = np.atleast_2d(np.loadtxt(path, delimiter=",", skiprows=1))
    if rows.shape[1] < 4:
        raise ValueError("Ожидается odometry.csv: stamp_ns,x,y,z,...")
    xyz = rows[:, 1:4]
    valid = np.isfinite(xyz).all(axis=1)
    if radius is not None:
        valid &= (np.abs(xyz[:, 0]) < radius) & (np.abs(xyz[:, 1]) < radius)
    # Keep original neighbours only: never join across a cropped or invalid segment.
    edges = np.flatnonzero(valid[:-1] & valid[1:])
    remap = np.full(len(xyz), -1, dtype=np.int64)
    remap[valid] = np.arange(int(valid.sum()))
    lines = o3d.geometry.LineSet()
    lines.points = o3d.utility.Vector3dVector(xyz[valid])
    lines.lines = o3d.utility.Vector2iVector(remap[np.column_stack([edges, edges+1])].astype(np.int32))
    lines.paint_uniform_color([1.0, 1.0, 1.0])
    return lines


def main():
    default_map = pathlib.Path(__file__).resolve().parent / "results/full/map.pcd"
    ap = argparse.ArgumentParser(description="Просмотр PCD с вращением, масштабированием и траекторией")
    ap.add_argument("map", nargs="?", type=pathlib.Path, default=default_map, help="PCD; по умолчанию results/full/map.pcd")
    ap.add_argument("--max-points", type=int, default=2000000, help="Лимит выборки до фильтрации; 0 = все точки")
    ap.add_argument("--voxel", type=float, default=0.0, help="Дополнительное voxel-прореживание, метры; 0 = выключено")
    ap.add_argument("--radius", type=float, help="Окно |x|,|y| < R вокруг начала координат; не радиус сферы")
    ap.add_argument("--point-size", type=float, default=2.0)
    ap.add_argument("--trajectory", type=pathlib.Path, help="CSV; по умолчанию odometry.csv рядом с картой")
    ap.add_argument("--no-trajectory", action="store_true")
    ap.add_argument("--check", action="store_true", help="Проверить загрузку без графического окна")
    a = ap.parse_args()
    if a.max_points < 0 or not math.isfinite(a.voxel) or a.voxel < 0:
        ap.error("--max-points и --voxel должны быть неотрицательными")
    if not math.isfinite(a.point_size) or not 1 <= a.point_size <= 20:
        ap.error("--point-size должен быть в диапазоне 1..20")
    if a.radius is not None and (not math.isfinite(a.radius) or a.radius <= 0):
        ap.error("--radius должен быть положительным")
    if not a.map.is_file():
        ap.error(f"Файл не найден: {a.map}")
    cloud = load_cloud(a.map, a.max_points, a.voxel, a.radius)
    colors = z_colors(cloud)
    cloud.colors = o3d.utility.Vector3dVector(colors)
    trajectory_path = a.trajectory or a.map.parent / "odometry.csv"
    trajectory = None
    if not a.no_trajectory and trajectory_path.is_file():
        trajectory = load_trajectory(trajectory_path, a.radius)
        print(f"Траектория: {len(trajectory.lines):,} отрезков")
    elif a.trajectory and not a.no_trajectory:
        ap.error(f"Траектория не найдена: {trajectory_path}")
    print("Цвет — координата z в camera_init, не гарантированная высота над землёй.")
    if a.check:
        print("Загрузка проверена; графическое окно не открывалось.")
        return

    help_text = ("Мышь: левая кнопка — вращение; колесо — масштаб; Ctrl+левая — перемещение.\n"
                 "+ / -: размер точек; C: цвет z / серый; T: траектория; R: общий вид; H: справка; Q/Esc: выход.\n"
                 "Плотность задаётся --max-points и --voxel при запуске. PCD не изменяется.")
    print(help_text)
    vis = o3d.visualization.VisualizerWithKeyCallback()
    if not vis.create_window(window_name=f"FAST-LIO map — {len(cloud.points):,} points", width=1400, height=900):
        raise RuntimeError("Не удалось создать окно Open3D. Запускайте скрипт в Windows с доступным рабочим столом.")
    try:
        vis.add_geometry(cloud)
        if trajectory is not None:
            vis.add_geometry(trajectory, reset_bounding_box=False)
        options = vis.get_render_option()
        options.background_color = np.array([0.06, 0.07, 0.09])
        options.point_size = a.point_size
        state = {"colored": True, "trajectory": trajectory is not None}

        def resize(delta):
            def callback(window):
                opt = window.get_render_option()
                opt.point_size = min(20, max(1, opt.point_size+delta))
                return True
            return callback

        def toggle_color(window):
            state["colored"] = not state["colored"]
            if state["colored"]:
                cloud.colors = o3d.utility.Vector3dVector(colors)
            else:
                cloud.paint_uniform_color([0.8, 0.8, 0.8])
            window.update_geometry(cloud)
            return True

        def toggle_trajectory(window):
            if trajectory is not None:
                if state["trajectory"]:
                    window.remove_geometry(trajectory, reset_bounding_box=False)
                else:
                    window.add_geometry(trajectory, reset_bounding_box=False)
                state["trajectory"] = not state["trajectory"]
            return True

        def reset(window):
            window.reset_view_point(True)
            return True

        def show_help(_):
            print(help_text)
            return False

        vis.register_key_callback(ord("="), resize(1))
        vis.register_key_callback(ord("+"), resize(1))
        vis.register_key_callback(ord("-"), resize(-1))
        vis.register_key_callback(ord("C"), toggle_color)
        vis.register_key_callback(ord("T"), toggle_trajectory)
        vis.register_key_callback(ord("R"), reset)
        vis.register_key_callback(ord("H"), show_help)
        vis.run()
    finally:
        vis.destroy_window()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, RuntimeError) as error:
        print(f"Ошибка: {error}", file=sys.stderr)
        raise SystemExit(1)
