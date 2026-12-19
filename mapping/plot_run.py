#!/usr/bin/env python3
"""Draw an XY overview from a saved Moonwake mapping run."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np


def read_map(path):
    header = {}
    with path.open("rb") as cloud:
        for line in cloud:
            line = line.strip()
            if not line or line.startswith(b"#"):
                continue
            key, value = line.split(maxsplit=1)
            header[key] = value
            if key == b"DATA":
                break
        if (
            header.get(b"DATA") != b"binary"
            or header.get(b"FIELDS") != b"x y z"
            or header.get(b"SIZE") != b"4 4 4"
            or header.get(b"TYPE") != b"F F F"
            or header.get(b"COUNT") != b"1 1 1"
        ):
            raise ValueError("需要保存器导出的二进制 XYZ PCD")
        points = np.frombuffer(cloud.read(), dtype="<f4").reshape(-1, 3)

    if not len(points) or len(points) != int(header.get(b"POINTS", b"0")):
        raise ValueError("PCD 点数与头部记录不符，或地图为空")
    return points


def save_overhead(run):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    points = read_map(run / "local_map.pcd")
    track = np.loadtxt(run / "base_trajectory.tum", usecols=(1, 2), ndmin=2)
    if not len(track) or not np.isfinite(track).all() or not np.isfinite(points).all():
        raise ValueError("地图或轨迹缺少有效坐标")

    figure = Figure(figsize=(9, 6), constrained_layout=True)
    FigureCanvasAgg(figure)
    axes = figure.subplots()
    axes.scatter(points[:, 0], points[:, 1], s=1, color="slategray", alpha=0.25)
    axes.plot(track[:, 0], track[:, 1], color="teal", linewidth=2.5)
    axes.scatter(*track[0], color="forestgreen", s=55, zorder=3, label="Start")
    axes.scatter(*track[-1], color="royalblue", s=48, marker="s", zorder=4, label="End")
    axes.set(xlabel="X (m)", ylabel="Y (m)", title="Local map and base trajectory | odom_lidar")
    axes.set_aspect("equal")
    axes.grid(alpha=0.2)
    axes.legend()

    output = run / "overhead.png"
    with TemporaryDirectory(dir=run) as staging:
        image = Path(staging) / output.name
        figure.savefig(image, dpi=180)
        image.replace(output)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="包含 local_map.pcd 和 base_trajectory.tum 的目录")
    args = parser.parse_args()
    try:
        print(f"已生成 {save_overhead(args.run)}")
    except ImportError:
        parser.exit(1, "绘图需要 Matplotlib，请安装 python3-matplotlib。\n")
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"绘图失败：{error}\n")


if __name__ == "__main__":
    main()
