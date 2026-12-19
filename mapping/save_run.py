#!/usr/bin/env python3
"""Save a KISS-ICP local map snapshot and the matching base_link trajectory."""

import argparse
import sys
from collections import deque
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from plot_run import save_overhead


MAP_FRAME = "odom_lidar"
LIDAR_FRAME = "vlp16_points"


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def xyz(message):
    return [message.x, message.y, message.z]


def xyzw(message):
    return [message.x, message.y, message.z, message.w]


class RunRecorder(Node):
    def __init__(self):
        super().__init__("moonwake_mapping_recorder")
        self.recent_maps = deque(maxlen=5)
        self.poses = {}
        self.lidar_from_base = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            Odometry, "/kiss/odometry", self.on_odometry, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2, "/kiss/local_map", self.on_map, qos_profile_sensor_data
        )

    def on_odometry(self, message):
        if message.header.frame_id != MAP_FRAME or message.child_frame_id != LIDAR_FRAME:
            return
        self.poses[stamp_ns(message.header)] = message.pose.pose
        if self.lidar_from_base is None:
            try:
                self.lidar_from_base = self.tf_buffer.lookup_transform(
                    LIDAR_FRAME, "base_link", Time()
                ).transform
            except TransformException:
                pass

    def on_map(self, message):
        if message.header.frame_id == MAP_FRAME and message.width * message.height:
            self.recent_maps.append(message)

    def save(self, output):
        if not self.recent_maps or self.lidar_from_base is None:
            raise ValueError("缺少 /kiss/local_map 或雷达与 base_link 的静态 TF")
        map_cloud = max(
            (cloud for cloud in self.recent_maps if stamp_ns(cloud.header) in self.poses),
            key=lambda cloud: stamp_ns(cloud.header),
            default=None,
        )
        if map_cloud is None:
            raise ValueError("缺少带相同时间戳的地图和位姿，请检查两个输出话题")
        map_stamp = stamp_ns(map_cloud.header)
        stamps = sorted(stamp for stamp in self.poses if stamp <= map_stamp)
        if len(stamps) < 2:
            raise ValueError("至少需要两个位姿才能保存轨迹")

        points = point_cloud2.read_points(
            map_cloud, field_names=("x", "y", "z"), skip_nans=True
        )
        points = np.column_stack([points[axis] for axis in ("x", "y", "z")])
        points = points[np.isfinite(points).all(axis=1)].astype("<f4")
        if not len(points):
            raise ValueError("地图没有有效点")

        offset = xyz(self.lidar_from_base.translation)
        mounting = Rotation.from_quat(xyzw(self.lidar_from_base.rotation))
        trajectory = []
        for stamp in stamps:
            pose = self.poses[stamp]
            rotation = Rotation.from_quat(xyzw(pose.orientation))
            position = np.asarray(xyz(pose.position)) + rotation.apply(offset)
            quaternion = (rotation * mounting).as_quat()
            if not np.isfinite(position).all():
                raise ValueError("轨迹包含无效坐标")
            sec, nanosec = divmod(stamp, 1_000_000_000)
            values = " ".join(f"{value:.9f}" for value in (*position, *quaternion))
            trajectory.append(f"{sec}.{nanosec:09d} {values}\n")

        output.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=output.parent) as staging:
            result = Path(staging) / "result"
            result.mkdir()
            with (result / "local_map.pcd").open("wb") as cloud_file:
                cloud_file.write((
                    "# Frame: odom_lidar\nVERSION 0.7\nFIELDS x y z\n"
                    "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                    f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                    f"POINTS {len(points)}\nDATA binary\n"
                ).encode("ascii"))
                cloud_file.write(points.tobytes())
            (result / "base_trajectory.tum").write_text(
                "# odom_lidar -> base_link: time_s x y z qx qy qz qw\n"
                + "".join(trajectory)
            )
            output.mkdir()
            result.rename(output)
        print(f"已保存 {len(points)} 个地图点、{len(trajectory)} 个底盘位姿至 {output}")
        try:
            print(f"已生成 {save_overhead(output)}")
        except ImportError:
            print("地图和轨迹已保存。安装 python3-matplotlib 后可用 mapping/plot_run.py 补图。", file=sys.stderr)
        except (OSError, RuntimeError, ValueError) as error:
            print(f"地图和轨迹已保存。生成俯视图失败：{error}", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="新的输出目录")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("输出目录已存在，请换一个目录名")
    rclpy.init(args=[])
    recorder = RunRecorder()
    print("开始收集 KISS-ICP 地图和轨迹。路线完成并停车后，按 Ctrl+C 保存。", flush=True)
    try:
        rclpy.spin(recorder)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        recorder.destroy_node()
        rclpy.try_shutdown()
    try:
        recorder.save(args.output)
    except (OSError, ValueError) as error:
        parser.exit(1, f"保存失败：{error}\n")


if __name__ == "__main__":
    main()
