# Moonwake SLAM 仿真环境

在 MVSim 中运行公开走廊 A，用差速底盘、16 线 LiDAR 和 IMU 提供 ROS 2 仿真数据。队员在自己的工程中接入这些话题，实现建图、定位和导航。

## 目录

```text
simulator/
  src/       C++ ROS 2 传感器和速度指令桥接源码
  launch/    仿真启动入口
  worlds/    场景地图及可碰撞几何
  models/    底盘和传感器配置
  tools/     C++ 传感器验收工具
docs/        宿主机复验记录
```

`simulator/` 是本仓库的 ROS 2 包 `moonwake_sim`。仿真引擎、物理和图形窗口来自系统安装的 MVSim。桥接和验收工具使用 C++17、`rclcpp` 和 `ament_cmake`。

## 克隆、构建和启动

在 Ubuntu 22.04 上使用已配置的 ROS 2 Humble 软件源。MVSim 目标版本为 2.2.0。首次使用时在桌面终端克隆并构建。

```bash
sudo apt install git build-essential pkg-config python3-colcon-common-extensions \
  libtinyxml2-dev nlohmann-json3-dev ros-humble-ros-base ros-humble-launch-xml ros-humble-mvsim
git clone https://github.com/kyy505zl/moonwake_slam_practice.git
cd moonwake_slam_practice
source /opt/ros/humble/setup.bash
colcon build --base-paths simulator --packages-select moonwake_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
```

`colcon` 选包时使用 `simulator/package.xml` 里的包名 `moonwake_sim`。构建测试时，CMake 会通过 `mvsim-simulator` 查找由 `ros-humble-mvsim` 安装的库。遇到 `ignoring unknown package` 时，先在仓库根目录运行 `colcon list --base-paths simulator` 核对可见包。

每次启动先加载环境。默认打开 MVSim 原生窗口，可以查看走廊、障碍物和机器人。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch moonwake_sim sim.launch.xml
```

SSH 或无显示环境在启动命令末尾加 `gui:=false`。该模式使用 Mesa 软件渲染，ROS 2 接口和场景与图形模式相同。

## 键盘操控

点击 MVSim 的 3D 视窗取得键盘焦点，然后使用以下按键。

| 按键 | 动作 |
| --- | --- |
| `W` | 提高前进速度。从静止开始时向前走 |
| `S` | 降低前进速度。从静止开始时向后走 |
| `A` | 增大向左的偏航速度 |
| `D` | 增大向右的偏航速度 |
| `Space` | 将线速度和角速度设为零 |

按键逐次调整速度设定，松开按键后会保持当前设定。想原地转向时，先按空格，再按 `A` 或 `D`。使用键盘时请停掉持续发布 `/cmd_vel` 的节点。无窗口模式可使用 `/cmd_vel` 控制底盘。[MVSim 键盘操控说明](https://mvsimulator.readthedocs.io/en/latest/teleoperation.html)

## 传感器安装

以 `base_link` 为父坐标系，x 向前、y 向左、z 向上。

| 传感器坐标系 | 平移 `(x, y, z)`（m） | 旋转 `(roll, pitch, yaw)`（deg） |
| --- | --- | --- |
| `vlp16_points` | `(0.04, 0.00, 0.205)` | `(0, 0, 0)` |
| `imu_link` | `(0.00, 0.00, 0.10)` | `(0, 0, 0)` |

LiDAR 的扫描原点在底盘原点前方 4 cm、上方 20.5 cm，外壳底部贴合底盘顶面。配置位于 `simulator/models/training_diff.vehicle.xml`，启动时按同一配置发布 `/tf_static`。

## 连接自己的 ROS 2 节点

在同一台机器的另一个终端加载 Humble，使用默认训练域 43。节点从自己的工程启动，并设置 `use_sim_time:=true`。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=43
ros2 topic list -t --no-daemon
```

| 方向 | 话题与类型 | 说明 |
| --- | --- | --- |
| 仿真 → 节点 | `/points_raw` · `sensor_msgs/msg/PointCloud2` | `vlp16_points`，16 线、10 Hz 配置 |
| 仿真 → 节点 | `/imu/data` · `sensor_msgs/msg/Imu` | `imu_link`，100 Hz 配置。输出角速度和线加速度 |
| 仿真 → 节点 | `/clock` · `rosgraph_msgs/msg/Clock` | 仿真时钟 |
| 仿真 → 节点 | `/tf_static` · `tf2_msgs/msg/TFMessage` | 两个传感器相对 `base_link` 的静态外参 |
| 节点 → 仿真 | `/cmd_vel` · `geometry_msgs/msg/Twist` | 连续发送 `linear.x`（m/s）和 `angular.z`（rad/s） |

C++ 节点可用 `rclcpp::SensorDataQoS()` 订阅点云和 IMU，用可靠、`transient_local()` QoS 订阅静态 TF。装有 RViz 时，可以在域 43 中启动 RViz，把 Fixed Frame 设为 `base_link`，添加 `/points_raw` 点云显示。真值和模拟器里程计留在默认仿真域 42。

## 开始练习

1. 启动走廊 A 后，用键盘让底盘前进、转弯和停车。在训练域中分别运行 `ros2 topic hz /points_raw` 和 `ros2 topic hz /imu/data`，确认数据持续到达。
2. 在自己的 C++ ROS 2 包里订阅点云和 IMU，检查消息时戳及传感器到 `base_link` 的静态 TF。用 `use_sim_time:=true` 启动练习节点。
3. 从空地图出发，选择一段含直行和转弯的路线。先实现轨迹估计和局部建图，保存点云地图及机器人轨迹，方便用同一路线重复检查。

任务 3 的配置、固定路线和地图保存方式见 [KISS-ICP 建图](docs/task3-kiss-icp.md)。

维护者可使用 [M0 复验记录](docs/m0.md) 检查软件渲染、点云、IMU 和录包。
