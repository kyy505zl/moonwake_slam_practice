# 任务 3 · 用 KISS-ICP 建图

在训练域 43 中，`/points_raw` 进入 KISS-ICP。每收到一帧，KISS-ICP 先把它和已有的局部点云对齐，得到 LiDAR 位姿，再把新点加入局部地图。`/clock` 提供仿真时间，`/tf_static` 提供雷达到底盘的外参。当前配置使用 LiDAR 单独估计运动。

KISS-ICP 输出 `/kiss/local_map` 和 `/kiss/odometry`，两者使用 `odom_lidar` 坐标系，该坐标系的原点是开始估计时的雷达位置。保存器把每个雷达位姿和静态外参相乘，得到同一坐标系下的 `base_link` 位姿。代码里查的是 **雷达坐标系下的底盘位姿**，所以做完这次乘法就得到了 **地图坐标系下的底盘位姿**。底盘起点相对雷达原点有安装偏移。

## 构建

在已经按仓库 README 配置好的 Ubuntu 22.04 / Humble 机器上，从本仓库根目录执行。将 KISS-ICP 放在旁边，便于两边各自更新。

```bash
sudo apt install libeigen3-dev libtbb-dev robin-map-dev ros-humble-sophus \
  ros-humble-sensor-msgs-py python3-scipy python3-matplotlib
git clone --branch v1.3.0 --depth 1 https://github.com/prbonn/kiss-icp.git ../kiss-icp
source /opt/ros/humble/setup.bash
colcon build --base-paths simulator ../kiss-icp/ros \
  --packages-select moonwake_sim kiss_icp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

启动前，每个终端都从本仓库根目录加载环境。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=43
```

## 启动和保存

1. 终端 A 启动走廊 A。每次复验都重新启动仿真和 KISS-ICP，从同一初始位置、空地图开始。

   ```bash
   ros2 launch moonwake_sim sim.launch.xml gui:=false
   ```

2. 终端 B 先启动保存器，确保它能收到起始位姿。为每次运行选择一个新目录。

   ```bash
   python3 mapping/save_run.py runs/corridor-kiss
   ```

3. 终端 C 启动 KISS-ICP。

   ```bash
   ros2 run kiss_icp kiss_icp_node --ros-args \
     --params-file mapping/corridor_kiss.yaml -r pointcloud_topic:=/points_raw
   ```

4. 终端 D 执行固定路线。它等到收到里程计并发现速度指令订阅端，再按仿真时间依次停车、直行、原地左转、再次直行并停车。用 GUI 时也可以自己开车，此时由键盘或路线脚本中的一个控制底盘。

   ```bash
   python3 mapping/drive_corridor.py
   ```

5. 路线结束后，在终端 B 按 Ctrl+C 保存，再关闭 C 和 A。输出目录中有 `local_map.pcd`（二进制 XYZ 点云）、`base_trajectory.tum`（仿真秒、XYZ、四元数 XYZW）和 `overhead.png`（点云与底盘轨迹的 XY 俯视图）。保存时选择有对应位姿的最近地图帧，轨迹也截止到该帧。RViz 可设置 Fixed Frame 为 `odom_lidar`，添加 `/kiss/local_map`。

   ```bash
   xdg-open runs/corridor-kiss/overhead.png
   ```

   已有 PCD 和 TUM 的目录可以直接补图，回放录包的结果也用同一条命令。绘图需要 `python3-matplotlib`。地图和轨迹会先落盘，绘图失败时可以用这条命令重试。

   ```bash
   python3 mapping/plot_run.py runs/corridor-kiss
   ```

## 参数

- `data.deskew: false` 适配 MVSim 的瞬时扫描。逐点去畸变用于一帧中的各个点在不同时刻采样的情况。
- `data.max_range: 15.0` 和 `mapping.voxel_size: 0.15` 是走廊 A 的起始配置，分别控制使用的点距雷达的最远距离，以及局部地图的体素边长。MVSim 的雷达配置量程仍为 30 m。
- `invert_odom_tf: true` 让 KISS-ICP 发布 `vlp16_points → odom_lidar`，与仿真已有的 `base_link → vlp16_points` 连成一棵 TF 树。
- 保存的是 KISS-ICP 的局部地图快照。它会随运动裁剪远处的点，位姿也可能随行程积累漂移。较长路线需要另行累积点云，闭环校正需要另外的模块。

## 走廊 A 实测

在 Ubuntu 22.04 / ROS 2 Humble 容器中，以 MVSim 2.2.0 无窗口模式运行。构建了 `moonwake_sim` 和 `kiss_icp` v1.3.0，原仓库的碰撞与键盘测试也通过。

- 固定路线完成后导出并重新读取了 **47,050 个地图点**和 **90 个底盘位姿**。轨迹覆盖 44.57 个仿真秒，保存频率约 2 Hz。
- 以各自起点为参考，KISS-ICP 估计停车时水平位移约为 `(2.743, 1.778) m`，左转约 `87.3°`。评测侧在域 42 单独读取停车真值，水平位移约为 `(2.765, 1.795) m`。本轮终点水平偏差约 2.8 cm，估计高度变化约 7.6 cm。
- 初试使用 0.10 m 体素和默认 500 次迭代上限。当前参数使用 0.15 m 和 60 次上限，减少了保存的地图点数，本轮停车位置更接近真值。两次都完成了直行和转弯，保存位姿频率接近。终点对比仅用于这条路线的复验。
