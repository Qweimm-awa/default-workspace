# ROS 2 Humble / Gazebo Fortress 空地协同仿真

## 安装和启动

使用 Ubuntu 22.04 或 WSL 2 Ubuntu 22.04，并先按 [ROS 2 Humble 安装文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 安装 ROS 2。WSL 下用 WSLg 显示 Gazebo 界面，也可加 `gui:=false` 无界面运行。

在 Ubuntu 终端运行下面的命令。已克隆仓库的读者可直接进入仓库下的 `air-ground-sim` 目录编译。

```bash
sudo apt update
sudo apt install --no-install-recommends ignition-fortress ros-humble-ros-gz-bridge \
  python3-colcon-common-extensions python3-pil python3-yaml

git clone https://github.com/Qweimm-awa/default-workspace.git
cd default-workspace/air-ground-sim
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch air_ground_sim demo.launch.py
```

蓝白色小车有四个驱动轮，左右两侧靠转速差转向。黄色无人机在约 1.55 m 高度横向巡航，每 0.5 s 通过模拟 LoRa 刷新目标点和行驶速度。小车默认以最高 0.35 m/s 行驶，绕过挡墙，到绿色标记处停车，并回传状态、测距和姿态角。

## 仓库绕障

在同一个 Ubuntu 终端加载上面的 ROS 2 和工作区环境后运行。

```bash
# 仓库场景默认选用 Autoware Hybrid A*，打开 Gazebo 界面
ros2 launch air_ground_sim demo.launch.py scene:=warehouse

# 仓库场景无界面运行，车速上限设为 0.50 m/s
ros2 launch air_ground_sim demo.launch.py scene:=warehouse gui:=false rover_speed_mps:=0.50

# 在原来的小场景中试用同一个规划器
ros2 launch air_ground_sim demo.launch.py scene:=compact planner:=autoware
```

仓库使用 `src/air_ground_sim/maps/warehouse` 中的原始 `map.yaml`、`map.pgm` 和配套 `warehouse.world`。占据图为 350 × 200 格，每格 0.05 m，地图原点为 (-1.50, -5.00) m。启动时将原仓库的静态模型载入 Gazebo Fortress 场景，并加载占据图供规划器使用。

示例任务从 (0.90, 0.00) m 出发，前往 (10.00, -2.30) m。起点离开了原出生位置附近的后墙占据区，终点设在中央货架另一侧的通道。默认车速上限 0.35 m/s 的有界面实跑行驶约 9.39 m，停在距目标约 0.10 m 处。小车通过 LoRa 回传 `arrived` 和 IMU 姿态角。

`air_ground_autoware` 把本地 Autoware.AI 1.12.0 (ROS 1) 的 C++ `astar_search` 移植到 ROS 2 Humble。Hybrid A* 在每个搜索状态中考虑位置、车头方向和矩形车体，本示例只生成前进路径。它读取 `/ground/map`，通过 `/ground/autoware/get_plan` 提供路径，由现有小车控制节点跟踪。仓库使用静态栅格图，运行时新增障碍由前向 ToF 触发近障停车。

## warehouse_2 仓库

```bash
ros2 launch air_ground_sim demo.launch.py scene:=warehouse_2
```

仿真副本在 `src/air_ground_sim/maps/warehouse_2`。原始 P2 文本地图有 3000 × 3000 格，每格 0.01 m。副本按 Gazebo 保存状态的坐标校正 90°，按 5 × 5 像素块保守合并到 0.05 m 分辨率，并将占据区向外扩 0.15 m。Gazebo 使用 `.world` 中保存的模型位姿，并从本地加载仓库网格和纹理。传送箱保留原来的两处碰撞体，外观使用两个简化方盒。

示例小车从 (-4.0, -1.0) m 出发，绕过中央货架后前往 (3.6, -1.0) m。该场景使用 Autoware Hybrid A* 和前向 ToF 停车逻辑。

仓库网格和纹理取自 [AWS RoboMaker Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world/tree/ros2) 的 `ros2` 分支。资产许可证位于 `src/air_ground_sim/maps/warehouse_2/assets/LICENSE`。

## 更换终点和车速

在 [simulation_assets.py](src/air_ground_sim/air_ground_sim/simulation_assets.py) 中修改 `WAREHOUSE_GOAL` 或 `WAREHOUSE_2_GOAL`。坐标格式为 `(X, Y)`，单位是米，当前每个坐标的接受范围为 -10 到 10。选取通道中的空闲位置并为车身留出转弯空间。重启仿真后，导航目标和绿色标记会一起移动。使用 `--symlink-install` 编译时，编辑该 Python 文件无需重编译。

```bash
ros2 launch air_ground_sim demo.launch.py scene:=warehouse_2 rover_speed_mps:=0.50
```

## 实测轨迹

| 场景 | 规划器 | 行驶距离 | 停车距目标 |
| --- | --- | --- | --- |
| 小场景 | Autoware Hybrid A* | 4.78 m | 0.10 m |
| `warehouse` | Autoware Hybrid A* | 9.39 m | 0.10 m |
| `warehouse_2` | Autoware Hybrid A* | 8.05 m | 0.10 m |

![warehouse_2 规划路径和实际轨迹](docs/images/warehouse_2_autoware_route.png)

[仓库地图轨迹](docs/images/warehouse_autoware_route.png) · [warehouse_2 场景截图](docs/images/warehouse_2_gazebo.png) · [原仓库场景截图](docs/images/warehouse_gazebo.png) · [四轮车截图](docs/images/gazebo_four_wheel_rover.png)

## 小场景绕障逻辑

- 地图直接读取 Gazebo 场景 `src/air_ground_sim/worlds/coordination.sdf` 中 `obstacle_` 开头的轴对齐障碍，以及 `goal_marker` 的位置。移动障碍或目标标记后重启，地图和默认目标随场景更新。
- A* 在 0.15 m 分辨率的网格上规划。障碍向外留出 0.69 m 的车体和测距余量，路线简化后由车辆逐段跟踪。定位读取 Gazebo 仿真位姿。
- 前向 ToF 独立执行近障停车，默认阈值为 0.35 m。新增或移动障碍时，当前版本具有前向急停功能，绕行路线依赖启动时加载的地图。ToF 停更 0.5 s 或 LoRa 指令超时 1.8 s 时，速度指令置零。
- ToF 参考附件中的 VL53L0X，用窄视场 GPU 扫描模拟单点距离，量程 0.03–2.00 m，频率 20 Hz。IMU 设置为 50 Hz，发布四元数、角速度和线加速度，Python 节点另发姿态角。
- LoRa 使用双向共享软件链路，模拟比特率、延时和丢包。无人机使用简化定高速度控制。

## 启动选项

```bash
# 无界面绕障
ros2 launch air_ground_sim demo.launch.py gui:=false

# 直行，测试 ToF 在挡墙前停车
ros2 launch air_ground_sim demo.launch.py scenario:=stop

# 提高速度并设置数传参数
ros2 launch air_ground_sim demo.launch.py rover_speed_mps:=0.45 \
  lora_delay_ms:=150.0 lora_bitrate_bps:=4800 lora_packet_loss:=0.10

# 等待指令再开始
ros2 launch air_ground_sim demo.launch.py auto_start:=false
# 在另一个加载了 ROS 与工作区环境的终端发出开始指令
ros2 topic pub --once /air/mission/enable std_msgs/msg/Bool '{data: true}'
```

启动参数可用 `ros2 launch air_ground_sim demo.launch.py --show-args` 查看。车速上限 0.6 m/s。可用 `stop_distance_m:=0.40` 调整停车阈值。

## ROS 2 话题

| 话题 | 内容 |
| --- | --- |
| `/ground/map` | 规划栅格地图 |
| `/ground/plan` | 规划路径，`nav_msgs/msg/Path` |
| `/ground/pose` | Gazebo 仿真坐标系下的小车位姿 |
| `/ground/odom` | 小车轮式里程计 |
| `/ground/tof/range` | ToF 距离，米 |
| `/ground/imu/data`、`/ground/imu/rpy_deg` | IMU 原始数据和三个姿态角，姿态角单位为度 |
| `/air/lora/tx` → `/ground/lora/rx` | 目标点和速度指令 |
| `/ground/lora/tx` → `/air/lora/rx` | 运动状态、距离和姿态回传 |
| `/lora/stats` | 链路接收、送达、丢包、拒绝计数 |

```bash
ros2 topic echo /ground/plan --qos-durability transient_local --once
ros2 topic echo /ground/tof/range
ros2 topic echo /air/lora/rx
```

## 复测与重建

在一个已加载环境的 Ubuntu 终端先运行 `ros2 run air_ground_sim check_demo`，再在另一个终端启动仿真。该脚本覆盖小场景的默认网格规划和直行停车。默认自测检查路径、到达位置、IMU、LoRa 双向传输和绕障间距。直行停车模式为自测加 `--scenario stop`。全丢包模式为自测加 `--expect-link-loss`，并为仿真添加 `lora_packet_loss:=1.0`。

本机默认绕障实测行驶约 4.68 m，停稳时距目标中心约 0.10 m。直行停车测试中，到墙约 0.32 m 时停稳。WSLg 下使用 Mesa 软件渲染。
