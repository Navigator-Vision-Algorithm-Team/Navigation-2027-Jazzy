# Navigation-2027-Jazzy

2027 导航代码，当前部署环境为 Ubuntu 24.04 + ROS2 Jazzy。

当前整理版保留远端目标决策与 Gazebo 功能，并合入本地 MID360S、重定位、速度变换和控制器更新。首次使用需要重新编译；编译、地图准备和可选功能说明见 [部署说明](docs/DEPLOYMENT.md)。

这套导航在整车使用时需要配合自瞄端的通信程序。自瞄与导航在同一台电脑的 ROS2 Jazzy 环境中运行，已确认速度订阅和 JointState 发布端点，并完成模拟关节反馈到模型 TF 的检查。真实关节反馈的物理含义、完整坐标链及故障停车仍需继续验收。

## 当前进度

当前新机是 Ubuntu 24.04 + ROS2 Jazzy，正式目录为 `/home/ubuntu/Navigation-2027`。以下状态更新于 2026-11-09，参数按最后确认的实车配置同步。

- 已完成 Jazzy 兼容修改，相关 17 个包编译通过；Nav2 主要节点完成过配置检查。
- MID-360S 已接通，点云约 20 Hz、IMU 约 200 Hz；Point-LIO 里程计和配准点云约 20 Hz，已完成桌面短距离移动测试。
- 已保存 `room_20261022.pcd`（64240 点），small_gicp 能加载地图并完成初始化，但存在间歇未收敛，稳定性检查暂缓。
- 雷达已固定在随云台 yaw 转动的安装位置，已同步安装外参、静止 IMU 重力配平值及 SLAM 生命周期修复；额外自旋默认关闭。
- 实车通信已接入，现场反馈建图模式 Goal 已可执行；保存地图后的持续定位、完整方向与停止测试、通信故障处理尚未形成完整验收记录。
- PCD 和二维地图需要来自同一次建图并核对坐标叠合，不能把建图模式 Goal 可用当作保存地图定位已通过。

完整待办和验收条件见 [TODO](TODO.md)。

## 应该先看什么

| 要做的事情 | 先看 |
|---|---|
| 接手当前进度，确认下一步任务 | [TODO.md](TODO.md) |
| 建图、设置地图名、保存地图并验证导航 | [建图和导航验证（Jazzy）](docs/建图和导航验证_Jazzy.txt) |
| 自瞄/通信同学实现收发接口 | [导航与自瞄通信接口说明](导航与自瞄通信接口说明.md) |
| 快速核对已有话题、目标点 Action 和决策输入 | [通信规范](通信规范.md) |
| 查看原有依赖、地图目录和可选功能 | [部署说明](docs/DEPLOYMENT.md) |

`docs/DEPLOYMENT.md` 保留的是原 Humble 环境的源码部署说明，依赖和目录说明可参考；当前新机使用 Jazzy，环境加载按本 README 执行。本仓库已收录新机编译通过的 Jazzy 适配和当前交接文档；此前的 `Navigation-2027` 仓库和整理压缩包仍保留原版本，后续进度以本仓库为准。

## 目录说明

- `ros_ws/`: ROS2 工作区，导航、建图、仿真和相关依赖包都在这里。
- `nav.py`, `serial_node.py`, `yaw.py`: 原有顶层辅助脚本，保留作参考；旧串口格式和数组消息不能直接当作本次新通信接口使用。
- `nav_run.sh`, `to_home.sh`, `to_center.sh`: 原有启动或目标点脚本，使用前核对其中的路径、环境和地图名。
- `ros_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/`: 主要导航启动文件、参数、地图和点云文件所在位置。
- `ros_ws/src/pb2025_sentry_nav/pb_nav_goal_decision/`: 可选自动目标决策，默认不开启。
- `Livox-SDK2_mid360s_v1_3_1/`: MID360S SDK 源码，用于依赖重建。
- `small_gicp/`: 重定位依赖源码。

## 使用前准备

进入 ROS 工作区：

干净源码不包含 `build/`、`install/`、`log/`。当前新机已经编译过，直接加载环境；换机器或更新源码后再按依赖和适配情况编译。

```bash
cd ros_ws
```

加载 ROS2 工作区环境：

```bash
source install/setup.bash
```

当前新机使用 ROS2 Jazzy，终端需要按顺序加载系统 ROS 和导航工作区：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## 启动串口

整车导航启动前，需要先运行自瞄侧通信程序，提供导航速度接收和云台关节反馈。当前实车使用外部自瞄工程的 `build/tests/sentry_multithread_debug`，启动命令见 [操作流程](docs/建图和导航验证_Jazzy.txt)，该程序源码不在本仓库中。收发约定和剩余验收要求见 [导航与自瞄通信接口说明](导航与自瞄通信接口说明.md)。共用的硬件串口由通信程序统一读写。

仓库保留独立的 `standard_robot_pp_ros2-main/` 组件，它不在 `ros_ws/src` 中，需按其自身 README 和实际部署流程准备；是否采用它由新通信实现决定，不默认要求再启动一份。

以下是旧部署额外提供 `rm_serial_driver` 包时的参考命令。该包未随本源码提供，不能在仅编译本仓库后假定它存在，也不要与占用同一串口的新通信程序同时启动：

```bash
cd ros_ws
source install/setup.bash
ros2 launch rm_serial_driver serial_driver.launch.py
```

通信节点正常、机器人模型与 TF 分工确认后，再启动整车建图或导航模式。下面保留原有启动方式；如果自瞄侧已经发布统一机器人模型，应先确认是否将 `use_robot_state_pub` 设为 `False`，避免重复发布同一套 TF。

## 建图模式

建图时开启 `slam:=True`。整车建图前先固定雷达并核对安装外参；启动完整入口前，停止单独运行的同一雷达和 Point-LIO 实例。

```bash
cd ros_ws
source install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=True \
  use_robot_state_pub:=True
```

## 导航模式

导航时关闭 SLAM，并指定地图名。以下 `final2` 仍是原有示例，只有对应场地的地图和定位都准备好后才能使用：

```bash
cd ros_ws
source install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  world:=final2 \
  slam:=False \
  use_robot_state_pub:=True
```

其中 `world:=final2` 里的 `final2` 是地图名字，可以根据实际使用的地图修改。比如地图文件名换成 `dona` 时，就把参数改成：

```bash
world:=dona
```

当前新建的 `room_20261022.pcd` 位于 `ros_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality/`。它只是已验证保存和读取的三维测试地图，尚无配套的 `room_20261022.yaml` / `.pgm`；不能仅把 `world` 改成 `room_20261022` 就认定完整导航已准备好。

## 注意事项

- 自动目标决策保留 `use_goal_decision` 开关，默认 `False`。启用方式、坐标和接口前提见 [部署说明](docs/DEPLOYMENT.md)。
- 启动顺序为：先启动自瞄侧统一通信程序，再启动建图或导航；不要为同一串口额外启动独立通信节点。
- 最终速度接口为 `/red_standard_robot1/cmd_vel`，类型为 `geometry_msgs/msg/Twist`。按 `gimbal_yaw` 方向处理，额外自旋默认设为 0；ROS 中正 Y 向左，外部通信封包通过一次 Y 取反适配电控的正 vy 向右。限幅、旋转方向和超时停车仍需实测。
- 实际云台反馈要求 `sensor_msgs/msg/JointState`，名称、弧度单位、零位和时间戳需要与模型一致。详细约定见通信文档。
- `build/`, `install/`, `log/` 不建议提交到 GitHub，换机器后应重新编译生成。
- 点云数据与源码分开管理，本仓库及源码压缩包不包含 PCD。旧 `Navigation-2027` 仓库已跟踪的 `dona.pcd` 仍保留在旧仓库，不因新仓库省略地图而删除。
