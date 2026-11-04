# Navigation-2027-Jazzy

2027 导航代码，支持 Ubuntu 24.04 + ROS 2 Jazzy 和 Ubuntu 26.04 + ROS 2 Lyrical。

当前整理版保留远端目标决策与 Gazebo 功能，并合入本地 MID360S、重定位、速度变换和控制器更新。首次使用需要重新编译；编译、地图准备和可选功能说明见 [部署说明](docs/DEPLOYMENT.md)。

这套导航在整车使用时需要配合自瞄端的通信程序。自瞄已在同一台电脑的 ROS2 Jazzy 环境中运行，新通信程序由自瞄/通信同学负责对接，目前还没有完全写好。雷达和 Point-LIO 已完成独立测试，整车接入还需要核对速度接口、实际云台关节反馈和 TF。

## 当前进度

当前新机是 Ubuntu 24.04 + ROS2 Jazzy，正式目录为 `/home/ubuntu/Navigation-2027`。

- `ros_ws` 的 29 个包已在 Ubuntu 24.04 + ROS 2 Jazzy 和 Ubuntu 26.04 + ROS 2 Lyrical 下分别通过全量 `colcon build`；Gazebo 仿真运行和整车集成尚未验证。
- MID-360S 已接通，点云约 20 Hz、IMU 约 200 Hz；Point-LIO 里程计和配准点云约 20 Hz，已完成桌面短距离移动测试。
- 已保存 `room_20261022.pcd`（64240 点），small_gicp 能加载地图并完成初始化，但存在间歇未收敛，稳定性检查暂缓。
- 尚未完成新通信接入、雷达最终安装、整车 TF、配套二维地图和完整 Nav2 实车闭环。当前还不能直接作为已验收的自动导航系统使用。

完整待办和验收条件见 [TODO](TODO.md)。

## 应该先看什么

| 要做的事情 | 先看 |
|---|---|
| 接手当前进度，确认下一步任务 | [TODO.md](TODO.md) |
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

整车导航启动前，需要先运行已对接好的通信程序，提供导航速度接收和实际云台关节反馈。新通信程序目前由自瞄/通信同学编写，收发要求见 [导航与自瞄通信接口说明](导航与自瞄通信接口说明.md)。如果共用同一个硬件串口，由通信程序统一读写。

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
- 启动顺序建议为：先启动自瞄程序，再启动串口节点，最后启动建图或导航。
- 最终速度接口为 `/red_standard_robot1/cmd_vel`，类型为 `geometry_msgs/msg/Twist`。当前按 `gimbal_yaw` 方向处理，平移时叠加 0.8 rad/s 自旋；首次底盘联调前需要确认坐标、限幅、自旋设置和超时处理。
- 实际云台反馈要求 `sensor_msgs/msg/JointState`，名称、弧度单位、零位和时间戳需要与模型一致。详细约定见通信文档。
- `build/`, `install/`, `log/` 不建议提交到 GitHub，换机器后应重新编译生成。
- 点云数据与源码分开管理，本仓库及源码压缩包不包含 PCD。旧 `Navigation-2027` 仓库已跟踪的 `dona.pcd` 仍保留在旧仓库，不因新仓库省略地图而删除。
