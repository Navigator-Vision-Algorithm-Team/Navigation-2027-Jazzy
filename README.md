# Navigation-2027-Jazzy

MIX-NUC 上的哨兵导航，使用 Ubuntu 24.04、ROS 2 Jazzy 和 MID-360S。雷达随大 yaw 转动，Point-LIO 提供里程计，small_gicp 用先验点云定位，Nav2 在二维代价地图上规划。`pb_info_relay_bridge` 从同机的 `info_relay` 读取姿态，并把底盘速度交给它发送。

## 当前实车配置

参数依据 **2026-11-14** 的实车运行记录。默认实车 YAML 选择底盘系输出。ROS 的 X 向前、Y 向左，电控的 Y 向右，通信封包时对 `vy` 取反一次。退让目标为 **0.50 m**，请求速度 **1.00 m/s**，单次限时 **3 s**。成功退让后稳定 **3 s** 再规划。决策节点有独立的目标超时和取消策略。

- 保存地图导航使用 `room_202611013`，车上已有同名 YAML、PGM 和 PCD；部署到新机器时从场地图资产补齐这三个文件。
- 11 月 14 日测得点云约 20 Hz、IMU 约 200 Hz、里程计约 20 Hz。日志记录过 RViz 目标成功，也出现过重复启动导致的同名节点和 TF 超时。持续定位、整车受阻恢复和故障停车仍待验收。

## 在车上发一个 RViz 目标

先看[实车运行说明](docs/实车运行说明.md)，按顺序启动 `info_relay`、导航和 RViz。换机器时先按[桥接包说明](ros_ws/src/pb2025_sentry_nav/pb_info_relay_bridge/README.md)编译可选的 IPC 节点。

| 启动参数 | 什么时候开 |
|---|---|
| `use_info_relay_bridge:=True` | 让模型和速度变换都读大 yaw 的反馈。只检查 TF 时开这一项就够了。 |
| `enable_info_relay_motion:=True` | 配合上一项，把底盘系 `cmd_vel` 发到 `rm_vision/cmd_nav`。此时手柄速度节点关闭。 |

两个参数默认都关。桥接模式下由 RViz 手动发 Goal。若已经看到路径但车没动，先检查 `info_relay/motion_ready` 和 `cmd_vel` 的订阅者。速度平滑参数在 [nav2_params.yaml](ros_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml) 中，桥接按原值转发。

## 应该先看什么

| 要做的事情 | 先看 |
|---|---|
| 接手当前进度，确认下一步任务 | [TODO.md](TODO.md) |
| 建图、设置地图名、保存地图并验证导航 | [建图和导航验证（Jazzy）](docs/建图和导航验证_Jazzy.txt) |
| 自瞄/通信同学实现收发接口 | [导航与自瞄通信接口说明](导航与自瞄通信接口说明.md) |
| 快速核对已有话题、目标点 Action 和决策输入 | [通信规范](通信规范.md) |
| 查看原有依赖、地图目录和可选功能 | [部署说明](docs/DEPLOYMENT.md) |

构建和依赖见[部署说明](docs/DEPLOYMENT.md)。节点参数逐项列在[实车参数索引](docs/实车参数索引.md)。

## 目录说明

- `ros_ws/`: ROS2 工作区，导航、建图、仿真和相关依赖包都在这里。
- `nav.py`, `serial_node.py`, `yaw.py`: 原有顶层辅助脚本，保留作参考；旧串口格式和数组消息不能直接当作本次新通信接口使用。
- `nav_run.sh`, `to_home.sh`, `to_center.sh`: 原有启动或目标点脚本，使用前核对其中的路径、环境和地图名。
- `ros_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/`: 主要导航启动文件、参数、地图和点云文件所在位置。
- `ros_ws/src/pb2025_sentry_nav/pb_nav_goal_decision/`: 可选自动目标决策，默认不开启。
- `Livox-SDK2_mid360s_v1_3_1/`: MID360S SDK 源码，用于依赖重建。
- `small_gicp/`: 重定位依赖源码。

## 建图与定位

- 建图用 `slam:=True`。正常退出会写入 `point_lio/PCD/scans.pcd`，先检查旧文件。命名、保存和加载步骤见[建图和导航验证](docs/建图和导航验证_Jazzy.txt)。
- 加载已有地图用 `slam:=False`。同一场地的 YAML、PGM、PCD 要配套，PCD 单独管理。
- 固定出生位姿校验默认关闭。完成场地标定后，按[部署说明](docs/DEPLOYMENT.md)先核对定位结果，再决定是否让首个自动目标等待校验。
- [旧自启动脚本](deploy/mix-nuc/start_rm.sh)仍用 `sentry_multithread`。切换到新通信流程前，先确认没有另一套导航或串口进程在运行。
