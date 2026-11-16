# Navigation-2027-Jazzy

MIX-NUC 上的哨兵导航，使用 Ubuntu 24.04、ROS 2 Jazzy 和 MID-360S。雷达随云台转动，Point-LIO 提供里程计，small_gicp 用先验点云定位，Nav2 在二维代价地图上规划。导航通过同机自瞄通信程序向底盘发送速度。

## 当前实车配置

参数依据 **2026-11-14** 的实车运行记录。默认实车 YAML 选择底盘系输出。ROS 的 X 向前、Y 向左，电控的 Y 向右，通信封包时对 `vy` 取反一次。退让目标为 **0.50 m**，请求速度 **1.00 m/s**，单次限时 **3 s**。成功退让后稳定 **3 s** 再规划。决策节点有独立的目标超时和取消策略。

- 保存地图导航使用 `room_202611013`，车上已有同名 YAML、PGM 和 PCD；部署到新机器时从场地图资产补齐这三个文件。
- 11 月 14 日测得点云约 20 Hz、IMU 约 200 Hz、里程计约 20 Hz。日志记录过 RViz 目标成功，也出现过重复启动导致的同名节点和 TF 超时。持续定位、整车受阻恢复和故障停车仍待验收。

## 在已部署的车上使用

开机后先执行 `systemctl is-active rm.service`。车上的服务负责启动自瞄、串口和完整导航。服务运行时，在 Ubuntu **桌面终端** 用下面的命令只打开 RViz。操作前先确认桌面没有已有窗口。

```bash
source /opt/ros/jazzy/setup.bash
source /home/ubuntu/Navigation-2027/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch pb2025_nav_bringup rviz_launch.py namespace:=red_standard_robot1
```

检查导航时，`ros2 action info /red_standard_robot1/navigate_to_pose` 应只有一个服务端，`ros2 lifecycle get /red_standard_robot1/bt_navigator` 应返回 `active [3]`。服务脚本等待 launch 进程退出才重试；即使服务显示 active，Nav2 也可能仍是 inactive。雷达发现、TF、代价地图和重复实例的排查见[实车运行说明](docs/实车运行说明.md)。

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

整车导航启动前，需要先运行自瞄侧通信程序，提供导航速度接收和云台关节反馈。当前实车使用外部自瞄工程的 `build/sentry_multithread`，启动命令见 [操作流程](docs/建图和导航验证_Jazzy.txt)，该程序源码不在本仓库中。收发约定和剩余验收要求见 [导航与自瞄通信接口说明](导航与自瞄通信接口说明.md)。共用的硬件串口由通信程序统一读写。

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

车上服务使用 `slam:=False`。需要手动加载已有地图时，先确认自启动导航已退出，只运行一套模型、雷达、里程计与 Nav2。手动入口、地图文件检查和关闭自动决策的参数见[建图和导航验证](docs/建图和导航验证_Jazzy.txt)第七节。

## 注意事项

- 自动目标决策保留 `use_goal_decision` 开关，默认 `False`。启用方式、坐标和接口前提见 [部署说明](docs/DEPLOYMENT.md)。
- 启动顺序为：先启动自瞄侧统一通信程序，再启动建图或导航；不要为同一串口额外启动独立通信节点。
- 最终速度接口为 `/red_standard_robot1/cmd_vel`，类型 `geometry_msgs/msg/Twist`。`use_chassis_velocity=False` 使用云台系，True 使用底盘系；额外自旋默认 0。ROS 正 Y 向左，封包对 vy 取反一次适配电控。切换后通信/电控须匹配，方向与停止需实测。
- 实际云台反馈要求 `sensor_msgs/msg/JointState`，名称、弧度单位、零位和时间戳需要与模型一致。详细约定见通信文档。
- `build/`, `install/`, `log/` 不建议提交到 GitHub，换机器后应重新编译生成。
- 点云数据与源码分开管理，本仓库及源码压缩包不包含 PCD。旧 `Navigation-2027` 仓库已跟踪的 `dona.pcd` 仍保留在旧仓库，不因新仓库省略地图而删除。
