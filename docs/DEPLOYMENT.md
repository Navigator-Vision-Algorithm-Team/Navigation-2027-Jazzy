# 编译与部署说明

本目录是用于版本管理的源码，构建产物、安装环境、日志、缓存和历史备份不随源码分发。目标平台为 Ubuntu 24.04 x86-64 和 ROS 2 Jazzy。车上已有工作区可直接加载。

## 目录与依赖

| 路径 | 用途 |
|---|---|
| `ros_ws/src/pb2025_sentry_nav/` | 导航启动、算法、驱动、插件和参数 |
| `ros_ws/src/pb2025_sentry_nav/pb_info_relay_bridge/` | 大 yaw 反馈和底盘速度转发 |
| `ros_ws/src/pb2025_sentry_nav/pb_nav_goal_decision/` | 可选自动目标决策 |
| `ros_ws/src/pb2025_robot_description/` | 机器人描述与状态发布 |
| `ros_ws/src/rmu_gazebo_simulator/`、`rmoss_*`、`sdformat_tools/` | 原仓库已有的仿真、接口与模型依赖 |
| `small_gicp/` | 重定位依赖源码 |
| `Livox-SDK2_mid360s_v1_3_1/` | MID360S SDK 源码与重建来源 |
| `standard_robot_pp_ros2-main/` | 独立机器人/串口组件，不由 ros_ws/src 的构建自动纳入 |

各依赖已经作为普通源码目录保留，无需执行原上游导航仓库的子模块初始化命令。

## 首次编译

先在目标 Linux 机器准备原工程依赖。`small_gicp` 不在 `ros_ws/src` 内，重定位模块需要其安装的头文件与 CMake 配置。按该库 README 的默认构建方式安装，例如在仓库根目录执行：

```bash
sudo apt-get install libeigen3-dev libomp-dev
cmake -S small_gicp -B small_gicp/build -DCMAKE_BUILD_TYPE=Release
cmake --build small_gicp/build --parallel
sudo cmake --install small_gicp/build
```

再编译 ROS 工作区：

```bash
source /opt/ros/jazzy/setup.bash
cd ros_ws
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

源码中的 Livox 驱动按机器架构链接其自身 `Livox-SDK2/lib/amd64/` 或 `lib/arm64/` 内的 SDK 库；这些 `.so` 是依赖，不能当成普通构建缓存删除。当前 amd64 库与所保留的 MID360S v1.3.1 SDK 构建产物一致。arm64 的 MID360S 兼容性尚未核实，部署到该架构时应先用配套 SDK 构建并核对库版本。

### 编译 info_relay 桥接

默认构建只注册可选包。实车要运行桥接，需要同机准备 iceoryx2-cxx 0.10.0 和匹配的 [info_relay](https://github.com/Navigator-Vision-Algorithm-Team/info_relay) 源码。按[桥接说明](../ros_ws/src/pb2025_sentry_nav/pb_info_relay_bridge/README.md)指定源码目录，单独编译该包。加载工作区后，`ros2 pkg executables pb_info_relay_bridge` 应列出 `info_relay_bridge`。

## 地图与启动

MIX-NUC 当前使用的地图为 `room_202611013`。查看桌面、手动启动和运行时检查见[实车运行说明](实车运行说明.md)。已有地图导航需要三份配套资源：

- `pb2025_nav_bringup/map/reality/<world>.yaml`
- YAML 指向的 PGM 图片
- `pb2025_nav_bringup/pcd/reality/<world>.pcd`

地图文件由场地单独管理。先启动 `info_relay`，再按[建图和导航验证](建图和导航验证_Jazzy.txt)开建图或加载现有地图。仓库内 `deploy/mix-nuc/start_rm.sh` 对应旧通信部署。

`ros_ws/start_nav_tuned.sh` 和 `start_rviz_safe.sh` 保留作原机器的辅助脚本，其中含 `/home/ubuntu/navigation_2025`、显示会话路径及 UID 等机器设置。更换机器或安装目录时先调整，通常也可直接使用上面的 ROS launch 命令。

## 可选目标决策

主入口默认关闭自动决策。启用 `use_info_relay_bridge` 后，launch 会跳过决策节点。以下命令只适用于另有实时 `referee/*` 输入及关节反馈的独立决策部署。

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  world:=room_202611013 \
  slam:=False \
  use_robot_state_pub:=True \
  use_goal_decision:=True
```

需要先检查 `pb_nav_goal_decision/config/goal_decision_params.yaml` 中 `center`、`spawn` 等坐标与当前地图一致。节点沿用与导航相同的命名空间，使用相对 `navigate_to_pose` 动作、`referee/*` 状态及 `tf`、`tf_static` 话题。低血量返航、人工目标优先、失败重试与超时处理保持远端实现。

## 固定出生位姿校验

默认按建图原点初始化。启用校验前，把场地标定文件放到对应 PCD 旁边，例如 `room_202611013.pcd.birth.yaml`。格式见[测试样例](../ros_ws/src/pb2025_sentry_nav/small_gicp_relocalization/test/test_birth_map.cpp)，样例数字仅用于测试。

| 字段 | 在现场量什么 |
|---|---|
| `pcd` | 带扩展名的 PCD 文件名，必须与启动参数指向的文件一致 |
| `map_from_pcd` | 从建图点云坐标系到 map 的变换。平移用米，单位四元数按 x、y、z、w 排列 |
| `birth_pose` | 出生时底盘在 map 中的 x、y 和 yaw，单位为米、米、弧度 |
| `structures` | 至少两处固定结构。每处填唯一的 name 和 map 下的三维 min、max，边界也要互相错开 |

1. 先在 `reality/nav2_params.yaml` 的 `small_gicp_relocalization.ros__parameters` 下开启 `use_known_start`。这个模式忽略 RViz 的初始位姿，标定缺失或不合法会报错。
2. 车停在标定位置，核对 `/red_standard_robot1/localization/ready` 和点云叠合。默认至少两处结构匹配、连续三批通过才接受初值。之后用整张地图配准，最近一次通过的点云超过 1.5 秒就绪信号会变假。
3. 实车验收后，如使用独立自动决策，再在 `goal_decision_params.yaml` 开启 `localization.require_verified_start`。首个自动目标被接受前，决策只认两秒内的有效心跳。RViz 手动目标由操作员确认定位。

## 回归测试

在加载过工作区的终端里，进入 `ros_ws` 后执行下面两条命令。构建时要开启 `BUILD_TESTING`，IPC 集成测试还需要开启 `BUILD_INFO_RELAY_BRIDGE`。

```bash
colcon test --packages-select pb_info_relay_bridge pb_nav_goal_decision small_gicp_relocalization
colcon test-result --verbose
```

测试使用模拟 IPC、合成点云和独立的 ROS 命名空间。实车方向、停车距离和赛场定位需要另行验收。
