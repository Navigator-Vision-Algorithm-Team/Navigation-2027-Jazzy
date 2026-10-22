# 编译与部署说明

本目录是用于版本管理的源码，构建产物、安装环境、日志、缓存和历史备份不随源码分发。沿用项目原有的 Linux / ROS2 Humble 环境；在 Windows 上整理文件不代表已经通过目标机器构建或实车测试。

## 目录与依赖

| 路径 | 用途 |
|---|---|
| `ros_ws/src/pb2025_sentry_nav/` | 导航启动、算法、驱动、插件和参数 |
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
source /opt/ros/humble/setup.bash
cd ros_ws
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

源码中的 Livox 驱动按机器架构链接其自身 `Livox-SDK2/lib/amd64/` 或 `lib/arm64/` 内的 SDK 库；这些 `.so` 是依赖，不能当成普通构建缓存删除。当前 amd64 库与所保留的 MID360S v1.3.1 SDK 构建产物一致。arm64 的 MID360S 兼容性尚未核实，部署到该架构时应先用配套 SDK 构建并核对库版本。

`standard_robot_pp_ros2-main/` 的构建、串口设备与协议应按其自身 README 和既有部署准备。导航 README 中历史命令所用的 `rm_serial_driver` 是另外的包；只有目标机器实际安装它时才能执行相应命令。仓库内 `serial_driver` 依赖名不代表提供了 `rm_serial_driver` 包。通信字段说明保留在根目录 `通信规范.md`。

## 地图与启动

实机入口仍为：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  world:=final2 \
  slam:=False \
  use_robot_state_pub:=True
```

`final2` 仅是原 README 示例，使用时替换为目标机器实际地图名。地图通常需要配套：

- `pb2025_nav_bringup/map/reality/<world>.yaml`
- YAML 指向的 PGM 图片
- `pb2025_nav_bringup/pcd/reality/<world>.pcd`

地图 YAML/PGM 随源码保留；大 PCD 按需独立提供。未打包 PCD 是源码分发策略，不表示对应地图或导航功能废弃。原 GitHub 已跟踪的 `dona.pcd` 继续保留；本地干净源码目录和压缩包省略该大文件，后续同步时不要将其删除。

建图入口与原工程一致：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=True \
  use_robot_state_pub:=True
```

`ros_ws/start_nav_tuned.sh` 和 `start_rviz_safe.sh` 保留作原机器的辅助脚本，其中含 `/home/ubuntu/navigation_2025`、显示会话路径及 UID 等机器设置。更换机器或安装目录时先调整，通常也可直接使用上面的 ROS launch 命令。

## 可选目标决策

远端已有的目标决策包、配置和启动入口完整保留，主入口默认 `use_goal_decision:=False`。准备好地图、裁判状态和接口后才按需启用：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  world:=final2 \
  slam:=False \
  use_robot_state_pub:=True \
  use_goal_decision:=True
```

需要先检查 `pb_nav_goal_decision/config/goal_decision_params.yaml` 中 `center`、`spawn` 等坐标与当前地图一致。节点沿用与导航相同的命名空间，使用相对 `navigate_to_pose` 动作、`referee/*` 状态及 `tf`、`tf_static` 话题。低血量返航、人工目标优先、失败重试与超时处理保持远端实现。

当前“定位就绪”门控检测是否出现 `map→odom`；它不等同于确认 GICP 已收敛。本地重定位的自动初始化可能先发布这一变换。启用自动发点前应在目标 ROS 环境进行回放或实车验证，不应仅凭这条 TF 就认定定位质量合格。

## 本地更新与原有功能

- MID360S 配置、配套 SDK 头与 amd64 库、驱动发布处理成套保留。
- 重定位、速度变换、控制器与实机 Nav2 参数采用本地当前正式版本。
- 控制器保留本地 `enable_collision_guard` 参数，当前实机配置为 `false`；整理过程没有擅自改变该开关。
- 远端目标决策的可选入口、RViz 退出触发 Shutdown、Gazebo 仿真及机器人资源保留。
- 插件 XML、行为树、模型纹理、许可证和源码文档 Makefile 均属于交付内容。

源码静态检查通过也不能替代目标 Linux/ROS 构建、插件加载、雷达通信及实车验证。
