# info_relay 导航桥接

雷达装在大 yaw 上。桥接从 `info_relay` 读取姿态，给模型和底盘速度变换提供同一份关节角。手动发 Goal 时，它还负责把底盘速度交给 `info_relay` 发往下位机。完整命令见[实车运行说明](../../../../docs/实车运行说明.md)。

## 编译

依赖 iceoryx2-cxx 0.10.0 和 [info_relay](https://github.com/Navigator-Vision-Algorithm-Team/info_relay) 的 `msg/relay_msgs.hpp`。选用实车同一份头文件，编译时检查 schema 3，运行时通过 `Health` 核对版本。

```bash
cd ~/Navigation-2027/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select pb_info_relay_bridge --cmake-args \
  -DBUILD_INFO_RELAY_BRIDGE=ON \
  -DINFO_RELAY_SOURCE_DIR="$HOME/autoaim/RM_Vision_2027/info_relay"
source install/setup.bash
```

## 启动和检查

在导航 launch 中加 `use_info_relay_bridge:=True use_robot_state_pub:=True` 可使用 IPC 反馈检查模型和 TF。速度转发默认关闭。也可单独运行监测节点，核对角度和通信状态。

```bash
ros2 run pb_info_relay_bridge info_relay_bridge --ros-args \
  -r __ns:=/red_standard_robot1 -p relay_prefix:=rm_vision
```

| 相对话题 | 数据 |
| --- | --- |
| `info_relay/transport_ready` | IPC 版本相符，且近期收到通信端上行 |
| `info_relay/motion_ready` | 启用转发时发布，表示当前版本、链路、反馈和底盘使能满足转发条件 |
| `info_relay/gimbal_joint_state` | 大 yaw 相对底盘的实际角度，供机器人模型和末端速度变换使用 |
| `info_relay/referee/game_progress` | relay 最近一次有效比赛阶段的缓存 |
| `info_relay/referee/current_hp`、`maximum_hp` | relay 最近一次有效血量的缓存 |

`info_relay/referee/*` 只供查看。schema 3 在发出缓存时填写时间，单路硬件反馈停更后也可能继续刷新时间戳。因此桥接模式下由操作员手动发 Goal。

## 坐标与时效

雷达安装在大 yaw 上，模型只使用大 yaw 相对底盘的角度。桥接从 `rm_vision/imu` 的世界角中扣除小 yaw 相对角，再减去 `rm_vision/chassis` 的底盘世界航向，所得差值经归一化后发布。`yaw_zero_offset_rad` 默认是 0，以大 yaw 与车头同向时的测量值校正。单独转小 yaw 时，大 yaw 反馈应保持稳定。

联调时，可在实车默认的底盘系配置下同时启用 `use_info_relay_bridge:=True enable_info_relay_motion:=True`。速度上限由导航 YAML 中的参数控制。桥接转发同命名空间的底盘 `cmd_vel`，保留消息中的速度数值。此模式使用手动 Goal，launch 关闭自动决策和手柄速度节点。

IMU 与底盘快照最多相差 15 ms，已配对的反馈可用 100 ms。速度指令从 DDS 发出时算起，有效期为 200 ms。桥接在反馈过期、底盘撤销使能或命令超时时尝试发送零速。底盘上地前还要由电控确认 `0x0401` 的 `target_angle=0` 行为及断线停车。

ROS 的前、左、逆时针符号直接写入 `NavCmd`，由 relay 在串口层处理 Y 的取反。单独运行桥接节点时，节点参数 `read_gimbal_from_info_relay:=false` 可切回外部关节反馈。
