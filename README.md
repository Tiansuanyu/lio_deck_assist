# lio_deck_assist

`lio_deck_assist` 是一个 ROS 2 Humble 中间层，用于把 SteamDeck 遥控数据和 MID360/Super-LIO 输出的航向 yaw 融合后，再发送给 ARES USB 底盘控制链路。

它的目标很直接：保留 SteamDeck 手动驾驶手感，同时在需要时用 LIO yaw 帮底盘走直线、转到固定方向，减少人工修正。

## 功能

- 接收 SteamDeck 原始 7 个 `float` 控制量
- 订阅 Super-LIO 的真实 odom yaw，默认话题为 `/lio/robo/odom`
- 输出处理后的 7 个 `float` 到 `/t0x0303_deck`
- 支持 VIEW 设置当前 yaw 为零点
- 支持左摇杆 LX/LY 平移时自动锁定当前 yaw 做走直辅助
- 支持 B / X 一键转到 `+90° / -90°`
- 支持 DPAD_DOWN 取消辅助
- 支持右摇杆 RX 人工接管，立即回到纯手动
- 带真实 LIO odom 接入日志，方便确认 MID360 yaw 是否进入辅助层

## 数据链路

```text
SteamDeck / 接收机
  -> ARES_deck ros_udp_receiver
  -> /controller
  -> lio_deck_assist_node
  -> /t0x0303_deck
  -> ares_usb_bridge
  -> C 板 0x0303
```

`/t0x0303_deck` 只能有一个发布者。启用 `lio_deck_assist_node` 后，不要再让 `ros_udp_receiver` 直接发布 `/t0x0303_deck`，否则两路控制包会互相抢。

## 默认话题

| 方向 | 话题 | 类型 |
| --- | --- | --- |
| 输入 | `/controller` | `std_msgs/msg/Float32MultiArray` |
| LIO odom | `/lio/robo/odom` | `nav_msgs/msg/Odometry` |
| 输出 | `/t0x0303_deck` | `std_msgs/msg/Float32MultiArray` |

SteamDeck 控制包保持 7 个 `float` 格式：

```text
[button_mask_0, button_mask_1, button_mask_2, lx, ly, rx, ry]
```

## 编译

```bash
cd ~/ros2_ws
colcon build --packages-select lio_deck_assist
source install/setup.bash
```

如果工作区里已经有旧的构建缓存，可以换一个临时 build base 重新安装到当前 `install/`：

```bash
cd ~/ros2_ws
colcon build --packages-select lio_deck_assist \
  --build-base /tmp/lio_deck_assist_build_wsinstall \
  --install-base install
source install/setup.bash
```

## 启动顺序

建议分 3 个终端启动，方便分别看日志、分别停止。

### 1. 启动 MID360 驱动

给 Super-LIO 使用时，需要启动 Livox `CustomMsg` 模式：

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

不要用 `rviz_MID360_launch.py` 直接接 Super-LIO。那个 launch 默认 `xfer_format = 0`，发布的是 `PointCloud2`，RViz 能显示点云，但 Super-LIO 的 Livox 模式收不到雷达帧。

检查雷达话题类型：

```bash
ros2 topic info /livox/lidar
```

期望看到：

```text
Type: livox_ros_driver2/msg/CustomMsg
```

### 2. 启动 Super-LIO

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch super_lio Livox_mid360.py rviz:=false
```

如果需要看 Super-LIO 的 RViz 显示，可以把 `rviz:=false` 改成 `rviz:=true`。

检查 Super-LIO 是否已经输出真实 odom：

```bash
ros2 topic hz /lio/robo/odom
ros2 topic echo --once /lio/robo/odom
```

### 3. 启动 lio_deck_assist

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch lio_deck_assist mid360_assist.launch.py
```

启动后应该看到类似日志：

```text
lio_deck_assist: /controller + /lio/robo/odom -> /t0x0303_deck
auto zero: current yaw set to 0 deg
LIO odom rx: topic=/lio/robo/odom count=1 frame=world child=... yaw_raw=...deg yaw_rel=...deg
```

如果想临时改用 `/lio/odom`：

```bash
ros2 launch lio_deck_assist mid360_assist.launch.py odom_topic:=/lio/odom
```

## 停止

在对应终端按 `Ctrl+C` 即可。`ros2 launch` 会给子节点发送正常退出信号，MID360 驱动、Super-LIO 和 `lio_deck_assist` 都可以这样停。

建议停止顺序与启动顺序相反：

```text
lio_deck_assist -> Super-LIO -> MID360 驱动
```

## ARES_deck 配置

辅助链路下，`src/ARES_deck/app/config/param.yaml` 中 `ros_udp_receiver.controller_topics` 应该只发布 `/controller`：

```yaml
ros_udp_receiver:
  controller_topics:
    - "/controller"
```

然后启动接收器：

```bash
cd ~/ros2_ws/src/ARES_deck
python3 -m app.ros_udp_receiver
```

确认 `/t0x0303_deck` 只有 `lio_deck_assist_node` 一个发布者：

```bash
ros2 topic info /t0x0303_deck -v
```

## 按键逻辑

| 操作 | 功能 | 说明 |
| --- | --- | --- |
| VIEW | 把当前 yaw 设为零点 | `yaw_rel = 0°` |
| 左摇杆 LX/LY | 自动航向保持平移 | 推动瞬间锁定当前 yaw，LX/LY 原样透传，RX 由 LIO 修正 |
| B | 一键转向 | 转到绝对 `yaw = +90°` |
| X | 一键转向 | 转到绝对 `yaw = -90°` |
| DPAD_DOWN | 取消辅助 | 回到纯手动 |
| 右摇杆 RX | 人工接管 | RX 超过 deadzone 立即取消辅助 |
| A/Y | 不使用 | 保留给原有升降机构 |
| RT | 不使用 | 保留给原有档位/速度切换 |

`-90°` 等价于 `270°`。代码会用 `wrap_pi()` 计算最短角度误差。

自动走直辅助不会固定保持 `yaw=0°`。它会在左摇杆刚开始被推动的那一刻，把当前 `yaw_rel` 记录为 `target_yaw`。例如车已经转到 `+90°` 后再推左摇杆，它会锁定 `+90°` 继续走直，而不是把车拉回 `0°`。

## 关键参数

实车初版默认使用偏保守的辅助输出：

```text
auto_hold_on_translation = true
translate_deadzone       = 0.10
rx_limit                 = 0.03
wz_max_hold              = 0.08
wz_max_turn              = 0.12
manual_rx_cancel_deadzone = 0.10
```

可以在启动时临时覆盖，例如：

```bash
ros2 launch lio_deck_assist mid360_assist.launch.py \
  rx_limit:=0.04 \
  wz_max_hold:=0.10 \
  translate_deadzone:=0.08
```

## 手动测试

发布空控制包：

```bash
ros2 topic pub -r 20 /controller std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟按 VIEW，把当前真实 LIO yaw 设为零点：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [2048.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟按 B，转到 `+90°`，button id 4，`data[0]` bit 4：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [16.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟按 X，转到 `-90°`，button id 5，`data[0]` bit 5：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [32.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

推动左摇杆 Y，自动锁定当前 yaw 并保持直走：

```bash
ros2 topic pub -r 20 /controller std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0, 0.2, 0.0, 0.0]}"
```

模拟按 DPAD_DOWN，取消辅助，button id 17，`data[1]` bit 1：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

查看辅助层输出：

```bash
ros2 topic echo /t0x0303_deck
```

## 控制原理

辅助层内部使用：

```text
yaw_rel   = wrap_pi(yaw_raw - yaw_zero_raw)
yaw_error = wrap_pi(target_yaw - yaw_rel)
rx_assist = -clamp(kp * yaw_error, -wz_max, wz_max) / gyro_speed_scale
```

B / X 是转到绝对辅助航向 `+90° / -90°`，不是在当前角度基础上再加减 `90°`。

自动走直时，`target_yaw` 是进入 `hold_heading` 那一刻的当前 `yaw_rel`。

## 常见问题

### RViz 有点云，但 Super-LIO 没有 odom

检查是否误用了 `rviz_MID360_launch.py`。它默认发布 `PointCloud2`，Super-LIO 的 Livox 模式需要 `CustomMsg`。

正确启动：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

### lio_deck_assist 只有启动日志，没有 `LIO odom rx`

说明它还没收到 `/lio/robo/odom`。先检查：

```bash
ros2 topic hz /lio/robo/odom
```

如果 Super-LIO 发布的是 `/lio/odom`，可以这样启动辅助层：

```bash
ros2 launch lio_deck_assist mid360_assist.launch.py odom_topic:=/lio/odom
```
