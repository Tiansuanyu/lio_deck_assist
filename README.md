# lio_deck_assist

`lio_deck_assist` 是一个 ROS 2 Humble 中间层，用于把 SteamDeck 遥控数据和 MID360/Super-LIO 输出的 yaw 融合后，再发送给 ARES USB 底盘控制链路。

它只在 ARES_deck 的虚拟按键 `ASSIST` 打开时介入底盘通道；普通遥控时保持原始控制包透传。

## 功能

- 接收 SteamDeck / ARES_deck 的 7 个 `float` 控制量。
- 订阅 Super-LIO odom，读取真实 MID360 yaw。
- 虚拟按键 `ZERO`：把当前 yaw 设置为 `0°`。
- 虚拟按键 `ASSIST`：进入辅助模式。
- 辅助模式下，D-pad 前/后/左/右平移，并锁住按下瞬间的当前 yaw。
- 辅助模式下，`X/Y/A/B` 分别转到 `-90°/0°/180°/+90°`。
- 右摇杆 `RX` 一动就人工接管，辅助层立即透传原始控制。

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

`/t0x0303_deck` 只能有一个发布者。启用 `lio_deck_assist_node` 后，不要再让 `ros_udp_receiver` 直接发布 `/t0x0303_deck`。

## 控制包格式

SteamDeck 控制包保持 7 个 `float`：

```text
[button_mask_0, button_mask_1, button_mask_2, lx, ly, rx, ry]
```

按键 ID 使用 ARES_deck 当前定义：

| 按键 | ID | mask |
| --- | ---: | --- |
| A | 3 | `data[0] bit3` |
| B | 4 | `data[0] bit4` |
| X | 5 | `data[0] bit5` |
| Y | 6 | `data[0] bit6` |
| DPAD_UP | 16 | `data[1] bit0` |
| DPAD_DOWN | 17 | `data[1] bit1` |
| DPAD_LEFT | 18 | `data[1] bit2` |
| DPAD_RIGHT | 19 | `data[1] bit3` |
| LIO_ZERO | 30 | `data[1] bit14` |
| LIO_ASSIST | 31 | `data[1] bit15` |

## 按键逻辑

| 操作 | 功能 | 输出行为 |
| --- | --- | --- |
| `ZERO` | 设置当前 yaw 为零点 | `yaw_rel = 0°` |
| `ASSIST` | 开启辅助模式 | 未开启时全量透传 |
| `ASSIST + DPAD_UP` | 向前平移 | 锁当前 yaw，输出 `ly=+1.0` |
| `ASSIST + DPAD_DOWN` | 向后平移 | 锁当前 yaw，输出 `ly=-1.0` |
| `ASSIST + DPAD_LEFT` | 向左平移 | 锁当前 yaw，输出 `lx=-1.0` |
| `ASSIST + DPAD_RIGHT` | 向右平移 | 锁当前 yaw，输出 `lx=+1.0` |
| `ASSIST + X` | 旋转到底盘左侧方向 | `target_yaw=-90°` |
| `ASSIST + Y` | 旋转到初始方向 | `target_yaw=0°` |
| `ASSIST + A` | 旋转到反方向 | `target_yaw=180°` |
| `ASSIST + B` | 旋转到底盘右侧方向 | `target_yaw=+90°` |
| 右摇杆 `RX` | 人工接管 | 立即退出辅助输出，透传原始包 |

辅助层不单独缩放平移速度。D-pad 会模拟左摇杆满幅输入，实际速度仍由下位机当前高速/低速档决定。

## 启动顺序

建议分 4 个终端启动，方便分别看日志、分别停止。

### 1. 启动 ARES_deck 接收器

辅助链路下，`ARES_deck/app/config/param.yaml` 里 `controller_topics` 应该只发布 `/controller`：

```yaml
ros_udp_receiver:
  controller_topics:
    - "/controller"
```

启动接收器：

```bash
cd ~/ARES_deck
./start_single_udp_receiver.sh
```

### 2. 启动 MID360 驱动

给 Super-LIO 使用时，需要启动 Livox `CustomMsg` 模式：

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

检查雷达话题类型：

```bash
ros2 topic info /livox/lidar
```

期望看到：

```text
Type: livox_ros_driver2/msg/CustomMsg
```

### 3. 启动 Super-LIO

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch super_lio Livox_mid360.py rviz:=false
```

检查 odom 是否输出：

```bash
ros2 topic hz /lio/robo/odom
ros2 topic echo --once /lio/robo/odom
```

### 4. 启动 lio_deck_assist

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch lio_deck_assist mid360_assist.launch.py
```

启动后应该看到类似日志：

```text
lio_deck_assist: /controller + /lio/robo/odom -> /t0x0303_deck
auto zero: current yaw set to 0 deg
LIO odom rx: topic=/lio/robo/odom count=1 ... yaw_raw=...deg yaw_rel=...deg
```

如果 Super-LIO 发布的是其他 odom 话题，可以覆盖参数：

```bash
ros2 launch lio_deck_assist mid360_assist.launch.py odom_topic:=/lio/odom
```

## 停止

在对应终端按 `Ctrl+C` 即可。建议停止顺序与启动顺序相反：

```text
lio_deck_assist -> Super-LIO -> MID360 驱动 -> ARES_deck
```

## 编译

```bash
cd ~/ros2_ws
colcon build --packages-select lio_deck_assist
source install/setup.bash
```

如果工作区里已有旧构建缓存，可以换临时 build base：

```bash
cd ~/ros2_ws
colcon build --packages-select lio_deck_assist \
  --build-base /tmp/lio_deck_assist_build \
  --install-base install
source install/setup.bash
```

## 关键参数

默认辅助输出偏保守：

```text
rx_limit                  = 0.03
wz_max_hold               = 0.08
wz_max_turn               = 0.12
manual_rx_cancel_deadzone = 0.10
```

临时覆盖示例：

```bash
ros2 launch lio_deck_assist mid360_assist.launch.py \
  rx_limit:=0.04 \
  wz_max_hold:=0.10 \
  wz_max_turn:=0.15
```

## 手动测试

发布空控制包：

```bash
ros2 topic pub -r 20 /controller std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟按 `ZERO`，button id 30，`data[1] bit14 = 16384`：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 16384.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟 `ASSIST + DPAD_UP`：

```bash
ros2 topic pub -r 20 /controller std_msgs/msg/Float32MultiArray \
  "{data: [0.0, 32769.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟 `ASSIST + X`，转到 `-90°`：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [32.0, 32768.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟 `ASSIST + Y`，转到 `0°`：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [64.0, 32768.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟 `ASSIST + A`，转到 `180°`：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [8.0, 32768.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

模拟 `ASSIST + B`，转到 `+90°`：

```bash
ros2 topic pub -1 /controller std_msgs/msg/Float32MultiArray \
  "{data: [16.0, 32768.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

查看辅助层输出：

```bash
ros2 topic echo /t0x0303_deck
```

## 控制原理

辅助层只改 `lx/ly/rx` 三个轴值，不改按键 mask。

平移锁航向时：

```text
target_yaw = 当前 yaw_rel
lx/ly      = D-pad 对应的固定方向
rx         = yaw 闭环修正量
```

转向时：

```text
target_yaw = X/Y/A/B 对应的绝对 yaw
lx/ly      = 0
rx         = yaw 闭环修正量
```

yaw 误差用 `wrap_pi()` 归一化到 `[-pi, pi]`，所以 `-90°` 和 `270°` 会自动走最短路径。

```text
yaw_rel   = wrap_pi(yaw_raw - yaw_zero_raw)
yaw_error = wrap_pi(target_yaw - yaw_rel)
rx_assist = -clamp(kp * yaw_error, -wz_max, wz_max) / gyro_speed_scale
```

## 常见问题

### RViz 有点云，但 Super-LIO 没有 odom

检查是否误用了 `rviz_MID360_launch.py`。Super-LIO 的 Livox 模式需要 `CustomMsg`：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

### lio_deck_assist 只有启动日志，没有 `LIO odom rx`

说明它还没收到 odom。先检查：

```bash
ros2 topic hz /lio/robo/odom
```

如果实际话题不同，用 `odom_topic:=...` 覆盖。

### 不想用辅助层，只想原始遥控

不要启动 `mid360_assist.launch.py`，让 ARES_deck 直接发布到 C 板使用的话题即可。
