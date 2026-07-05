import math
from typing import List, Optional, Set, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry


BTN_A = 3
BTN_B = 4
BTN_X = 5
BTN_Y = 6
BTN_DPAD_UP = 16
BTN_DPAD_DOWN = 17
BTN_DPAD_LEFT = 18
BTN_DPAD_RIGHT = 19
BTN_LIO_ZERO = 30
BTN_LIO_ASSIST = 31

MONITORED_BUTTONS = (
    BTN_A,
    BTN_B,
    BTN_X,
    BTN_Y,
    BTN_DPAD_UP,
    BTN_DPAD_DOWN,
    BTN_DPAD_LEFT,
    BTN_DPAD_RIGHT,
    BTN_LIO_ZERO,
    BTN_LIO_ASSIST,
)

# These are the final /controller axis values after ARES_deck's ROS bridge.
DPAD_DIRECTIONS = (
    (BTN_DPAD_UP, "up", 0.0, 1.0),
    (BTN_DPAD_DOWN, "down", 0.0, -1.0),
    (BTN_DPAD_LEFT, "left", -1.0, 0.0),
    (BTN_DPAD_RIGHT, "right", 1.0, 0.0),
)

TURN_TARGETS = (
    (BTN_X, "X", -90.0),
    (BTN_Y, "Y", 0.0),
    (BTN_A, "A", 180.0),
    (BTN_B, "B", 90.0),
)


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def wrap_pi(x: float) -> float:
    while x > math.pi:
        x -= 2.0 * math.pi
    while x < -math.pi:
        x += 2.0 * math.pi
    return x


def quat_to_yaw(q) -> float:
    x = q.x
    y = q.y
    z = q.z
    w = q.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def mask_value(v: float) -> int:
    if not math.isfinite(v) or v <= 0.0:
        return 0
    if v >= 65535.0:
        return 65535
    return int(v + 0.5)


def button_pressed(data: List[float], button_id: int) -> bool:
    if len(data) < 3:
        return False
    masks = [mask_value(data[0]), mask_value(data[1]), mask_value(data[2])]
    return (masks[button_id // 16] & (1 << (button_id % 16))) != 0


class LioDeckAssistNode(Node):
    def __init__(self):
        super().__init__("lio_deck_assist_node")

        self.declare_parameter("input_topic", "/controller")
        self.declare_parameter("output_topic", "/t0x0303_deck")
        self.declare_parameter("odom_topic", "/lio/robo/odom")

        self.declare_parameter("gyro_speed_scale", 7.5)
        self.declare_parameter("kp_hold", 0.8)
        self.declare_parameter("kp_turn", 1.2)
        self.declare_parameter("wz_max_hold", 0.08)
        self.declare_parameter("wz_max_turn", 0.12)
        self.declare_parameter("rx_limit", 0.03)
        self.declare_parameter("yaw_tolerance_deg", 2.0)
        self.declare_parameter("manual_rx_cancel_deadzone", 0.10)
        self.declare_parameter("auto_zero_on_first_odom", True)
        self.declare_parameter("odom_log_interval_sec", 1.0)

        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.odom_topic = self.get_parameter("odom_topic").value

        self.gyro_speed_scale = float(self.get_parameter("gyro_speed_scale").value)
        self.kp_hold = float(self.get_parameter("kp_hold").value)
        self.kp_turn = float(self.get_parameter("kp_turn").value)
        self.wz_max_hold = float(self.get_parameter("wz_max_hold").value)
        self.wz_max_turn = float(self.get_parameter("wz_max_turn").value)
        self.rx_limit = float(self.get_parameter("rx_limit").value)
        self.yaw_tolerance = math.radians(float(self.get_parameter("yaw_tolerance_deg").value))
        self.manual_rx_cancel_deadzone = float(self.get_parameter("manual_rx_cancel_deadzone").value)
        self.auto_zero_on_first_odom = bool(self.get_parameter("auto_zero_on_first_odom").value)
        self.odom_log_interval_ns = int(
            max(0.1, float(self.get_parameter("odom_log_interval_sec").value)) * 1e9
        )

        self.yaw_raw = 0.0
        self.has_odom = False
        self.yaw_zero_raw = 0.0
        self.has_zero = False
        self.odom_count = 0
        self.last_odom_log_ns = 0
        self.last_no_odom_log_ns = 0

        self.mode = "manual"
        self.target_yaw = 0.0
        self.translate_lock_direction = ""
        self.assist_suppressed_by_rx = False
        self.prev_buttons: Set[int] = set()

        self.pub = self.create_publisher(Float32MultiArray, self.output_topic, 20)
        self.sub_ctrl = self.create_subscription(
            Float32MultiArray,
            self.input_topic,
            self.on_controller,
            20,
        )
        self.sub_odom = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.on_odom,
            20,
        )

        self.get_logger().info(
            f"lio_deck_assist: {self.input_topic} + {self.odom_topic} -> {self.output_topic}"
        )

    def on_odom(self, msg: Odometry):
        self.yaw_raw = quat_to_yaw(msg.pose.pose.orientation)
        self.has_odom = True
        self.odom_count += 1

        if self.auto_zero_on_first_odom and not self.has_zero:
            self.yaw_zero_raw = self.yaw_raw
            self.has_zero = True
            self.get_logger().info("auto zero: current yaw set to 0 deg")

        now_ns = self.get_clock().now().nanoseconds
        if (
            self.odom_count == 1
            or now_ns - self.last_odom_log_ns >= self.odom_log_interval_ns
        ):
            self.get_logger().info(
                "LIO odom rx: "
                f"topic={self.odom_topic} count={self.odom_count} "
                f"frame={msg.header.frame_id} child={msg.child_frame_id} "
                f"yaw_raw={math.degrees(self.yaw_raw):.1f}deg "
                f"yaw_rel={math.degrees(self.current_yaw_rel()):.1f}deg"
            )
            self.last_odom_log_ns = now_ns

    def current_yaw_rel(self) -> float:
        return wrap_pi(self.yaw_raw - self.yaw_zero_raw)

    def warn_no_odom_passthrough(self):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_no_odom_log_ns >= 2_000_000_000:
            self.get_logger().warn(
                f"no LIO odom from {self.odom_topic} yet, passthrough controller data"
            )
            self.last_no_odom_log_ns = now_ns

    def set_zero(self):
        if not self.has_odom:
            self.get_logger().warn("cannot set zero: no odom yet")
            return
        self.yaw_zero_raw = self.yaw_raw
        self.has_zero = True
        self.mode = "manual"
        self.translate_lock_direction = ""
        self.get_logger().info("LIO_ZERO pressed: current yaw_rel set to 0 deg")

    def enter_turn_abs(self, target_deg: float):
        if not self.has_odom:
            self.get_logger().warn("ignore turn_abs: no odom yet")
            return
        self.target_yaw = wrap_pi(math.radians(target_deg))
        self.mode = "turn_abs"
        self.translate_lock_direction = ""
        self.get_logger().info(f"enter turn_abs: target={target_deg:.1f} deg")

    def enter_translate_lock(self, direction_name: str):
        if not self.has_odom or not self.has_zero:
            return
        self.target_yaw = self.current_yaw_rel()
        self.mode = "translate_lock"
        self.translate_lock_direction = direction_name
        self.get_logger().info(
            f"enter translate_lock {direction_name}: "
            f"target=current {math.degrees(self.target_yaw):.1f} deg"
        )

    def cancel_assist(self, reason: str = ""):
        if self.mode != "manual":
            suffix = f": {reason}" if reason else ""
            self.get_logger().info(f"cancel assist -> manual{suffix}")
        self.mode = "manual"
        self.translate_lock_direction = ""

    def compute_rx_assist(self, kp: float, wz_max: float):
        yaw_rel = self.current_yaw_rel()
        err = wrap_pi(self.target_yaw - yaw_rel)

        wz_cmd = clamp(kp * err, -wz_max, wz_max)
        rx = -wz_cmd / self.gyro_speed_scale
        rx = clamp(rx, -self.rx_limit, self.rx_limit)
        return rx, err

    def current_dpad_direction(
        self,
        pressed: Set[int],
    ) -> Optional[Tuple[str, float, float]]:
        for button_id, name, lx, ly in DPAD_DIRECTIONS:
            if button_id in pressed:
                return name, lx, ly
        return None

    def on_controller(self, msg: Float32MultiArray):
        data = list(msg.data)

        if len(data) < 7:
            self.get_logger().warn(f"ignore controller packet: len={len(data)} < 7")
            return

        data = data[:7]
        rx_raw = float(data[5])
        ry = float(data[6])

        pressed = {
            button_id for button_id in MONITORED_BUTTONS
            if button_pressed(data, button_id)
        }
        rising = pressed - self.prev_buttons
        self.prev_buttons = pressed

        if BTN_LIO_ZERO in rising:
            self.set_zero()
            out = data
            self.pub.publish(Float32MultiArray(data=out))
            return

        assist_active = BTN_LIO_ASSIST in pressed
        if not assist_active:
            self.assist_suppressed_by_rx = False
            self.cancel_assist("LIO_ASSIST off")
            self.pub.publish(Float32MultiArray(data=data))
            return

        if abs(rx_raw) > self.manual_rx_cancel_deadzone:
            if not self.assist_suppressed_by_rx:
                self.get_logger().info(
                    "right stick moved: suppress assist until LIO_ASSIST toggles off"
                )
            self.assist_suppressed_by_rx = True
            self.cancel_assist("manual RX override")
            self.pub.publish(Float32MultiArray(data=data))
            return

        if self.assist_suppressed_by_rx:
            self.pub.publish(Float32MultiArray(data=data))
            return

        out = data.copy()

        if not self.has_odom or not self.has_zero:
            self.warn_no_odom_passthrough()
            self.pub.publish(Float32MultiArray(data=out))
            return

        for button_id, button_name, target_deg in TURN_TARGETS:
            if button_id in rising:
                self.get_logger().info(
                    f"{button_name} pressed in assist: turn to {target_deg:.1f} deg"
                )
                self.enter_turn_abs(target_deg)
                break

        if self.mode == "turn_abs":
            rx_assist, err = self.compute_rx_assist(self.kp_turn, self.wz_max_turn)

            out[3] = 0.0
            out[4] = 0.0
            out[6] = ry

            if abs(err) < self.yaw_tolerance:
                out[5] = 0.0
                self.mode = "manual"
                self.get_logger().info("turn_abs reached target -> manual")
            else:
                out[5] = rx_assist

            self.pub.publish(Float32MultiArray(data=out))
            return

        dpad_direction = self.current_dpad_direction(pressed)
        if dpad_direction is None:
            if self.mode == "translate_lock":
                self.cancel_assist("D-pad released")
            self.pub.publish(Float32MultiArray(data=out))
            return

        direction_name, lx_cmd, ly_cmd = dpad_direction
        if (
            self.mode != "translate_lock"
            or self.translate_lock_direction != direction_name
        ):
            self.enter_translate_lock(direction_name)

        if self.mode == "translate_lock":
            rx_assist, _ = self.compute_rx_assist(self.kp_hold, self.wz_max_hold)

            out[3] = lx_cmd
            out[4] = ly_cmd
            out[5] = rx_assist
            out[6] = ry

            self.pub.publish(Float32MultiArray(data=out))
            return

        self.pub.publish(Float32MultiArray(data=out))


def main():
    rclpy.init()
    node = LioDeckAssistNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
