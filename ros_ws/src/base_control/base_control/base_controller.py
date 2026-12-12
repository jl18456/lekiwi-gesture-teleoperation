"""LeKiwi base controller: gesture Twist -> hardware base commands."""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


def twist_to_base(linear_x, angular_z, max_linear, max_angular_rad,
                  forward_sign=1.0, turn_sign=1.0):
    if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
        return [0.0, 0.0, 0.0]
    v = max(-max_linear, min(max_linear, linear_x))
    w_rad = max(-max_angular_rad, min(max_angular_rad, angular_z))
    return [forward_sign * v, 0.0, turn_sign * math.degrees(w_rad)]


class BaseController(Node):
    def __init__(self):
        super().__init__("base_controller")
        self.declare_parameter("input_topic", "/gesture_test/base_velocity")
        self.declare_parameter("output_topic", "/base_commands")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("max_linear", 0.15)
        self.declare_parameter("max_angular_rad", 0.50)
        self.declare_parameter("accel", 0.30)
        self.declare_parameter("turn_accel_deg", 90.0)
        self.declare_parameter("watchdog", 0.30)
        self.declare_parameter("forward_sign", 1.0)
        self.declare_parameter("turn_sign", 1.0)

        p = self.get_parameter
        self.dry_run = p("dry_run").value
        self.rate = p("rate_hz").value
        self.max_linear = p("max_linear").value
        self.max_angular = p("max_angular_rad").value
        self.accel = p("accel").value
        self.turn_accel = p("turn_accel_deg").value
        self.watchdog = p("watchdog").value
        self.fwd_sign = p("forward_sign").value
        self.turn_sign = p("turn_sign").value

        self.twist = (0.0, 0.0)
        self.last_rx = None
        self.out = [0.0, 0.0, 0.0]
        self.last_log = 0.0

        self.create_subscription(Twist, p("input_topic").value, self.on_twist, 10)
        if not self.dry_run:
            self.pub = self.create_publisher(
                Float64MultiArray, p("output_topic").value, 10)

        self.dt = 1.0 / self.rate
        self.create_timer(self.dt, self.on_timer)

        mode = "DRY RUN (nothing reaches the motors)" if self.dry_run else "LIVE"
        self.get_logger().info(
            f"{mode} | in={p('input_topic').value} out={p('output_topic').value} | "
            f"max_linear={self.max_linear} m/s max_angular={self.max_angular} rad/s "
            f"watchdog={self.watchdog} s")

    def on_twist(self, msg):
        self.twist = (msg.linear.x, msg.angular.z)
        self.last_rx = self._now()

    def on_timer(self):
        now = self._now()
        fresh = self.last_rx is not None and (now - self.last_rx) <= self.watchdog
        tw = self.twist if fresh else (0.0, 0.0)

        target = twist_to_base(tw[0], tw[1], self.max_linear, self.max_angular,
                               self.fwd_sign, self.turn_sign)

        if target == [0.0, 0.0, 0.0]:
            self.out = [0.0, 0.0, 0.0]
        else:
            self.out = [
                self._ramp(self.out[0], target[0], self.accel * self.dt),
                self._ramp(self.out[1], target[1], self.accel * self.dt),
                self._ramp(self.out[2], target[2], self.turn_accel * self.dt),
            ]

        if self.dry_run:
            if now - self.last_log > 1.0:
                self.last_log = now
                self.get_logger().info(
                    f"DRY cmd=({tw[0]:+.3f}, {tw[1]:+.3f}) -> "
                    f"{[round(v, 3) for v in self.out]}"
                    f"{'' if fresh else '  [WATCHDOG]'}")
        else:
            self.pub.publish(Float64MultiArray(data=self.out))

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def _ramp(current, target, step):
        if target > current:
            return min(target, current + step)
        return max(target, current - step)


def main():
    rclpy.init()
    node = BaseController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
