import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.exceptions import RCLError
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

ODOMETRY_TIMEOUT = 0.5


class StraightLineNode(Node):
    """Drive forward until odometry reports the requested relative distance."""

    def __init__(self):
        super().__init__("straight_line")
        self.declare_parameter("target_distance", 1.0)
        self.declare_parameter("linear_speed", 0.15)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/odom")

        self.target_distance = float(self.get_parameter("target_distance").value)
        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value).strip()
        self.odom_topic = str(self.get_parameter("odom_topic").value).strip()
        self._validate_parameters()

        self._start_position = None
        self._position = None
        self._last_odom_time = None
        self.finished = False

        self._publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self._subscription = self.create_subscription(
            Odometry, self.odom_topic, self._on_odometry, odom_qos
        )
        self._timer = self.create_timer(1.0 / 20.0, self._on_timer)
        self.get_logger().info(
            f"Driving {self.target_distance:.3f} m at {self.linear_speed:.3f} m/s "
            f"using odometry from {self.odom_topic}"
        )
        self.get_logger().info(
            f"Waiting for first odometry message on {self.odom_topic}; robot remains stopped"
        )

    def _validate_parameters(self):
        if not math.isfinite(self.target_distance) or self.target_distance <= 0.0:
            raise ValueError("target_distance must be a finite value greater than zero")
        if not math.isfinite(self.linear_speed) or self.linear_speed <= 0.0:
            raise ValueError("linear_speed must be a finite value greater than zero")
        if not self.cmd_vel_topic:
            raise ValueError("cmd_vel_topic must not be empty")
        if not self.odom_topic:
            raise ValueError("odom_topic must not be empty")

    def _on_odometry(self, message):
        position = message.pose.pose.position
        self._position = (float(position.x), float(position.y))
        self._last_odom_time = time.monotonic()
        if self._start_position is None:
            self._start_position = self._position

    def _on_timer(self):
        if self.finished:
            return

        now = time.monotonic()
        if self._start_position is None:
            return
        if now - self._last_odom_time >= ODOMETRY_TIMEOUT:
            self.stop()
            self.finished = True
            self._timer.cancel()
            self.get_logger().error("Odometry timed out; stopping motion")
            return

        dx = self._position[0] - self._start_position[0]
        dy = self._position[1] - self._start_position[1]
        travelled = math.hypot(dx, dy)
        if travelled >= self.target_distance or math.isclose(
            travelled, self.target_distance, rel_tol=1e-9, abs_tol=1e-9
        ):
            self.stop()
            self.finished = True
            self._timer.cancel()
            self.get_logger().info(f"Reached target distance ({travelled:.3f} m)")
            return

        command = Twist()
        command.linear.x = self.linear_speed
        self._publisher.publish(command)

    def stop(self):
        """Publish a zero command; safe to call more than once."""
        try:
            if not self.context.ok():
                return False
            self._publisher.publish(Twist())
            return True
        except RCLError:
            return False


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = StraightLineNode()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except ValueError as error:
        print(f"Invalid straight_line parameter: {error}", file=sys.stderr)
    finally:
        try:
            if node is not None:
                node.stop()
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                try:
                    rclpy.shutdown()
                except RCLError:
                    pass


if __name__ == "__main__":
    main()
