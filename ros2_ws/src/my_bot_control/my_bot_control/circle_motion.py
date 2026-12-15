import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.exceptions import RCLError
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class CircleMotionNode(Node):
    """Publish a constant twist for a requested duration."""

    def __init__(self):
        super().__init__("circle_motion")
        self.declare_parameter("linear_speed", 0.15)
        self.declare_parameter("radius", 0.5)
        self.declare_parameter("duration", 21.0)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")

        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.radius = float(self.get_parameter("radius").value)
        self.duration = float(self.get_parameter("duration").value)
        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value).strip()
        self._validate_parameters()
        self.angular_speed = self.linear_speed / self.radius
        if not math.isfinite(self.angular_speed):
            raise ValueError("linear_speed / radius must be finite")

        self.finished = False
        self._start_time = time.monotonic()
        self._publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self._timer = self.create_timer(1.0 / 20.0, self._on_timer)
        self.get_logger().info(
            f"Driving in a circle for {self.duration:.3f} s at "
            f"{self.linear_speed:.3f} m/s on a {self.radius:.3f} m radius "
            f"({self.angular_speed:.3f} rad/s)"
        )

    def _validate_parameters(self):
        for name, value in (
            ("linear_speed", self.linear_speed),
            ("radius", self.radius),
            ("duration", self.duration),
        ):
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
        if self.linear_speed <= 0.0:
            raise ValueError("linear_speed must be greater than zero")
        if self.radius <= 0.0:
            raise ValueError("radius must be greater than zero")
        if self.duration <= 0.0:
            raise ValueError("duration must be greater than zero")
        if not self.cmd_vel_topic:
            raise ValueError("cmd_vel_topic must not be empty")

    def _on_timer(self):
        if time.monotonic() - self._start_time >= self.duration:
            self.stop()
            self.finished = True
            self._timer.cancel()
            self.get_logger().info("Circle motion duration completed")
            return

        command = Twist()
        command.linear.x = self.linear_speed
        command.angular.z = self.angular_speed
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
        node = CircleMotionNode()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    except ValueError as error:
        print(f"Invalid circle_motion parameter: {error}", file=sys.stderr)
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
