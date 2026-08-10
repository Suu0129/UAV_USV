#!/usr/bin/python3
"""Map a USV-M1500 velocity command to port and starboard thrust commands.

All topic names are relative to the node namespace.  A standalone instance
therefore uses ``/usv_m1500/*`` by default, while launch files can remap the
node namespace to run one isolated controller per vessel.
"""

import json
import math
import threading
from typing import Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64, String


class UsvM1500DiffThrusterController(Node):
    """Convert body velocity commands into bounded differential thrust."""

    def __init__(self) -> None:
        # A launch-level ``__ns`` remap overrides this default namespace.
        super().__init__(
            'usv_m1500_diff_thruster_controller',
            namespace='usv_m1500',
        )

        self.declare_parameter('namespace', 'usv_m1500')
        self.declare_parameter('max_thrust', 80.0)
        self.declare_parameter('thrust_gain', 60.0)
        # The 1:1 model places the propeller centres at y = +/-0.38 m.
        self.declare_parameter('track_width', 0.76)
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('command_timeout', 0.5)
        # Jazzy's rclpy Node normally declares this automatically.  Retain a
        # fallback for environments where the time source does not do so.
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)

        self.configured_namespace = (
            self.get_parameter('namespace').get_parameter_value().string_value
        )
        self.max_thrust = self._positive_parameter('max_thrust')
        self.thrust_gain = self._positive_parameter('thrust_gain')
        self.track_width = self._positive_parameter('track_width')
        self.control_rate = self._positive_parameter('control_rate')
        self.command_timeout = self._positive_parameter('command_timeout')
        self._validate_namespace_parameter(self.configured_namespace)

        self._left_thrust = 0.0
        self._right_thrust = 0.0
        self._linear_x = 0.0
        self._angular_z = 0.0
        self._last_command_time = None
        self._timed_out = True
        self._lock = threading.Lock()

        self._left_publisher = self.create_publisher(
            Float64, 'left_thruster_cmd', 10
        )
        self._right_publisher = self.create_publisher(
            Float64, 'right_thruster_cmd', 10
        )
        self._debug_publisher = self.create_publisher(String, 'thruster_debug', 10)
        self._cmd_subscription = self.create_subscription(
            Twist, 'cmd_vel', self._cmd_vel_callback, 10
        )
        self._timer = self.create_timer(1.0 / self.control_rate, self._publish_commands)

        if self.configured_namespace != self.get_namespace().strip('/'):
            self.get_logger().info(
                "Parameter 'namespace' is '%s'; active ROS namespace is '%s'. "
                'Relative topics follow the active ROS namespace.'
                % (self.configured_namespace, self.get_namespace())
            )

        self.get_logger().info(
            'USV-M1500 differential controller ready in %s: '
            'track_width=%.3f m, thrust_gain=%.3f N/(m/s), '
            'max_thrust=%.3f N, rate=%.1f Hz, timeout=%.3f s'
            % (
                self.get_namespace(),
                self.track_width,
                self.thrust_gain,
                self.max_thrust,
                self.control_rate,
                self.command_timeout,
            )
        )

    def _positive_parameter(self, name: str) -> float:
        value = self.get_parameter(name).get_parameter_value().double_value
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(
                f"Parameter '{name}' must be a finite value greater than zero; "
                f'got {value!r}'
            )
        return value

    @staticmethod
    def _validate_namespace_parameter(namespace: str) -> None:
        if not namespace or not namespace.strip('/'):
            raise ValueError("Parameter 'namespace' must not be empty")
        if any(character.isspace() for character in namespace):
            raise ValueError("Parameter 'namespace' must not contain whitespace")

    def _cmd_vel_callback(self, message: Twist) -> None:
        linear_x = float(message.linear.x)
        angular_z = float(message.angular.z)
        if not math.isfinite(linear_x) or not math.isfinite(angular_z):
            self.get_logger().warning(
                'Ignoring cmd_vel containing a non-finite linear.x or angular.z'
            )
            return

        left_cmd = linear_x - angular_z * self.track_width / 2.0
        right_cmd = linear_x + angular_z * self.track_width / 2.0
        left_thrust = self._clamp(left_cmd * self.thrust_gain)
        right_thrust = self._clamp(right_cmd * self.thrust_gain)

        with self._lock:
            self._linear_x = linear_x
            self._angular_z = angular_z
            self._left_thrust = left_thrust
            self._right_thrust = right_thrust
            self._last_command_time = self.get_clock().now()
            self._timed_out = False

    def _clamp(self, thrust: float) -> float:
        return max(-self.max_thrust, min(self.max_thrust, thrust))

    def _current_commands(self) -> Tuple[float, float, float, float, bool, float]:
        now = self.get_clock().now()
        with self._lock:
            age = math.inf
            if self._last_command_time is not None:
                age = (now - self._last_command_time).nanoseconds / 1.0e9

            # A negative age can occur after a simulation clock reset.  Treat
            # it as stale so a command from the previous run cannot persist.
            stale = age < 0.0 or age > self.command_timeout
            if stale:
                self._left_thrust = 0.0
                self._right_thrust = 0.0

            newly_timed_out = stale and not self._timed_out
            self._timed_out = stale
            return (
                self._left_thrust,
                self._right_thrust,
                self._linear_x,
                self._angular_z,
                newly_timed_out,
                age,
            )

    def _publish_commands(self) -> None:
        (
            left_thrust,
            right_thrust,
            linear_x,
            angular_z,
            newly_timed_out,
            command_age,
        ) = self._current_commands()

        if newly_timed_out:
            self.get_logger().warning(
                'cmd_vel timeout after %.3f s; commanding zero thrust'
                % self.command_timeout
            )

        left_message = Float64()
        left_message.data = left_thrust
        self._left_publisher.publish(left_message)

        right_message = Float64()
        right_message.data = right_thrust
        self._right_publisher.publish(right_message)

        debug_message = String()
        debug_message.data = json.dumps(
            {
                'linear_x': linear_x,
                'angular_z': angular_z,
                'left_thrust_n': left_thrust,
                'right_thrust_n': right_thrust,
                'command_age_s': None if math.isinf(command_age) else command_age,
                'timed_out': self._timed_out,
            },
            separators=(',', ':'),
        )
        self._debug_publisher.publish(debug_message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = UsvM1500DiffThrusterController()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as error:
        if node is not None:
            node.get_logger().fatal(str(error))
        else:
            print(f'Invalid USV-M1500 controller configuration: {error}')
        raise
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except (KeyboardInterrupt, ExternalShutdownException):
                # ros2 launch may deliver SIGINT while rclpy is already
                # tearing down entities.  Shutdown is still complete.
                pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except (KeyboardInterrupt, ExternalShutdownException):
                pass


if __name__ == '__main__':
    main()
