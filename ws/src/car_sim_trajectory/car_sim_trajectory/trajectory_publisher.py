import math
import random

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TrajectoryPublisher(Node):
    """Publishes /cmd_vel for a smooth, randomly generated non-linear path:
    constant forward speed, curvature = a sum of a handful of sinusoids with
    random period/phase/amplitude (bounded so their sum never exceeds
    ANGULAR_AMPLITUDE_RAD_S). Summing several incommensurate periods keeps
    the path from ever exactly repeating while remaining C-infinity smooth
    (no steering discontinuities). Stops the car once it has driven
    `target_distance_m` (measured by commanded speed * elapsed time, which
    is accurate here since forward speed is constant regardless of turning).
    """

    LINEAR_SPEED_MPS = 1.5
    ANGULAR_AMPLITUDE_RAD_S = 0.3
    PUBLISH_RATE_HZ = 20.0
    NUM_HARMONICS = 4
    MIN_PERIOD_S = 15.0
    MAX_PERIOD_S = 70.0

    def __init__(self):
        super().__init__('trajectory_publisher')
        self.declare_parameter('target_distance_m', 1300.0)
        # -1 (default) picks an unpredictable seed so every run drives a
        # different path; set >=0 to reproduce a specific path.
        self.declare_parameter('random_seed', -1)

        self._target_distance_m = float(
            self.get_parameter('target_distance_m').get_parameter_value().double_value
        )
        seed_param = self.get_parameter('random_seed').get_parameter_value().integer_value
        self._seed = (
            seed_param if seed_param >= 0 else random.SystemRandom().randrange(2**31)
        )

        rng = random.Random(self._seed)
        # Random positive weights normalized to sum to 1, so the harmonics'
        # amplitudes sum to exactly ANGULAR_AMPLITUDE_RAD_S -- that bounds
        # the worst-case (all-peaks-aligned) combined angular velocity to
        # the same limit the old single-sine trajectory used.
        weights = [rng.random() for _ in range(self.NUM_HARMONICS)]
        weight_total = sum(weights)
        self._harmonics = [
            (
                self.ANGULAR_AMPLITUDE_RAD_S * w / weight_total,
                rng.uniform(self.MIN_PERIOD_S, self.MAX_PERIOD_S),
                rng.uniform(0.0, 2.0 * math.pi),
            )
            for w in weights
        ]

        self.get_logger().info(
            f'target_distance_m={self._target_distance_m}, random_seed={self._seed}, '
            f'harmonics (amplitude_rad_s, period_s, phase_rad)={self._harmonics}'
        )

        self._pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # Deliberately not captured here: with use_sim_time, get_clock().now()
        # in __init__ runs before the executor is spinning and has processed
        # this node's first /clock message, so it would silently read back 0
        # -- inflating every later elapsed_s (and therefore the commanded
        # distance) by however much sim time had already passed by the first
        # timer callback. Captured lazily on the first _on_timer call
        # instead, by which point the clock is guaranteed to have started
        # (the sim-time timer couldn't have fired otherwise).
        self._start_time = None
        self._distance_reached = False
        self._timer = self.create_timer(1.0 / self.PUBLISH_RATE_HZ, self._on_timer)

    def _on_timer(self):
        if self._start_time is None:
            self._start_time = self.get_clock().now()
        elapsed_s = (self.get_clock().now() - self._start_time).nanoseconds * 1e-9
        distance_travelled_m = self.LINEAR_SPEED_MPS * elapsed_s

        msg = Twist()
        if distance_travelled_m >= self._target_distance_m:
            if not self._distance_reached:
                self._distance_reached = True
                self.get_logger().info(
                    f'Target distance {self._target_distance_m:.1f} m reached after '
                    f'{elapsed_s:.1f} s, stopping.'
                )
            # msg is left as the zero Twist -> car stops.
        else:
            msg.linear.x = self.LINEAR_SPEED_MPS
            msg.angular.z = sum(
                amplitude * math.sin(2.0 * math.pi * elapsed_s / period + phase)
                for amplitude, period, phase in self._harmonics
            )
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
