import csv
import math
import os
from datetime import datetime

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class AccuracyLogger(Node):
    """Compares the EKF-fused pose estimate (/odometry/filtered) against
    simulator ground truth (/odometry_ground_truth) and, once the car has
    driven `target_distance_m` (or `run_duration_s` sim seconds have
    elapsed, whichever comes first -- the latter is just a safety cap),
    writes a per-timestep CSV plus a trajectory/error plot to the results
    directory.
    """

    RESULTS_DIR = '/workspace/results'

    def __init__(self):
        super().__init__('accuracy_logger')
        self.declare_parameter('run_duration_s', 120.0)
        # 0 (default) disables the distance-based stop and falls back to
        # run_duration_s alone.
        self.declare_parameter('target_distance_m', 0.0)
        # If set, used verbatim as the output filename timestamp (so it can
        # be matched up with a rosbag recorded over the same run); empty
        # string (default) falls back to a timestamp taken when results are
        # written.
        self.declare_parameter('run_tag', '')

        self._run_duration_s = float(
            self.get_parameter('run_duration_s').get_parameter_value().double_value
        )
        self._target_distance_m = float(
            self.get_parameter('target_distance_m').get_parameter_value().double_value
        )
        self._run_tag = self.get_parameter('run_tag').get_parameter_value().string_value

        self._latest_gt = None
        self._prev_gt_xy = None
        self._cum_distance_m = 0.0
        self._records = []
        self._start_time = None
        self._finished = False

        self.create_subscription(
            Odometry, '/odometry_ground_truth', self._on_ground_truth, 10
        )
        self.create_subscription(
            Odometry, '/odometry/filtered', self._on_filtered, 10
        )
        self.create_timer(1.0, self._check_timeout)

        self.get_logger().info(
            f'accuracy_logger started, run_duration_s={self._run_duration_s}, '
            f'target_distance_m={self._target_distance_m}'
        )

    def _on_ground_truth(self, msg: Odometry):
        if self._start_time is None:
            self._start_time = self.get_clock().now()
        pos = msg.pose.pose.position
        if self._prev_gt_xy is not None:
            self._cum_distance_m += math.hypot(
                pos.x - self._prev_gt_xy[0], pos.y - self._prev_gt_xy[1]
            )
        self._prev_gt_xy = (pos.x, pos.y)
        self._latest_gt = msg

    def _on_filtered(self, msg: Odometry):
        if self._latest_gt is None or self._finished:
            return
        t = self.get_clock().now()
        gt = self._latest_gt.pose.pose.position
        est = msg.pose.pose.position
        err_x = est.x - gt.x
        err_y = est.y - gt.y
        err_2d = math.hypot(err_x, err_y)
        self._records.append({
            't': t.nanoseconds * 1e-9,
            'gt_x': gt.x, 'gt_y': gt.y,
            'est_x': est.x, 'est_y': est.y,
            'err_x': err_x, 'err_y': err_y, 'err_2d': err_2d,
        })

    def _check_timeout(self):
        if self._finished or self._start_time is None:
            return
        elapsed_s = (self.get_clock().now() - self._start_time).nanoseconds * 1e-9
        distance_done = (
            self._target_distance_m > 0.0 and self._cum_distance_m >= self._target_distance_m
        )
        if elapsed_s >= self._run_duration_s or distance_done:
            self._finished = True
            self._write_results()
            rclpy.shutdown()

    def _write_results(self):
        if not self._records:
            self.get_logger().warn('No records collected, nothing to write.')
            return

        os.makedirs(self.RESULTS_DIR, exist_ok=True)
        timestamp = self._run_tag or datetime.now().strftime('%Y%m%d_%H%M%S')
        csv_path = os.path.join(self.RESULTS_DIR, f'run_{timestamp}.csv')
        summary_path = os.path.join(self.RESULTS_DIR, f'run_{timestamp}_summary.txt')
        plot_path = os.path.join(self.RESULTS_DIR, f'run_{timestamp}_plot.png')

        with open(csv_path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(self._records[0].keys()))
            writer.writeheader()
            writer.writerows(self._records)

        errors = [r['err_2d'] for r in self._records]
        rmse = math.sqrt(sum(e * e for e in errors) / len(errors))
        max_err = max(errors)
        mean_err = sum(errors) / len(errors)

        summary = (
            f'samples: {len(self._records)}\n'
            f'path length (ground truth): {self._cum_distance_m:.1f} m\n'
            f'2D position error (fused estimate vs ground truth):\n'
            f'  mean: {mean_err:.4f} m\n'
            f'  rmse: {rmse:.4f} m\n'
            f'  max:  {max_err:.4f} m\n'
        )
        with open(summary_path, 'w') as f:
            f.write(summary)
        self.get_logger().info('\n' + summary)

        try:
            self._write_plot(plot_path)
        except Exception as exc:  # matplotlib/backend issues shouldn't lose the CSV
            self.get_logger().warn(f'Could not generate plot: {exc}')

        self.get_logger().info(f'Results written to {csv_path}')

    def _write_plot(self, plot_path):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt

        t0 = self._records[0]['t']
        ts = [r['t'] - t0 for r in self._records]
        gt_x = [r['gt_x'] for r in self._records]
        gt_y = [r['gt_y'] for r in self._records]
        est_x = [r['est_x'] for r in self._records]
        est_y = [r['est_y'] for r in self._records]
        err_2d = [r['err_2d'] for r in self._records]

        fig, (ax_traj, ax_err) = plt.subplots(1, 2, figsize=(12, 5))

        ax_traj.plot(gt_x, gt_y, label='ground truth', linewidth=2)
        ax_traj.plot(est_x, est_y, label='EKF fused (IMU+GNSS)', linestyle='--')
        ax_traj.set_xlabel('x (m)')
        ax_traj.set_ylabel('y (m)')
        ax_traj.set_title('Trajectory')
        ax_traj.axis('equal')
        ax_traj.legend()

        ax_err.plot(ts, err_2d)
        ax_err.set_xlabel('time (s)')
        ax_err.set_ylabel('2D position error (m)')
        ax_err.set_title('Fused estimate error vs ground truth')

        fig.tight_layout()
        fig.savefig(plot_path, dpi=150)
        plt.close(fig)


def main(args=None):
    rclpy.init(args=args)
    node = AccuracyLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
