"""Standalone (non-ROS-node) script: reads a rosbag2 recorded by
car_sim_bringup's sim.launch.py and plots the EKF-fused pose estimate
(/odometry/filtered) against simulator ground truth (/odometry_ground_truth),
the same way accuracy_logger does live, but after the fact from the bag.

Usage (inside the container, or anywhere rosbag2_py + rclpy are installed):
    ros2 run car_sim_analysis plot_bag --bag /workspace/results/bag_20260716_190000
"""

import argparse
import csv
import math
import os

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

GT_TOPIC = '/odometry_ground_truth'
EST_TOPIC = '/odometry/filtered'


def _open_reader(bag_path: str) -> rosbag2_py.SequentialReader:
    # storage_id='' lets rosbag2 read it from the bag's own metadata.yaml,
    # so this works whether it was recorded as sqlite3 or mcap.
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='')
    converter_options = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)
    return reader


def read_records(bag_path: str):
    """Replays the bag in timestamp order, mirroring accuracy_logger's live
    matching: each estimate sample is paired with the most recently seen
    ground-truth sample (zero-order hold)."""
    reader = _open_reader(bag_path)
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for topic in (GT_TOPIC, EST_TOPIC):
        if topic not in type_map:
            raise RuntimeError(
                f"Bag at {bag_path} has no '{topic}' topic. "
                f'Topics present: {sorted(type_map)}'
            )

    records = []
    latest_gt = None
    t0_ns = None

    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        if topic not in (GT_TOPIC, EST_TOPIC):
            continue
        if t0_ns is None:
            t0_ns = t_ns

        if topic == GT_TOPIC:
            latest_gt = deserialize_message(raw, Odometry)
            continue

        # topic == EST_TOPIC
        if latest_gt is None:
            continue
        est = deserialize_message(raw, Odometry)
        gt_pos = latest_gt.pose.pose.position
        est_pos = est.pose.pose.position
        err_x = est_pos.x - gt_pos.x
        err_y = est_pos.y - gt_pos.y
        records.append({
            't': (t_ns - t0_ns) * 1e-9,
            'gt_x': gt_pos.x, 'gt_y': gt_pos.y,
            'est_x': est_pos.x, 'est_y': est_pos.y,
            'err_x': err_x, 'err_y': err_y, 'err_2d': math.hypot(err_x, err_y),
        })

    return records


def write_outputs(records, out_dir: str, tag: str):
    if not records:
        raise RuntimeError('No matched estimate/ground-truth samples found in bag.')

    os.makedirs(out_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, f'{tag}_bagplot.csv')
    summary_path = os.path.join(out_dir, f'{tag}_bagplot_summary.txt')
    plot_path = os.path.join(out_dir, f'{tag}_bagplot.png')

    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
        writer.writeheader()
        writer.writerows(records)

    errors = [r['err_2d'] for r in records]
    rmse = math.sqrt(sum(e * e for e in errors) / len(errors))
    mean_err = sum(errors) / len(errors)
    max_err = max(errors)

    summary = (
        f'samples: {len(records)}\n'
        f'2D position error (fused estimate vs ground truth):\n'
        f'  mean: {mean_err:.4f} m\n'
        f'  rmse: {rmse:.4f} m\n'
        f'  max:  {max_err:.4f} m\n'
    )
    with open(summary_path, 'w') as f:
        f.write(summary)
    print(summary)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    ts = [r['t'] for r in records]
    gt_x = [r['gt_x'] for r in records]
    gt_y = [r['gt_y'] for r in records]
    est_x = [r['est_x'] for r in records]
    est_y = [r['est_y'] for r in records]
    err_2d = [r['err_2d'] for r in records]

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

    print(f'Wrote {csv_path}\nWrote {summary_path}\nWrote {plot_path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', required=True, help='Path to the rosbag2 directory')
    parser.add_argument(
        '--out-dir', default=None,
        help='Where to write the plot/CSV/summary (default: same directory as the bag)',
    )
    args = parser.parse_args()

    bag_path = os.path.normpath(args.bag)
    tag = os.path.basename(bag_path)
    out_dir = args.out_dir or os.path.dirname(bag_path) or '.'

    records = read_records(bag_path)
    write_outputs(records, out_dir, tag)


if __name__ == '__main__':
    main()
