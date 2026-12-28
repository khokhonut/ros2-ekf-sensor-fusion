#!/usr/bin/env python3
"""Position RMSE of raw wheel odometry and EKF vs. Gazebo ground truth, from a rosbag2."""
import argparse

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

TOPICS = {'/ground_truth': 'Ground truth', '/wheel/odom': 'Raw odometry', '/ekf/odom': 'EKF'}


def load(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    data = {t: [] for t in TOPICS}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic in data:
            m = deserialize_message(raw, Odometry)
            t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec  # sim time
            p = m.pose.pose.position
            data[topic].append((t, p.x, p.y))
    out = {}
    for topic, rows in data.items():
        if not rows:
            raise SystemExit(f'No messages on {topic} in {path}')
        a = np.array(rows)
        out[topic] = a[np.argsort(a[:, 0])]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('-o', '--out', default='drift.png')
    args = ap.parse_args()
    d = load(args.bag)
    gt = d['/ground_truth']

    # Same time window for both estimators.
    t0 = max(a[0, 0] for a in d.values())
    t1 = min(a[-1, 0] for a in d.values())

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    ax1.plot(gt[:, 1], gt[:, 2], 'k', label='Ground truth')
    rmse = {}
    for topic in ('/wheel/odom', '/ekf/odom'):
        a = d[topic][(d[topic][:, 0] >= t0) & (d[topic][:, 0] <= t1)]
        ref = np.column_stack([np.interp(a[:, 0], gt[:, 0], gt[:, i]) for i in (1, 2)])
        err = np.linalg.norm(a[:, 1:] - ref, axis=1)
        rmse[topic] = np.sqrt(np.mean(err ** 2))
        label = f'{TOPICS[topic]} (RMSE {rmse[topic]:.3f} m)'
        ax1.plot(a[:, 1], a[:, 2], '--', label=TOPICS[topic])
        ax2.plot(a[:, 0] - t0, err, label=label)
        print(f'{label}, final error {err[-1]:.3f} m')
    seg = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1), 1:]
    length = np.linalg.norm(np.diff(seg, axis=0), axis=1).sum()
    gain = 100 * (1 - rmse['/ekf/odom'] / rmse['/wheel/odom'])
    print(f'Distance driven {length:.1f} m, RMSE reduction {gain:.1f} %')

    ax1.set(title='Trajectory', xlabel='x [m]', ylabel='y [m]', aspect='equal')
    ax2.set(title='Position error', xlabel='sim time [s]', ylabel='error [m]')
    for ax in (ax1, ax2):
        ax.grid(True)
        ax.legend()
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)


if __name__ == '__main__':
    main()
