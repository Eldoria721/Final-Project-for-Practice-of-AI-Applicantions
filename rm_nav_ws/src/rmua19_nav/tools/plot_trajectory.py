#!/usr/bin/env python3
"""把 record_trajectory.py 记录的轨迹画到静态地图上，输出 PNG（开题报告配图用）。

用法:
  python3 plot_trajectory.py --csv /tmp/traj.csv \
      --map maps/rmua19_field.yaml --out /tmp/traj.png \
      --start -3.5 -2.0 --goal 3.5 2.0
"""

import argparse
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from PIL import Image  # noqa: E402


def read_map(yaml_path):
    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)
    img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), cfg['image'])
    img = Image.open(img_path).convert('L')
    res = cfg['resolution']
    ox, oy = cfg['origin'][0], cfg['origin'][1]
    width_m = img.size[0] * res
    height_m = img.size[1] * res
    extent = [ox, ox + width_m, oy, oy + height_m]
    return img, extent


def read_csv(path):
    data = {'map': [], 'odom': []}
    with open(path) as f:
        for row in csv.DictReader(f):
            data[row['src']].append((float(row['x']), float(row['y'])))
    return data


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', required=True)
    parser.add_argument('--map', default=os.path.join(here, 'maps', 'rmua19_field.yaml'))
    parser.add_argument('--out', default='/tmp/trajectory.png')
    parser.add_argument('--start', nargs=2, type=float, default=None)
    parser.add_argument('--goal', nargs=2, type=float, default=None)
    args = parser.parse_args()

    img, extent = read_map(args.map)
    data = read_csv(args.csv)

    fig, ax = plt.subplots(figsize=(11, 8))
    ax.imshow(img, cmap='gray', extent=extent, origin='upper', alpha=0.85,
              vmin=0, vmax=255)
    if data['odom']:
        xs, ys = zip(*data['odom'])
        ax.plot(xs, ys, '--', color='tab:orange', lw=1.2,
                label='wheel odometry (odom frame)')
    if data['map']:
        xs, ys = zip(*data['map'])
        ax.plot(xs, ys, '-', color='tab:blue', lw=2.0,
                label='AMCL pose / driven trajectory (map frame)')
        ax.plot(xs[0], ys[0], 'o', color='lime', ms=12, mec='k',
                label='start')
        ax.plot(xs[-1], ys[-1], '*', color='red', ms=20, mec='k',
                label='final pose')
    if args.start:
        ax.plot(args.start[0], args.start[1], 's', color='green', ms=10,
                mfc='none', mew=2, label='A: start (spawn)')
    if args.goal:
        ax.plot(args.goal[0], args.goal[1], 'X', color='red', ms=16,
                label='B: goal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('RMUA19 Gazebo + LiDAR + AMCL + Nav2: autonomous A -> B navigation')
    ax.grid(alpha=0.3)
    ax.set_aspect('equal')
    ax.legend(loc='upper left', fontsize=8)
    fig.tight_layout()
    fig.savefig(args.out, dpi=140)
    print('saved %s (amcl samples=%d, odom samples=%d)'
          % (args.out, len(data['map']), len(data['odom'])))


if __name__ == '__main__':
    main()
