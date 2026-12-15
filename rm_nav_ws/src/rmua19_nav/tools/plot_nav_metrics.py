#!/usr/bin/env python3
"""把一次导航实验的时间序列画成 2x2 面板图（速度 / 到目标距离 / 定位偏差 / 航向）。

用法:
  python3 plot_nav_metrics.py --csv /tmp/traj_final.csv --out /tmp/nav_metrics.png --goal 3.5 2.0
"""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def load(path):
    d = {'map': [], 'odom': []}
    with open(path) as f:
        for r in csv.DictReader(f):
            d[r['src']].append((float(r['sim_time']), float(r['x']), float(r['y']),
                                float(r['yaw'])))
    return d


def interp(pts, t):
    if t <= pts[0][0]:
        return pts[0][1:]
    if t >= pts[-1][0]:
        return pts[-1][1:]
    for p, q in zip(pts, pts[1:]):
        if p[0] <= t <= q[0]:
            r = (t - p[0]) / (q[0] - p[0])
            return tuple(p[i] + r * (q[i] - p[i]) for i in (1, 2, 3))
    return pts[-1][1:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', required=True)
    ap.add_argument('--out', default='/tmp/nav_metrics.png')
    ap.add_argument('--goal', nargs=2, type=float, default=[3.5, 2.0])
    ap.add_argument('--reach_tol', type=float, default=0.15)
    args = ap.parse_args()

    d = load(args.csv)
    odom, amap = d['odom'], d['map']
    t0 = odom[0][0]
    to = [p[0] - t0 for p in odom]
    ao = [p[1:] for p in odom]

    # 速度
    sp_t, sp_v = [], []
    for p, q in zip(odom, odom[1:]):
        dt = q[0] - p[0]
        if dt > 1e-6:
            sp_t.append(q[0] - t0)
            sp_v.append(math.dist(p[1:3], q[1:3]) / dt)

    # 到目标距离
    dist = [math.dist(p[1:3], args.goal) for p in odom]

    # AMCL 与 odom 偏差
    dev_t = [p[0] - t0 for p in amap]
    dev_v = []
    for t, x, y, _ in amap:
        ox, oy, _ = interp(odom, t)
        dev_v.append(math.hypot(x - ox, y - oy))

    # 航向
    yaw_deg = [math.degrees(p[3]) for p in odom]

    fig, ax = plt.subplots(2, 2, figsize=(13, 8))

    ax[0][0].plot(sp_t, sp_v, color='tab:blue')
    ax[0][0].axhline(0.8, color='r', ls='--', lw=1, label='DWB max_vel_x = 0.8 m/s')
    ax[0][0].set_xlabel('time since motion start [s]')
    ax[0][0].set_ylabel('|v| [m/s]')
    ax[0][0].set_title('(a) linear speed (wheel odometry)')
    ax[0][0].legend(fontsize=8)
    ax[0][0].grid(alpha=0.3)

    ax[0][1].plot(to, dist, color='tab:green')
    ax[0][1].axhline(args.reach_tol, color='r', ls='--', lw=1,
                     label='goal checker xy tol = %.2f m' % args.reach_tol)
    reach_t = next((t for t, dd in zip(to, dist) if dd <= args.reach_tol), None)
    if reach_t is not None:
        ax[0][1].axvline(reach_t, color='k', ls=':', lw=1)
        ax[0][1].annotate('reach %.2f m @ %.1f s' % (args.reach_tol, reach_t),
                          xy=(reach_t, args.reach_tol),
                          xytext=(reach_t * 0.35, max(dist) * 0.45),
                          arrowprops=dict(arrowstyle='->'))
    ax[0][1].set_xlabel('time since motion start [s]')
    ax[0][1].set_ylabel('distance to goal [m]')
    ax[0][1].set_title('(b) distance to goal B (odom frame)')
    ax[0][1].legend(fontsize=8)
    ax[0][1].grid(alpha=0.3)

    ax[1][0].plot(dev_t, dev_v, 'o-', color='tab:red', ms=4)
    if dev_v:
        ax[1][0].axhline(sum(dev_v) / len(dev_v), color='k', ls='--', lw=1,
                         label='mean = %.3f m' % (sum(dev_v) / len(dev_v)))
        ax[1][0].legend(fontsize=8)
    ax[1][0].set_xlabel('time since motion start [s]')
    ax[1][0].set_ylabel('|AMCL - odom| [m]')
    ax[1][0].set_title('(c) localization vs wheel-odometry deviation (map frame)')
    ax[1][0].grid(alpha=0.3)

    ax[1][1].plot(to, yaw_deg, color='tab:purple')
    ax[1][1].axhline(0, color='k', ls=':', lw=1)
    ax[1][1].set_xlabel('time since motion start [s]')
    ax[1][1].set_ylabel('yaw [deg]')
    ax[1][1].set_title('(d) heading (wheel odometry)')
    ax[1][1].grid(alpha=0.3)

    fig.suptitle('RMUA19 + Nav2 autonomous A->B navigation: measured metrics')
    fig.tight_layout()
    fig.savefig(args.out, dpi=140)
    print('saved %s' % args.out)
    print('speed: mean %.3f max %.3f m/s | dist: start %.2f -> end %.3f m | '
          'AMCL-odom dev: mean %.3f max %.3f m'
          % (sum(sp_v) / len(sp_v), max(sp_v), dist[0], dist[-1],
             sum(dev_v) / len(dev_v), max(dev_v)))


if __name__ == '__main__':
    main()
