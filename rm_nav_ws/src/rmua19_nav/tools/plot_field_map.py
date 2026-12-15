#!/usr/bin/env python3
"""绘制仿真场地 + 静态地图 + A/B 任务点示意图（开题报告用）。

用法: python3 plot_field_map.py --out /tmp/field_map.png --A -3.5 -2.0 --B 3.5 2.0
"""

import argparse
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
from PIL import Image  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generate_map_from_world import OBSTACLES, WALLS, ARENA_X, ARENA_Y  # noqa: E402

plt.rcParams['font.sans-serif'] = ['Noto Sans CJK HK', 'Noto Sans CJK SC',
                                   'Noto Sans CJK JP', 'AR PL UMing CN',
                                   'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=os.path.join(here, 'maps', 'rmua19_field.yaml'))
    ap.add_argument('--out', default='/tmp/field_map.png')
    ap.add_argument('--A', nargs=2, type=float, default=[-3.5, -2.0])
    ap.add_argument('--B', nargs=2, type=float, default=[3.5, 2.0])
    args = ap.parse_args()

    with open(args.map) as f:
        cfg = yaml.safe_load(f)
    img = Image.open(os.path.join(os.path.dirname(args.map), cfg['image'])).convert('L')
    res = cfg['resolution']
    ox, oy = cfg['origin'][0], cfg['origin'][1]
    extent = [ox, ox + img.size[0] * res, oy, oy + img.size[1] * res]

    fig, ax = plt.subplots(figsize=(12, 8))
    ax.imshow(img, cmap='gray', extent=extent, origin='upper', vmin=0, vmax=255,
              alpha=0.9)

    for name, cx, cy, sx, sy in WALLS + OBSTACLES:
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fill=False,
                               ec='tab:blue', lw=1.0, ls='--'))
    for name, cx, cy, sx, sy in OBSTACLES:
        ax.annotate('%s\n%.2f×%.2f m\n(%.2f, %.2f)' % (name, sx, sy, cx, cy),
                    xy=(cx, cy), xytext=(cx, cy + 0.62), ha='center', fontsize=7.5,
                    color='tab:blue',
                    arrowprops=dict(arrowstyle='-', lw=0.6, color='tab:blue'))

    ax.plot(*args.A, 'o', color='lime', ms=16, mec='k', label='A 点：起点（出生点）')
    ax.plot(*args.B, 'X', color='red', ms=18, mec='k', label='B 点：目标点')
    ax.annotate('A (%.2f, %.2f)' % tuple(args.A), xy=args.A,
                xytext=(args.A[0] - 0.1, args.A[1] - 0.75), fontsize=10, weight='bold')
    ax.annotate('B (%.2f, %.2f)' % tuple(args.B), xy=args.B,
                xytext=(args.B[0] - 1.9, args.B[1] + 0.35), fontsize=10, weight='bold')

    # 场地内尺寸标注
    ax.annotate('', xy=(-ARENA_X, -ARENA_Y - 0.35), xytext=(ARENA_X, -ARENA_Y - 0.35),
                arrowprops=dict(arrowstyle='<->', color='k', lw=1.2))
    ax.text(0, -ARENA_Y - 0.62, '场地内部 %.0f × %.0f m' % (2 * ARENA_X, 2 * ARENA_Y),
            ha='center', fontsize=10)

    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('RMUA19 仿真场地、静态地图与 A→B 任务点（地图 %d×%d px @%.3f m/px）'
                 % (img.size[0], img.size[1], res))
    ax.set_aspect('equal')
    ax.legend(loc='lower right', fontsize=9)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(args.out, dpi=140)
    print('saved %s' % args.out)


if __name__ == '__main__':
    main()
