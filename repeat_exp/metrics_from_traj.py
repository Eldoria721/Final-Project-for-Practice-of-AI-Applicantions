#!/usr/bin/env python3
"""从 record_trajectory.py 输出的 CSV 计算单轮实验指标，输出一行 JSON。

用法:
  python3 metrics_from_traj.py --csv /tmp/traj_1.csv --goal 3.5 2.0 --run 1 --success 1
"""
import argparse, csv, json, math

def load(path):
    d = {'map': [], 'odom': []}
    with open(path) as f:
        for r in csv.DictReader(f):
            d[r['src']].append((float(r['sim_time']), float(r['x']),
                                float(r['y']), float(r['yaw'])))
    return d

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', required=True)
    ap.add_argument('--goal', nargs=2, type=float, required=True)
    ap.add_argument('--run', type=int, default=0)
    ap.add_argument('--success', type=int, default=0,
                    help='1 表示 action 返回 SUCCEEDED')
    args = ap.parse_args()

    d = load(args.csv)
    gx, gy = args.goal
    out = {'run': args.run, 'success': bool(args.success), 'csv': args.csv}

    odom = d['odom']
    if odom:
        L = sum(math.hypot(b[1]-a[1], b[2]-a[2]) for a, b in zip(odom, odom[1:]))
        fx, fy = odom[-1][1], odom[-1][2]
        ef = math.hypot(fx-gx, fy-gy)
        t0 = odom[0][0]
        reach = None
        for t, x, y, _ in odom:
            if math.hypot(x-gx, y-gy) <= 0.15:
                reach = t - t0
                break
        out['odom_path_len_m'] = round(L, 3)
        out['odom_final_error_m'] = round(ef, 4)
        out['odom_end'] = [round(fx, 4), round(fy, 4), round(odom[-1][3], 4)]
        out['reach_015m_s'] = None if reach is None else round(reach, 2)
        out['odom_samples'] = len(odom)
    else:
        out['odom_path_len_m'] = None
        out['odom_final_error_m'] = None

    amap = d['map']
    if amap:
        ax, ay = amap[-1][1], amap[-1][2]
        out['amcl_final_error_m'] = round(math.hypot(ax-gx, ay-gy), 4)
        out['amcl_end'] = [round(ax, 4), round(ay, 4), round(amap[-1][3], 4)]
        out['amcl_samples'] = len(amap)
    else:
        out['amcl_final_error_m'] = None

    print(json.dumps(out, ensure_ascii=False))

if __name__ == '__main__':
    main()
