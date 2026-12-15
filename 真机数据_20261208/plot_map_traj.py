#!/usr/bin/env python3
"""真机建图数据出图：地图 + 里程计轨迹。用法：python -I plot_map_traj.py <数据目录>"""
import sys, os, math
from PIL import Image, ImageDraw, ImageFont

sys.stdout.reconfigure(encoding='utf-8')
data = sys.argv[1]

def load_font(size):
    for f in ('C:/Windows/Fonts/msyh.ttc', 'C:/Windows/Fonts/simhei.ttf', 'C:/Windows/Fonts/simsun.ttc'):
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()

meta = {}
for line in open(os.path.join(data, 'lab_final.yaml'), encoding='utf-8'):
    k, sep, v = line.partition(':')
    if sep:
        meta[k.strip()] = v.strip()
res = float(meta['resolution'])
ox, oy = [float(t) for t in meta['origin'].strip('[]').split(',')[:2]]
img = Image.open(os.path.join(data, 'lab_final.pgm')).convert('L')
w, h = img.size
ymax = oy + h * res
hist = img.histogram()
print('map %dx%d cells = %.2f x %.2f m ; free %.1f m2 ; occupied cells %d ; origin [%s, %s]' % (
    w, h, w * res, h * res, hist[254] * res * res, hist[0], ox, oy))

rows = []
for line in open(os.path.join(data, 'odom_track_1208.csv')):
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    p = line.split(',')
    rows.append((float(p[0]), float(p[1]), float(p[2]), float(p[3]), float(p[4])))
path, t_move = rows[-1][4], 0.0
for a, b in zip(rows, rows[1:]):
    if b[4] - a[4] > 1e-4:
        t_move += b[0] - a[0]
t0 = next(r[0] for r in rows if r[4] > 0.05)
print('track %d rows, %.0f s logged, path %.1f m, moving %.0f s, avg speed %.2f m/s, log started at stamp %.0f' % (
    len(rows), rows[-1][0] - rows[0][0], path, t_move, path / t_move if t_move else 0, t0))
print('bbox x[%.2f, %.2f] y[%.2f, %.2f] ; end x=%.2f y=%.2f yaw=%.0f deg' % (
    min(r[1] for r in rows), max(r[1] for r in rows), min(r[2] for r in rows), max(r[2] for r in rows),
    rows[-1][1], rows[-1][2], math.degrees(rows[-1][3])))

S = 6
ML, MT, MR, MB = 86, 78, 26, 58
W, H = w * S + ML + MR, h * S + MT + MB
lut = [232 if v == 205 else (255 if v > 205 else v) for v in range(256)]
m = img.point(lut).resize((w * S, h * S), Image.NEAREST).convert('RGB')
canvas = Image.new('RGB', (W, H), 'white')
canvas.paste(m, (ML, MT))
m.save(os.path.join(data, 'lab_map.png'))
d = ImageDraw.Draw(canvas)
f_title, f_note, f_tick = load_font(26), load_font(18), load_font(16)

def px(x): return ML + (x - ox) / res * S
def py(y): return MT + (ymax - y) / res * S

for gx in range(int(math.ceil(ox / 2.0)) * 2, int(math.floor((ox + w * res) / 2.0)) * 2 + 1, 2):
    d.line([(px(gx), MT), (px(gx), MT + h * S)], fill=(205, 205, 214), width=1)
    d.text((px(gx) - 8, MT + h * S + 8), '%d' % gx, fill=(60, 60, 60), font=f_tick)
for gy in range(int(math.ceil(oy / 2.0)) * 2, int(math.floor(ymax / 2.0)) * 2 + 1, 2):
    d.line([(ML, py(gy)), (ML + w * S, py(gy))], fill=(205, 205, 214), width=1)
    d.text((ML - 36, py(gy) - 10), '%d' % gy, fill=(60, 60, 60), font=f_tick)
d.rectangle([ML, MT, ML + w * S, MT + h * S], outline=(120, 120, 120), width=1)
d.text((ML + w * S / 2 - 24, H - 30), 'x (m)', fill=(60, 60, 60), font=f_tick)
d.text((8, MT + h * S / 2 - 10), 'y (m)', fill=(60, 60, 60), font=f_tick)

# 轨迹：里程计原始记录，只在地图范围内画
def inside(x, y): return ox <= x <= ox + w * res and oy <= y <= ymax
step = max(1, len(rows) // 4000)
prev = None
for r in rows[::step]:
    cur = (r[1], r[2])
    if prev and inside(*prev) and inside(*cur) and math.hypot(cur[0] - prev[0], cur[1] - prev[1]) < 0.3:
        d.line([(px(prev[0]), py(prev[1])), (px(cur[0]), py(cur[1]))], fill=(30, 90, 220), width=3)
    prev = cur
sx, sy = px(0), py(0)
d.ellipse([sx - 9, sy - 9, sx + 9, sy + 9], fill=(20, 170, 60), outline='white', width=2)
d.line([(sx, sy), (px(0.6), py(0))], fill=(20, 150, 50), width=4)
ex, ey = px(rows[-1][1]), py(rows[-1][2])
d.rectangle([ex - 8, ey - 8, ex + 8, ey + 8], fill=(220, 50, 40), outline='white', width=2)

d.text((ML, 10), 'JetAuto 真机 SLAM 建图与遥控建图轨迹（2026-12-08）', fill=(20, 20, 20), font=f_title)
d.text((ML, 46), 'slam_toolbox，分辨率 5 cm · 地图 %.1f m × %.1f m · 行驶 %.1f m · 有效移动 %.0f 分 %.0f 秒' % (
    w * res, h * res, path, t_move // 60, t_move % 60), fill=(90, 90, 90), font=f_note)
d.text((ML, H - 52), '蓝线：里程计轨迹（未做回环校正，与地图有漂移偏差，仅供示意）　绿点：起点（地图原点，箭头为初始朝向）　红块：终点　浅灰：未知区域', fill=(90, 90, 90), font=f_note)
bx2, by2 = ML + w * S - 2.0 / res * S - 16, MT + h * S - 34
d.line([(bx2, by2), (bx2 + 2.0 / res * S, by2)], fill='black', width=5)
d.text((bx2 + 2.0 / res * S / 2 - 26, by2 - 28), '2 m', fill='black', font=f_tick)

out = os.path.join(data, 'fig_map_trajectory.png')
canvas.save(out)
print('saved', out, canvas.size)
