#!/usr/bin/env python3
"""真机自主导航 5 次重复实验轨迹叠图 + 统计摘要（PIL 版）。"""
import csv, math, os, statistics, sys
from PIL import Image, ImageDraw, ImageFont

sys.stdout.reconfigure(encoding='utf-8')
# 本脚本放在 nav_20261208/ 内；地图（lab_final.pgm/yaml）在上一级目录，全部用相对路径定位
nav_dir = os.path.dirname(os.path.abspath(__file__))
base = os.path.dirname(nav_dir)
traj_dir = os.path.join(nav_dir, "nav_traj")

def load_csv(path):
    with open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))

def wilson_lb(k, n, z=1.95996):
    p = k / n
    denom = 1 + z*z/n
    center = p + z*z/(2*n)
    half = z * math.sqrt((p*(1-p) + z*z/(4*n)) / n)
    return (center - half) / denom

rows_open = load_csv(os.path.join(nav_dir, "nav_runs_open_1208.csv"))
rows_ret = load_csv(os.path.join(nav_dir, "nav_runs_return_1208.csv"))
print(f"Wilson 95% lower bound (5/5): {100*wilson_lb(5, 5):.1f}%")
print(f"Wilson 95% lower bound (9/9): {100*wilson_lb(9, 9):.1f}%")

meta = {}
for line in open(os.path.join(base, 'lab_final.yaml'), encoding='utf-8'):
    k, sep, v = line.partition(':')
    if sep:
        meta[k.strip()] = v.strip()
res = float(meta['resolution'])
ox, oy = [float(t) for t in meta['origin'].strip('[]').split(',')[:2]]
img = Image.open(os.path.join(base, 'lab_final.pgm')).convert('L')
w, h = img.size

# Crop central open area: x in [1.0, 7.2], y in [-6.2, 1.2]
cx0, cx1, cy0, cy1 = 1.0, 7.2, -6.2, 1.2
i0, i1 = max(0, int((cx0 - ox) / res)), min(w, int((cx1 - ox) / res))
j0, j1 = max(0, h - int((cy1 - oy) / res)), min(h, h - int((cy0 - oy) / res))
crop = img.crop((i0, j0, i1, j1))
cw, ch = crop.size
cox = ox + i0 * res
cymax = oy + (h - j0) * res
coy = cymax - ch * res

S = 8
ML, MT, MR, MB = 78, 86, 30, 96
W, H = cw * S + ML + MR, ch * S + MT + MB
lut = [232 if v == 205 else (255 if v > 205 else v) for v in range(256)]
m = crop.point(lut).resize((cw * S, ch * S), Image.NEAREST).convert('RGB')
canvas = Image.new('RGB', (W, H), 'white')
canvas.paste(m, (ML, MT))
dr = ImageDraw.Draw(canvas)
f_title = ImageFont.truetype('C:/Windows/Fonts/msyh.ttc', 24)
f_sub = ImageFont.truetype('C:/Windows/Fonts/msyh.ttc', 16)
f_tick = ImageFont.truetype('C:/Windows/Fonts/msyh.ttc', 15)

px = lambda x: ML + (x - cox) / res * S
py = lambda y: MT + (cymax - y) / res * S

for gx in range(int(math.ceil(cox)), int(math.floor(cox + cw*res)) + 1):
    dr.line([(px(gx), MT), (px(gx), MT + ch*S)], fill=(212, 214, 222), width=1)
    dr.text((px(gx) - 6, MT + ch*S + 6), str(gx), fill=(60, 60, 60), font=f_tick)
for gy in range(int(math.ceil(coy)), int(math.floor(cymax)) + 1):
    dr.line([(ML, py(gy)), (ML + cw*S, py(gy))], fill=(212, 214, 222), width=1)
    dr.text((ML - 34, py(gy) - 9), str(gy), fill=(60, 60, 60), font=f_tick)
dr.rectangle([ML, MT, ML + cw*S, MT + ch*S], outline=(110, 110, 110), width=1)
dr.text((ML + cw*S/2 - 20, MT + ch*S + 28), 'x (m)', fill=(60, 60, 60), font=f_tick)
dr.text((8, MT + ch*S/2 - 10), 'y (m)', fill=(60, 60, 60), font=f_tick)

# 0.25 m tolerance circle around B
gx, gy = 4.75, -1.75
r_tol = 0.25 / res * S
dr.ellipse([px(gx)-r_tol, py(gy)-r_tol, px(gx)+r_tol, py(gy)+r_tol], outline=(210, 60, 60), width=2)

# 4 B->A return trajectories
for i in range(1, 5):
    pts = [(float(r["x"]), float(r["y"])) for r in csv.DictReader(open(os.path.join(traj_dir, f"traj_open_B2A_r{i}.csv")))]
    for a, b in zip(pts, pts[1:]):
        dr.line([(px(a[0]), py(a[1])), (px(b[0]), py(b[1]))], fill=(165, 175, 195), width=2)

# 5 formal A->B trajectories
colors = [(14, 63, 140), (30, 115, 215), (0, 150, 136), (230, 126, 34), (192, 57, 43)]
for i in range(1, 6):
    pts = [(float(r["x"]), float(r["y"])) for r in csv.DictReader(open(os.path.join(traj_dir, f"traj_open_A2B_r{i}.csv")))]
    for a, b in zip(pts, pts[1:]):
        dr.line([(px(a[0]), py(a[1])), (px(b[0]), py(b[1]))], fill=colors[i-1], width=4)
    if pts:
        ex, ey = px(pts[-1][0]), py(pts[-1][1])
        dr.ellipse([ex-4, ey-4, ex+4, ey+4], fill=colors[i-1], outline='white', width=1)

# Mark A and B (offset B text right of the 0.25 m red circle)
ax, ay = px(3.75), py(-4.50)
dr.ellipse([ax-10, ay-10, ax+10, ay+10], fill=(20, 165, 70), outline='white', width=2)
dr.text((ax + 14, ay - 10), 'A (3.75, -4.50)', fill=(15, 120, 45), font=f_sub)

bx, by = px(4.75), py(-1.75)
dr.ellipse([bx-10, by-10, bx+10, by+10], fill=(200, 35, 35), outline='white', width=2)
dr.text((bx + r_tol + 10, by - 20), 'B (4.75, -1.75)', fill=(175, 25, 25), font=f_sub)
dr.text((bx + r_tol + 10, by + 4), '红圈：0.25 m 停车容差', fill=(175, 25, 25), font=f_tick)

# Legend box
lx0, ly0 = ML + 14, MT + 14
dr.rectangle([lx0, ly0, lx0 + 252, ly0 + 168], fill=(255, 255, 255), outline=(180, 185, 195), width=1)
dr.text((lx0 + 10, ly0 + 8), '轨迹图例（AMCL map 系）', fill=(30, 30, 30), font=f_tick)
for i in range(5):
    yy = ly0 + 34 + i * 21
    dr.line([(lx0 + 12, yy + 9), (lx0 + 40, yy + 9)], fill=colors[i], width=4)
    r = rows_open[i]
    dr.text((lx0 + 48, yy), f"A→B #{i+1}: {r['time_s']}s, e={r['distance_error_m']}m", fill=(40, 40, 40), font=f_tick)
yy = ly0 + 34 + 5 * 21
dr.line([(lx0 + 12, yy + 9), (lx0 + 40, yy + 9)], fill=(165, 175, 195), width=2)
dr.text((lx0 + 48, yy), "B→A 自动复位 (4次)", fill=(100, 105, 115), font=f_tick)

# Scale bar 1 m
sbx, sby = ML + cw*S - 1.0/res*S - 20, MT + ch*S - 30
dr.line([(sbx, sby), (sbx + 1.0/res*S, sby)], fill='black', width=5)
dr.text((sbx + 0.5/res*S - 14, sby - 24), '1 m', fill='black', font=f_tick)

dr.text((ML, 10), 'JetAuto 真机自主导航重复实验轨迹叠图（开阔区 A→B，N = 5）', fill=(20, 20, 20), font=f_title)
dr.text((ML, 48), 'AMCL + NavFn + DWB · 成功率 5/5 (100%) · 终点误差 0.235 ± 0.003 m · 用时 13.14 ± 0.19 s', fill=(80, 80, 80), font=f_sub)
dr.text((ML, H - 30), '注：轨迹为 AMCL 校正后的 map→base_footprint 位姿（5 Hz 采样）；5 次末点均稳定停在 0.25 m 容差圈边缘', fill=(90, 90, 90), font=f_tick)

out = os.path.join(nav_dir, "fig_real_nav_trajectories.png")
canvas.save(out)
print("saved", out, canvas.size)
