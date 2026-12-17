#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""shot.py - 抓取实验运行画面并保存为 PNG（适配 Ubuntu 22.04 Wayland/Xwayland）。

背景：本机为 GNOME/Wayland 会话，X 根窗口无法用 `xwd -root` 抓取（BadMatch）；
而 RViz / Gazebo / turtlesim / rqt 等 Qt 程序运行在 Xwayland 下，它们的窗口
本身可以被 `xwd -id <窗口ID>` 正常抓取，因此本脚本按窗口标题截图。

另外 xwd 生成的 .xwd 文件带 256 个 colormap 表项（即使 TrueColor 也会写），
PIL 的 XwdImagePlugin 会因此无法识别，所以这里自己解析 XWD 头部再解码像素。

用法：
    python3 shot.py --list                                # 列出可截图的窗口
    python3 shot.py out.png --window "Turtle"             # 抓标题含 Turtle 的窗口
    python3 shot.py out.png --window "RViz" --scale 2     # 缩小 2 倍保存
"""

import os
import re
import struct
import subprocess
import sys

from PIL import Image


def list_windows(display=":0"):
    out = subprocess.run(
        ["xwininfo", "-root", "-tree", "-display", display],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
    ).stdout.decode("utf-8", "replace")
    wins = []
    for line in out.splitlines():
        m = re.match(r'\s*(0x[0-9a-fA-F]+)\s+"(.*?)":\s+\(.*?\)\s+(\d+)x(\d+)', line)
        if not m:
            continue
        wid, title, w, h = m.group(1), m.group(2), int(m.group(3)), int(m.group(4))
        if w > 100 and h > 100 and title:
            wins.append((wid, title, w, h))
    return wins


def capture_xwd(wid, display=":0"):
    tmp = "/tmp/_shot_%s.xwd" % wid.replace("0x", "")
    r = subprocess.run(["xwd", "-display", display, "-id", wid, "-out", tmp],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if r.returncode != 0 or not os.path.exists(tmp) or os.path.getsize(tmp) == 0:
        sys.stderr.write(r.stderr.decode("utf-8", "replace"))
        return None
    return tmp


def xwd_to_image(path):
    """解析 XWD 文件，返回 PIL.Image（RGB）。"""
    d = open(path, "rb").read()
    f = struct.unpack(">25I", d[:100])
    (hdr, ver, fmt, depth, w, h, xoff, byte_order, bunit, bbit, bpad, bpp,
     bpl, vclass, rmask, gmask, bmask, bits_rgb, cmap_entries, ncolors,
     win_w, win_h, win_x, win_y, bdr) = f
    data = d[hdr + ncolors * 12:]

    if fmt == 2 and bpp == 32:
        # TrueColor 32bpp：按字节序还原 BGRX / XRGB
        mode = "BGRX" if byte_order == 0 else "XRGB"
        return Image.frombytes("RGB", (w, h), data, "raw", mode, bpl)
    if fmt == 2 and bpp == 24:
        mode = "BGR" if byte_order == 0 else "RGB"
        return Image.frombytes("RGB", (w, h), data, "raw", mode, bpl)
    if fmt == 2 and bpp == 16:
        # 5-6-5 打包像素
        rows = []
        for y in range(h):
            row = data[y * bpl: y * bpl + w * 2]
            px = []
            for x in range(0, len(row), 2):
                v = row[x] | (row[x + 1] << 8) if byte_order == 0 else (row[x] << 8) | row[x + 1]
                r = (v >> 11) & 0x1F
                g = (v >> 5) & 0x3F
                b = v & 0x1F
                px.append((r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2))
            rows.append(px)
        im = Image.new("RGB", (w, h))
        im.putdata([p for row in rows for p in row])
        return im
    # 其他格式回退给 PIL
    import io
    return Image.open(io.BytesIO(d)).convert("RGB")


def main():
    args = sys.argv[1:]
    display = ":0"
    if "--display" in args:
        display = args[args.index("--display") + 1]
    scale = 1
    if "--scale" in args:
        scale = int(args[args.index("--scale") + 1])

    if "--list" in args:
        for wid, title, w, h in list_windows(display):
            print("%s  %-45s %dx%d" % (wid, title, w, h))
        return 0

    if not args or args[0].startswith("--"):
        print(__doc__)
        return 2
    out = args[0]

    wins = list_windows(display)
    if "--window" in args:
        pat = args[args.index("--window") + 1].lower()
        wins = [x for x in wins if pat in x[1].lower()]
    if not wins:
        print("ERROR: 没有找到可截图的窗口")
        return 1

    # 同一标题可能有多个窗口（主窗口 + 面板），取面积最大的那个
    wins.sort(key=lambda w: w[2] * w[3], reverse=True)
    wid, title = wins[0][0], wins[0][1]
    tmp = capture_xwd(wid, display)
    if tmp is None:
        print("ERROR: xwd 抓取窗口 %s (%s) 失败" % (wid, title))
        return 1

    im = xwd_to_image(tmp)
    if scale > 1:
        im = im.resize((im.size[0] // scale, im.size[1] // scale))
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    im.save(out)
    os.remove(tmp)
    print("saved %s  window='%s' id=%s size=%dx%d"
          % (out, title, wid, im.size[0], im.size[1]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
