# -*- coding: utf-8 -*-
"""把 twoline_check 里的 overlay 拼成审阅大图（带文件名 / 解算值）。"""
import glob
import json
import os

from PIL import Image, ImageDraw, ImageFont

import twoline_calib as T

F = ImageFont.truetype(r"C:\Windows\Fonts\msyh.ttc", 11)


def sheet(paths, out, cols=4, tw=320, th=240):
    rows = (len(paths) + cols - 1) // cols
    im = Image.new("RGB", (cols * tw, rows * (th + 14)), (25, 25, 25))
    dr = ImageDraw.Draw(im)
    for i, p in enumerate(paths):
        t = Image.open(p).convert("RGB")
        t = t.resize((tw, th), Image.LANCZOS)
        r, c = divmod(i, cols)
        im.paste(t, (c * tw, r * (th + 14) + 14))
        dr.text((c * tw + 2, r * (th + 14) + 1), os.path.basename(p)[:44], font=F, fill=(255, 235, 120))
    im.save(out)
    print("saved", out, im.size)


def main():
    d = T.OUT_DIR
    ph = sorted(glob.glob(os.path.join(d, "photo__*.png")))
    print("photo overlays:", len(ph))
    dec = [p for p in ph if "decision__" in p]
    ref = [p for p in ph if "ref__" in p]
    sho = [p for p in ph if "shots__" in p]
    sheet(dec, os.path.join(d, "_review_decision.png"))
    sheet(sho + ref, os.path.join(d, "_review_ref.png"), cols=4)
    rd = sorted(glob.glob(os.path.join(d, "render__*.png")))
    print("render overlays:", len(rd))
    sheet(rd[:36], os.path.join(d, "_review_render_a.png"), cols=6, tw=320, th=240)
    sheet(rd[36:], os.path.join(d, "_review_render_b.png"), cols=6, tw=320, th=240)


main()
