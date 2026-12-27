#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Bernhard Scholz
"""Crop a render to its content: remove the uniform background border (the colour of the corner pixel),
keep a margin. usage: python tools/autocrop.py image.png [--margin 30]"""
import argparse

from PIL import Image, ImageChops

ap = argparse.ArgumentParser()
ap.add_argument("image"); ap.add_argument("--margin", type=int, default=30)
a = ap.parse_args()
im = Image.open(a.image).convert("RGB")
bg = Image.new("RGB", im.size, im.getpixel((0, 0)))
diff = ImageChops.difference(im, bg).convert("L").point(lambda v: 255 if v > 12 else 0)
box = diff.getbbox()
if box:
    m = a.margin
    box = (max(0, box[0] - m), max(0, box[1] - m), min(im.width, box[2] + m), min(im.height, box[3] + m))
    im.crop(box).save(a.image)
