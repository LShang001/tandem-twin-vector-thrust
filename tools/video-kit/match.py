"""@file match.py @module 技术视频 / 跨媒介配准
@brief 用对位台导出的参数，将两张静帧或两组有序帧合成为无声扫描过渡。
@details 先铺满居中，再围绕画布中心变换 B。输入可为图片或从 0 编号的 PNG 帧。
         输出为新建目录中的连续 PNG。输入顺序、运动方向、露边由剪辑者复核。
@theory N/A。@ref motion/match.html，Pillow Image.transform 逆仿射映射
@frame 左上为原点，x 向右，y 向下。@units px、角度 °、帧、fps
"""
import argparse
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageFilter, ImageOps

import video


def validate(doc):
    """拒绝错用其他画幅的参数，避免静默改变中心。"""
    if doc.get("format") != "match-v1" or doc.get("size") != [1920, 864]:
        raise ValueError("需要对位台的 match-v1 参数")
    limits = {"x": (-1920, 1920), "y": (-864, 864), "scale": (.1, 6),
              "angle": (-180, 180), "fps": (1, 120), "length": (2, 120)}
    for key, (lo, hi) in limits.items():
        if type(doc[key]) not in (float, int) or not lo <= doc[key] <= hi:
            raise ValueError(f"{key} 超出范围")
    video.integer(doc["length"], "长度", 2)


def place(image, config, moving):
    """和页面约定一致，B 先居中裁切，缩放、顺时针旋转后再平移。"""
    w, h = config["size"]
    image = ImageOps.exif_transpose(image).convert("RGBA")
    image = ImageOps.fit(image, (w, h), method=Image.Resampling.LANCZOS)
    if moving:
        x, y = w / 2 + config["x"], h / 2 + config["y"]
        theta = math.radians(config["angle"])
        a, b = math.cos(theta)/config["scale"], math.sin(theta)/config["scale"]
        # @formula p_in = C + R(−θ)·(p_out − C − Δ)/s，Pillow 使用目标到源的逆映射。
        inv = (a, b, w/2-a*x-b*y, -b, a, h/2+b*x-a*y)
        image = image.transform((w, h), Image.Transform.AFFINE, inv, Image.Resampling.BICUBIC)
    base = Image.new("RGB", (w, h), (5, 9, 14))
    base.paste(image, mask=image.getchannel("A"))
    return base


def wipe(a, b, progress, warm=False):
    """保留纯 A 和纯 B 两个端点，扫线越界时只取有效像素区。"""
    if a.size != b.size or not 0 <= progress <= 1:
        raise ValueError("两幅画面要等大，进度须在 0 到 1 之间")
    if progress == 0 or progress == 1:
        return (a if progress == 0 else b).copy()
    w, h = a.size
    t = progress * progress * (3 - 2 * progress)
    border = round((-170 + 2310 * t) * w / 1920)
    y, x = np.ogrid[:h, :w]
    dist = x + .19 * (y-h/2) - border
    pixels = np.where((dist < 0)[:, :, None], np.asarray(b), np.asarray(a))
    band = (dist >= -102) & (dist <= -2)
    if band.any():
        edge = b.convert("L").filter(ImageFilter.FIND_EDGES).filter(ImageFilter.MaxFilter(3))
        pixels[band] = np.clip(.52*pixels[band] + .56*np.asarray(edge)[band, None] + 4, 0, 255)
    glow = .51*np.exp(-np.abs(dist)*.051) + .82*(np.abs(dist) < 2)
    color = (255, 131, 50) if warm else (84, 234, 255)
    return Image.fromarray(np.minimum(255, pixels + glow[:, :, None] * color).astype(np.uint8))


def sources(path, n):
    """单文件保持静止，目录只接受连续的 0000.png 到末帧。"""
    if path.is_file():
        return [path] * n
    files = [path / f"{i:04}.png" for i in range(n)]
    for frame in files:
        if not frame.is_file():
            raise ValueError(f"缺少输入 {frame}")
    return files


def export(config, first, second, out, warm=False):
    """顺序读帧，静图在同一镜头只做一次变换。"""
    validate(config)
    n = config["length"]
    paths = [sources(p, n) for p in (first, second)]
    out.mkdir(parents=True, exist_ok=False)
    pair = [None, None]
    for i in range(n):
        for j, frames in enumerate(paths):
            if not i or frames[i-1] != frames[i]:
                with Image.open(frames[i]) as image:
                    pair[j] = place(image, config, j == 1)
        wipe(*pair, i/(n-1), warm).save(out / f"{i:04}.png", compress_level=2)
    video.save(out / "match.json", dict(config, warm=warm))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("params", "a", "b", "out"):
        parser.add_argument("--"+name, type=Path, required=True)
    parser.add_argument("--warm", action="store_true", help="用橙色扫线")
    args = parser.parse_args()
    try:
        doc = video.load(args.params)
        export(doc, args.a, args.b, args.out, args.warm or doc.get("warm", False))
        print(f"完成 {doc['length']} 帧，按 {doc['fps']} fps 导入剪辑软件。")
        return 0
    except (ValueError, OSError, KeyError, TypeError, AttributeError) as exc:
        print(f"无法生成过渡。{exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

