#!/usr/bin/env python3
"""Render the faint campus image behind the page header.

An oblique view of the campus point cloud (static/cloud/campus_xyz_u16.bin, from build_cloud.py), seen from the
south-west, in soft greys shaded by height above the ground, with the five ground-truth paths
(static/data/trajectories.json, every pose) drawn faintly over it in muted payload colours, so they do not compete with the
title. Each image is drawn on its theme's page colour (--surface in site.css), which keeps the file small; the page
fades it further with CSS.

Writes static/images/head_cloud.webp (grey points for the light theme) and static/images/head_cloud_dark.webp
(light points for the dark theme). Needs numpy and Pillow:

    python3 tools/build_head_image.py [--out DIR]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
CLOUD = ROOT / "static" / "cloud"
DATA = ROOT / "static" / "data"

WIDTH, HEIGHT = 2000, 640
SUPER = 2                       # render at twice the size, then downsample
NORTH = np.array([0.718, 0.686])  # map-frame direction of north (fit of the GT to the georeferenced paths)
AZIMUTH_DEG = 45.0              # turn the view this far east of due north, so the campus spans the width
ELEVATION_DEG = 28.0            # camera pitch below the horizon
FOV_DEG = 30.0
DISTANCE_M = 1000.0
CENTER_SHIFT = (-15.0, 100.0)     # look-at point relative to the path centroid, (east, north) metres
HEIGHT_SPAN_M = 30.0            # height that reaches the darkest grey
PATH_SATURATION = 0.45          # payload colours mixed this much with the grey of the points (1 = full colour)
PATH_WIDTH = 2                  # path width in output pixels
THEMES = {
    # name: (page colour, ground grey, roof grey) as 0..255, path alpha (0 leaves the paths out)
    "head_cloud": ((246, 245, 242), (196, 195, 189), (112, 111, 106), 130),
    "head_cloud_dark": ((20, 20, 19), (92, 92, 88), (205, 204, 198), 130),
}


def load_cloud() -> tuple[np.ndarray, dict]:
    meta = json.loads((CLOUD / "campus_meta.json").read_text())
    q = np.fromfile(CLOUD / "campus_xyz_u16.bin", dtype="<u2").reshape(-1, 3).astype(np.float64)
    lo = np.array(meta["bbox_min"])
    hi = np.array(meta["bbox_max"])
    return lo + q / 65535.0 * (hi - lo), meta


def camera(center: np.ndarray):
    """World (east, north, up) -> camera axes for a view from the south-west, looking at center."""
    az = np.radians(AZIMUTH_DEG)
    el = np.radians(ELEVATION_DEG)
    fwd = np.array([np.sin(az) * np.cos(el), np.cos(az) * np.cos(el), -np.sin(el)])
    eye = center - fwd * DISTANCE_M
    right = np.cross(fwd, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    W, H = WIDTH * SUPER, HEIGHT * SUPER
    f = (W / 2) / np.tan(np.radians(FOV_DEG) / 2)

    def project(p: np.ndarray):
        d = p - eye
        zc = d @ fwd
        u = W / 2 + f * (d @ right) / zc
        v = H / 2 - f * (d @ up) / zc
        return u, v, zc

    return project


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, default=ROOT / "static" / "images")
    args = ap.parse_args()

    xyz, meta = load_cloud()
    a, b, c = meta["ground_plane"]
    traj = json.loads((DATA / "trajectories.json").read_text())["payloads"]
    all_xy = np.array([p[1:3] for pl in traj.values() for p in pl["points"]])
    origin = all_xy.mean(axis=0)
    east = np.array([NORTH[1], -NORTH[0]])

    def to_enu(x, y, z):
        dx, dy = x - origin[0], y - origin[1]
        return np.stack([dx * east[0] + dy * east[1], dx * NORTH[0] + dy * NORTH[1], z - (a * x + b * y + c)], -1)

    pts = to_enu(xyz[:, 0], xyz[:, 1], xyz[:, 2])
    center = np.array([CENTER_SHIFT[0], CENTER_SHIFT[1], 0.0])
    project = camera(center)
    W, H = WIDTH * SUPER, HEIGHT * SUPER
    u, v, zc = project(pts)
    ok = (zc > 1) & (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
    u, v, zc, h = u[ok], v[ok], zc[ok], pts[ok, 2]

    # Nearest point wins each pixel; each point covers a 2x2 block at the supersampled size.
    order = np.argsort(zc)
    ui = u[order].astype(np.int64)
    vi = v[order].astype(np.int64)
    hh = h[order]
    zz = zc[order]
    pix = np.concatenate([vi * W + ui, vi * W + ui + 1, (vi + 1) * W + ui, (vi + 1) * W + ui + 1])
    rank = np.tile(np.arange(len(ui)), 4)
    first = np.unique(pix, return_index=True)[1]
    keep_pix = pix[first]
    keep = rank[first]
    t = np.clip(hh[keep] / HEIGHT_SPAN_M, 0, 1) ** 0.8
    near = np.clip((zz[keep] - zz.min()) / (np.percentile(zz, 99) - zz.min()), 0, 1)

    paths = []
    for pl in traj.values():
        p = np.array(pl["points"])
        run = [0]
        for i in range(1, len(p)):
            if p[i, 0] - p[i - 1, 0] > 60:
                paths.append((pl["color"], p[run[0]:i]))
                run = [i]
        paths.append((pl["color"], p[run[0]:]))

    for name, (page, g0, g1, path_alpha) in THEMES.items():
        g0a, g1a = np.array(g0, float), np.array(g1, float)
        rgb = g0a + (g1a - g0a) * t[:, None]
        alpha = 255 * (1 - 0.45 * near)            # distant points fade a little
        img = np.zeros((H * W, 4), np.uint8)
        img[keep_pix, :3] = rgb.astype(np.uint8)
        img[keep_pix, 3] = alpha.astype(np.uint8)
        im = Image.fromarray(img.reshape(H, W, 4))

        layer = Image.new("RGBA", im.size, (0, 0, 0, 0))
        draw = ImageDraw.Draw(layer)
        for color, seg in paths if path_alpha else []:
            if len(seg) < 2:
                continue
            e = to_enu(seg[:, 1], seg[:, 2], seg[:, 3])
            pu, pv, pz = project(e)
            grey = (g0a + g1a) / 2
            line_rgb = [int(grey[k] + (int(color[1 + 2 * k:3 + 2 * k], 16) - grey[k]) * PATH_SATURATION) for k in range(3)]
            draw.line(list(zip(pu.tolist(), pv.tolist())), fill=tuple(line_rgb) + (path_alpha,),
                      width=PATH_WIDTH * SUPER, joint="curve")
        im = Image.alpha_composite(Image.new("RGBA", im.size, page + (255,)), Image.alpha_composite(im, layer))
        im = im.convert("RGB").resize((WIDTH, HEIGHT), Image.LANCZOS)
        out = args.out / f"{name}.webp"
        im.save(out, "WEBP", quality=60, method=6)
        print(f"{out}: {out.stat().st_size / 1e3:.0f} kB")


if __name__ == "__main__":
    main()
