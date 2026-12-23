#!/usr/bin/env python3
"""Each robot's own point cloud map for the Overview table, the maps that sit beside the robots in the paper's Fig. 1.

Writes static/images/robots/maps/<slug>.webp (the panel beside the table) and <slug>_large.webp (the larger view
opened on click).

Source: paper_scripts/Teaser_fig/<slug>.png, the author's screenshots behind Fig. 1 (5093 x 2856). Every pixel there
is either empty or the robot's color at one alpha, so each map is a mask. It is cropped to its content as
paper_scripts/proto_teaser.py prep() crops it, drawn in the page's color for that robot (Fig. 1 uses slightly different
hues), and scaled down onto white: the page shows the maps on a white tile in both themes, as it does the robot photos,
and with the points in a transparent layer the files are three to four times larger.

    python3 tools/build_robot_maps.py --src /path/to/paper_scripts/Teaser_fig
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image

from build_trajectories import COLOR

Image.MAX_IMAGE_PIXELS = None
SLUG = {0: "spot", 1: "scout", 2: "hunter", 3: "go2w", 4: "go2"}
SIZES = {"": (960, 76), "_large": (1600, 70)}   # file suffix -> longest side (px), WebP quality
ALPHA = 230                                     # every point, before scaling down
OUT = Path(__file__).resolve().parent.parent / "static" / "images" / "robots" / "maps"


def load_mask(path: Path) -> np.ndarray:
    """True where the screenshot shows a point: the most common non-empty color (a few stray gray pixels are not)."""
    a = np.asarray(Image.open(path).convert("RGBA"))
    packed = (a[..., 0].astype(np.uint32) << 16) | (a[..., 1].astype(np.uint32) << 8) | a[..., 2]
    on = a[..., 3] > 0
    colors, counts = np.unique(packed[on], return_counts=True)
    return on & (packed == colors[np.argmax(counts)])


def crop_box(mask: np.ndarray, pad: int = 30, q: float = 0.4) -> tuple[int, int, int, int]:
    """Crop to the dense part, as proto_teaser.prep(): sparse stray points reach the edges."""
    ys, xs = np.nonzero(mask)
    x0, x1 = np.percentile(xs, [q, 100 - q]).astype(int) + [-pad, pad + 1]
    y0, y1 = np.percentile(ys, [q, 100 - q]).astype(int) + [-pad, pad + 1]
    return max(x0, 0), max(y0, 0), min(x1, mask.shape[1]), min(y1, mask.shape[0])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", type=Path, required=True, help="paper_scripts/Teaser_fig, the screenshots behind Fig. 1")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    for pid, slug in SLUG.items():
        mask = load_mask(args.src / f"{slug}.png")
        x0, y0, x1, y1 = crop_box(mask)
        mask = mask[y0:y1, x0:x1]
        rgb = tuple(int(COLOR[pid][i:i + 2], 16) for i in (1, 3, 5))
        im = np.zeros(mask.shape + (4,), np.uint8)
        im[..., :3] = rgb
        im[..., 3] = mask * ALPHA
        im = Image.fromarray(im)
        for suffix, (longest, quality) in SIZES.items():
            f = longest / max(im.size)
            small = im.resize((round(im.size[0] * f), round(im.size[1] * f)), Image.LANCZOS)
            out = Image.new("RGBA", small.size, (255, 255, 255, 255))
            out.alpha_composite(small)
            path = OUT / f"{slug}{suffix}.webp"
            out.convert("RGB").save(path, quality=quality, method=6)
            print(f"{path.relative_to(OUT.parents[3])}: {out.size[0]}x{out.size[1]}, {path.stat().st_size / 1024:.0f} kB")


if __name__ == "__main__":
    main()
