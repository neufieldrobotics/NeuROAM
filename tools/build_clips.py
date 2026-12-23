#!/usr/bin/env python3
"""Build the page's camera clips from the face-blurred release images.

Each clip is one continuous shot from a robot's left camera (the elevator ride is two, joined by a crossfade),
so nothing cuts between places while it loops. Two sets:

- hard: the ten challenging conditions of the paper's scenario figure (figures/scenario.tex), written to
  static/video/hard/<id>.mp4 with a poster <id>.webp. Seven are timed at the release frame that matches the
  paper's image; the crowd, the doorway and the stairs, whose paper images are not among the release frames,
  use the matching Fig. 9 cases (fig_failures.py) and the feature stair P0 climbs in EXP.
- scenes: everyday traversal, one or two per robot, written to static/video/scenes/.

Writes static/data/hard_clips.json and static/data/scene_clips.json for the page. Needs numpy, opencv, Pillow and
ffmpeg, and the release drive:

    python3 tools/build_clips.py [hard scenes] --release /path/to/NeuROAM_2025_11_19
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RELEASE = None   # the release folder, from --release
LEFT_CAM = {0: "cam1", 1: "cam0", 2: "cam0", 3: "cam0", 4: "cam1"}  # cam0 is the RIGHT camera on P0 and P4
ROBOT = {0: "Spot", 1: "Scout", 2: "Hunter", 3: "Go2-W", 4: "Go2"}
FPS = 20  # the cameras' rate
FONT = "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"

# Shots: (payload, center time [UTC epoch s], start, end [s from the center], speed)
# Hard cases, in the order of the paper's figure. Center times are the matched release frames unless noted.
HARD = [
    dict(id="elev", caption="Elevator ride", text="Traversing multi-floor buildings using elevators.",
         shots=[(0, 1763574121.073, -7, -1, 1.5), (0, 1763574121.073, 80, 92, 2.0)]),
    dict(id="visual_degenerate", caption="Visual degeneracy", text="Facing a plain wall with no usable visual features.",
         shots=[(0, 1763574045.574, -6, 4, 1.25)]),
    dict(id="lidar_degenerate", caption="LiDAR degeneracy", text="Degenerate point clouds on the long bridge.",
         shots=[(2, 1763573523.068, -8, 8, 2.0)]),
    # Fig. 9 "Doorway to Daylight"
    dict(id="transition", caption="Indoor–outdoor transition", text="Transitions through glass doors.",
         shots=[(3, 1763577697.220, -9, 1, 1.25)]),
    # Fig. 9 "Class-Change Crowd"
    dict(id="dynamic", caption="Crowds during class change", text="Navigating through crowds during school hours.",
         shots=[(3, 1763576879.169, -1, 8, 1.0)]),
    dict(id="basement", caption="Signal-denied basement", text="Basement with limited communication signal.",
         shots=[(0, 1763574062.325, -6, 2, 1.0)]),
    # the curved feature stair in EXP, climbed right after the floor-3 aliasing frame
    dict(id="irreg_stair", caption="Irregular stairs", text="Long, irregularly shaped staircases.",
         shots=[(0, 1763574534.675, 5, 21, 2.0)]),
    dict(id="reflective_floor", caption="Reflective floor", text="Ghost points caused by reflective floor materials.",
         shots=[(0, 1763575322.121, -4, 4, 1.0)]),
    dict(id="glass", caption="Glass and glare", text="Large and curved glass surfaces.",
         shots=[(0, 1763574706.322, -2, 6, 1.0)]),
    # the same spot on four floors of EXP, as in the paper's 2x2 image
    dict(id="perceptual_aliasing", caption="Perceptual aliasing", text="Severe perceptual aliasing in the buildings.",
         grid=[("Floor 3", (0, 1763574534.675, -1.5, 4.5, 1.0)), ("Floor 4", (0, 1763574828.175, -1.5, 4.5, 1.0)),
               ("Floor 5", (0, 1763574769.873, -1.5, 4.5, 1.0)), ("Floor 6", (0, 1763574798.171, -1.5, 4.5, 1.0))]),
]

# Everyday traversal, one continuous shot each (times found from the earlier site clips' frames)
SCENES = [
    dict(id="p0_isec", caption="ISEC atrium", shots=[(0, 1763573536.925, -10, -2, 1.0)]),
    dict(id="p1_outdoor", caption="On the way to EXP", shots=[(1, 1763573475.518, -8, 2, 1.25)]),
    dict(id="p2_campus", caption="Campus plaza", shots=[(2, 1763573756.819, -8, 8, 2.0)]),
    dict(id="p3_campus", caption="Campus walkway", shots=[(3, 1763575223.873, -8, 8, 2.0)]),
    dict(id="p4_follow", caption="Following Spot", shots=[(4, 1763573462.267, -8, 8, 2.0)]),
    dict(id="p0_exp", caption="EXP lobby", shots=[(0, 1763574251.275, -10, -2, 1.0)]),
]

SIZE = {"hard": (720, 602), "scenes": (560, 468)}
CROSSFADE_S = 0.4


@lru_cache(None)
def sequences(p: int):
    js = json.loads((RELEASE / f"payload{p}" / f"payload{p}_sequences.json").read_text())
    seqs = js["sequences"] if isinstance(js, dict) and "sequences" in js else js
    return [(s["name"], s["start_ns"] / 1e9, s["end_ns"] / 1e9) for s in seqs]


@lru_cache(None)
def frame_index(p: int, seq: str):
    d = RELEASE / f"payload{p}" / "extracted" / LEFT_CAM[p] / seq
    stamps = np.array(sorted(int(f[:-4]) for f in os.listdir(d) if f.endswith(".png")), dtype=np.int64)
    return d, stamps


def frame_at(p: int, t: float) -> Path:
    for name, a, b in sequences(p):
        if a - 0.05 <= t <= b + 0.05:
            d, st = frame_index(p, name)
            i = int(np.clip(np.searchsorted(st, int(t * 1e9)), 1, len(st) - 1))
            i -= (t * 1e9 - st[i - 1]) < (st[i] - t * 1e9)
            return d / f"{st[i]}.png"
    raise SystemExit(f"P{p}: no camera frame at {t:.3f}")


def shot_frames(shot, size):
    p, t0, a, b, speed = shot
    n = int(round((b - a) / speed * FPS))
    for k in range(n):
        im = cv2.imread(str(frame_at(p, t0 + a + k * speed / FPS)))[:, :, ::-1]
        yield cv2.resize(im, size, interpolation=cv2.INTER_AREA)


def label(img: np.ndarray, text: str) -> np.ndarray:
    """A white label on black in the top right corner, as in the paper's aliasing figure."""
    im = Image.fromarray(img)
    d = ImageDraw.Draw(im)
    f = ImageFont.truetype(FONT, max(14, img.shape[0] // 14))
    x0, y0, x1, y1 = d.textbbox((0, 0), text, font=f)
    pad = 6
    w, h = x1 - x0 + 2 * pad, y1 - y0 + 2 * pad
    X = img.shape[1] - w - 8
    d.rectangle((X, 8, X + w, 8 + h), fill=(0, 0, 0))
    d.text((X + pad - x0, 8 + pad - y0), text, font=f, fill=(255, 255, 255))
    return np.asarray(im)


def clip_frames(spec, size):
    if "grid" in spec:
        half = (size[0] // 2, size[1] // 2)
        streams = [list(shot_frames(shot, half)) for _, shot in spec["grid"]]
        for k in range(min(len(s) for s in streams)):
            tiles = [label(s[k], name) for s, (name, _) in zip(streams, spec["grid"])]
            yield np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
        return
    prev_tail = None
    nx = int(CROSSFADE_S * FPS)
    for j, shot in enumerate(spec["shots"]):
        frames = list(shot_frames(shot, size))
        if prev_tail is not None:  # crossfade the last frames of the previous shot into the first of this one
            for k in range(nx):
                w = (k + 1) / (nx + 1)
                yield (prev_tail[k] * (1 - w) + frames[k] * w).astype(np.uint8)
            frames = frames[nx:]
        if j + 1 < len(spec["shots"]):
            prev_tail, frames = frames[-nx:], frames[:-nx]
        yield from frames


def encode(spec, size, out_dir: Path) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    mp4, poster = out_dir / f"{spec['id']}.mp4", out_dir / f"{spec['id']}.webp"
    ff = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
         "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264", "-preset", "slow", "-crf", "25",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(mp4)], stdin=subprocess.PIPE)
    n = 0
    for frame in clip_frames(spec, size):
        if n == 0:
            Image.fromarray(frame).save(poster, quality=80)
        ff.stdin.write(np.ascontiguousarray(frame).tobytes())
        n += 1
    ff.stdin.close()
    if ff.wait():
        raise SystemExit(f"ffmpeg failed on {spec['id']}")
    shots = [s for _, s in spec["grid"]] if "grid" in spec else spec["shots"]
    p = shots[0][0]
    speeds = sorted({s[4] for s in shots})
    print(f"{mp4.relative_to(ROOT)}: {n / FPS:.1f} s, {mp4.stat().st_size / 1e6:.2f} MB")
    return {
        "id": spec["id"],
        "caption": spec["caption"],
        "text": spec.get("text", ""),
        "payload": p,
        "robot": ROBOT[p],
        "speed": " / ".join(f"{s:g}×" for s in speeds),
        "file": f"{mp4.relative_to(ROOT)}",
        "poster": f"{poster.relative_to(ROOT)}",
        "duration_s": round(n / FPS, 2),
    }


def main() -> None:
    global RELEASE
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("sets", nargs="*", default=["hard", "scenes"], choices=["hard", "scenes"])
    ap.add_argument("--only", nargs="*", help="clip ids to rebuild (the json is rewritten with all clips)")
    ap.add_argument("--release", type=Path, required=True, help="the release folder, NeuROAM_2025_11_19")
    args = ap.parse_args()
    RELEASE = args.release
    for name in args.sets:
        specs = HARD if name == "hard" else SCENES
        out_dir = ROOT / "static" / "video" / name
        meta_path = ROOT / "static" / "data" / f"{'hard' if name == 'hard' else 'scene'}_clips.json"
        old = {c["id"]: c for c in json.loads(meta_path.read_text())["clips"]} if meta_path.exists() else {}
        clips = []
        for spec in specs:
            if args.only and spec["id"] not in args.only and spec["id"] in old:
                clips.append(old[spec["id"]])
                continue
            clips.append(encode(spec, SIZE[name], out_dir))
        meta_path.write_text(json.dumps({"clips": clips}, indent=1, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
