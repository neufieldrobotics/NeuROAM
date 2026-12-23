#!/usr/bin/env python3
"""Export the release ground truth for the project page: static/data/trajectories.json.

Every pose of every robot is kept, at the ground truth's full 10 Hz, from the release's merged trajectories
(payloadN/ground_truth/merged/*.tum; P3 and P4 have three segments each). Positions stay in the ground-truth map frame
(x, y horizontal, z up), rounded to the millimetre; times are UTC seconds rounded to 10 ms. The page draws the 3D views
from these points and places the same points on the 2D map with the georeference stored in the file: a 2D similarity
fitted to P2's GNSS fixes, mapping map-frame (x, y) to Web Mercator meters, mercator = K * R @ (x, y) + t.

    python3 tools/build_trajectories.py --release /path/to/NeuROAM_2025_11_19 --georef /path/to/georef.json
"""
from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "static" / "data" / "trajectories.json"
ROBOT = {0: "Spot", 1: "Scout", 2: "Hunter", 3: "Go2-W", 4: "Go2"}
COLOR = {0: "#2a78d6", 1: "#eb6834", 2: "#1baf7a", 3: "#eda100", 4: "#4a3aa7"}


def load_gt(release: Path, p: int) -> np.ndarray:
    """(t, x, y, z) rows of payload p's whole ground truth, sorted by time; segments must not overlap in time."""
    parts = []
    for f in sorted(glob.glob(str(release / f"payload{p}/ground_truth/merged/*.tum"))):
        parts.append(np.atleast_2d(np.loadtxt(f, comments="#", usecols=(0, 1, 2, 3))))
    parts.sort(key=lambda a: a[0, 0])
    for a, b in zip(parts, parts[1:]):
        assert a[-1, 0] < b[0, 0], f"P{p}: merged segments overlap in time"
    a = np.concatenate(parts)
    assert np.all(np.diff(a[:, 0]) > 0), f"P{p}: timestamps not strictly increasing"
    return a


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--release", type=Path, required=True, help="the release folder, NeuROAM_2025_11_19")
    ap.add_argument("--georef", type=Path, required=True,
                    help="georef.json, the 2D similarity from the map frame to Web Mercator fitted to P2's GNSS")
    args = ap.parse_args()

    g = json.loads(args.georef.read_text())
    georef = {
        "R": g["R"], "t": g["t"], "K": g["K"],
        "note": f"2D similarity fitted to {g.get('fit_payload', 'P2')} GNSS fixes; "
                f"~{float(g.get('residual_median_m', 5)):.0f} m median residual",
    }
    payloads = {}
    for p in range(5):
        a = load_gt(args.release, p)
        t = np.round(a[:, 0], 2)
        assert np.all(np.diff(t) > 0), f"P{p}: rounding to 10 ms merged two poses"
        pts = [[ti, *row] for ti, row in zip(t.tolist(), np.round(a[:, 1:4], 3).tolist())]
        payloads[str(p)] = {"robot": ROBOT[p], "color": COLOR[p], "points": pts}
        print(f"P{p} {ROBOT[p]}: {len(pts)} poses")
    OUT.write_text(json.dumps({"source": "release ground_truth/merged/*.tum, every pose", "georef": georef,
                               "payloads": payloads}, separators=(",", ":")))
    print(f"-> {OUT} ({OUT.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
