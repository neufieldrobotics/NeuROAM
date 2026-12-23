#!/usr/bin/env python3
"""Export the ground-truth revisits for the project page: static/data/revisits.json.

Reads the release's revisit lists (payloadN/ground_truth/payloadN_revisits.csv, the paper's 143 intra-robot and
103 inter-robot revisits, written by paper_scripts/export_gt_revisits.py) and the release ground truth
(payloadN/ground_truth/merged/*.tum). For each revisit it stores:

  - the later pass, the stretch of the revisiting robot between start_s and end_s;
  - the earlier pass: the partner robot's ground truth between partner_start_s and partner_end_s, kept only where it
    lies within the revisit thresholds (5 m horizontally, 1.5 m vertically) of the later pass, since that time span
    can include parts of the partner's path that are not retraced;
  - the CSV's own point for the revisit (x_m, y_m, z_m), the sequences, the length and the visual flag.

Paths are resampled every RESAMPLE_M metres and rounded to 0.1 m, which is plenty for display. Positions stay in the ground-truth frame,
the frame of trajectories_3d.json.

    python3 tools/build_revisits.py [--release /media/thor/NeuROAM/NeuROAM_2025_11_19]
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "static" / "data" / "revisits.json"
H_M = 5.0          # revisit thresholds of the paper (Sec. 3.3)
V_M = 1.5
RESAMPLE_M = 2.0


def load_gt(release: Path, p: int) -> tuple[np.ndarray, np.ndarray]:
    """(t, xyz) of payload p's whole ground truth, sorted by time."""
    rows = []
    for f in sorted(glob.glob(str(release / f"payload{p}/ground_truth/merged/*.tum"))):
        a = np.loadtxt(f, comments="#", usecols=(0, 1, 2, 3))
        rows.append(np.atleast_2d(a))
    a = np.concatenate(rows)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], a[:, 1:4]


def resample(xyz: np.ndarray, step: float = RESAMPLE_M) -> np.ndarray:
    """Points every `step` metres along the path, with both ends kept."""
    if len(xyz) < 2:
        return xyz
    d = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))])
    if d[-1] < step:
        return xyz[[0, -1]]
    s = np.append(np.arange(0.0, d[-1], step), d[-1])
    return np.stack([np.interp(s, d, xyz[:, k]) for k in range(3)], axis=1)


def runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """[start, end) index ranges where mask is True."""
    m = np.concatenate([[False], mask, [False]]).astype(int)
    edges = np.flatnonzero(np.diff(m))
    return list(zip(edges[::2], edges[1::2]))


def rounded(xyz: np.ndarray) -> list[list[float]]:
    return np.round(xyz, 1).tolist()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--release", type=Path, default=Path("/media/thor/NeuROAM/NeuROAM_2025_11_19"))
    args = ap.parse_args()

    gt = {p: load_gt(args.release, p) for p in range(5)}
    out = []
    for p in range(5):
        with open(args.release / f"payload{p}/ground_truth/payload{p}_revisits.csv") as fh:
            rows = list(csv.DictReader(fh))
        for r in rows:
            q = int(r["partner_payload"])
            t, xyz = gt[p]
            later = xyz[(t >= float(r["start_s"]) - 1e-3) & (t <= float(r["end_s"]) + 1e-3)]
            tq, xq = gt[q]
            cand = xq[(tq >= float(r["partner_start_s"]) - 1e-3) & (tq <= float(r["partner_end_s"]) + 1e-3)]
            earlier = []
            if len(later) and len(cand):
                dh = np.linalg.norm(cand[:, None, :2] - later[None, :, :2], axis=2)
                dv = np.abs(cand[:, None, 2] - later[None, :, 2])
                near = ((dh <= H_M) & (dv <= V_M)).any(axis=1)
                earlier = [rounded(resample(cand[a:b])) for a, b in runs(near) if b - a >= 1]
            out.append({
                "id": r["revisit_id"],
                "kind": r["kind"],
                "p": p,
                "q": q,
                "length_m": float(r["length_m"]),
                "visual": r["visual"] == "1",
                "at": [float(r["x_m"]), float(r["y_m"]), float(r["z_m"])],
                "seq": r["sequences"].split(";"),
                "partner_seq": r["partner_sequences"].split(";"),
                "later": rounded(resample(later)),
                "earlier": earlier,
            })
    intra = sum(r["kind"] == "intra" for r in out)
    inter = sum(r["kind"] == "inter" for r in out)
    assert (intra, inter) == (143, 103), (intra, inter)
    meta = {
        "intra": intra,
        "inter": inter,
        "visual": sum(r["visual"] for r in out),
        "thresholds_m": [H_M, V_M],
        "source": "release ground_truth/payloadN_revisits.csv (paper_scripts/export_gt_revisits.py)",
    }
    OUT.write_text(json.dumps({"meta": meta, "revisits": out}, separators=(",", ":")))
    empty = sum(not r["earlier"] for r in out)
    print(f"{len(out)} revisits ({intra} intra, {inter} inter, {meta['visual']} visual) -> {OUT} "
          f"({OUT.stat().st_size / 1e3:.0f} kB); {empty} without an earlier stretch")


if __name__ == "__main__":
    main()
