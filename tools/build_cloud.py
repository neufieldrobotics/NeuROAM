#!/usr/bin/env python3
"""Build the campus point cloud for the project page from the released reference map.

Reads every point of campus_reference_map/merged.pcd (binary PCD, x y z rgb float32), then:

1. averages the points in 0.2 m voxels, keeping each voxel's point count;
2. keeps voxels with at least 3 points (drops single stray returns and things that moved);
3. removes statistical outliers (20 neighbours, 2 standard deviations, Open3D);
4. thins the result to 0.3 m voxels for the web, each voxel at the count-weighted mean of its points.

Writes static/cloud/campus_xyz_u16.bin (x y z as little-endian uint16, quantized over the bounding box,
about 5 mm steps) and static/cloud/campus_meta.json (bounding box, point counts, the height range used for
colour, the mean point and robust extent for the home view). The page computes colour from height, so no colour file is stored.

Needs numpy and open3d. Peak memory is about 15 GB:

    python3 tools/build_cloud.py --pcd /media/thor/NeuROAM/NeuROAM_2025_11_19/campus_reference_map/merged.pcd
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "static" / "cloud"
FILTER_VOXEL_M = 0.2
MIN_POINTS = 3
SOR_NEIGHBOURS = 20
SOR_STD = 2.0
WEB_VOXEL_M = 0.3
CHUNK = 20_000_000


def read_pcd(path: Path) -> np.ndarray:
    """Memory-map a binary x y z rgb float32 PCD as an (n, 4) array."""
    with open(path, "rb") as fh:
        head = fh.read(4096)
    if b"FIELDS x y z rgb" not in head or b"DATA binary\n" not in head:
        raise SystemExit(f"{path}: expected a binary PCD with fields x y z rgb")
    off = head.index(b"DATA binary\n") + len(b"DATA binary\n")
    n = int(head.split(b"POINTS ")[1].split(b"\n")[0])
    return np.memmap(path, dtype=np.float32, mode="r", offset=off, shape=(n, 4))


def voxel_keys(xyz: np.ndarray, lo: np.ndarray, size: float, dims: np.ndarray) -> np.ndarray:
    ijk = np.floor((xyz - lo) / size).astype(np.int64)
    return ijk[:, 0] + dims[0] * (ijk[:, 1] + dims[1] * ijk[:, 2])


def voxel_average(pts: np.memmap, size: float) -> tuple[np.ndarray, np.ndarray]:
    """Mean position and point count of every occupied voxel, read in chunks."""
    lo = np.full(3, np.inf)
    hi = np.full(3, -np.inf)
    for s in range(0, len(pts), CHUNK):
        c = np.asarray(pts[s:s + CHUNK, :3])
        c = c[np.isfinite(c).all(1)]
        lo = np.minimum(lo, c.min(0))
        hi = np.maximum(hi, c.max(0))
    dims = np.floor((hi - lo) / size).astype(np.int64) + 1
    keys, sums, counts = [], [], []
    for s in range(0, len(pts), CHUNK):
        c = np.asarray(pts[s:s + CHUNK, :3]).astype(np.float64)
        c = c[np.isfinite(c).all(1)]
        u, inv, cnt = np.unique(voxel_keys(c, lo, size, dims), return_inverse=True, return_counts=True)
        keys.append(u)
        sums.append(np.stack([np.bincount(inv, weights=c[:, k], minlength=len(u)) for k in range(3)], 1))
        counts.append(cnt)
    u, inv = np.unique(np.concatenate(keys), return_inverse=True)
    count = np.bincount(inv, weights=np.concatenate(counts), minlength=len(u))
    sums = np.concatenate(sums)
    xyz = np.stack([np.bincount(inv, weights=sums[:, k], minlength=len(u)) for k in range(3)], 1) / count[:, None]
    return xyz, count


def thin(xyz: np.ndarray, weight: np.ndarray, size: float) -> np.ndarray:
    """Weighted mean position per voxel of the given size."""
    lo = xyz.min(0)
    dims = np.floor((xyz.max(0) - lo) / size).astype(np.int64) + 1
    _, inv = np.unique(voxel_keys(xyz, lo, size, dims), return_inverse=True)
    w = np.bincount(inv, weights=weight)
    return np.stack([np.bincount(inv, weights=xyz[:, k] * weight) for k in range(3)], 1) / w[:, None]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--pcd", type=Path, required=True, help="campus_reference_map/merged.pcd")
    args = ap.parse_args()
    t0 = time.time()

    pts = read_pcd(args.pcd)
    xyz, count = voxel_average(pts, FILTER_VOXEL_M)
    print(f"{len(pts):,} points -> {len(xyz):,} voxels of {FILTER_VOXEL_M} m ({time.time() - t0:.0f} s)")

    keep = count >= MIN_POINTS
    xyz, count = xyz[keep], count[keep]
    print(f"at least {MIN_POINTS} points per voxel: {len(xyz):,} kept")

    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
    _, idx = pc.remove_statistical_outlier(nb_neighbors=SOR_NEIGHBOURS, std_ratio=SOR_STD)
    idx = np.asarray(idx)
    print(f"statistical outlier removal ({SOR_NEIGHBOURS} neighbours, {SOR_STD} std): "
          f"{len(xyz) - len(idx):,} removed, {len(idx):,} kept")
    xyz, count = xyz[idx], count[idx]

    web = thin(xyz, count.astype(np.float64), WEB_VOXEL_M)
    lo, hi = web.min(0), web.max(0)
    q = np.round((web - lo) / (hi - lo) * 65535).astype("<u2")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "campus_xyz_u16.bin").write_bytes(q.tobytes())
    z_lo, z_hi = np.percentile(web[:, 2], [2, 98])
    meta = {
        "count": int(len(web)),
        "source_points": int(len(pts)),
        "filter_voxel_m": FILTER_VOXEL_M,
        "min_points": MIN_POINTS,
        "sor_neighbours": SOR_NEIGHBOURS,
        "sor_std": SOR_STD,
        "voxel_m": WEB_VOXEL_M,
        "encoding": "uint16 x y z, little-endian, quantized over bbox_min..bbox_max",
        "bbox_min": [round(float(v), 4) for v in lo],
        "bbox_max": [round(float(v), 4) for v in hi],
        "mean": [round(float(v), 4) for v in web.mean(0)],
        # diagonal of the 1st..99th percentile box: frames the home view without the few far structures
        "view_span": round(float(np.linalg.norm(np.diff(np.percentile(web, [1, 99], axis=0), axis=0))), 2),
        "z_color": [round(float(z_lo), 3), round(float(z_hi), 3)],
    }
    (OUT / "campus_meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"{len(web):,} points at {WEB_VOXEL_M} m -> {OUT / 'campus_xyz_u16.bin'} "
          f"({q.nbytes / 1e6:.1f} MB), {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
