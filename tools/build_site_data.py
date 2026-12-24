#!/usr/bin/env python3
"""Build sequences.json, platforms.json, comm.json and the two payload renders for the NeuROAM project page.

    python3 tools/build_site_data.py --backup /path/to/NeuROAM_backup --overleaf /path/to/overleaf_clone

--backup holds paper_figure_scripts/ (the dataset statistics and the radio trace); --overleaf is a clone of the
paper, for the payload renders in figures/.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
PAPER_SCRIPTS = COMM = OVERLEAF = None   # set from the arguments in main()

OUT_DATA = ROOT / "static" / "data"
OUT_IMG = ROOT / "static" / "images"

PCOLOR = {
    0: "#2a78d6",
    1: "#eb6834",
    2: "#1baf7a",
    3: "#eda100",
    4: "#4a3aa7",
}
ROBOT = {0: "Spot", 1: "Scout", 2: "Hunter", 3: "Go2-W", 4: "Go2"}
LIDAR = {0: "OS1-128", 1: "OS1-32", 2: "OS1-128", 3: "OS1-32", 4: "OS1-32"}


def place(name: str) -> str:
    if "elevator" in name:
        return "Elevator"
    if "init" in name:
        return "Start area"
    if "neu_campus" in name or "_to_" in name:
        return "Outdoor campus"
    if "highbay" in name:
        return "High bay"
    if "isec" in name:
        return "ISEC"
    if "exp" in name or name.endswith("end"):
        return "EXP"
    return "Start area"


def build_sequences():
    stats = json.loads((PAPER_SCRIPTS / "out" / "dataset_stats.json").read_text())
    payloads = {}
    t0 = None
    t1 = None
    for k, v in stats.items():
        p = int(k)
        seqs = []
        for s in v["sequences"]:
            start = s["start_ns"] / 1e9
            end = s["end_ns"] / 1e9
            t0 = start if t0 is None else min(t0, start)
            t1 = end if t1 is None else max(t1, end)
            seqs.append(
                {
                    "name": s["name"],
                    "start": round(start, 3),
                    "end": round(end, 3),
                    "duration_s": round(s["duration_s"], 2),
                    "length_m": round(s.get("gt_length_m") or 0, 2),
                    "z_range_m": round(s.get("gt_z_range_m") or 0, 2),
                    "place": place(s["name"]),
                    "elevator": bool(s.get("elevator")),
                }
            )
        payloads[str(p)] = {
            "robot": ROBOT[p],
            "color": PCOLOR[p],
            "lidar": LIDAR[p],
            "n_sequences": len(seqs),
            "duration_min": round(sum(s["duration_s"] for s in seqs) / 60.0, 1),
            "distance_km": round(sum(s["length_m"] for s in seqs) / 1000.0, 2),
            "sequences": seqs,
        }
    return {
        "t_start": round(t0, 3),
        "t_end": round(t1, 3),
        "payloads": payloads,
        "places": [
            {"id": "Start area", "color": "#d9d4c7"},
            {"id": "Outdoor campus", "color": "#9bc97f"},
            {"id": "ISEC", "color": "#7fb2e0"},
            {"id": "EXP", "color": "#e8a37a"},
            {"id": "High bay", "color": "#c3a6dc"},
            {"id": "Elevator", "color": "#4d4d4d"},
        ],
    }


def build_comm():
    meta = json.loads((COMM / "trace" / "comm_trace.json").read_text())
    links = []
    with (COMM / "trace" / "comm_trace_links.csv").open() as f:
        for row in csv.DictReader(f):
            links.append(
                {
                    "a": row["node_a"],
                    "b": row["node_b"],
                    "t0": float(row["t_start"]),
                    "t1": float(row["t_end"]),
                    "state": row["state"],
                    "rssi": float(row["rssi_dbm"]) if row["rssi_dbm"] else None,
                }
            )
    return {
        "meta": {
            "t_start": meta["t_start"],
            "t_end": meta["t_end"],
            "grid_step_s": meta["grid_step_s"],
            "nodes": meta["nodes"],
            "states": meta["states"],
        },
        "links": links,
    }


def save_webp(src: Path, dst: Path, max_w: int = 1600, quality: int = 82):
    im = Image.open(src).convert("RGB")
    if im.width > max_w:
        h = int(im.height * max_w / im.width)
        im = im.resize((max_w, h), Image.LANCZOS)
    dst.parent.mkdir(parents=True, exist_ok=True)
    im.save(dst, "WEBP", quality=quality, method=6)
    print(f"image {dst.name} {dst.stat().st_size / 1024:.0f} KB")


def build_images():
    """The payload renders beside the 3D model, at full size (they open larger on click)."""
    OUT_IMG.mkdir(parents=True, exist_ok=True)
    for name in ("hw_payload.png", "hw_layers.png"):
        save_webp(OVERLEAF / "figures" / name, OUT_IMG / (Path(name).stem + ".webp"), max_w=1400, quality=85)


def write_json(name: str, obj):
    OUT_DATA.mkdir(parents=True, exist_ok=True)
    path = OUT_DATA / name
    with path.open("w") as f:
        json.dump(obj, f, separators=(",", ":"))
    print(f"json {name} {path.stat().st_size / 1024:.1f} KB")


def main():
    global PAPER_SCRIPTS, COMM, OVERLEAF
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--backup", type=Path, required=True, help="NeuROAM_backup, with paper_figure_scripts/")
    ap.add_argument("--overleaf", type=Path, required=True, help="a clone of the paper")
    args = ap.parse_args()
    PAPER_SCRIPTS = args.backup / "paper_figure_scripts" / "paper_scripts"
    COMM = args.backup / "paper_figure_scripts" / "NeuROAM" / "data_post_processing" / "bag_analysis" / "comm"
    OVERLEAF = args.overleaf
    # trajectories.json (every ground-truth pose, with the georeference) is written by tools/build_trajectories.py.
    seq = build_sequences()
    write_json("sequences.json", seq)

    platforms = []
    for p in range(5):
        info = seq["payloads"][str(p)]
        platforms.append(
            {
                "id": p,
                "label": f"P{p}",
                "robot": info["robot"],
                "color": info["color"],
                "lidar": info["lidar"],
                "sequences": info["n_sequences"],
                "duration_min": info["duration_min"],
                "distance_km": info["distance_km"],
                "scenes": ", ".join(
                    sorted({s["place"] for s in info["sequences"]})
                ),
            }
        )
    write_json(
        "platforms.json",
        {
            "platforms": platforms,
            "sensors": [
                {"name": "Stereo camera", "rate": "20 Hz", "detail": "2× FLIR Blackfly S BFS-U3-50S4C-C, Tamron 8 mm"},
                {"name": "LiDAR", "rate": "10 Hz", "detail": "Ouster OS1-128 (P0, P2) or OS1-32 (P1, P3, P4)"},
                {"name": "IMU", "rate": "200 Hz", "detail": "VectorNav VN-100"},
                {"name": "GNSS", "rate": "1 Hz", "detail": "u-blox ZED-F9T timing receiver"},
                {"name": "Radio", "rate": "0.2 Hz", "detail": "Doodle Labs RM-2450 mesh radio"},
            ],
            "totals": {"sequences": 67, "hours": 3.95, "km": 12.7, "floors": 14, "elevators": 28},
        },
    )

    write_json("comm.json", build_comm())
    build_images()
    print("done")


if __name__ == "__main__":
    main()
