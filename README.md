# NeuROAM project page

Static GitHub Pages site for [NeuROAM](https://neufieldrobotics.github.io/NeuROAM/), served from this `webpage` branch.

Rebuild the derived assets with:

```bash
python3 tools/build_site_data.py --backup /path/to/NeuROAM_backup --overleaf /path/to/paper  # sequences, platforms, radio links, payload renders
python3 tools/build_trajectories.py --release /path/to/NeuROAM_2025_11_19 --georef /path/to/georef.json  # every ground-truth pose
python3 tools/build_revisits.py --release /path/to/NeuROAM_2025_11_19  # ground-truth revisits
python3 tools/build_clips.py --release /path/to/NeuROAM_2025_11_19  # scene and hard-case clips, from the face-blurred release
python3 tools/build_cloud.py --pcd /path/to/NeuROAM_2025_11_19/campus_reference_map/merged.pcd  # needs open3d, ~15 GB RAM
python3 tools/build_head_image.py  # header background, after build_cloud.py
python3 tools/build_robot_maps.py --src /path/to/paper_scripts/Teaser_fig  # each robot's map, from Fig. 1
python3 tools/process_cad.py --step /path/to/NEUROAM_PAYLOAD.STEP --out static/models/payload.glb
```

Preview locally with `python3 -m http.server 8765`.
