# NeuROAM project page

Static GitHub Pages site for [NeuROAM](https://neufieldrobotics.github.io/NeuROAM/).

Served from this `webpage` branch. Rebuild derived assets with:

```bash
python3 tools/build_site_data.py
python3 tools/build_trajectories.py --release /path/to/NeuROAM_2025_11_19  # every ground-truth pose (10 Hz) for the maps
python3 tools/process_cad.py --step /path/to/NEUROAM_PAYLOAD.STEP --out static/models/payload.glb
python3 tools/build_cloud.py --pcd /path/to/NeuROAM_2025_11_19/campus_reference_map/merged.pcd  # needs open3d, ~15 GB RAM
python3 tools/build_clips.py --release /path/to/NeuROAM_2025_11_19  # camera clips for Scenes and Hard cases, from the face-blurred release
python3 tools/build_revisits.py --release /path/to/NeuROAM_2025_11_19  # ground-truth revisits for the Revisits section
python3 tools/build_head_image.py  # point-cloud background behind the header, after build_cloud.py
python3 tools/build_robot_maps.py --src /path/to/paper_scripts/Teaser_fig  # each robot's own map (from Fig. 1) for the Overview table
```

Preview locally: `python3 -m http.server 8765`
