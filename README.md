# Airplane Inspection Planner (Voxel-ESDF)

A fork of Sandia National Laboratories' [Aerial Inspection Planner](https://github.com/sandialabs/aerial_inspection_planner).
Geometry is no longer evaluated on a triangle mesh: all geometric queries (collision, clearance, inside/outside,
occlusion) run on a signed distance field (ESDF) built from voxelized parts, and the coverage unit is the set of
surface voxels.

> 中文简述：在 Sandia `aerial_inspection_planner` 的基础上，把几何判定从三角面网格改为 0.1 m 有符号距离场（ESDF）+
> 表面体素。覆盖单元 = 表面体素；逐体素生成并修复视点；可见性按体素门控 + 沿线段定步长采样；贪心集合覆盖 + OR-Tools TSP。
> 在 A320 外表面（77 301 个表面体素）上：单次规划 2 703 s → 18.2 s，覆盖率 30.0% → 91.41%。

## Results (Airbus A320 exterior, 0.1 m ESDF)

| Metric | Upstream (triangle mesh) | This fork (voxel ESDF) |
|---|---|---|
| Coverage unit | 33 006 triangles | **77 301 surface voxels** |
| Candidate viewpoints | 66 012 → 10 477 kept | 69 717 → **4 248 selected** |
| Covered | 30.0% | **91.41%** (70 662 / 77 301) |
| Visibility (FOV/incidence/occlusion) | 217.3 s | **1.51 s** |
| TSP cost-matrix fill (pairwise leg collision on `is_collision(i,j)`) | 2 468.6 s | **11.48 s** |
| TSP solve | 5.1 s | 5.12 s |
| Total planning time | 2 703 s | **18.2 s** |
| Exported pose | `[x, y, z, yaw]` | `[x, y, z, yaw, pitch]` (legacy format also written) |
| Path length | — | 2 624.26 m |

Same host, same aircraft model. Remaining 8.59% uncovered voxels are candidates that are unreachable under the
task constraints (belly height band, tight cavities), not a greedy-coverage deficiency.

## What changed

| Layer | Upstream | This fork |
|---|---|---|
| Geometry queries | Triangle mesh, per-triangle loops: point-to-triangle distance, segment/triangle intersection, ray parity (`is_point_inside_mesh`) | `EsdfGrid`: trilinear `signedDistance(p)`, `gradient(p)`, `segmentBelow(a, b, stop_below, skip_tail)` (fixed-step ray marching, step = 0.5·pitch, early exit) |
| Inside/outside + collision | Separate: parity test (`inside`) **and** per-triangle distance (`< 0.75 m`) | One threshold: `sdf(p) < min_distance` (inside is negative, so both cases collapse into one check) |
| Occlusion | Viewpoint → **3 triangle vertices**, checked against all triangles (only own index skipped) | `is_occluded(c, t)` → `segmentBelow(c, t, 0, 2·pitch)`, cost independent of triangle count |
| Coverage unit | Every triangle | Surface voxels: solid voxel with a free 6-neighbour (derived from ESDF, normal = `∇sdf`) |
| Viewpoint generation | Per triangle, two candidates `centroid ± 1.5·n` | Per voxel, adaptive search: `p+1.5n`, else radial `d∈{1.2,1.0,0.8}`, else lateral gradient ascent ≤ 6 steps inside the 20° incidence cone |
| Visibility matrix | Viewpoint × all triangles + occlusion recomputed | Cone-AABB query on a 0.5 m coarse grid → per-voxel distance/FOV/incidence gating → ray marching → CSR edge list |
| Greedy set cover | Re-scans candidates each round | Lazy max-heap, `O(E log V)`; viewpoints seeing nothing are dropped (upstream kept 1 330 of them) |
| Output visualization | `Marker` line strip | `nav_msgs/Path` on `/inspection_path`; coverage-coloured surface voxels |
| New parameters | — | `voxel_coverage`, `esdf_name` |

## Repository layout

```
CMakeLists.txt, package.xml        ROS 2 package (aerial_inspection_planner / node cpp_planner)
config/                            planner parameters (upstream mocap config)
launch/                            launch file
include/aerial_inspection_planner/ esdf_grid.hpp  voxel_surface.hpp  cpp_planner.hpp  mesh_utils.hpp  bvh.hpp
include/tsp_solvers/ortools.hpp
src/                               esdf_grid.cpp  voxel_surface.cpp  cpp_planner.cpp  mesh_utils.cpp  bvh.cpp
test/                              upstream test
docker/                            upstream notes
tools/                             assemble.py  build_esdf.py   (data preparation, not built by colcon)
rviz/                              a320_plan.rviz  a320_plan_vps.rviz
data/esdf/, data/meshes/           placeholders — binary data is not tracked (see below)
```

## Prerequisites

- ROS 2 Humble, C++17, Eigen, Google OR-Tools C++ (same as upstream; see `docker/notes.md`)
- Python 3 with `numpy`, `scipy`, `trimesh`, `scikit-image` — only for data preparation

## Build

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone https://github.com/XIA-S1R/Airplane_Inspection_Planner.git aerial_inspection_planner
cd ~/ws
source /opt/ros/humble/setup.bash
colcon build --packages-select aerial_inspection_planner --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Data preparation (not tracked in git)

The A320 model and the generated ESDF binary are **not** in this repository:

- Aircraft model: [FGMEMBERS/A320-family](https://github.com/FGMEMBERS/A320-family), **GPL-2.0**.
- `a320_esdf.bin` is ~82 MB (382×347×124 float32 SDF + uint8 part id), so it is not committed.

Steps:

1. Download the 17 exterior `.ac` parts used by `tools/assemble.py` from `FGMEMBERS/A320-family` and put them in
   `tools/ac/` (fuselage, wings, winglets, hstab, vstab, nacelle, cfm56, pylons left/right, nlg, nlg tires,
   mlg left/right, mlg tires …). Assembly offsets are hard-coded from the model XMLs at the top of the scripts.
2. `python tools/build_esdf.py` → `tools/a320_esdf.bin` and `tools/a320_esdf.npz` (~35 s; signed distance in
   metres, + outside / − inside, with a 0.5-voxel bias correction applied).
3. Copy `tools/a320_esdf.bin` to `<package>/data/esdf/a320_esdf.bin` (in a `--symlink-install` workspace, run
   `colcon build` again afterwards so the installed share directory picks up the new file).

## Run

```bash
source /opt/ros/humble/setup.bash
source ~/ws/install/setup.bash

ros2 run aerial_inspection_planner cpp_planner --ros-args \
  -p mesh_name:=none -p esdf_name:=a320_esdf.bin -p voxel_coverage:=true \
  -p visualize_mesh:=false -p export_to_yaml:=true \
  -p max_height:=13.0 -p min_height:=0.5 -p min_distance:=0.75 \
  -p distance_from_surface:=1.5 -p max_view_distance:=2.0 \
  -p camera_half_fov:=25.0 -p max_incidence_angle:=20.0 \
  -p min_view_redundancy:=1 -p planner_type:=greedy -p tsp_method:=ortools
```

`mesh_name:=none` skips the STL entirely (no ASCII STL is needed in voxel mode). `config/cpp_planner.yaml` still
holds the upstream mocap defaults; override parameters on the command line or edit the YAML.

### Key parameters

| Parameter | Value used | Meaning |
|---|---|---|
| `voxel_coverage` | `true` | coverage unit = surface voxels (else triangles) |
| `esdf_name` | `a320_esdf.bin` | ESDF file under `data/esdf/` |
| `min_distance` | 0.75 m | required clearance: `sdf(p) ≥ 0.75` |
| `min_height` / `max_height` | 0.5 / 13.0 m | height band |
| `distance_from_surface` | 1.5 m | nominal standoff (radial fallbacks 1.2 / 1.0 / 0.8) |
| `max_view_distance` | 2.0 m | maximum viewpoint-to-voxel distance |
| `camera_half_fov` | 25° | half field of view |
| `max_incidence_angle` | 20° | maximum incidence angle at the surface |
| `min_view_redundancy` | 1 | each voxel covered at least once |
| `planner_type` / `tsp_method` | greedy / ortools | selection and ordering |

### Outputs

- `inspection_path.yaml` — upstream format, `[x, y, z, yaw]`
- `inspection_path_poses.yaml` — `[x, y, z, yaw, pitch]`

### RViz2

```bash
export DISPLAY=:1   # if on a remote X display
rviz2 -d rviz/a320_plan.rviz        # coverage-coloured voxel surface + /inspection_path (nav_msgs/Path)
rviz2 -d rviz/a320_plan_vps.rviz    # candidate + selected viewpoint arrows
```

Topics: `/visualization_mesh` (CUBE_LIST), `/visualization_mesh_colored_as_views` (green = uncovered, blue→red = cover count),
`/all_vps` (arrows, subsampled to ≤ 8000), `/visualize_vps_after_trimmed`, `/inspection_path` (`nav_msgs/Path`).

## Known limitations

- TSP unreachable pairs are encoded as a `999999` penalty in a fully connected matrix, so the solver may still use
  them. Independent ESDF check of the exported path: 10 of 4 245 legs cut through the body and 57 graze inside
  0.75 m (98.4% compliant). A hard constraint is not implemented yet.
- Unreachable surface voxels: 7 584 total (height band 2 822 / cavity clearance 4 532 / other 230) = 8.59% of
  surface voxels cannot be covered by any viewpoint under the current constraints.
- 0.1 m voxels erase structures thinner than ~0.1 m (wing trailing edges, antennas, gear struts), so occlusion is
  optimistic for those.
- `segmentBelow` is fixed-step sampling (0.5 voxel), not an exact Amanatides–Woo grid traversal.
- TSP cost is straight-line distance between camera poses; for a ground vehicle + articulated arm this should be
  replaced by base travel + arm reconfiguration cost using reachability analysis.
- `tools/assemble.py` and `tools/build_esdf.py` hard-code the assembly offsets from the A320 XMLs.

## License and credits

- Upstream: Aerial Inspection Planner — Brady Moon, Sandia National Laboratories, 2024, **MIT** (see `LICENSE`).
  Release v1.0 (2024-10-30), DOI [10.11578/dc.20250819.4](https://doi.org/10.11578/dc.20250819.4).
- Modifications in this repository are distributed under the same MIT license.
- A320 model: `FGMEMBERS/A320-family` (**GPL-2.0**) — not included in this repository.

### References

- B. Moon, *Aerial Inspection Planner*, Sandia National Laboratories, 2024. https://doi.org/10.11578/dc.20250819.4
- Y. Sun, B. Ma et al., *Automating Aircraft Scanning with UAVs*, Drones, 2022; code: https://github.com/suneric/aircraft_scanning (MIT)
