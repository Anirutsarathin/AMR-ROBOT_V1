# Factory v2 simulation map

AMR-011 release `v0.0.8` promotes the map from the complete R03 corrected-scan replay. The occupancy image and serialized graph are byte-identical to the tested candidate. The YAML uses the release image filename.

- [Occupancy YAML](occupancy/factory_v2.yaml) and [PGM](occupancy/factory_v2.pgm)
- [Pose graph](pose_graph/factory_v2.posegraph) and [graph data](pose_graph/factory_v2.data)
- Grid size 241 × 182, resolution 0.05 m/cell, and grid origin (−1.20 m, −1.48 m, 0 rad) in `map`

| Point | Map X (m) | Map Y (m) | Map yaw (rad) | Loaded turning clearance (m) |
| --- | ---: | ---: | ---: | ---: |
| A | 0.050 | −0.005 | 0.000 | 0.563 |
| B | 9.650 | 6.195 | 0.000 | 0.563 |

Clearance is calculated from free cells after allowing for the 0.85 × 0.78 m loaded footprint and cell size. Unknown cells are excluded from free space.

After sourcing the workspace, the installed YAML is available at `$(ros2 pkg prefix --share amr_mapping)/maps/factory_v2/occupancy/factory_v2.yaml`.

Simulation acceptance includes limitations. One historical corrected replay still produced overlapping walls and failed the north–south corridor check. SLAM repeatability is incompletely validated, physical YDLIDAR behavior is untested, and the workspace currently has zero registered colcon tests. See `docs/SLAM_MAPPING.md` for release evidence.
