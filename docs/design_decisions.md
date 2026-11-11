# Pipeline design decisions

Agreed with the user on 2026-11-09 … 11-10 while rebuilding the turntable_04 (box) scan step by step and turning
it into `run_pipeline.py`. Rule: **no per-scan judgement**. Every number is a user input, a datasheet value, or a
documented convention. Defaults live in `pipeline/config.py` (`DEFAULT_PROCESSING`) and can be overridden in
`system.json` → `processing`. The user expects to tune these on the real robot (see `robot_testing.md`).

All stages are plain Open3D + numpy/scipy.

## 0. Load
- Per waypoint `view_XXX.ply` (camera frame, metres in file → mm) + `view_XXX.json` with `T_base_ee` (4×4, mm).
- Unpaired files are skipped with a warning.

## 1. Place into the base frame
- `T_base_cam(i) = T_base_ee(i) @ T_ee_cam` (hand-eye from `system.json`).
- No refinement here; the poses are trusted as given.

## 2. Workspace crop + outlier removal
- One crop in the base frame removes background **and** floor:
  - z from `table_z + 3σ` (floor margin = `floor_margin_sigma` × σ) to `table_z + H + m`.
  - Footprint box: `center ± (L/2 + m, W/2 + m)`; or cylinder (object may be rotated on the table):
    `r = sqrt(L² + W²)/2 + m`.
  - Inputs: table z (or plane), workspace centre, object L/W/H, placement tolerance m (all from system/job JSON).
- σ = 0.77 mm: LUCID datasheet precision, Helios2+ Narrow, 1250 mode, 0.5 m. Floor margin 3σ = 2.31 mm.
- Statistical outlier removal: 20 neighbours, std ratio 2.0 (Open3D tutorial defaults).
- Largest-cluster (DBSCAN, eps 4 mm, min 10 points): **off by default**, because it deletes objects that appear
  as several pieces (holes, thin parts). Optional flag.
- Why the crop works for "points on top of the box": those were background ~0.5 m behind lining up in
  perspective; radius + height remove them. Points truly on the top edge remain (no incidence-angle filter yet).

## 3. ICP preparation
- ICP voxel = 2 × pixel pitch = 0.94 mm (pitch 0.47 mm at 0.5 m).
- Normals: radius 3 mm (≈ 30 neighbours at the ICP voxel; matches max_nn 30), oriented toward each view's camera.
- The robot scans from a fixed distance (~0.5 m, not final), so pitch-based values stay valid. If the distance
  changes, update pitch and σ.

## 4. Registration: ICP + pose graph
- Point-to-plane ICP, coarse to fine: max correspondence distance **8 → 4 → 2 mm**, 30 iterations each.
  - First value ≥ expected start error (robot accuracy + hand-eye residual); last ≈ 2–3σ.
- Edges: every pair whose overlap fitness ≥ **0.3** at 8 mm (not only neighbours). Non-neighbour edges are
  marked uncertain.
- Open3D pose graph, LM: edge prune threshold 0.25, loop-closure preference 2.0 (Open3D defaults).
- Reference view = the one with most edges (tie → largest summed fitness).
- Report per-view corrections (deg, mm), per-edge fitness/RMSE, unlinked views → `report.json`.
- Pose graph vs chained ICP gave the same result on 5 views in a line; kept for loops, many views, and
  robustness to one bad match.

## 5. Final merge (end of the pipeline)
- Per view: voxel + normals toward that view's camera, then combine → voxel **1 mm** (user's choice for visual
  quality) → SOR 20/2.0 → normals (radius 2 × output voxel).
- Numeric QC (step 6) and meshing are optional and not part of the pipeline.

## Open items
- Incidence-angle (grazing) filter: not in the pipeline; candidate to evaluate on the robot.
- 360° loop test to show the pose-graph benefit.
- ICP degeneracy check (information-matrix eigenvalue ratio): a one-time choice, tune on test objects.
