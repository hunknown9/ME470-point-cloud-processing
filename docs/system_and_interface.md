# System overview and the robot ↔ pipeline interface

## Planned system (2026-11-10, integration with teammates still being decided)
- The robot visits predefined waypoints. At each: stop, capture one scan, save the current pose and the scan.
- Team operator software (GUI): object size and job inputs; buttons start / pause / e-stop / finish & merge.
  "Merge" calls `run_pipeline.run(...)`.
- Configuration is JSON:
  - `system.json`: the cell, set once by engineers (hand-eye, table plane, workspace centre, sensor σ / pitch,
    processing overrides).
  - `job.json`: per scan, written by the GUI (object L/W/H, footprint, tolerance, output voxel, name).

## Scan folder contract (shared with `../ME470-robot-control/`)
Changing anything here means updating both projects.

```
data/<scan name>/
  system.json
  job.json
  view_000.ply   # Helios capture, camera frame, metres in file (comment units metres), valid pixels only
  view_000.json  # {"T_base_ee": [[...4 rows of 4...]], ...}  mm, row-major
  view_001.ply
  view_001.json
  ...
```

- `T_base_ee`: end-effector pose in the robot base frame, 4×4 homogeneous, translation in **mm**, from the
  robot's forward kinematics at the moment of capture (robot stopped).
- `T_a_b` maps frame-b coordinates into frame a. Camera pose: `T_base_cam = T_base_ee @ T_ee_cam`.
- Camera frame: x right, y down, z forward. Extra keys in `view_XXX.json` are allowed and ignored.

### As written by the operator app (ME470-integrated_sw Run scan, 2026-12-06)
- Folder `data/scan_<YYYYmmdd_HHMMSS>/` with `job.json` and `view_XXX.ply` / `.npz` / `.json`; file number =
  plan view - 1 (`"id"` in the JSON). The app does **not** write `system.json`: pass the cell's file with
  `--system` (uncalibrated arm: `configs/robot/system_uncalibrated.json`).
- `view_XXX.json`: `T_base_ee` = FK of the MEASURED joints (DH frame 6 of `robot.toml`), `q_deg`,
  `j3_gravity_proxy`, `j3_approach` (+1 / -1 / 0), plus the capture tool's metadata.
- `job.json`: object L/W/H, footprint, tolerance, voxel, `waypoint_set`, `size_range_in`, and
  **`object_centre_xy_mm`** (x 1000 for the "1m" set, x 800 for "p8m"). The pipeline uses `object_centre_xy_mm`
  as the workspace centre when present, else `system.json` `workspace_center_xy_mm`.
- If a J3 offset comes out of the hand-eye calibration, the app must write `T_base_ee` with q3 + offset
  (`docs/hand_eye_calibration.md`).
