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
