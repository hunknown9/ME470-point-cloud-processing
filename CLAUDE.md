# CLAUDE.md — point-cloud processing pipeline

Project-wide context (system, components, shared conventions, working rules) is in `../CLAUDE.md`. Current state
and next steps: `docs/progress.md`.

This pipeline fuses the per-waypoint scans into one cloud: load → place (`T_base_ee @ T_ee_cam`) → workspace crop
+ outlier removal → ICP 8/4/2 mm + pose graph → merge (1 mm voxel). It ends at the merge; numeric QC and meshing
are optional. Verified on Zaber turntable scans converted to robot format. This folder is the **canonical copy**
(created 2026-11-10 from `../ME470-point-cloud-demo/`, which will be deleted). Git repo: github.com/hunknown9/ME470-point-cloud-processing (`main`).

## Docs
- `README.md`: how to add a scan, run, and read results (user manual).
- `docs/progress.md`: where we stopped, next steps, open questions.
- `docs/design_decisions.md`: every stage, every number, and why. Settled with the user; don't change defaults
  without discussing.
- `docs/robot_testing.md`: what the user must provide on the real robot, and the tuning plan. **Raise it when
  robot testing starts.**
- `docs/system_and_interface.md`: the scan-folder contract shared with `../ME470-robot-control/`.
- `docs/hand_eye_calibration.md`: checkerboard hand-eye (T_ee_cam) procedure, tool, expected accuracy.

## Layout
- `run_pipeline.py --scan data/<name> [--system ...] [--job ...] [--out ...] [--viewer]`; also `run()` for the
  operator GUI. Defaults: `<scan>/system.json`, `<scan>/job.json`, output `results/<job name>/`.
- `pipeline/`: `config.py` (system/job JSON + `DEFAULT_PROCESSING`, `Workspace`), `dataset.py`
  (`load_captures`: `view_XXX.ply` + `view_XXX.json`), `helios.py` (read capture PLYs), `stages.py`
  (place, crop, SOR, ICP, pose graph, finalize), `viewer.py` (self-contained three.js HTML).
- `configs/`: `system.template.json`, `job.template.json`, `turntable/turntable_2026-10-28_calibration.json`.
- `tools/turntable_to_robot.py`: turntable capture folder → robot-format scan folder.
- `tools/hand_eye_checkerboard.py` (+ `hand_eye_synthetic.py` test data): T_ee_cam from checkerboard captures
  (capture-tool `.npz` + `T_base_ee`). Needs `opencv-python-headless`.
- `data/cube/`: turntable_04 (box) in robot format. `results/turntable_04_robot/`: reference run.

## Run
- Interpreter `python3.12` (open3d 0.20, numpy, scipy). Metal/Filament log lines are noise.
- Results viewer: serve `results/` on port 8470, open `http://127.0.0.1:8470/<job>/index.html`.

## Conventions
- Capture PLYs from the team's capture tool are **metres** (`comment units metres`), camera frame, float x y z +
  ushort intensity, valid pixels only → `pipeline.helios.read_capture` converts to mm.
- Every processing number comes from user input, a datasheet/spec, or a documented convention, never a per-scan
  judgement. Put new parameters in the config with their source.

## Reference results
- `data/cube`: neighbour gap 2.00 → 0.565 mm, 97 % within 3σ (all pairs 1.815 → 0.682, 92 %), 31,585 points.
- turntable_05 (lattice cube, run only in a scratchpad, not saved): table z 1.2 mm, gap 3.37 → 1.69 mm, 60 %;
  ~380 stray points at 94–103 mm from an overhead object fixed to the camera → use real height (~55 mm + margin,
  H ≈ 70). User judged it visually good.
- Pose graph vs chained ICP: no difference on 5 views without a loop (0.57 vs 0.54 mm). Untested on a loop (360°).

## Gotchas
- Workspace height must come from the real object size: a 150 mm placeholder pulled in a camera-fixed overhead
  object and broke ICP (one pair 23.8°).
- Patterned ICP corrections (turntable_04: ~5° tilt growing with angle) = calibration error → recalibrate, don't
  tune ICP. On turntable data the axis direction from the platter top plane is weak (grazing view).
- Turntable data: `data/cube` was converted with `--sign 1` (its files look reversed); physical sign is −1.
- If camera settings ever change, update σ / pixel pitch in `system.json`.
- Raw turntable captures live only in `../ME470-point-cloud-demo/data/` (git-ignored, not backed up). Copy them
  to `raw/` before that repo is deleted; they cannot be regenerated.
