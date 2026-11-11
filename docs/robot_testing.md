# Testing on the real robot

## A. Inputs the user must provide
These replace every value that was estimated from turntable data.

1. **Hand-eye calibration** `T_ee_cam` (e.g. checkerboard or sphere target + `cv2.calibrateHandEye`), saved with
   date and residual.
2. **Table plane** in the base frame: `table.z_mm`, or a plane `[a, b, c, d]` from 3 touched points.
3. **Workspace centre** `workspace_center_xy_mm`: touch a marker or fixture with the robot.
4. **Per capture** `T_base_ee` (4×4, mm) logged by the controller at each waypoint (the team's software saves
   4×4 matrices, so no Euler/quaternion conversion).
5. **Object spec per job**: max L/W/H (mm), footprint `box` or `cylinder`, `placement_tolerance_mm`
   (+ hand-eye residual).
6. **Sensor** σ and pixel pitch at the real working distance and settings: LUCID datasheet (Narrow, 1250 mode:
   0.77 mm @ 0.5 m, 0.84 mm @ 1 m; 5000 mode 0.60 / 0.64 mm) or one documented repeat-capture test.
7. **Robot accuracy / repeatability** (datasheet or measured) + hand-eye residual → first ICP distance.
8. **Desired output resolution** → output voxel. **Accuracy requirement** (open) → pass / rescan thresholds.

Fixed conventions that are not replaced by inputs: SOR 20/2.0, 3σ, ICP voxel 2 × pitch, normal radius 3 mm,
halving schedule, overlap threshold 0.3, pose graph 0.25 / 2.0, reference view = most edges.

## B. Tuning plan
1. **Inputs first** (list A), recording residuals.
2. **Sanity checks before tuning**: one static view; the table should land at z ≈ table_z in the base frame and
   the marker at the workspace centre (viewer stages 1–2). Repeat one waypoint twice → repeatability (pose-only
   gap ≈ noise?).
3. **Reference objects, simplest first**: box with caliper-measured dimensions → cylinder / sphere → irregular,
   thin, holed (largest_cluster stays off) → dark / shiny parts.
4. **Tune in pipeline order, one parameter at a time**, with `--viewer` and `report.json`:
   workspace (nothing of the object cut, no clutter) → ICP schedule (first ≥ observed start error) →
   normal radius → min_overlap (check edges) → output voxel.
   ICP symptoms: views stuck apart = first distance too small; snapping to the wrong place = too large or too
   little overlap; fuzzy/thick surfaces = last distance too large or calibration error.
5. **Watch the corrections**: per-view corrections should be small and random. Large or patterned (like the ~5°
   tilt pattern on turntable_04) across repeated scans = hand-eye / robot calibration error → recalibrate, don't
   tune ICP.
6. **Waypoint set**: vary count and heights; every view must get ≥ 1 edge (`unlinked_views` in the report).
7. **Keep each test's `system.json` / `job.json` with its output**, and add a short entry (date, object, settings changed, result) to `docs/test_log.md`.
8. Evaluate the incidence-angle (grazing) filter there.
