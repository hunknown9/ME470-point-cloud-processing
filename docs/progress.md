# Progress

Update at the end of every session: what was done, where we stopped, what's next.

## Where we stopped (2026-11-11)
- Pipeline built and verified on turntable scans converted to robot format:
  - `data/cube` (turntable_04, box): neighbour gap 2.00 → 0.565 mm, 97 % within 3σ.
  - turntable_05 (lattice cube): 3.37 → 1.69 mm, 60 % (repetitive lattice confuses ICP); visually good. Only run in
    a scratchpad, not saved here.
- The user judged the pipeline ready for real robot testing. Camera settings are final.
- Handover from the demo-repo session: CLAUDE.md + docs/ written; project-wide `../CLAUDE.md` added.

## First scans with the real arm (2026-11-16, demo for 2026-11-17)
- 3 scans of a ~73-75 mm cube: J1 -30 / 0 / +30 (`wp1` / `wp3` / `wp6`), J2 62, J3 at its forward limit, J4 turned
  by hand (about +-45), J5 = J6 = 0, camera rolled 90 deg on J6. Raw: `raw/arm_demo_2026-11-16/`.
- Demo-only script `demos/arm_demo_2026-11-16/run_demo.py` (pipeline/ untouched) → `results/arm_demo_2026-11-16/`
  (viewers 0-4, `merged.ply`, `merged_squared.ply`, `report.json`). FK = teammate's `DEMO/FK_DEMO.m` in Python
  (`fk.py`). Pose-only placement is off by ~9 cm, so stage 3 first aligns the views on the cube's front face +
  floor, then runs the pipeline's ICP 8/4/2 + pose graph (rmse 0.75-0.82 mm).
- Findings: the camera is level (J3 ≈ 118 deg = forearm vertical, assumed); vs nominal FK the J1 ±30 cameras end
  up ~90 mm closer to the centre view (J1 moved less than 30 deg, or the wrist radius is smaller than FK says) and
  J4 was within ~1 / 7 deg of ±45. Side faces seen at 70-76 deg incidence lean 0.3-4.4 deg (ToF grazing bias) and
  stretch to ~100 mm; clipped to the measured cube, and a "squared" version shears them back to 90 deg.
- Front face bottom: the lowest ~15 mm bulges 1-3 mm towards the camera (multipath in the face/floor corner).
  Fusion now takes the front face from wp1 only (it reaches lowest, 1.4 mm above the floor, and is the cleanest),
  removes spikes at its bottom corners (> 3σ in front of the median per 5 x 10 mm cell, 115 points), and keeps the
  other views for the side/top faces. Earlier tries (re-cut with a +4 mm bottom band, flattening) looked unnatural.
- Front/side seams (2026-11-16 evening): each view is cropped from its raw scan in the cube frame with its own
  floor cut (local floor next to the cube + 3σ; floors differ by up to 4 mm after registration: wp1 -1.9, wp3 -0.8,
  wp6 +2.2 mm). Front face from wp1, but its last 10 mm at each corner from the scan that sees that side (-x: wp1,
  +x: wp6), below wp6's floor cut from wp1. Spikes removed on all front points. The +x side face still starts
  ~4 mm above the floor (wp6's floor). Segmentation is cached in results/.../segmentation_cache.npz so reruns are
  repeatable (delete it to redo the RANSAC fits).
- Top face removed by orientation (top 8 mm, normal within ~35 deg of vertical; 1,992 points), so the walls keep
  their full height. Bottom-corner noise removed: front run-on past the corners, floor-blend trailing > 5 mm in
  front of the face, floor just beside the side faces' bottom edge (167 points).
- Stray points beside the side faces removed: each side face fitted as a plane x = a + b*y + c*z (it leans in
  height too), points more than 3 mm off it dropped (299 points). Near the front corner (-12 < y < -3) only points
  outside the cube are dropped: a two-sided test there emptied the top of the +x seam (the face bends to meet the front).

## Hand-eye calibration tool (2026-12-05)
- ME 445 Lab 6 (fixed RGB camera, planar homography) is not reusable as is; only the checkerboard handling and its
  lesson (validate on points not used for fitting) carry over. Spheres would be the better 3D target on a ToF, but
  none were available, so a checkerboard method was prepared: `tools/hand_eye_checkerboard.py`, procedure and
  expected accuracy in `docs/hand_eye_calibration.md`. Board: user's OpenCV print, 10 x 7 squares (9 x 6 inner
  corners), ~24.5-25 mm squares (to be measured; Lab 6 notes say 23.58 mm).
- Corners from the intensity image, 3D from the Helios points (no intrinsics, same frame as the pipeline), joint
  least squares of T_ee_cam + board pose, leave-one-out check. Input: capture-tool `.npz` (organised payload) +
  `.json` with `T_base_ee` (+ `q_deg`). Synthetic test generator `tools/hand_eye_synthetic.py`.
- Tested on synthetic captures only: 0.003 deg / 0.08 mm without robot error; robot pose noise dominates
  (0.5 mm + 0.1 deg per pose → 1.3 mm). Not tried on a real Helios image of the board yet.
- Same day, after a review with the robot-control session (orchestrated; user approved "둘 다 진행"): calibration is
  needed (1 deg of mount error = 10-20 mm between scan views at 525-779 mm vs the 8 mm ICP window; tape-measured
  mount, unknown angles). EE = DH frame 6 of `../ME470-integrated_sw/config/robot.toml`. The tool now recomputes
  T_base_ee = FK(q_deg) from that `[dh]` and fits a J3 offset with T_ee_cam (J3 belt backlash is loaded on the + side
  by gravity in almost all poses, so it acts as an offset); views with J3 on the - side are a backlash check.
  JSON per view: `q_deg`, `T_base_ee`, `j3_gravity_proxy`, `j3_approach` (robot side writes them). Synthetic
  joint-mode tests recover offset and backlash exactly; 0.1 deg random joint error → ~3 mm leave-one-out.
- **Status (user, 2026-12-05): hand-eye calibration on hold; first scans run WITHOUT it.** Robot side ready and
  waiting: `../ME470-integrated_sw/config/hand_eye_poses.json` (18 poses: 12 calib + 4 check + 2 backlash, board
  flat on the table), `hand_eye_run.py` dry run 18/18, JSON as in `docs/hand_eye_calibration.md`.
- For the uncalibrated scans use the model mount (EE = DH frame 6 of robot.toml, d = [154.375, 0, 0, 181.4, 0,
  138]; 168 waypoints regenerated): view +x6, lens glass 39.25 mm along x6 → T_ee_cam translation [39.25, 0, 0].
  The roll about the view is unknown, so try both and keep the one that registers:
  up = +y6: R = [[0,0,1],[0,-1,0],[1,0,0]] (x_cam = z6; what the 2026-11-16 demo data suggested),
  up = -y6: R = [[0,0,1],[0,1,0],[-1,0,0]] (x_cam = -z6). Expect several mm / ~1-2 deg of error → the 8 mm ICP
  window may not be enough; the demo's front-face pre-alignment trick may be needed again.
- 2026-12-06: camera roll decided by the user: image up = +y6 → `configs/robot/system_uncalibrated.json` holds the
  nominal T_ee_cam [[0,0,1,39.25],[0,-1,0,0],[1,0,0,0]] for the first real scans. The app's scan folders bring their
  own `job.json` with `object_centre_xy_mm`, which now sets the workspace centre (pipeline/config.py; contract in
  `docs/system_and_interface.md`). Run: `python3.12 run_pipeline.py --scan <scan folder> --system
  configs/robot/system_uncalibrated.json --viewer`.
- Needs from the user: measured square size, board on a flat rigid backing, check the print is visible at 850 nm
  (`--detect-only`), 10-20 poses at 0.6-0.7 m with rotations about >= 2 axes, T_base_ee + q_deg per capture.
  Check the FK dimensions first (demo: J1 ±30 cameras ~90 mm off nominal).

## Next steps (to agree with the user; nothing started)
Before the robot arrives:
- [ ] Copy raw turntable captures from `../ME470-point-cloud-demo/data/` (~160 MB) into `raw/` (git-ignored) and
      back them up. Must happen before the demo repo is deleted.
- [x] Make this folder a git repo (then GitHub): done, `origin` = github.com/hunknown9/ME470-point-cloud-processing.
- [ ] Operator-GUI integration: what `run()` must offer the GUI (progress callbacks, errors, partial scans, return
      values), and validation of the scan folder / JSON inputs.
- [ ] Optional: incidence-angle (grazing) filter as a config option (off by default).
- [ ] Optional: 360° turntable scan (12 × 30°) to test the pose graph on a loop vs chained ICP.
- [ ] Optional: ICP degeneracy check (information-matrix eigenvalue ratio).
- [ ] Optional: convert turntable_05 into `data/` and rerun with H ≈ 70 mm.

- [ ] Hand-eye: `--detect-only` on a real capture of the board (visibility at 850 nm, corner detection).

When the robot is assembled: follow `docs/robot_testing.md` (inputs, sanity checks, tuning in pipeline order);
log each test in `docs/test_log.md`.

## Open questions
- Accuracy requirement for pass / rescan (no spec yet).
- Final working distance (~0.5 m, not final) → σ and pixel pitch.
