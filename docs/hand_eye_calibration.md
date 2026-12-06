# Hand-eye calibration with a checkerboard (T_ee_cam)

Tool: `tools/hand_eye_checkerboard.py` (prepared 2026-12-05, J3 offset + FK from joints added the same day; tested on
synthetic captures only). Result goes into
`system.json` → `hand_eye.T_ee_cam` (input 1 in `docs/robot_testing.md`).

## Why this method
- Spheres were the first choice (3D target, no colour-dependent depth bias), but none were available; the user's
  printed board is used instead: OpenCV pattern, **10 x 7 squares = 9 x 6 inner corners**, A4, squares about
  24.5-25 mm (the same board as the ME 445 Lab 6 RGB test; that lab's notes recorded 23.58 mm, so **measure it**).
- Corners are found in the Helios **intensity** image, but their 3D positions come from the Helios **points**
  (board plane fit + local fit around each corner). So: no lens intrinsics needed, and the result is in exactly the
  frame of the point clouds the pipeline fuses (Helios origin = front of the housing, not the optical centre: a
  PnP-based method would be off along the viewing axis by that offset).
- Solve: T_ee_cam, the board pose in the base frame and a **J3 offset** together, least squares over all corners
  of all views, started from `cv2.calibrateHandEye`. The robot poses are recomputed from the measured joint angles
  with the app's model (`../ME470-integrated_sw/config/robot.toml` `[dh]`, DH frame 6 = the end-effector frame).

## End-effector frame and the J3 offset (agreed with the robot-control session, 2026-12-05)
- EE = DH frame 6 of `robot.toml`: on the J6 axis at the lens height (d6 = 96 J5 axis → J6 face + 42 face → lens
  height), z6 = J6 axis, x6 = viewing direction. Not the J6 flange face; that is fine, because a shift along z6 is
  absorbed exactly by T_ee_cam. **Calibration and scanning must use the same FK and the same `[dh]`** (incl. joint
  zeros); each view keeps `q_deg` so poses can be recomputed when `[dh]` changes (then re-solve).
- What a constant T_ee_cam absorbs: J6 zero error and d6 error exactly; J5 / J1-J4 zero errors and link lengths only
  partly (they show up in the leave-one-out error).
- J3 has belt backlash (~5 deg at the joint measured 2026-11-14, before the tensioner) and its encoder is on the
  motor side. While the motor holds, gravity loads the forearm on one side; in our poses almost always the + side
  (hand-eye plan: 12 of 16 strongly +; scan poses: 2 of 168 clearly -). Backlash on a fixed side is the same as a J3
  zero offset, so one parameter **`j3_offset_deg`** is fitted (it also absorbs the J3 zero-reading error, ±1-2 deg):
  `T_base_ee = FK(q with q3 + j3_offset_deg)`. Every pose is approached with J3 from below (`j3_approach = +1`) so
  poses where gravity is weak sit on the same side.
- Views loaded on the - side (`j3_gravity_proxy <= -50 mm`, e.g. the plan's elbow-flipped views 8/9) are left out of
  the first fit and used as a **backlash check**: predicted with the result, and their own J3 offset gives the
  backlash b. If they fit like the others (<= 2 x leave-one-out), all views are refitted; otherwise they stay out
  and poses with J3 on the - side must be avoided or corrected by b.
- **The result is a set**: `T_ee_cam` + `j3_offset_deg` + the `[dh]` they were fitted with (all in
  `hand_eye.json`). At scan time the robot side writes `T_base_ee = FK(q3 + j3_offset_deg)` with that `[dh]`.

## Values for the first session (user, 2026-12-05)
- Board: checker area about 236 x 166.5 mm (10 x 7 squares; user measured 27.6 - 4 cm and 21.65 - 5 cm), i.e.
  23.6 / 23.8 mm per square by direction. Use `--square-mm 23.6` (long side: more squares, matches the Lab 6
  record 23.58 mm) and compare with the size the tool reports; re-measure between inner corner lines if it differs
  by > 0.2 mm (the tool assumes square squares; per-direction sizes would be a small change).
- Glued on 2 mm cardboard: `--board-thickness-mm 2.1`. The board lies **directly on the table** (objects are scanned
  on the table too; user, 2026-12-05) → board top ≈ 2.1 mm, and `table_hint_z_mm` is a direct table-height check.
- Camera (model values, only for the sanity check of the result): 39.25 mm = J6 axis → lens glass (Helios Z origin
  = housing front: same plane if the glass is flush, else a few mm along the view); 42 mm = J6 face → centre of the
  large receiving lens (= Helios X/Y origin). The 90 deg roll of the camera on J6 is still to be read from a scan;
  the calibration does not depend on it.

## What you need
| Item | Notes |
|---|---|
| Board, **flat and rigid** | Glue/tape the print onto something flat (foam board, acrylic, glass, a clipboard). A bent sheet is a direct error. Don't move it during the whole session. |
| **Square size, measured** | Steel ruler or caliper along the long side: first to last inner corner (8 squares) ÷ 8, or the whole 10-square row edge to edge ÷ 10. Pass with `--square-mm`. The tool also prints the size the camera measures; they should agree within ~0.1 mm. |
| Print visible to the Helios | The Helios sees at 850 nm. Inkjet (dye) black can be nearly invisible in near-infrared; laser toner is safe. Check first with `--detect-only` (below). |
| Robot state per capture | JSON next to each `.npz` (robot stopped): `q_deg` (MEASURED: J3-J6 CAN encoders, J1/J2 step counts), `T_base_ee` (= FK(q_deg), 4x4 mm, only a cross-check: the tool recomputes FK and warns if they differ), `j3_gravity_proxy` (mm, z2 · (r × (0,0,-1)), r = J3 axis → EE origin (frame 6); + = gravity pushes J3 towards +), `j3_approach` (+1; 0 = the approach from below was refused → if gravity is weak there too, the view is left out). Written by the robot-control side (`hand_eye_run.py`). |
| Board thickness (optional) | Paper + backing, for the table-height hint. |

## Capture procedure
1. Fix the board on the table near where objects will be scanned. Camera settings: the final ones.
2. **Visibility check** (no robot needed): one or two captures with the capture tool, then
   `python3.12 tools/hand_eye_checkerboard.py --captures <folder> --square-mm <measured> --detect-only`
   and look at `results/hand_eye/<folder>/detections/*.png` (corners drawn, corner 0 circled in red).
3. **Distance 0.6-0.7 m.** At 0.5 m the Narrow lens sees only ~290 x 220 mm, and the board plus its white margin
   nearly fills it; every corner (all 54) must be in the image with some margin, so tilted views need more room.
4. **10-20 poses**, robot stopped at each, one capture each, J3 approached from below. Name them `view_000.npz` +
   `view_000.json` (`{"q_deg": [...], "T_base_ee": [[...]], "j3_gravity_proxy": ..., "j3_approach": 1}`),
   flat in one folder (preferred), or keep the capture tool's own folders and put the keys in its `.json`.
   The plan: `../ME470-integrated_sw/tools/hand_eye_plan.py` (board flat on the table at about (700, 0), 12 calibration
   + 4 check poses, all six joints).
5. **Vary the orientation, not just the position.** Hand-eye is only determined by rotations about at least
   two non-parallel axes: tilt the camera 15-30 deg towards different sides of the board, and turn it about its
   viewing axis (J6/J4) between poses. Pure translations add almost nothing. With only J1-J3 working, J1 (vertical
   axis) and J2/J3 (horizontal axes) give two axes, but J4-J6 make it much better: do the final calibration once
   they run.
6. Keep 3-4 extra poses aside as a check (or rely on the tool's leave-one-out number).
7. Run (the tool never moves the robot):
   `python3.12 tools/hand_eye_checkerboard.py --captures <folder> --square-mm <measured> [--board-thickness-mm t]`
   (`--robot-toml` defaults to `../ME470-integrated_sw/config/robot.toml`; `--no-j3-offset` to compare;
   `--no-fk` uses the JSON `T_base_ee` as is.)

## Reading the result
- `corner rms` / `leave-one-out rms` (mm): how far each corner lands from where the other views put it in the base
  frame. Leave-one-out = calibrate without a view, predict it: the honest accuracy number. It contains the FK
  error, the robot repeatability and the corner noise together.
- `square size seen by the camera` ≠ `--square-mm` → re-measure the board (a wrong size raises the residual even
  when T_ee_cam is fine).
- `j3`: `offset_deg` ± `sigma_deg`, and leave-one-out **with and without** the offset (if it barely helps, the J3 zero
  was already right). `backlash_check`: the - side views' prediction error and the backlash estimate `backlash_deg`;
  `joined_final_fit` says whether they were used.
- `suspect_views` (> 3x the median residual): check those detection images and poses; rerun with `--exclude`.
- `rotation_diversity.axis_spread` near 0 → rotations about one axis only: add poses turned about another axis.
- `board_plane_base`: tilt of the board in the base frame and its height; with the thickness it is a table-height
  hint (`table_hint_z_mm`) for `system.json`. A tilted "table" usually means a base-frame or FK error.
- Output: `results/hand_eye/<folder>/hand_eye.json` (`T_ee_cam`, `j3_offset_deg`, `fk_model`; `T_ee_cam` goes into
  `system.json`, the J3 offset into the robot side's FK), `report.json`, `detections/`.

## Expected accuracy (synthetic tests, 0.6-0.7 m)
Without joints (T_base_ee given directly, 15 views):
| Simulated error | T_ee_cam error | corner rms |
|---|---|---|
| none (σ 0.77 mm depth noise only) | 0.003 deg, 0.08 mm | 0.05 mm |
| dark squares 1.5 mm deeper (ToF intensity bias) | 0.002 deg, 0.7 mm (along the viewing axis) | 0.10 mm |
| dark squares invalid (no depth) | 0.005 deg, 0.06 mm | 0.06 mm |
| robot pose noise 0.5 mm + 0.1 deg per view | 0.1 deg, 1.3 mm | 1.5 mm |
| both of the above | 0.1 deg, 1.9 mm | 1.5 mm |
| robot pose noise 2 mm + 0.5 deg per view | 0.7 deg, 5.8 mm | 7.4 mm |
| wrong square size (24.0 given, 24.5 true) | 0.01 deg, 0.07 mm | 1.6 mm (flagged) |

So the board and the method are good to well under a millimetre; **the robot's pose accuracy sets the result**.
Systematic FK errors (wrong link lengths, J1 angle scale, ~90 mm discrepancy in the 2026-11-16 demo) are partly
absorbed into T_ee_cam and then hold only near the calibration poses: check the FK dimensions first, and judge the
calibration by the leave-one-out number and by poses that were not used.

With joints (robot.toml `[dh]` of 2026-12-05: d1 154.375, d4 181.4, d6 138; 14 views by IK, board at (700, 0,
76.5) — generated before the board moved to the table; the height does not change the method —, 2 views with J3
loaded on the - side):
| Simulated error | T_ee_cam error | J3 offset fitted (true) | backlash check | leave-one-out with / without offset |
|---|---|---|---|---|
| none | 0.002 deg, 0.04 mm | -0.000 (0) | b 0.00 deg, joined | 0.06 / 0.06 mm |
| J3 zero error 1.5 deg | 0.002 deg, 0.04 mm | +1.500 (1.5) | b 0.00 deg, joined | 0.06 / 5.1 mm |
| J3 zero 1.5 + backlash 3 deg | 0.006 deg, 0.08 mm | +2.999 (1.5 + 3/2) | b 3.00 deg, - side views 24 mm off → kept out | 0.06 / 10.3 mm |
| same + 0.1 deg random error on every joint reading | 0.5 deg, 5.7 mm | +3.24 ± 0.02 (3.0) | b 2.86 deg, kept out | 3.0 / 11.6 mm |

Random joint-reading errors of 0.1 deg already cost ~3 mm (leave-one-out): repeatable joint readings matter more
than anything on the camera side.

Test data: `tools/hand_eye_synthetic.py --out <folder> [--dark-bias-mm 1.5] [--dark-invalid]
[--pose-noise-mm 0.5 --pose-noise-deg 0.1]` writes captures with a known `truth.json`; joint mode:
`--robot-toml <toml> [--j3-offset-deg 1.5] [--j3-backlash-deg 3] [--j3-neg-views 2] [--joint-noise-deg 0.1]`.
