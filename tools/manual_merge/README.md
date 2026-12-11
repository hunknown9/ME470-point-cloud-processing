# Manual merge (object-based registration, FK used only as a rough prior)

Made for `scan_20261207_160205` (lattice cube, 50.8 mm, 5 views, 2026-12-07) because the robot's FK poses were
too far off for the pipeline (object up to ~60 mm apart between views, 2-5 deg rotation error). Not part of
`pipeline/`; scan-specific choices are marked below. Run every step from the repo root with `python3.12`.

Environment: `MM_SCAN` = scan folder (view_XXX.ply/.json + job.json, required), `MM_OUT` = output folder
(default `results/<scan folder name>_manual`). Example: `MM_SCAN=~/scans/scan_20261207_160205 python3.12 tools/manual_merge/register_init.py`.

| Step | Script | What it does |
|---|---|---|
| 1 | `register_init.py` | Per view: DBSCAN cluster nearest `object_centre_xy_mm` (< 150 mm) = object. Initial guess: FK rotation, translation so the object centroids coincide. Pairwise ICP + pose graph (only an intermediate; step 2 replaces it). Prints each view's object extent: pick two clean views for `MM_REF`. |
| 2 | `register.py` | Reference box = min. oriented box of the `MM_REF` views (default `003,004`), edge = job object size + 4 mm margin. Each other view: 27 start rotations (±10 deg), ICP 8/4/2/1.2 mm (Tukey, point-to-plane), cropped to the box; keep the best fit **within 15 deg of the FK relative rotation** (the lattice cube has 90-deg look-alikes: unconstrained, view 001 locked on 88 deg off). Then 4 rounds of each view vs all others. Writes `poses_final.npy`, `box.npy`, `report.json`. |
| 3 | `fuse_viewers.py` | Fuse (0.5 mm voxel, SOR, normals) → `merged.ply`; stage viewers `0_raw` … `4_merged.html` + `index.html`. |
| 4 | `crop_bottom.py CUT` | Remove the lowest CUT mm along the box's up axis → `merged_crop_XXmm.ply` + `crop_XXmm.html` (red = removed). 2026-12-07: **7 mm** (height 55.7 mm). This was chosen against a wrong cube size of 55.88 mm; the cube is 50.8 mm, so a deeper cut (about 12 mm, see `crop_12mm.html`) should match it better (not re-run). |
| 5 | `mark_tip.py DX Y_MIN`, `apply_tip.py DX` | Hand cleanup in one saved browser view: mark points within DX css px of the leftmost point and below Y_MIN, then remove them → `merged_final.ply`. Camera constants are the user's view (read from the viewer page; see the docstring). 2026-12-07: **15 px, y > 432** (474 points). |
| – | `hole_check.py MARGIN` | Free-space check: flags points that another view looked through (its organized depth, pinhole fitted from the npz, all 3×3 pixels > MARGIN mm farther). 2026-12-07: no filled holes (> 30 mm: 0.1-1 %, never by 2 views; 5-15 mm flags sit on outline edges). |
| – | `render_slides.py still|swing|full [SIZE]` | Slide renders at the user's iso view (shaded points, rotation about the object's vertical axis): `presentation/iso_view.png`, `rotation_swing_60deg.mp4`, `rotation_360deg.mp4` (H.264, 30 fps). |

Re-run check (2026-12-07, into a scratch folder): same relative poses (a common ~0.4 deg frame difference),
final cloud within 0.18 mm median / 0.39 mm 99 % of the saved one (DBSCAN/SOR/pose-graph details vary slightly).

Limits: needs a shape ICP can lock onto (flat-faced cubes, cylinders slide); the result's placement/tilt in the
base frame follows the reference view's FK (only shape is reliable); FK rotation must be within ~15 deg.
