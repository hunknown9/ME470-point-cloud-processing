# ME 470 robotic 3D scanner: point-cloud processing

Merges the views of one scan into **one point cloud of the object**. The scans come from the
operator app ([ME470-integrated_sw](https://github.com/hunknown9/ME470-integrated_sw)): a LUCID
Helios2+ Narrow time-of-flight camera on a 6-DOF arm captures the object from several poses,
and the arm's pose (forward kinematics, FK) is saved with every view.

## Why the merge is guided by an LLM

On the real arm the FK poses are only roughly right: between views the object can appear up
to about 60 mm apart and 2-5 deg turned (joint sag and backlash, camera mount not calibrated).
A fixed pose-based pipeline does not hold up against that. What worked is a set of steps that
uses the **object's own shape** for the alignment and the FK only as a rough prior, with the
choices in each step (which cluster is the object, which views are clean enough to be the
reference, how much to crop, how far the rotation may move) made per scan. Those choices are
made by an LLM coding agent (we used Claude Code) that runs the steps, reads their output and
viewers, and adjusts them, with the steps below as its guideline.

Result on a 55.88 mm lattice cube (5 views, 2026-12-07): the views agree within 0.67-0.76 mm
(ICP fit), about the sensor noise (0.6-0.8 mm).

## Input: a scan folder from the app

```
scan_YYYYmmdd_HHMMSS/
  job.json            object size (mm), object centre, pose set
  view_XXX.ply        capture, camera frame (metres)
  view_XXX.npz        raw camera payload (480 x 640)
  view_XXX.json       robot state: "T_base_ee" (4x4, mm, base -> end effector), measured joints
```

Contract between the app and this repository: [docs/system_and_interface.md](docs/system_and_interface.md).
The camera mount (end effector -> camera, `T_ee_cam`) is nominal, not calibrated:
[configs/robot/system_uncalibrated.json](configs/robot/system_uncalibrated.json).

## Setup

Python 3.12:

```bash
python3.12 -m pip install -r requirements.txt
```

To view `.ply` files: CloudCompare (or any PLY viewer). The HTML viewers need a local web
server (below).

## The merge steps (guideline)

All from the repository root; `MM_SCAN` is the scan folder, results go to
`results/<scan folder name>_manual/` (or `MM_OUT`). Details of every step and the choices
made for the lattice cube: [tools/manual_merge/README.md](tools/manual_merge/README.md).

| Step | Script | What it does | Choice to check per scan |
|---|---|---|---|
| 1. Find the object | `register_init.py` | Per view, clusters the points; the cluster nearest `object_centre_xy_mm` (and under 150 mm) is the object. | Right cluster? (attached table pieces, holders) |
| 2. Rough alignment | `register_init.py` | Orientation from FK, position by putting the object centroids on top of each other (FK positions are the least reliable part). Prints each view's object extent. | Pick two clean views that see the whole object (`MM_REF`) |
| 3. Crop | `register.py` | Box from the reference views, edge = object size from `job.json` + 4 mm; every view is cropped to it. | Margin: enough to keep the object, small enough to drop the table |
| 4. ICP | `register.py` | Each view against the reference: 27 start rotations (+-10 deg), ICP 8 -> 4 -> 2 -> 1.2 mm; only results within 15 deg of the FK rotation count (symmetric objects have look-alike fits 90 deg off); then all views together, 4 rounds. | Per-view fit and rotation vs FK in `report.json` |
| 5. Fuse | `fuse_viewers.py` | 0.5 mm voxel grid, outlier removal, normals -> `merged.ply`; HTML viewers of every stage. | Look at the viewers |
| 6. Clean up (optional) | `crop_bottom.py`, `mark_tip.py` / `apply_tip.py`, `hole_check.py` | Cut the base off, remove marked stray points, check no view looked through a filled hole. | Compare size with the real object |

`render_slides.py` renders still images and rotation videos of the result.

### Running it with an LLM agent

Open an agent (e.g. Claude Code) in this repository and give it the scan folder and the
object, for example:

> Merge the scan in `<path to scan folder>` (object: about 56 mm cube, lattice). Follow the
> steps in README.md and tools/manual_merge/README.md. After each step show me the viewer and
> tell me what you chose and why (object cluster, reference views, crop margin, ICP results
> per view). Adjust the scripts' settings if this object needs it, and tell me what you changed.

What to check before trusting a result:

- every view's ICP fit near the sensor noise (under about 1 mm) and its rotation vs FK small
  (a few degrees);
- the merged size close to the real object;
- in the viewers (`index.html`), no view sitting off or doubled.

Limits: the object needs a shape ICP can lock onto (a flat-faced cube can slide, a cylinder
can turn); the result's placement in the robot frame follows the reference view's FK (the
shape is reliable, the absolute position less so).

### Viewing the results

```bash
python3.12 -m http.server 8470 --bind 127.0.0.1 --directory results
```

then open `http://127.0.0.1:8470/<scan folder name>_manual/index.html` (drag to rotate,
right-drag to pan, scroll to zoom, tick views on and off). `merged.ply` (mm, robot base
frame) opens in CloudCompare.

## Automatic pipeline (when the poses are accurate)

`run_pipeline.py` is the fixed version, driven by the poses alone: place every view with
`T_base_ee @ T_ee_cam`, crop to the object's workspace from `job.json`, pairwise ICP + pose
graph, merge. It works when the poses are within a few mm (it was developed on turntable
scans with a calibrated axis); on the current arm the merge above is needed.

```bash
python3.12 run_pipeline.py --scan <scan folder> --system configs/robot/system_uncalibrated.json --viewer
```

| Option | Meaning |
|---|---|
| `--scan` | scan folder (required) |
| `--system`, `--job` | config files (default: inside the scan folder; `job.json` is written by the app) |
| `--out` | results folder (default `results/<job name>/`) |
| `--viewer` | also write HTML viewers of every stage |

Output in `results/<job name>/`: `merged.ply` (robot base frame, mm, with normals),
`report.json` (settings, point counts, per-view ICP corrections and fit), and with `--viewer`
the stage viewers `0_raw` ... `4_merged.html`. All settings, with where each number comes
from, are in `DEFAULT_PROCESSING` in `pipeline/config.py`; override them in `system.json` ->
`"processing"`. Templates: `configs/system.template.json`, `configs/job.template.json`.

## Layout

```
run_pipeline.py            automatic pipeline (command line, or run(scan, system, job, out_dir))
pipeline/                  its stages: config, dataset reading, Helios PLY reading, stages, HTML viewer
tools/manual_merge/        the guided merge steps
configs/                   system.json / job.json templates; robot/system_uncalibrated.json (nominal camera mount)
docs/system_and_interface.md   app <-> pipeline contract
data/, results/            scans and results, not committed
```
