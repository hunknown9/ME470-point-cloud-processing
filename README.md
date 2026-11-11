# ME470 point-cloud processing

Merges the scans a robot takes at several waypoints (Lucid Helios2+ ToF camera on the end effector)
into **one clean point cloud** of the object.

```
ME470-point-cloud-processing/
├── run_pipeline.py        ← the one command you run
├── pipeline/              ← the processing code (Open3D + numpy + scipy)
│   ├── config.py            reads system.json / job.json, builds the workspace, default settings
│   ├── dataset.py           reads a scan folder (view_XXX.ply + view_XXX.json)
│   ├── helios.py            reads Helios capture PLYs (metres or mm → mm)
│   ├── stages.py            the processing stages
│   └── viewer.py            writes the HTML stage viewers
├── configs/               ← templates to copy for a new setup / scan
│   ├── system.template.json
│   ├── job.template.json
│   └── turntable/           turntable calibration (stand-in for the hand-eye)
├── tools/
│   └── turntable_to_robot.py  converts a turntable scan into a scan folder (section 4)
├── data/                  ← INPUT: one folder per scan (any name)
│   └── cube/                test scan (5 views of a box) + its system.json and job.json
├── results/               ← OUTPUT: one folder per run, named after "name" in job.json
└── requirements.txt
```

## 1. Data (input) — `data/<scan name>/`

One folder per scan. For every waypoint the robot software saves a pair:

| File | Content |
|---|---|
| `view_000.ply` | the Helios capture, as saved by the capture tool (camera frame; metres or mm, read from the `comment units` header line) |
| `view_000.json` | `{"id": 0, "T_base_ee": [[...4x4...]]}` — the robot pose (base → end effector, **mm**, 4×4 matrix) at the moment of capture. Extra fields (timestamp, waypoint) are allowed |

A `.ply` without its `.json` (or the reverse) is skipped with a warning, so an interrupted scan still runs.

Two config files describe the cell and the scan. By default they are read from the scan folder
(`data/<scan>/system.json`, `data/<scan>/job.json`); you can also point to them with `--system` / `--job`.

| File | Who writes it | Contents |
|---|---|---|
| `system.json` | engineers, once per setup | hand-eye `T_ee_cam` (end effector → camera), table height, workspace centre, sensor noise σ and point spacing, optional processing overrides |
| `job.json` | operator software, per scan | object size L × W × H, footprint `box` or `cylinder` (if the object may sit at any rotation), placement tolerance, output voxel size, job name |

Start from `configs/system.template.json` and `configs/job.template.json`; every field is explained in
the `_help` entries and at the top of `pipeline/config.py`. All lengths are **mm** in the **robot base frame**
(as read from the robot controller).

**Test scan** `data/cube/`: a box scanned on a turntable at −60…+60° in 30° steps, rewritten as
if a robot had taken it (turntable angle → `T_base_ee`, turntable-axis calibration → `T_ee_cam`).
Its `job.json` uses a **placeholder** workspace (cylinder r 77 mm, height 100 mm).

## 2. Run the pipeline

Requirements: Python 3.12 with Open3D, numpy, scipy (`python3.12 -m pip install -r requirements.txt`).

```bash
cd "/Users/dongheonlee/Desktop/2026 Fall/ME 470/Repository/ME470-point-cloud-processing"
python3.12 run_pipeline.py --scan data/cube --viewer
```

| Option | Meaning |
|---|---|
| `--scan` | scan folder (required) |
| `--system`, `--job` | config files (default: inside the scan folder) |
| `--out` | results folder (default: `results/<job name>/`) |
| `--viewer` | also write HTML viewers of every stage |

Takes about 10 s for 5 views. Lines mentioning Metal / Filament are harmless Open3D log noise.
From other Python code (e.g. the operator software): `from run_pipeline import run; run(scan, system, job, out_dir)`.

### What it does
1. **Place** — every view is moved into the robot base frame with `T_base_cam = T_base_ee @ T_ee_cam`.
2. **Crop** — keep only the workspace: from the table + 3σ (removes the table/floor) up to the object height,
   inside the object box/cylinder (removes background); then statistical outlier removal per view.
3. **Register** — views that overlap are aligned pairwise with point-to-plane ICP, coarse to fine
   (8 → 4 → 2 mm); a pose graph spreads the corrections over all views; the best-connected view stays fixed.
4. **Merge** — combine the views, voxel grid (output resolution), outlier removal, normals → `merged.ply`.

All settings, with where each number comes from, are in `DEFAULT_PROCESSING` in `pipeline/config.py`;
override any of them in `system.json` → `"processing"`.

## 3. Results — `results/<job name>/`

| File | Content |
|---|---|
| `merged.ply` | **the final point cloud** (robot base frame, mm, with normals) |
| `report.json` | every setting used, workspace, point counts per view, per-view ICP corrections (deg / mm), per-pair fit, overlap gaps before / after registration |
| `index.html`, `0_raw.html` … `4_merged.html` | (with `--viewer`) 3D viewers of every stage: 0 raw captures, 1 placed, 2 cropped, 3 registered, 4 merged |

**Open the point cloud** in CloudCompare (or any PLY viewer):

```bash
open -a CloudCompare results/cube/merged.ply
```

**Open the stage viewers**: start a local web server (leave it running, stop with Ctrl+C), then open
http://127.0.0.1:8470/cube/index.html in a browser:

```bash
python3.12 -m http.server 8470 --bind 127.0.0.1 --directory results
```

In the viewers: drag to rotate, right-drag to pan, scroll to zoom; tick views on/off; the gray
checkbox shows the previous stage (what was removed / where the views were before ICP).

**Reading `report.json`**: per-view corrections should be small and random. Large corrections that follow a
pattern over repeated scans point to a hand-eye (or robot) calibration error — recalibrate rather than relying on ICP.

Test-scan result: overlap gap between views 1.82 → 0.68 mm, 92 % of points within 3σ (all overlapping pairs);
31,585 points at 1 mm.

## 4. Turntable scans (before the robot is available)

A turntable scan has Zaber angles instead of robot poses. `tools/turntable_to_robot.py` rewrites it as a
normal scan folder: each angle becomes a pose `T_base_ee = Rz(-sign·angle)`, and the turntable calibration
(`configs/turntable/…_calibration.json`, camera → turntable axis frame) takes the place of the hand-eye.

```bash
python3.12 tools/turntable_to_robot.py --src PATH/TO/RAW_CAPTURES --out data/my_turntable_scan \
    --views view_m60:-60 view_m30:-30 view_0:0 view_p30:30 view_p60:60
python3.12 run_pipeline.py --scan data/my_turntable_scan --viewer
```

- `--views`: each capture file (name without `.ply`) with its Zaber angle in degrees, in capture order.
- The original `.ply` files are copied unchanged; the raw folder can live anywhere.
- `job.json` gets a placeholder workspace (anything on the platter up to `--height`, default 100 mm) — edit it
  if you know the object size. Too high a limit can catch things above the object that do not turn with it.
- The calibration is valid only while the camera and turntable stay where they were (2026-10-28 setup).
  If either moves, the turntable axis has to be calibrated again.
- Rotation direction: the calibration's `sign` (-1) is the physical direction for files named by their true angle.
  `data/cube` was made with `--sign 1` because those captures appear to be named in reverse.

