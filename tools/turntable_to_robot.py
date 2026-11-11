"""
Turn a TURNTABLE scan into a scan folder the pipeline can run (robot format).

A camera orbiting a still object = a still camera with the object turning. With the turntable frame
as the "robot base" (origin on the axis at platter top, z up):

    T_base_ee(i) = Rz(-sign * angle_i)      stands in for the robot pose
    T_ee_cam     = T_base_camera            stands in for the hand-eye (turntable calibration file)

Writes <out>/view_XXX.ply (original capture bytes, untouched) + view_XXX.json, plus system.json and a
job.json with a PLACEHOLDER workspace (cylinder = platter radius, height --height); edit job.json if
you know the object size.

    python3.12 tools/turntable_to_robot.py --src RAW_FOLDER --out data/my_scan \\
        --views view_m60:-60 view_m30:-30 view_0:0 view_p30:30 view_p60:60

--views lists the capture files (name without .ply) in capture order, each with its Zaber angle in degrees.
--calib is the turntable calibration (default: configs/turntable/turntable_2026-10-28_calibration.json);
it is only valid while the camera and turntable stay where they were when it was made.
"""
import argparse
import json
import shutil
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent.parent

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--src", required=True, help="folder with the raw turntable captures (.ply)")
p.add_argument("--out", required=True, help="scan folder to create, e.g. data/my_scan")
p.add_argument("--views", nargs="+", required=True, metavar="FILE:ANGLE",
               help="capture file name (without .ply) and Zaber angle in degrees, in capture order")
p.add_argument("--calib", default=str(HERE / "configs/turntable/turntable_2026-10-28_calibration.json"))
p.add_argument("--sign", type=int, choices=(1, -1), help="override the calibration's rotation sign")
p.add_argument("--name", help="job name = results folder name (default: the --out folder name)")
p.add_argument("--height", type=float, default=100.0, help="placeholder max object height above the platter, mm")
p.add_argument("--voxel", type=float, default=1.0, help="output voxel size, mm")
a = p.parse_args()

calib = json.loads(Path(a.calib).read_text())
T_base_cam = np.asarray(calib["T_base_camera"], float)
sign = a.sign or calib["sign"]
radius = float(calib["platter_radius_mm"])
src, out = Path(a.src), Path(a.out)
out.mkdir(parents=True, exist_ok=True)
for old in list(out.glob("view_*.ply")) + list(out.glob("view_*.json")):
    old.unlink()


def rz(deg):
    t = np.deg2rad(deg)
    T = np.eye(4)
    T[:2, :2] = [[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]]
    return T


for i, spec in enumerate(a.views):
    stem, angle = spec.rsplit(":", 1)
    ply = src / f"{stem}.ply"
    if not ply.exists():
        raise SystemExit(f"missing capture: {ply}")
    shutil.copyfile(ply, out / f"view_{i:03d}.ply")
    (out / f"view_{i:03d}.json").write_text(json.dumps({
        "id": i, "T_base_ee": np.round(rz(-sign * float(angle)), 9).tolist(),
        "turntable_angle_deg": float(angle), "source_file": str(ply)}, indent=1))

(out / "system.json").write_text(json.dumps({
    "units": "mm",
    "hand_eye": {"T_ee_cam": np.round(T_base_cam, 6).tolist(),
                 "source": f"turntable stand-in: {Path(a.calib).name} (sign {sign:+d})"},
    "table": {"z_mm": 0.0},
    "workspace_center_xy_mm": [0.0, 0.0],
    "sensor": {"sigma_mm": 0.77, "pixel_pitch_mm": 0.47,
               "source": "sigma: LUCID Helios2 family datasheet, Narrow, 1250 mode, 0.5 m; pitch: measured at 0.5 m"},
}, indent=1))

side = round(radius * np.sqrt(2), 2)           # cylinder radius = hypot(L, W) / 2 = platter radius
(out / "job.json").write_text(json.dumps({
    "units": "mm", "name": a.name or out.name,
    "_note": f"PLACEHOLDER workspace: anything on the platter (cylinder r {radius:.1f} mm), up to {a.height:g} mm. "
             "Too high a limit can catch things above the object that do not turn with it.",
    "object": {"length": side, "width": side, "height": a.height},
    "footprint": "cylinder", "placement_tolerance_mm": 0.0, "output_voxel_mm": a.voxel,
}, indent=1))
print(f"wrote {len(a.views)} views + system.json + job.json to {out}")
print(f"run:  python3.12 run_pipeline.py --scan {out} --viewer")
