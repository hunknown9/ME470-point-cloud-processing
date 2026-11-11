"""
Point-cloud processing pipeline — merge stop-and-scan robot captures into one clean point cloud.

Inputs
    --scan    folder with view_XXX.ply + view_XXX.json per waypoint (or the older poses.json layout),
              see pipeline/dataset.py
    --system  system.json: hand-eye, table, workspace centre, sensor, processing settings (pipeline/config.py)
              default: <scan>/system.json
    --job     job.json: object size, footprint, placement tolerance, output voxel (written by the operator software)
              default: <scan>/job.json
    --out     results folder, default: results/<job name>/ next to this script

Stages (all in the robot base frame after stage 1)
    1. place      T_base_cam(i) = T_base_ee(i) @ T_ee_cam, move every view into the base frame
    2. crop       workspace from the config: above the table by 3 sigma (removes the floor), inside the
                  object box/cylinder (removes background); per-view statistical outlier removal;
                  optional largest-cluster filter (off by default)
    3. register   ICP grid + normals toward each camera; pairs that overlap get multiscale point-to-plane ICP
                  (e.g. 8 -> 4 -> 2 mm); a pose graph spreads the corrections; the best-connected view stays fixed
    4. merge      per-view normals → combine → output voxel grid → outlier removal → merged.ply
Report (report.json): every setting, workspace, point counts, per-view corrections (deg / mm), per-edge fit,
overlap gaps before/after registration (informational). Large or patterned corrections mean the
hand-eye calibration (or robot accuracy) is off — recalibrate rather than trusting ICP.

    python3.12 run_pipeline.py --scan data/turntable_04_robot --viewer
    python3.12 run_pipeline.py --scan data/my_scan --system configs/system.json --job my_job.json

Or from other Python code (e.g. the operator software):  run(scan, system, job, out_dir)
"""
import argparse
import copy
import json
import time
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from pipeline import config, dataset, stages, viewer

HERE = Path(__file__).resolve().parent


def _gap_summary(clouds, pairs, sigma, window=10.0):
    """Median nearest-neighbour distance (within `window` mm) over overlapping pairs, and share within 3 sigma."""
    d = []
    for i, j in pairs:
        a, b = np.asarray(clouds[i].points), np.asarray(clouds[j].points)
        for s, t in ((a, b), (b, a)):
            dd = cKDTree(t).query(s)[0]
            d.append(dd[dd < window])
    if not d:
        return None
    d = np.concatenate(d)
    return {"median_mm": round(float(np.median(d)), 3), "within_3sigma": round(float(np.mean(d < 3 * sigma)), 3)}


def run(scan, system, job, out_dir=None, make_viewer=False, log=print):
    t0 = time.time()
    cfg = config.load(system, job)
    P, ws = cfg.proc, cfg.workspace
    scan = Path(scan)
    out = Path(out_dir) if out_dir else HERE / "results" / cfg.job.get("name", scan.name)
    out.mkdir(parents=True, exist_ok=True)

    # ---- load -------------------------------------------------------------------------
    if (scan / "poses.json").exists():
        ds = dataset.load(scan)
        if not np.allclose(ds.T_ee_cam, cfg.T_ee_cam):
            log("  note: poses.json has its own T_ee_cam; using the hand-eye from the system config")
    else:
        ds = dataset.load_captures(scan, cfg.T_ee_cam, log=log)
    n = len(ds.views)
    log(f"loaded {n} views from {scan}")

    # ---- 1. place -----------------------------------------------------------------------
    placed, T_base_cam = stages.place(ds, cfg.T_ee_cam)
    cams = [T[:3, 3] for T in T_base_cam]

    # ---- 2. crop ------------------------------------------------------------------------
    log(f"workspace: {ws.describe()}")
    cropped, counts = [], []
    for c in placed:
        k = stages.crop_workspace(c, ws)
        n_crop = len(k.points)
        if len(k.points) > P["sor"]["nb_neighbors"]:
            k, _ = k.remove_statistical_outlier(**P["sor"])
        if P["largest_cluster"]["enabled"]:
            k = stages.largest_cluster(k, P["largest_cluster"]["eps_mm"], P["largest_cluster"]["min_points"])
        cropped.append(k)
        counts.append({"raw": len(c.points), "in_workspace": n_crop, "after_cleanup": len(k.points)})
    empty = [i for i, k in enumerate(cropped) if len(k.points) < 50]
    if empty:
        log(f"  WARNING: views {empty} have (almost) no points in the workspace — check placement / table height")

    # ---- 3. register --------------------------------------------------------------------
    icp = P["icp"]
    prepped = [stages.prep_icp(k, cam, cfg.icp_voxel, icp["normal_radius_mm"], icp["max_nn"])
               for k, cam in zip(cropped, cams)]
    log(f"registration: ICP voxel {cfg.icp_voxel:.2f} mm, normal radius {icp['normal_radius_mm']} mm, "
        f"schedule {icp['schedule_mm']} mm")
    C, reg_report = stages.refine_pose_graph(
        prepped, icp["schedule_mm"], icp["min_overlap"], icp["max_iteration"],
        P["pose_graph"]["edge_prune_threshold"], P["pose_graph"]["preference_loop_closure"],
        P["pose_graph"]["reference"], log=log)
    pairs = [(e["source"], e["target"]) for e in reg_report["edges"]]
    refined = [copy.deepcopy(k).transform(Ci) for k, Ci in zip(cropped, C)]
    refined_prep = [copy.deepcopy(k).transform(Ci) for k, Ci in zip(prepped, C)]
    cams_refined = [(Ci @ T)[:3, 3] for Ci, T in zip(C, T_base_cam)]
    per_view = []
    for v, Ci, cnt in zip(ds.views, C, counts):
        rot_deg, tr_mm = stages.correction_size(Ci)
        per_view.append({"id": v.id, **cnt, "correction_deg": round(rot_deg, 3), "correction_mm": round(tr_mm, 3),
                         "C": np.round(Ci, 6).tolist()})
        log(f"  view {v.id:3d}: correction {rot_deg:5.2f} deg, {tr_mm:5.2f} mm")
    gaps = {"before": _gap_summary(prepped, pairs, cfg.sigma), "after": _gap_summary(refined_prep, pairs, cfg.sigma)}
    log(f"  overlap gaps (informational): before {gaps['before']}, after {gaps['after']}")

    # ---- 4. merge -----------------------------------------------------------------------
    merged = stages.finalize(refined, cams_refined, cfg.output_voxel,
                               P["output"]["normal_radius_voxel_multiple"] * cfg.output_voxel,
                               P["sor"]["nb_neighbors"], P["sor"]["std_ratio"])
    o3d.io.write_point_cloud(str(out / "merged.ply"), merged)
    log(f"merged: {len(merged.points):,} points at {cfg.output_voxel} mm → {out / 'merged.ply'}")

    report = {
        "scan": str(scan), "units": "mm, deg", "frame": "robot base",
        "elapsed_s": round(time.time() - t0, 1),
        "inputs": {"system": str(system), "job": str(job), "job_values": cfg.job},
        "sensor": {"sigma_mm": cfg.sigma, "pixel_pitch_mm": cfg.pitch},
        "workspace": ws.describe(), "processing": P,
        "derived": {"icp_voxel_mm": cfg.icp_voxel, "output_voxel_mm": cfg.output_voxel},
        "views": per_view, "registration": reg_report, "overlap_gaps": gaps,
        "output": {"merged": "merged.ply", "points": len(merged.points)},
    }
    (out / "report.json").write_text(json.dumps(report, indent=1))

    if make_viewer:
        _write_viewers(out, ds, T_base_cam, placed, cropped, refined, merged, reg_report["reference_view"], gaps)
        log(f"viewers: {out / 'index.html'}")
    return report


def _write_viewers(out, ds, T_base_cam, placed, cropped, refined, merged, ref, gaps):
    col = lambda i: viewer.PALETTE[i % len(viewer.PALETTE)]
    name = lambda v: f"view {v.id}"
    pts = lambda c: np.asarray(c.points)
    eye = T_base_cam[ref][:3, 3]
    center = np.median(np.concatenate([pts(c) for c in cropped if len(c.points)]), axis=0)
    base = dict(up=(0, 0, 1), eye=eye, center=center)
    stages = [
        ("0_raw.html", "0 · raw captures (camera frame)",
         [viewer.layer(name(v), pts(v.cloud), col(i)) for i, v in enumerate(ds.views)],
         dict(up=(0, -1, 0), eye=(0, 0, 0), center=np.median(pts(ds.views[ref].cloud), axis=0)),
         "camera frame, mm, no processing", None),
        ("1_placed.html", "1 · pose-based merge (base frame)",
         [viewer.layer(name(v), pts(c), col(i)) for i, (v, c) in enumerate(zip(ds.views, placed))],
         base, "T_base_ee @ T_ee_cam, nothing removed", None),
        ("2_cropped.html", "2 · workspace crop (background + floor removed)",
         [viewer.layer(name(v), pts(c), col(i), ghost=pts(p))
          for i, (v, c, p) in enumerate(zip(ds.views, cropped, placed))],
         base, "kept: inside the workspace, outliers removed", "show stage 1"),
        ("3_registered.html", "3 · ICP + pose graph",
         [viewer.layer(name(v), pts(r), col(i), ghost=pts(c))
          for i, (v, r, c) in enumerate(zip(ds.views, refined, cropped))],
         base, f"overlap gap median {gaps['before'] and gaps['before']['median_mm']} → "
               f"{gaps['after'] and gaps['after']['median_mm']} mm", "show before ICP"),
        ("4_merged.html", "4 · merged (final)",
         [viewer.layer("merged", pts(merged), "#E24B4A")], base, "merged.ply as saved", None),
    ]
    links = []
    for fname, title, layers, view_kw, note, ghost_label in stages:
        viewer.write(out / fname, title, layers, note=note, ghost_label=ghost_label or "", **view_kw)
        links.append(f'<a href="{fname}">{title}</a>')
    (out / "index.html").write_text(
        "<!doctype html><html><head><meta charset='utf-8'><title>scan stages</title><style>"
        "body{margin:0;padding:24px;background:#111;color:#ddd;font:14px -apple-system,sans-serif}"
        "a{display:block;margin:10px 0;padding:12px 14px;border:1px solid #333;border-radius:8px;color:#ddd;"
        "text-decoration:none}a:hover{background:#1c1c1c}</style></head><body>"
        f"<h3 style='font-weight:500'>{out.name} · robot pipeline stages</h3>{''.join(links)}</body></html>")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scan", required=True)
    p.add_argument("--system", help="default: <scan>/system.json")
    p.add_argument("--job", help="default: <scan>/job.json")
    p.add_argument("--out", help="results folder (default results/<job name>/)")
    p.add_argument("--viewer", action="store_true", help="also write HTML stage viewers + index.html")
    a = p.parse_args()
    run(a.scan, a.system or Path(a.scan) / "system.json", a.job or Path(a.scan) / "job.json", a.out, a.viewer)
