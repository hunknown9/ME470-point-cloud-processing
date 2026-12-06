"""
One-off demo (2026-11-16): fuse three scans taken with the partly built arm.

Setup (user): zero pose = arm straight up. J1/J2 commanded (J2 62 deg, J1 -30 / 0 / +30), J3 held at its
forward limit, J4 turned by hand about +-45 deg so the camera faces the cube, J5 = J6 = 0. Camera mounted rolled
90 deg clockwise. Only J1/J2 are accurate, so the pipeline's pose-only placement is coarse here; this script adds
demo-only steps around the pipeline functions (pipeline/ is not modified):

  0 raw scans (camera frame)
  1 pose alignment: teammate FK (DEMO/FK_DEMO.m) with commanded J1/J2 and nominal J3 / J4 / mount
  2 workspace crop: floor plane removed (3 sigma) + nearest object cluster kept (the cube)
  3 registration: views aligned on the cube's front face + floor (seen in all three scans), then the pipeline's
    ICP 8/4/2 mm + pose graph (pipeline.stages.refine_pose_graph)
  4 fusion: points clipped to the measured cube box (removes the stretched grazing-angle edges),
    then the pipeline's final merge (pipeline.stages.finalize, 1 mm voxel)

Run from the repository root:  python3.12 demos/arm_demo_2026-11-16/run_demo.py
"""
import json
import re
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(HERE))
from fk import fk  # noqa: E402
from pipeline import stages, viewer  # noqa: E402
from pipeline.helios import read_capture  # noqa: E402

RAW = ROOT / "raw" / "arm_demo_2026-11-16"
OUT = ROOT / "results" / "arm_demo_2026-11-16"
SIGMA = 0.77          # mm, datasheet (Narrow, 1250 mode, 0.5 m)
NEAR_MM = 900         # only the near scene is used to find the floor and the cube

# File names as captured (checked against the registration: wp1 is the J1 = -30 view).
# J4 sign in this FK: +J4 turns the camera clockwise seen from above, so J1 -30 needs J4 about -45.
VIEWS = [  # (file, J1 deg, nominal J4 deg)
    ("wp1.ply", -30.0, -45.0),
    ("wp3.ply", 0.0, 0.0),
    ("wp6.ply", 30.0, 45.0),
]
J2 = 62.0
J3_NOMINAL = 118.0    # forearm vertical: the camera is level in all scans (floor normal within 1 deg of camera x)
COLORS = ["#378ADD", "#1D9E75", "#E24B4A"]
# camera axes in frame 6: x_cam = z6 (down, camera rolled 90 deg), y_cam = -y6, z_cam = x6 (viewing direction)
R_6_CAM = np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]], float)


def T_base_cam_nominal(j1, j4):
    T, _ = fk([j1, J2, J3_NOMINAL, j4, 0, 0])
    M = np.eye(4)
    M[:3, :3] = R_6_CAM
    return T @ M


def tf(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def fit_plane(pc, thr, iters):
    """RANSAC plane, then least-squares refits on the points within thr (removes most of RANSAC's run-to-run
    randomness). Returns ([a, b, c, d], inlier indices)."""
    pts = np.asarray(pc.points)
    plane, _ = pc.segment_plane(thr, 3, iters)
    plane = np.asarray(plane)
    for _ in range(3):
        inl = np.flatnonzero(np.abs(pts @ plane[:3] + plane[3]) < thr)
        c = pts[inl].mean(0)
        n = np.linalg.svd(pts[inl] - c, full_matrices=False)[2][-1]
        if n @ plane[:3] < 0:
            n = -n
        plane = np.r_[n, -n @ c]
    inl = np.flatnonzero(np.abs(pts @ plane[:3] + plane[3]) < thr)
    return plane, inl.tolist()


def find_floor_and_cube(p):
    near = p[p[:, 2] < NEAR_MM]
    rest = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(near))
    for _ in range(6):        # largest plane whose normal is ~ x_cam (down: the camera is rolled 90 deg)
        plane, inl = fit_plane(rest, 2 * SIGMA, 5000)
        plane = np.asarray(plane) / np.linalg.norm(plane[:3])
        if abs(plane[0]) > 0.9:
            break
        rest = rest.select_by_index(inl, invert=True)
    if plane[0] < 0:
        plane = -plane
    dist = near @ plane[:3] + plane[3]          # < 0 above the floor
    above = near[dist < -3 * SIGMA]
    lab = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(above)).cluster_dbscan(4.0, 10))
    sizes = [(lab == k).sum() for k in range(lab.max() + 1)]
    # nearest large cluster that stands up from the floor (> 40 mm tall) = the cube;
    # leftover floor strips (the floor is not one perfect plane) are flat and are skipped
    tall = lambda k: np.ptp(np.percentile(-(above[lab == k] @ plane[:3]), [1, 99])) > 40
    cands = [k for k in range(lab.max() + 1) if sizes[k] > 2000 and tall(k)]
    k = min(cands, key=lambda k: np.median(above[lab == k][:, 2]))
    return plane, above[lab == k]


def cube_frame(cube, plane):
    """Pose of the cube's front face in the camera frame: origin = bottom centre of the face (on the floor),
    x along the face, y out of the face (towards the camera), z up. Also returns width and height."""
    nf, d = plane[:3], plane[3]
    up = -nf
    rest = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cube))
    best = None
    for _ in range(4):
        pl, inl = fit_plane(rest, 1.5, 3000)
        pl = np.asarray(pl)
        pts = np.asarray(rest.points)[inl]
        if abs(pl[:3] @ up) < 0.15 and (best is None or len(pts) > len(best[1])):
            best = (pl, pts)
        rest = rest.select_by_index(inl, invert=True)
        if len(rest.points) < 300:
            break
    pl, pts = best
    n = pl[:3] - (pl[:3] @ up) * up
    n /= np.linalg.norm(n)
    if n[2] > 0:
        n = -n
    h = np.cross(n, up)          # right-handed frame (h, n, up)
    u, v = pts @ h, pts @ up
    lo, hi = np.percentile(u, [0.5, 99.5])
    mid = pts.mean(0) + ((lo + hi) / 2 - pts.mean(0) @ h) * h
    mid = mid - (mid @ nf + d) * nf
    T = np.eye(4)
    T[:3, :3] = np.stack([h, n, up], 1)
    T[:3, 3] = mid
    return T, hi - lo, np.percentile(v, 99.5) - mid @ up


def white_viewer(path):
    """Viewer tweaks for photos: white background, no axes, smallest point size."""
    s = Path(path).read_text()
    for a, b in [("background:#111;color:#ddd", "background:#fff;color:#222"),
                 ("background:rgba(0,0,0,.6)", "background:rgba(255,255,255,.85);box-shadow:0 1px 4px rgba(0,0,0,.2)"),
                 ("new THREE.Color(0x111111)", "new THREE.Color(0xffffff)"),
                 ("scene.add(new THREE.AxesHelper(50));", ""),
                 ('step="0.5" value="1.5"', 'step="0.5" value="0.5"'),
                 ("size:1.5, sizeAttenuation", "size:0.5, sizeAttenuation"),
                 ("color:'#555', size:1,", "color:'#aaa', size:0.5,")]:
        s = s.replace(a, b)
    Path(path).write_text(s)


def write(name, title, layers, **kw):
    viewer.write(OUT / name, title, layers, **kw)
    white_viewer(OUT / name)


def main():
    o3d.utility.random.seed(0)          # RANSAC plane fits: same result every run
    OUT.mkdir(parents=True, exist_ok=True)
    report = {"views": []}
    raw, floors, cubes, T_cam_cube, labels = [], [], [], [], []
    # The RANSAC floor / face fits vary slightly between runs; the first run's segmentation is cached so every
    # later run (and every tweak of the fusion step) starts from the same points. Delete the file to redo it.
    cache_path = OUT / "segmentation_cache.npz"
    cache = dict(np.load(cache_path)) if cache_path.exists() else {}
    for (f, j1, j4), col in zip(VIEWS, COLORS):
        p, _ = read_capture(RAW / f)
        if f + "_cube" in cache:
            plane, cube = cache[f + "_plane"], cache[f + "_cube"]
        else:
            plane, cube = find_floor_and_cube(p)
            cache[f + "_plane"], cache[f + "_cube"] = plane, cube
        if f + "_Tc" not in cache:
            Tc, w, h = cube_frame(cube, plane)
            cache[f + "_Tc"], cache[f + "_wh"] = Tc, np.array([w, h])
        Tc, (w, h) = cache[f + "_Tc"], cache[f + "_wh"]
        raw.append(p); floors.append(plane); cubes.append(cube); T_cam_cube.append(Tc)
        labels.append(f"J1 {j1:+.0f}° ({f})")
        print(f"{f}: {len(p)} pts, cube {len(cube)} pts, front face {w:.1f} x {h:.1f} mm, "
              f"camera {-(plane[3]):.0f} mm above the floor")
        report["views"].append({"file": f, "J1_deg": j1, "J2_deg": J2, "J4_nominal_deg": j4,
                                "front_face_mm": [round(w, 1), round(h, 1)]})
    np.savez(cache_path, **cache)

    # 0 raw (camera frame; x_cam points down because the camera is rolled)
    write("0_raw.html", "0 · Raw Scans",
          [viewer.layer(l, p[p[:, 2] < 2500], c, f"{len(p):,} pts") for l, p, c in zip(labels, raw, COLORS)],
          note="camera frame, mm, no processing", up=(-1, 0, 0))

    # 1 pose alignment with nominal joint values
    T_nom = [T_base_cam_nominal(j1, j4) for _, j1, j4 in VIEWS]
    placed = [tf(T, p[p[:, 2] < 2500]) for T, p in zip(T_nom, raw)]
    write("1_pose_alignment.html", "1 · Pose Alignment",
          [viewer.layer(l, p, c, "FK") for l, p, c in zip(labels, placed, COLORS)],
          note=f"robot base frame; FK with J1 commanded, J2 {J2:.0f}°, J3 {J3_NOMINAL:.0f}° (est.), J4 ±45° (by hand), mount 0")

    # 2 workspace crop (floor + background removed), still at the nominal poses
    cube_nom = [tf(T, c) for T, c in zip(T_nom, cubes)]
    centre = cube_nom[1].mean(0)
    cam_eye = centre + np.array([-260.0, -170.0, 170.0])
    write("2_workspace_crop.html", "2 · Workspace Crop",
          [viewer.layer(l, c, col, f"{len(c):,} pts") for l, c, col in zip(labels, cube_nom, COLORS)],
          note="floor (3σ) and background removed; same poses as stage 1", center=centre, eye=cam_eye)

    # 3 registration: front face + floor (all views) → pipeline ICP + pose graph
    T_base_cube = T_nom[1] @ T_cam_cube[1]                       # anchor: centre view
    T_reg = [T_base_cube @ np.linalg.inv(Tc) for Tc in T_cam_cube]
    voxel = 2 * 0.47
    pcs = []
    for T, c in zip(T_reg, cubes):
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(tf(T, c)))
        pcs.append(stages.prep_icp(pc, T[:3, 3], voxel, 3.0))
    C, pg = stages.refine_pose_graph(pcs, [8.0, 4.0, 2.0], log=print)
    T_fin = [Ci @ T for Ci, T in zip(C, T_reg)]
    reg_cubes = [tf(T, c) for T, c in zip(T_fin, cubes)]
    centre = reg_cubes[1].mean(0)
    cam_eye = centre + np.array([-260.0, -170.0, 170.0])
    write("3_icp_refinement.html", "3 · ICP Refinement",
          [viewer.layer(l, c, col, f"{len(c):,} pts", ghost=g)
           for l, c, col, g in zip(labels, reg_cubes, COLORS, cube_nom)],
          note="aligned on the cube front face + floor, then ICP 8/4/2 mm + pose graph",
          center=centre, eye=cam_eye, ghost_label="show stage 2 (before)")
    report["pose_graph"] = pg

    # what the registration says about the real joint values / mount (relative to the nominal FK)
    for v, Tn, Tf in zip(report["views"], T_nom, T_fin):
        D = np.linalg.inv(Tn) @ Tf
        v["camera_shift_from_nominal_mm"] = np.round(Tf[:3, 3] - Tn[:3, 3], 1).tolist()
        v["camera_yaw_from_nominal_deg"] = round(float(np.degrees(np.arctan2(
            (Tf[:3, 2] @ [0, 1, 0]), (Tf[:3, 2] @ [1, 0, 0])) - np.arctan2(Tn[1, 2], Tn[0, 2]))), 1)
        v["rotation_from_nominal_deg"] = round(float(np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1)))), 1)

    # 4 fusion: clip to the measured cube box in the cube frame, then the pipeline's final merge
    Tb = T_fin[1] @ T_cam_cube[1]                                    # cube frame (base)
    np.savez(OUT / "transforms.npz", T_base_cam=np.stack(T_fin), T_base_cube=Tb)
    inv = np.linalg.inv(Tb)
    allc = np.concatenate([tf(inv, c) for c in reg_cubes])
    face = allc[np.abs(allc[:, 1]) < 1.5]                           # front face points from all views
    half = np.percentile(np.abs(face[:, 0]), 99.5)
    width = 2 * half
    height = np.percentile(allc[:, 2], 99.5)
    m = 1.0
    # Start from the stage-3 points. The front face is taken from one view only (FRONT_VIEW: its front reaches
    # lowest and is the cleanest); the other views keep their side / top faces. Front-face points that stick
    # out from the face's own local shape (spikes at the bottom corners, where the face meets the floor) are
    # removed: median depth per 5 x 10 mm cell (x, z), drop points more than 3 sigma in front of it.
    # Near each front corner (last CORNER_MM of the face) the front comes from the view that also sees that side
    # face, so the face and the side come from one scan and the seam is continuous.
    FRONT_VIEW, CORNER_MM = 0, 10.0
    # Points come from each raw scan, cropped to the cube box in the common cube frame. Floor cut per view at
    # its own floor height next to the cube + 3 sigma: after registration the floors differ by a few mm between
    # views (-1.4 / -0.7 / +2.2 mm), and one shared cut left gaps at the bottom of the seams.
    qs, cuts = [], []
    report["local_floor_mm"] = {}
    for (f, _, _), T, p in zip(VIEWS, T_fin, raw):
        q = tf(inv @ T, p[p[:, 2] < NEAR_MM])
        fl = q[(np.abs(q[:, 0]) < 120) & (q[:, 1] > 8) & (q[:, 1] < 80) & (np.abs(q[:, 2]) < 15), 2]
        zf = float(np.median(fl))
        report["local_floor_mm"][f] = round(zf, 2)
        cuts.append(zf + 3 * SIGMA)
        qs.append(q[(np.abs(q[:, 0]) <= half + 4.0) & (q[:, 1] >= -width - m) & (q[:, 1] <= 12)
                    & (q[:, 2] >= zf + 3 * SIGMA) & (q[:, 2] <= height + m)])
    side_view = {s: max((0, 2), key=lambda i: ((s * qs[i][:, 0] > half - 3) & (qs[i][:, 1] < -10)).sum())
                 for s in (-1, 1)}                      # wp1 / wp6 (the centre view sees the sides edge-on)
    report["front_face"] = {"view": VIEWS[FRONT_VIEW][0], "spike_points_removed": 0,
                            "corner_views": {("+x" if s > 0 else "-x"): VIEWS[v][0] for s, v in side_view.items()}}
    for i, q in enumerate(qs):
        front = q[:, 1] > -3
        owner = np.full(len(q), FRONT_VIEW)
        for s, v in side_view.items():
            # below that view's floor cut the corner is taken from FRONT_VIEW instead (its floor sits lower)
            owner[(s * q[:, 0] > half - CORNER_MM) & (q[:, 2] >= cuts[v])] = v
        f = q[front & (owner == i)]
        if len(f):
            cell = np.floor(f[:, 0] / 5).astype(int) * 1000 + np.floor(f[:, 2] / 10).astype(int)
            med = np.zeros(len(f))
            for c in np.unique(cell):
                med[cell == c] = np.median(f[cell == c, 1])
            spike = f[:, 1] > med + 3 * SIGMA
            report["front_face"]["spike_points_removed"] += int(spike.sum())
            f = f[~spike]
        qs[i] = np.concatenate([q[~front], f])
    # sideways limit is wider than the front face (+4 mm): near the front corners the side faces sit 1-2 mm
    # outside the front face's edge, and a tight limit cut them (gap between the front and the side faces)
    keeps = [(np.abs(q[:, 0]) <= half + 4.0) & (q[:, 1] >= -width - m) & (q[:, 2] <= height + m) for q in qs]
    # the centre view sees the side faces almost edge-on (~86 deg): drop those few points (they stuck out as fins)
    keeps[1] &= ~((np.abs(qs[1][:, 0]) > half - 3) & (qs[1][:, 1] < -3))
    # Top face: not a scan target (only seen at grazing angles). Removed by orientation, not by lowering the
    # height limit, so the front / side faces keep their full height: points in the top 8 mm whose normal is
    # within ~35 deg of vertical.
    # Bottom corners: the front face run on past the corner near the floor (mixed pixels): drop points outside
    # the front face's edge (+0.5 mm) in the bottom 8 mm, in front of the side faces.
    report["removed"] = {"top_face": 0, "bottom_corner": 0}
    for i, q in enumerate(qs):
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(q))
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30))
        top = (q[:, 2] > height - 8) & (np.abs(np.asarray(pc.normals)[:, 2]) > 0.82)
        corner = (q[:, 2] < 8) & (np.abs(q[:, 0]) > half + 0.5) & (q[:, 1] > -6)
        corner |= q[:, 1] > 5.0   # floor-blend points trailing forward from the face's bottom edge (bulge is <= 4 mm)
        corner |= (q[:, 2] < 4) & (np.abs(q[:, 0]) > half + 1)   # floor just beside the side faces' bottom edge
        report["removed"]["top_face"] += int((keeps[i] & top).sum())
        report["removed"]["bottom_corner"] += int((keeps[i] & corner).sum())
        keeps[i] &= ~(top | corner)
    reg_cubes = [tf(Tb, q) for q in qs]

    # Side faces are only seen at 70-76 deg incidence (wp1 / wp6). ToF depth there is biased: each side face
    # leans up to ~4 deg inwards. "Squared" version: rotate each side face about its front corner back to 90 deg
    # (known cube shape); where it meets the front face is left as measured, so the corner stays closed.
    allq = np.concatenate([q[k] for q, k in zip(qs, keeps)])
    side_fit = {}
    for s in (-1, 1):
        sel = (allq[:, 1] < -10) & (s * allq[:, 0] > half - 12) & (allq[:, 2] > 5) & (allq[:, 2] < height - 5)
        b, a = np.polyfit(allq[sel, 1], allq[sel, 0], 1)          # x = a + b * y on that side face
        side_fit[s] = (a, b)
        report.setdefault("side_faces", {})["+x" if s > 0 else "-x"] = {
            "lean_deg": round(float(np.degrees(np.arctan(b))), 2), "offset_at_front_mm": round(float(a - s * half), 2)}

    # Stray points beside the side faces: fit each side face as a plane x = a + b*y + c*z (it also leans a little
    # in height) and drop side-region points more than 3 mm off it (behind the front face, y < -3).
    report["removed"]["off_side_face"] = 0
    for s in (-1, 1):
        sel = (allq[:, 1] < -8) & (s * allq[:, 0] > half - 12)
        A = np.c_[np.ones(sel.sum()), allq[sel, 1], allq[sel, 2]]
        coef = np.linalg.lstsq(A, allq[sel, 0], rcond=None)[0]
        for _ in range(2):                                          # refit without the outliers
            r = np.abs(A @ coef - allq[sel, 0])
            coef = np.linalg.lstsq(A[r < 3], allq[sel, 0][r < 3], rcond=None)[0]
        for i, q in enumerate(qs):
            on = (q[:, 1] < -3) & (s * q[:, 0] > half - 12)
            res = q[:, 0] - (coef[0] + coef[1] * q[:, 1] + coef[2] * q[:, 2])
            # near the front corner (-12 < y < -3) the side face bends to meet the front, so there only points
            # outside the cube (beyond the plane and the front face's edge) are dropped
            near = q[:, 1] > -12
            off = on & np.where(near, (s * res > 3.0) & (s * q[:, 0] > half + 1), np.abs(res) > 3.0)
            report["removed"]["off_side_face"] += int((keeps[i] & off).sum())
            keeps[i] &= ~off

    def squared(q):
        q = q.copy()
        for s, (a, b) in side_fit.items():
            on = (q[:, 1] < -2) & (s * q[:, 0] > half - 12)
            q[on, 0] -= b * q[on, 1]
        return q

    cams = [T[:3, 3] for T in T_fin]
    raw_pcs = [o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c[k])) for c, k in zip(reg_cubes, keeps)]
    sq_pcs = [o3d.geometry.PointCloud(o3d.utility.Vector3dVector(tf(Tb, squared(q[k])))) for q, k in zip(qs, keeps)]
    merged = stages.finalize(raw_pcs, cams, voxel=1.0, normal_radius=2.0)
    merged_sq = stages.finalize(sq_pcs, cams, voxel=1.0, normal_radius=2.0)
    o3d.io.write_point_cloud(str(OUT / "merged.ply"), merged)
    o3d.io.write_point_cloud(str(OUT / "merged_squared.ply"), merged_sq)
    mp, mq = np.asarray(merged.points), np.asarray(merged_sq.points)
    write("4_fusion.html", "4 · Fusion",
          [viewer.layer("fused cube, side faces squared", mq, "#E24B4A", f"{len(mq):,} pts"),
           viewer.layer("fused cube, as measured", mp, "#378ADD", f"{len(mp):,} pts", on=False)],
          note=f"front face from {VIEWS[FRONT_VIEW][0]}, its two corners from the scan that also sees that side (spikes removed); per-view floor cut; clipped to the measured cube ({width:.1f} × {width:.1f} × {height:.1f} mm), 1 mm voxel, SOR, normals. "
               "Squared: grazing-angle side faces sheared back to 90° (cube shape)",
          center=mq.mean(0), eye=mq.mean(0) + np.array([-260.0, -170.0, 170.0]))
    report["cube_mm"] = {"width": round(width, 1), "depth_assumed": round(width, 1), "height": round(height, 1)}
    report["merged_points"] = len(mp)

    links = "".join(f'<a href="{f}">{t}</a>' for f, t in [
        ("0_raw.html", "0 · Raw Scans"), ("1_pose_alignment.html", "1 · Pose Alignment"),
        ("2_workspace_crop.html", "2 · Workspace Crop"), ("3_icp_refinement.html", "3 · ICP Refinement"),
        ("4_fusion.html", "4 · Fusion")])
    (OUT / "index.html").write_text(
        "<!doctype html><html><head><meta charset='utf-8'><title>arm demo</title><style>"
        "body{margin:0;padding:24px;background:#fff;color:#222;font:14px -apple-system,sans-serif}"
        "a{display:block;margin:10px 0;padding:12px 14px;border:1px solid #ccc;border-radius:8px;color:#222;"
        "text-decoration:none}a:hover{background:#f0f0f0}</style></head><body>"
        f"<h3 style='font-weight:500'>Arm demo 2026-11-16 · three scans</h3>{links}</body></html>")
    (OUT / "report.json").write_text(json.dumps(report, indent=2, default=float))
    print(json.dumps({k: report[k] for k in ("cube_mm", "merged_points")}))
    for v in report["views"]:
        print(v)


if __name__ == "__main__":
    main()
