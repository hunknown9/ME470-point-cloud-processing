#!/usr/bin/env python3
"""Hand-eye calibration (eye-in-hand) of the Helios on J6 from checkerboard captures -> T_ee_cam.

Input: a folder of captures, each a capture-tool `.npz` (organised 640x480 payload: XYZ + intensity per pixel) and a
`.json` with the robot state at capture time (robot stopped):
  "q_deg"            measured joint angles J1..J6 (deg): J3-J6 encoders, J1/J2 step counts
  "T_base_ee"        4x4 mm, FK of q_deg (DH frame 6 of the app's robot.toml); used as is only with --no-fk
  "j3_gravity_proxy" mm, z2 . (r x (0,0,-1)), r = J3 axis -> EE origin (frame 6);
                     + = gravity pushes J3 towards + (optional; computed from FK if missing)
  "j3_approach"      +1 / -1, side J3 approached the pose from; 0 = unknown (optional)
Files may sit flat (`view_000.npz` + `view_000.json`, preferred) or in the capture tool's own sub-folders
(`<name>/<name>.npz` + `<name>/<name>.json`, keys at the top level or under "robot_pose").

Method (all in the camera's own 3D point frame, the frame the pipeline uses):
  1. Inner corners found in the intensity image (OpenCV), ordered consistently (handedness + square colour).
  2. Each corner's 3D position: board plane fitted to the ToF points inside the corner grid; around each corner a
     local affine map pixel -> point on that plane, evaluated at the sub-pixel corner. No lens intrinsics needed,
     and the Helios coordinate origin (front of the housing) is automatically the one the pipeline sees.
  3. Board pose per view (Kabsch, board model from the square size).
  4. Robot pose per view = FK(q_deg) with robot.toml [dh], J3 replaced by q3 + J3 offset. The J3 offset absorbs
     the J3 zero error and the belt backlash on the side gravity loads it (almost always +).
  5. Initial T_ee_cam from cv2.calibrateHandEye (several methods), then a joint least-squares fit of T_ee_cam,
     the board pose in the base frame and the J3 offset over all corners:
         FK(q_i, q3 + offset) @ T_ee_cam @ c_ij  ==  T_base_board @ q_j
     on the views where J3 is loaded on the + side (|proxy| >= threshold: its sign, else the approach side).
  6. Backlash check: views loaded on the - side are predicted with that result; their own J3 offset gives the
     backlash b. If they fit about as well as the others (<= --backlash-ratio x leave-one-out), all views are
     refitted together; otherwise they stay out and b is reported.
  7. Report: corner residuals per view, leave-one-out error with and without the J3 offset (the honest
     accuracy number), rotation diversity, square size as measured by the camera, board plane (table hint).

Usage:
  python3.12 tools/hand_eye_checkerboard.py --captures calib/2026-12-xx --square-mm 24.5 [--pattern 9 6]
  python3.12 tools/hand_eye_checkerboard.py --captures calib/2026-12-xx --square-mm 24.5 --detect-only
Output: results/hand_eye/<captures folder name>/ (hand_eye.json, report.json, detections/*.png)
"""
from __future__ import annotations

import argparse
import datetime
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ROBOT_TOML = ROOT.parent / "ME470-integrated_sw" / "config" / "robot.toml"
HANDEYE_METHODS = {"TSAI": cv2.CALIB_HAND_EYE_TSAI, "PARK": cv2.CALIB_HAND_EYE_PARK,
                   "HORAUD": cv2.CALIB_HAND_EYE_HORAUD, "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
                   "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS}


# ---------------------------------------------------------------- loading
def load_npz(path: Path):
    """Capture-tool .npz -> xyz (H, W, 3) mm, intensity (H, W), valid (H, W)."""
    with np.load(path) as d:
        raw = d["raw"]
        valid = d["valid"].astype(bool)
        xyz = raw[..., :3].astype(np.float64) * d["scale_mm"] + d["offset_mm"]
    return xyz, raw[..., 3].astype(np.float64), valid


def load_pose(json_path: Path):
    """Pose JSON of one capture: "T_base_ee" (4x4 mm), "q_deg" (measured joints), "j3_gravity_proxy" (mm),
    "j3_approach" (+1 / -1); top level or under "robot_pose". Missing keys -> None."""
    doc = json.loads(json_path.read_text()) if json_path.exists() else {}
    rp = doc.get("robot_pose") if isinstance(doc.get("robot_pose"), dict) else {}
    get = lambda k: doc.get(k, rp.get(k))  # noqa: E731
    T, q = get("T_base_ee"), get("q_deg")
    return {"T_be": None if T is None else np.asarray(T, float).reshape(4, 4),
            "q": None if q is None else np.radians(np.asarray(q, float)),
            "proxy": None if get("j3_gravity_proxy") is None else float(get("j3_gravity_proxy")),
            "approach": get("j3_approach")}


def find_captures(folder: Path):
    npzs = sorted(folder.rglob("*.npz"))
    return [(p, p.with_suffix(".json")) for p in npzs]


# ---------------------------------------------------------------- corners
def tone(intensity: np.ndarray) -> np.ndarray:
    """8-bit image; square-root curve (ToF intensity falls with distance squared), as in the capture tool."""
    pos = intensity[intensity > 0]
    peak = np.percentile(pos, 99.5) if pos.size else 1.0
    return (np.sqrt(np.clip(intensity / peak, 0, 1)) * 255).astype(np.uint8)


def detect_corners(img: np.ndarray, pattern):
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE
    for scale in (1, 2):  # low resolution: retry on a 2x upsampled image
        im = img if scale == 1 else cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        ok, c = cv2.findChessboardCornersSB(im, pattern, flags=flags)
        if not ok:
            ok, c = cv2.findChessboardCorners(im, pattern,
                                              cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
            if ok:
                c = cv2.cornerSubPix(im, c, (5 * scale, 5 * scale), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01))
        if ok:
            # pixel centres: (x + 0.5) / s - 0.5 maps upsampled coordinates back
            return (c.reshape(-1, 2).astype(float) + 0.5) / scale - 0.5
    return None


def sample(img, pt, r=2):
    u, v = int(round(pt[0])), int(round(pt[1]))
    win = img[max(v - r, 0):v + r + 1, max(u - r, 0):u + r + 1]
    return float(win.mean()) if win.size else np.nan


def fix_order(c, img, cols):
    """Make the corner order the same physical labelling in every view. OpenCV may return any of 4 orders (180-degree
    turn, row or column mirror). A planar grid cannot tell a mirror from a flip in 3D, so two rules are imposed:
      - handedness: board z = x (along a row) cross y (down the columns) points towards the camera, i.e. in the
        image (x right, y down) cross(c[1] - c[0], c[cols] - c[0]) < 0 (the board always faces the camera);
      - colour: the first inner square (corners 0, 1, cols, cols+1) is the dark one (fixes the 180-degree turn on a
        board with an even number of squares along one side, e.g. 10 x 7)."""
    rows = len(c) // cols
    grid = c.reshape(rows, cols, 2)
    for g in (grid, grid[::-1, ::-1], grid[::-1], grid[:, ::-1]):
        cc = g.reshape(-1, 2)
        a, b = cc[1] - cc[0], cc[cols] - cc[0]
        if a[0] * b[1] - a[1] * b[0] >= 0:
            continue
        sq0 = cc[[0, 1, cols, cols + 1]].mean(0)
        sq1 = cc[[1, 2, cols + 1, cols + 2]].mean(0)
        if sample(img, sq0) < sample(img, sq1):
            return cc.copy()
    return None  # no consistent order (should not happen with a 10 x 7 board)


def fit_plane(P, iters=4):
    keep = np.ones(len(P), bool)
    for _ in range(iters):
        cen = P[keep].mean(0)
        n = np.linalg.svd(P[keep] - cen, full_matrices=False)[2][2]
        res = (P - cen) @ n
        s = 1.4826 * np.median(np.abs(res[keep]))
        keep = np.abs(res) < max(3 * s, 1.0)
    if n @ cen > 0:  # normal towards the camera
        n = -n
    return n, -n @ cen, float(np.sqrt(np.mean(res[keep] ** 2))), keep.mean()


def corners_3d(c, xyz, valid, r_px=6, min_pts=12):
    hull = cv2.convexHull(c.astype(np.float32)).astype(np.int32)
    mask = np.zeros(valid.shape, np.uint8)
    cv2.fillConvexPoly(mask, hull, 1)
    m = mask.astype(bool) & valid
    if m.sum() < 500:
        return None, None
    n, d0, rms, frac = fit_plane(xyz[m])
    H, W = valid.shape
    out = np.full((len(c), 3), np.nan)
    for k, (u, v) in enumerate(c):
        u0, u1 = max(int(u - r_px), 0), min(int(u + r_px) + 2, W)
        v0, v1 = max(int(v - r_px), 0), min(int(v + r_px) + 2, H)
        vv, uu = np.mgrid[v0:v1, u0:u1]
        sel = valid[v0:v1, u0:u1] & ((uu - u) ** 2 + (vv - v) ** 2 <= r_px ** 2)
        if sel.sum() < min_pts:
            continue
        p = xyz[v0:v1, u0:u1][sel]
        p = p - ((p @ n) + d0)[:, None] * n  # onto the board plane
        A = np.c_[uu[sel] - u, vv[sel] - v, np.ones(sel.sum())]
        out[k] = np.linalg.lstsq(A, p, rcond=None)[0][2]
    return out, {"normal": n.tolist(), "d": float(d0), "plane_rms_mm": rms, "plane_inlier_frac": float(frac)}


# ---------------------------------------------------------------- geometry
def board_model(pattern, square):
    cols, rows = pattern
    j, i = np.divmod(np.arange(cols * rows), cols)
    return np.c_[i * square, j * square, np.zeros(cols * rows)]


def kabsch(Q, C):
    """T (4x4) with C ~= R Q + t, plus the best-fit scale of Q (square-size check)."""
    qc, cc = Q.mean(0), C.mean(0)
    U, S, Vt = np.linalg.svd((C - cc).T @ (Q - qc))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    scale = np.trace(np.diag(S) @ D) / np.sum((Q - qc) ** 2)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, cc - R @ qc
    return T, scale


def to_T(rv, t):
    T = np.eye(4)
    T[:3, :3] = Rot.from_rotvec(rv).as_matrix()
    T[:3, 3] = t
    return T


def from_T(T):
    return np.r_[Rot.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]]


def apply(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


# ---------------------------------------------------------------- robot model (FK from q_deg)
def load_dh(path: Path):
    """[dh] of the app's robot.toml (standard DH, mm / deg): theta_i = q_i + theta_offset_i."""
    import tomllib
    with open(path, "rb") as f:
        dh = tomllib.load(f)["dh"]
    return {"a": np.asarray(dh["a"], float), "alpha": np.radians(dh["alpha_deg"]),
            "d": np.asarray(dh["d"], float), "offset": np.radians(dh["theta_offset_deg"])}


def fk_frames(dh, q_rad):
    """Base frame and frames 1..6 (same formula as ME470-integrated_sw scanner.arm.kinematics.fk)."""
    H, frames = np.eye(4), [np.eye(4)]
    for a, al, d, off, q in zip(dh["a"], dh["alpha"], dh["d"], dh["offset"], q_rad):
        t = q + off
        ct, st, ca, sa = np.cos(t), np.sin(t), np.cos(al), np.sin(al)
        H = H @ np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
                          [0, sa, ca, d], [0, 0, 0, 1.0]])
        frames.append(H)
    return frames


def fk(dh, q_rad):
    return fk_frames(dh, q_rad)[-1]


def j3_gravity_proxy(dh, q_rad, point):
    """Direction of the gravity torque about J3 (mm): z2 . (r x (0, 0, -1)), r = J3 axis -> point.
    + = gravity pushes J3 towards +. Same definition as the robot-control side."""
    F2 = fk_frames(dh, q_rad)[2]
    return float(F2[:3, 2] @ np.cross(point - F2[:3, 3], [0.0, 0.0, -1.0]))


def view_T_be(v, d3, dh):
    """Robot pose of a view: FK of the measured joints with the J3 offset, or the JSON T_base_ee."""
    if dh is None or v["q"] is None:
        return v["T_be"]
    q = v["q"].copy()
    q[2] += d3
    return fk(dh, q)


# ---------------------------------------------------------------- solver
def residuals_all(X, B, views, Q, d3=0.0, dh=None):
    return [apply(view_T_be(v, d3, dh) @ X, v["C"][v["ok"]]) - apply(B, Q[v["ok"]]) for v in views]


def refine(X0, views, Q, dh=None, fit_j3=False, B0=None, d30=0.0, fix=None):
    """Least squares over all corners. Unknowns: T_ee_cam (6), T_base_board (6), J3 offset (1, if fit_j3).
    fix = (X, B) holds those and fits only the J3 offset (backlash check). Returns X, B, d3 (rad), sigma_d3."""
    if fix is not None:
        X, B = fix
        sol = least_squares(lambda x: np.concatenate([r.ravel() for r in residuals_all(X, B, views, Q, x[0], dh)]),
                            [d30], loss="soft_l1", f_scale=1.0)
        return X, B, float(sol.x[0]), _sigma(sol)[-1]
    if B0 is None:
        Ts = [view_T_be(v, d30, dh) @ X0 @ v["T_cb"] for v in views]
        B0 = np.eye(4)
        B0[:3, :3] = Rot.from_matrix([T[:3, :3] for T in Ts]).mean().as_matrix()
        B0[:3, 3] = np.mean([T[:3, 3] for T in Ts], 0)

    def f(x):
        d3 = x[12] if fit_j3 else d30
        return np.concatenate([r.ravel() for r in residuals_all(to_T(x[:3], x[3:6]), to_T(x[6:9], x[9:12]),
                                                                 views, Q, d3, dh)])
    x0 = np.r_[from_T(X0), from_T(B0), [d30] if fit_j3 else []]
    sol = least_squares(f, x0, loss="soft_l1", f_scale=1.0, x_scale="jac")
    d3 = float(sol.x[12]) if fit_j3 else d30
    sig = _sigma(sol)[12] if fit_j3 else 0.0
    return to_T(sol.x[:3], sol.x[3:6]), to_T(sol.x[6:9], sol.x[9:12]), d3, sig


def _sigma(sol):
    """1-sigma parameter uncertainty from the Gauss-Newton approximation."""
    J = sol.jac
    dof = max(J.shape[0] - J.shape[1], 1)
    try:
        cov = np.linalg.pinv(J.T @ J) * (2 * sol.cost / dof)
    except np.linalg.LinAlgError:
        return np.full(J.shape[1], np.nan)
    return np.sqrt(np.clip(np.diag(cov), 0, None))


def rms(r):
    return float(np.sqrt(np.mean(np.sum(r ** 2, axis=1))))


def rms_views(X, B, views, Q, d3, dh):
    return rms(np.vstack(residuals_all(X, B, views, Q, d3, dh))) if views else float("nan")


def leave_one_out(X, B, d3, views, Q, dh, fit_j3):
    loo = {}
    for i, v in enumerate(views):  # calibrate without view i, predict its corners
        Xi, Bi, d3i, _ = refine(X, views[:i] + views[i + 1:], Q, dh, fit_j3, B0=B, d30=d3)
        loo[v["name"]] = rms(residuals_all(Xi, Bi, [v], Q, d3i, dh)[0])
    return float(np.sqrt(np.mean(np.square(list(loo.values()))))), loo


def rotation_diversity(views):
    """Pairwise relative EE rotations: largest angle, and how well they span two independent axes."""
    axes, angles = [], []
    for a in range(len(views)):
        for b in range(a + 1, len(views)):
            rv = Rot.from_matrix(views[a]["T_be"][:3, :3].T @ views[b]["T_be"][:3, :3]).as_rotvec()
            ang = np.linalg.norm(rv)
            if ang > np.radians(1):
                axes.append(rv)  # length = angle (weighting)
                angles.append(np.degrees(ang))
    if len(axes) < 2:
        return {"max_relative_rotation_deg": float(max(angles, default=0)), "axis_spread": 0.0}
    s = np.linalg.svd(np.asarray(axes), compute_uv=False)
    return {"max_relative_rotation_deg": float(max(angles)), "axis_spread": float(s[1] / s[0]),
            "_help": "axis_spread = 2nd/1st singular value of the angle-weighted rotation axes; "
                     "near 0 = all rotations about one axis (hand-eye poorly determined)"}


def initial_guess(views, Q, dh):
    """cv2.calibrateHandEye with several methods, each refined (no J3 offset); the best one."""
    Rg = [v["T_be"][:3, :3] for v in views]
    tg = [v["T_be"][:3, 3] for v in views]
    Rt = [v["T_cb"][:3, :3] for v in views]
    tt = [v["T_cb"][:3, 3] for v in views]
    best = None
    for mname, method in HANDEYE_METHODS.items():
        try:
            R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=method)
        except cv2.error:
            continue
        X0 = np.eye(4)
        X0[:3, :3], X0[:3, 3] = R, t.ravel()
        if not np.isfinite(X0).all():
            print(f"init {mname:10s}: failed (non-finite)")
            continue
        try:
            X, B, _, _ = refine(X0, views, Q, dh)
        except (np.linalg.LinAlgError, ValueError):
            print(f"init {mname:10s}: refinement failed")
            continue
        e = rms_views(X, B, views, Q, 0.0, dh)
        print(f"init {mname:10s}: refined corner rms {e:.3f} mm")
        if best is None or e < best[2]:
            best = (X, B, e, mname)
    if best is None:
        raise SystemExit("hand-eye failed for every initial method; check the poses (T_base_ee) and detections")
    return best


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--captures", required=True, type=Path)
    ap.add_argument("--square-mm", required=True, type=float, help="measured square size (no default on purpose)")
    ap.add_argument("--pattern", nargs=2, type=int, default=[9, 6], metavar=("COLS", "ROWS"),
                    help="inner corners (10 x 7 squares -> 9 6)")
    ap.add_argument("--robot-toml", type=Path, default=DEFAULT_ROBOT_TOML,
                    help="app robot model; its [dh] recomputes T_base_ee from q_deg (default: %(default)s)")
    ap.add_argument("--no-fk", action="store_true", help="use the JSON T_base_ee as is (no J3 offset)")
    ap.add_argument("--no-j3-offset", action="store_true", help="FK from q_deg but do not fit a J3 offset")
    ap.add_argument("--j3-proxy-threshold-mm", type=float, default=50.0,
                    help="|j3_gravity_proxy| below this = gravity too weak, the J3 approach side decides")
    ap.add_argument("--backlash-ratio", type=float, default=2.0,
                    help="negative-gravity views join the final fit if their residual <= this x the "
                         "leave-one-out rms of the others")
    ap.add_argument("--board-thickness-mm", type=float, default=None,
                    help="printed surface above the table (paper + backing); only used for the table hint")
    ap.add_argument("--exclude", nargs="*", default=[], help="capture names to leave out")
    ap.add_argument("--detect-only", action="store_true", help="only check corner detection (no poses needed)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()

    pattern = tuple(args.pattern)
    cols = pattern[0]
    Q = board_model(pattern, args.square_mm)
    out = args.out or ROOT / "results" / "hand_eye" / args.captures.name
    (out / "detections").mkdir(parents=True, exist_ok=True)

    views, report_views = [], []
    for npz, js in find_captures(args.captures):
        name = npz.stem
        if name in args.exclude:
            continue
        xyz, inten, valid = load_npz(npz)
        img = tone(inten)
        c = detect_corners(img, pattern)
        entry = {"name": name, "valid_fraction": float(valid.mean()), "corners_found": c is not None}
        vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        if c is None:
            cv2.imwrite(str(out / "detections" / f"{name}_FAILED.png"), vis)
            print(f"{name}: corners NOT found")
            report_views.append(entry)
            continue
        c = fix_order(c, img, cols)
        if c is None:
            cv2.imwrite(str(out / "detections" / f"{name}_FAILED.png"), vis)
            print(f"{name}: corner order ambiguous (check --pattern)")
            entry["corners_found"] = False
            report_views.append(entry)
            continue
        cv2.drawChessboardCorners(vis, pattern, c.reshape(-1, 1, 2).astype(np.float32), True)
        cv2.circle(vis, tuple(int(round(x)) for x in c[0]), 7, (0, 0, 255), 2)  # corner 0
        cv2.imwrite(str(out / "detections" / f"{name}.png"), vis)

        C, plane = corners_3d(c, xyz, valid)
        if C is None:
            print(f"{name}: too few valid 3D points on the board")
            entry["corners_found"] = False
            report_views.append(entry)
            continue
        ok = np.isfinite(C).all(1)
        T_cb, scale = kabsch(Q[ok], C[ok])
        board_rms = rms(apply(T_cb, Q[ok]) - C[ok])
        tilt = float(np.degrees(np.arccos(abs(T_cb[2, 2]))))
        entry.update({"corners_3d": int(ok.sum()), "distance_mm": float(np.linalg.norm(T_cb[:3, 3])),
                      "board_tilt_deg": tilt, "board_fit_rms_mm": board_rms,
                      "square_measured_mm": float(args.square_mm * scale), **plane})
        print(f"{name}: {ok.sum()}/{len(Q)} corners, distance {entry['distance_mm']:.0f} mm, tilt {tilt:.0f} deg, "
              f"board fit {board_rms:.2f} mm, square {entry['square_measured_mm']:.2f} mm, "
              f"plane rms {plane['plane_rms_mm']:.2f} mm")
        pose = load_pose(js)
        entry["has_pose"] = pose["T_be"] is not None or pose["q"] is not None
        report_views.append(entry)
        if entry["has_pose"] and ok.sum() >= 0.8 * len(Q):
            views.append({"name": name, "C": C, "ok": ok, "T_cb": T_cb, **pose})

    report = {"date": datetime.date.today().isoformat(), "captures": str(args.captures), "pattern": pattern,
              "square_mm": args.square_mm, "views": report_views}
    sq = [v["square_measured_mm"] for v in report_views if "square_measured_mm" in v]
    if sq:
        report["square_measured_mm_median"] = float(np.median(sq))
        print(f"\nsquare size seen by the camera: median {np.median(sq):.2f} mm (given {args.square_mm} mm)")
    if args.detect_only:
        (out / "report.json").write_text(json.dumps(report, indent=1))
        print(f"detect-only: see {out}/detections/")
        return
    if len(views) < 6:
        raise SystemExit(f"only {len(views)} usable views with a pose; need at least 6 (10-20 recommended)")

    # ---- robot poses: FK from the measured joints (robot.toml [dh]) or the JSON T_base_ee
    dh = None
    have_q = all(v["q"] is not None for v in views)
    if not args.no_fk and have_q and args.robot_toml.exists():
        dh = load_dh(args.robot_toml)
        for v in views:
            T_fk = fk(dh, v["q"])
            if v["T_be"] is not None:  # the JSON pose must come from the same model
                dpos = np.linalg.norm(T_fk[:3, 3] - v["T_be"][:3, 3])
                drot = np.degrees(np.linalg.norm(Rot.from_matrix(T_fk[:3, :3].T @ v["T_be"][:3, :3]).as_rotvec()))
                if dpos > 0.5 or drot > 0.05:
                    print(f"WARNING {v['name']}: JSON T_base_ee differs from FK(q_deg) of {args.robot_toml.name} "
                          f"by {dpos:.1f} mm / {drot:.2f} deg (written with another [dh]?); using FK")
            v["T_be"] = T_fk
            if v["proxy"] is None:  # not recorded: compute it (load point = EE origin, as the robot side does)
                v["proxy"] = j3_gravity_proxy(dh, v["q"], T_fk[:3, 3])
        report["fk_model"] = {"robot_toml": str(args.robot_toml.resolve()),
                              "dh": {k: np.degrees(val).tolist() if k in ("alpha", "offset") else val.tolist()
                                     for k, val in dh.items()}}
        print(f"\nrobot poses: FK of q_deg with {args.robot_toml}")
    elif any(v["T_be"] is None for v in views):
        raise SystemExit("views without T_base_ee and no usable FK model (q_deg + --robot-toml)")
    else:
        print("\nrobot poses: JSON T_base_ee (no FK, no J3 offset)")
    fit_j3 = dh is not None and not args.no_j3_offset

    # ---- J3 load side per view: gravity when it is strong, else the approach direction
    for v in views:
        p, appr = v["proxy"], v["approach"]
        v["side"] = (int(np.sign(p)) if p is not None and abs(p) >= args.j3_proxy_threshold_mm
                     else (appr if appr in (1, -1, 0) else 1))  # 0: weak gravity and unknown approach
    main_views = [v for v in views if v["side"] > 0]
    other = [v for v in views if v["side"] < 0]
    unknown = [v for v in views if v["side"] == 0]
    if unknown:
        print(f"J3 side unknown (weak gravity, j3_approach 0), left out: {[v['name'] for v in unknown]}")
        views = main_views + other
    if fit_j3 and other:
        print(f"J3 loaded on the - side (backlash check, left out of the first fit): {[v['name'] for v in other]}")
    if len(main_views) < 6:
        raise SystemExit(f"only {len(main_views)} views with J3 loaded on the + side; need at least 6")

    # ---- initial guess (no J3 offset), then the full fit on the + side views
    X, B, e0, mname = initial_guess(main_views, Q, dh)
    X0, B0 = X, B
    X, B, d3, s3 = refine(X0, main_views, Q, dh, fit_j3, B0=B0)
    loo_rms, loo = leave_one_out(X, B, d3, main_views, Q, dh, fit_j3)
    j3 = {"fitted": fit_j3}
    if fit_j3:
        loo_no, _ = leave_one_out(X0, B0, 0.0, main_views, Q, dh, False)
        j3.update({"offset_deg": float(np.degrees(d3)), "sigma_deg": float(np.degrees(s3)),
                   "leave_one_out_rms_mm_with": loo_rms, "leave_one_out_rms_mm_without": loo_no})
        print(f"J3 offset {np.degrees(d3):+.3f} +- {np.degrees(s3):.3f} deg; leave-one-out "
              f"{loo_rms:.3f} mm with it, {loo_no:.3f} mm without")

    # ---- backlash check on the - side views
    used = main_views
    if fit_j3 and other:
        pred = rms_views(X, B, other, Q, d3, dh)
        _, _, d3_neg, s_neg = refine(X, other, Q, dh, fix=(X, B), d30=d3)
        b = d3 - d3_neg  # q3_real = q3 + offset + side * b/2
        join = pred <= args.backlash_ratio * loo_rms
        j3["backlash_check"] = {"views": [v["name"] for v in other], "predicted_rms_mm": pred,
                                "reference_loo_rms_mm": loo_rms, "backlash_deg": float(np.degrees(b)),
                                "backlash_sigma_deg": float(np.degrees(np.hypot(s3, s_neg))),
                                "joined_final_fit": bool(join)}
        print(f"backlash check: - side views predicted with {pred:.3f} mm rms (others' leave-one-out "
              f"{loo_rms:.3f} mm); backlash estimate b = {np.degrees(b):.2f} deg")
        if join:
            used = views
            X, B, d3, s3 = refine(X, views, Q, dh, fit_j3, B0=B, d30=d3)
            loo_rms, loo = leave_one_out(X, B, d3, views, Q, dh, fit_j3)
            j3.update({"offset_deg": float(np.degrees(d3)), "sigma_deg": float(np.degrees(s3)),
                       "leave_one_out_rms_mm_with": loo_rms})
            print(f"  similar -> refit with all {len(views)} views: J3 offset {np.degrees(d3):+.3f} +- "
                  f"{np.degrees(s3):.3f} deg, leave-one-out {loo_rms:.3f} mm")
        else:
            print(f"  larger than {args.backlash_ratio} x -> kept out of the result; the backlash is real: "
                  f"poses with J3 loaded on the - side will be off by about b")

    e_all = rms_views(X, B, used, Q, d3, dh)
    per_view = {v["name"]: rms(r) for v, r in zip(used, residuals_all(X, B, used, Q, d3, dh))}
    for v in used:
        v["T_be"] = view_T_be(v, d3, dh)
    n_b = B[:3, 2] if B[2, 2] > 0 else -B[:3, 2]  # board normal, upward
    board_z = float(B[2, 3])
    report.update({
        "init_method": mname, "T_ee_cam": X.tolist(), "T_base_board": B.tolist(), "j3": j3,
        "views_used": [v["name"] for v in used],
        "j3_side": {v["name"]: {"side": v["side"], "proxy": v["proxy"], "approach": v["approach"]} for v in views},
        "corner_rms_mm": e_all, "per_view_rms_mm": per_view,
        "leave_one_out_rms_mm": loo_rms, "leave_one_out_mm": loo,
        "rotation_diversity": rotation_diversity(used),
        "board_plane_base": {"normal_up": n_b.tolist(), "tilt_from_vertical_deg":
                             float(np.degrees(np.arccos(np.clip(n_b[2], -1, 1)))),
                             "corner0_z_mm": board_z},
    })
    if args.board_thickness_mm is not None:
        report["table_hint_z_mm"] = board_z - args.board_thickness_mm
    med = np.median(list(per_view.values()))
    report["suspect_views"] = [k for k, val in per_view.items() if val > 3 * med]

    eu = Rot.from_matrix(X[:3, :3]).as_euler("xyz", degrees=True)
    print(f"\nT_ee_cam (init {mname}), {len(used)} views:\n{np.array2string(X, precision=4, suppress_small=True)}")
    print(f"  translation {X[:3, 3].round(2)} mm, rotation xyz-euler {eu.round(2)} deg")
    if fit_j3:
        print(f"J3 offset {np.degrees(d3):+.3f} deg (apply as q3 + offset in FK, with this T_ee_cam only)")
    print(f"corner rms {e_all:.3f} mm, leave-one-out rms {loo_rms:.3f} mm")
    print(f"rotation diversity: {report['rotation_diversity']}")
    if report["suspect_views"]:
        print(f"suspect views (> 3x median residual): {report['suspect_views']}")

    source = (f"checkerboard {pattern[0]}x{pattern[1]} inner corners, {args.square_mm} mm squares, "
              f"{len(used)} views, {report['date']}; corner rms {e_all:.2f} mm, leave-one-out {loo_rms:.2f} mm "
              f"(tools/hand_eye_checkerboard.py, {args.captures.name})")
    he = {"T_ee_cam": X.tolist(), "source": source}
    if dh is not None:
        he["j3_offset_deg"] = float(np.degrees(d3)) if fit_j3 else 0.0
        he["fk_model"] = report["fk_model"]
        he["_help"] = ("T_ee_cam is valid only with T_base_ee = FK(q) of this [dh] with q3 + j3_offset_deg. "
                       "Redo or recompute if [dh] or a joint zero changes.")
    (out / "hand_eye.json").write_text(json.dumps({"hand_eye": he}, indent=1))
    (out / "report.json").write_text(json.dumps(report, indent=1, default=str))
    print(f"\nwrote {out}/hand_eye.json (paste into system.json) and report.json")


if __name__ == "__main__":
    main()
