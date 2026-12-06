#!/usr/bin/env python3
"""Synthetic checkerboard captures for testing tools/hand_eye_checkerboard.py (known T_ee_cam).

Renders capture-tool style `.npz` files (640 x 480, raw XYZ + intensity, scale 0.25 mm) of a 10 x 7 board lying on a
table, seen from random camera poses, plus `view_XXX.json` with T_base_ee and `truth.json`. Camera model from a real
Helios capture (fx ~ 1105 px); the reported origin is placed 5 mm in front of the optical centre, like the Helios
(origin = front of the housing), to check the method does not depend on it. Optional: depth noise, a depth bias on
dark squares (ToF intensity effect), dark squares dropped as invalid, and noise on the robot poses (FK error).
All numbers here are test inputs, not calibration values.

  python3.12 tools/hand_eye_synthetic.py --out <folder> [--views 15] [--square-mm 24.5] [--dark-bias-mm 1.5]
      [--dark-invalid] [--pose-noise-mm 0.5 --pose-noise-deg 0.1] [--seed 0]
  joint mode (poses by IK on the app's robot model, writes q_deg / j3_gravity_proxy / j3_approach):
      --robot-toml <robot.toml> [--j3-offset-deg 1.5] [--j3-backlash-deg 3] [--j3-neg-views 2]
      [--joint-noise-deg 0.1]
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

W, H, FX, FY, CX, CY, Z0 = 640, 480, 1105.0, 1105.0, 319.5, 239.5, 5.0
SCALE, OFFSET = 0.25, np.array([-8192.0, -8192.0, 0.0])


def render(T_cam_board, square, rng, sigma, dark_bias, dark_invalid, ss=3):
    R, t = T_cam_board[:3, :3], T_cam_board[:3, 3]
    n = R[:, 2]
    O = np.array([0, 0, -Z0])
    off = (np.arange(ss) + 0.5) / ss - 0.5
    vv, uu = np.mgrid[0:H, 0:W].astype(float)

    def hit(u, v):
        d = np.stack([(u - CX) / FX, (v - CY) / FY, np.ones_like(u)], -1)
        lam = ((t - O) @ n) / (d @ n)
        p = O + lam[..., None] * d
        q = (p - t) @ R
        return p, q, d, lam

    def albedo(q):
        x, y = q[..., 0], q[..., 1]
        ix, iy = np.floor(x / square), np.floor(y / square)
        on_sq = (x >= -square) & (x < 9 * square) & (y >= -square) & (y < 6 * square)
        on_paper = (x >= -square - 15) & (x < 9 * square + 15) & (y >= -square - 15) & (y < 6 * square + 15)
        a = np.where(on_paper, 1.0, 0.35)  # white margin, then table
        a = np.where(on_sq & ((ix + iy) % 2 == 0), 0.08, a)  # first inner square dark
        return np.where(np.abs(q[..., :2]).max(-1) < 400, a, 0.0)  # nothing beyond the table

    acc = np.zeros((H, W))
    for du in off:
        for dv in off:
            _, q, _, lam = hit(uu + du, vv + dv)
            acc += albedo(q) * 700 * (600 / lam) ** 2
    inten = acc / ss ** 2 + rng.normal(0, 8, (H, W))
    p, q, d, lam = hit(uu, vv)
    a = albedo(q)
    dark = (a > 0) & (a < 0.2)
    ray = d / np.linalg.norm(d, axis=-1, keepdims=True)
    p = p + ray * (rng.normal(0, sigma, (H, W)) + dark * dark_bias)[..., None]
    valid = (a > 0) & (lam > 0)
    if dark_invalid:
        valid &= ~dark
    raw = np.zeros((H, W, 4), np.uint16)
    raw[..., :3] = np.clip(np.round((p - OFFSET) / SCALE), 0, 65534)
    raw[..., 3] = np.clip(inten, 0, 65535)
    raw[~valid, 2] = 65535
    raw[~valid, 3] = 0
    return raw, valid


def project(P):
    return np.c_[FX * P[:, 0] / (P[:, 2] + Z0) + CX, FY * P[:, 1] / (P[:, 2] + Z0) + CY]


def solve_ik(dh, T_target, lim_deg, rng, tries=12):
    """Numerical IK on the same FK as the calibration tool: all distinct solutions found from random starts."""
    from hand_eye_checkerboard import fk
    lo, hi = np.radians(lim_deg[0]), np.radians(lim_deg[1])

    def err(q):
        T = fk(dh, q)
        return np.r_[T[:3, 3] - T_target[:3, 3], 300 * (T[:3, :3] - T_target[:3, :3]).ravel()]
    sols = []
    for _ in range(tries):
        r = least_squares(err, rng.uniform(lo, hi), bounds=(lo, hi))
        if np.abs(r.fun).max() < 1e-4 and not any(np.abs(r.x - q).max() < 1e-3 for q in sols):
            sols.append(r.x)
    return sols


def camera_poses(centre, rng, tilt_max, dist_range):
    while True:
        th, ph = np.radians(rng.uniform(0, tilt_max)), rng.uniform(0, 2 * np.pi)
        dist = rng.uniform(*dist_range)
        pos = centre + dist * np.array([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)])
        z = (centre - pos) / dist
        x0 = np.cross(z, [0, 0, 1.0]) if abs(z[2]) < 0.99 else np.array([1.0, 0, 0])
        x0 -= (x0 @ z) * z  # orthogonal to the optical axis
        x0 /= np.linalg.norm(x0)
        roll = np.radians(rng.uniform(-180, 180))
        x = Rot.from_rotvec(z * roll).apply(x0)
        T_bc = np.eye(4)
        T_bc[:3, :3] = np.c_[x, np.cross(z, x), z]
        T_bc[:3, 3] = pos
        yield T_bc, dist, np.degrees(th), np.degrees(roll)


def board_in_view(T_cb, s, corners):
    uv = project((T_cb[:3, :3] @ corners.T).T + T_cb[:3, 3])
    border = project((T_cb[:3, :3] @ np.array([[-s - 15, -s - 15, 0], [9 * s + 15, 6 * s + 15, 0],
                                                [-s - 15, 6 * s + 15, 0], [9 * s + 15, -s - 15, 0]]).T).T
                     + T_cb[:3, 3])
    return not (uv.min() < 20 or uv[:, 0].max() > W - 20 or uv[:, 1].max() > H - 20
                or border[:, 0].min() < 0 or border[:, 0].max() > W or border[:, 1].min() < 0
                or border[:, 1].max() > H)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--views", type=int, default=15)
    ap.add_argument("--square-mm", type=float, default=24.5)
    ap.add_argument("--sigma-mm", type=float, default=0.77)
    ap.add_argument("--dark-bias-mm", type=float, default=0.0)
    ap.add_argument("--dark-invalid", action="store_true")
    ap.add_argument("--pose-noise-mm", type=float, default=0.0, help="noise on T_base_ee (no-joint mode)")
    ap.add_argument("--pose-noise-deg", type=float, default=0.0, help="noise on T_base_ee (no-joint mode)")
    ap.add_argument("--robot-toml", type=Path, default=None,
                    help="joint mode: poses from IK on this [dh]; writes q_deg, T_base_ee = FK(q_deg), J3 proxy")
    ap.add_argument("--j3-offset-deg", type=float, default=0.0, help="true J3 zero error (joint mode)")
    ap.add_argument("--j3-backlash-deg", type=float, default=0.0, help="true J3 backlash b (joint mode)")
    ap.add_argument("--j3-neg-views", type=int, default=0, help="how many views with J3 loaded on the - side")
    ap.add_argument("--joint-noise-deg", type=float, default=0.0, help="random error per joint reading")
    ap.add_argument("--proxy-threshold-mm", type=float, default=50.0)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    s = a.square_mm
    a.out.mkdir(parents=True, exist_ok=True)
    corners = np.array([[i * s, j * s, 0] for j in range(6) for i in range(9)])

    # test values: camera rolled 90 deg on the flange (as on the arm), arbitrary small mount errors
    X = np.eye(4)
    X[:3, :3] = Rot.from_euler("xyz", [1.5, -2.0, 3.0], degrees=True).as_matrix() @ \
        np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]])
    B = np.eye(4)
    B[:3, :3] = Rot.from_euler("z", 10, degrees=True).as_matrix()
    dh = None
    if a.robot_toml:
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from hand_eye_checkerboard import fk, j3_gravity_proxy, load_dh
        dh = load_dh(a.robot_toml)
        X[:3, 3] = [41.0, 1.5, -2.0]          # lens front ~39 mm along the view from the J6 axis
        centre = np.array([700.0, 0.0, 2.1])  # board flat on the table (2.1 mm cardboard + paper), as in the plan
        lim = ([-90, -65, -95, -170, -95, -170], [90, 85, 95, 170, 95, 170])  # robot.toml limits (J4/J6 +-170)
        tilt_max, dists = 35, (580, 700)
    else:
        X[:3, 3] = [35.0, -4.0, 62.0]
        centre = np.array([550.0, 30.0, 3.0]) + B[:3, :3] @ [4 * s, 2.5 * s, 0]
        tilt_max, dists = 30, (580, 700)
    B[:3, 3] = centre - B[:3, :3] @ [4 * s, 2.5 * s, 0]
    Xi = np.linalg.inv(X)

    k, n_neg, tries = 0, 0, 0
    for T_bc, dist, tilt, roll in camera_poses(centre, rng, tilt_max, dists):
        tries += 1
        if k >= a.views or tries > 20000:
            break
        T_cb = np.linalg.inv(T_bc) @ B
        if not board_in_view(T_cb, s, corners):
            continue
        T_be_true = T_bc @ Xi
        meta = {}
        if dh is not None:
            sols = solve_ik(dh, T_be_true, lim, rng)
            if not sols:
                continue
            want_neg = n_neg < a.j3_neg_views
            pick = None
            for q in sols:
                p = j3_gravity_proxy(dh, q, fk(dh, q)[:3, 3])  # load point = EE origin (same as the robot side)
                side = int(np.sign(p)) if abs(p) >= a.proxy_threshold_mm else 1  # approach from below = +1
                if (side < 0) == want_neg:
                    pick = (q, p, side)
                    break
            if pick is None:
                continue
            q_true, p, side = pick
            q_meas = q_true + rng.normal(0, np.radians(a.joint_noise_deg), 6)
            q_meas[2] -= np.radians(a.j3_offset_deg + side * a.j3_backlash_deg / 2)  # real = meas + off + side b/2
            n_neg += side < 0
            T_json = fk(dh, q_meas)
            meta = {"q_deg": np.degrees(q_meas).tolist(), "j3_gravity_proxy": p, "j3_approach": 1}
            extra = f", proxy {p:+.0f} mm (side {side:+d}), q {np.degrees(q_true).round(1).tolist()}"
        else:
            dT = np.eye(4)
            dT[:3, :3] = Rot.from_rotvec(rng.normal(0, np.radians(a.pose_noise_deg), 3)).as_matrix()
            dT[:3, 3] = rng.normal(0, a.pose_noise_mm, 3)
            T_json = T_be_true @ dT
            extra = ""
        raw, valid = render(T_cb, s, rng, a.sigma_mm, a.dark_bias_mm, a.dark_invalid)
        name = f"view_{k:03d}"
        np.savez_compressed(a.out / f"{name}.npz", raw=raw, valid=valid, scale_mm=np.full(3, SCALE),
                            offset_mm=OFFSET, frame_id=k, timestamp_ns=0, host_time=0.0)
        (a.out / f"{name}.json").write_text(json.dumps({"T_base_ee": T_json.tolist(), **meta}))
        print(f"{name}: distance {dist:.0f} mm, tilt {tilt:.0f} deg, roll {roll:.0f} deg{extra}")
        k += 1
    if k < a.views:
        raise SystemExit(f"only {k} views generated (reach / view constraints)")
    (a.out / "truth.json").write_text(json.dumps({"T_ee_cam": X.tolist(), "T_base_board": B.tolist(),
                                                  "square_mm": s, "j3_offset_deg": a.j3_offset_deg,
                                                  "j3_backlash_deg": a.j3_backlash_deg, "args": vars(a)},
                                                 default=str, indent=1))


if __name__ == "__main__":
    main()
