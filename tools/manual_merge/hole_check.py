"""Hole check: a point from view u is suspicious if another view v looked straight through that spot
(v measured something clearly farther along the same pixel ray, in all 3x3 neighbouring pixels)."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys, copy, numpy as np, open3d as o3d
sys.path.insert(0, '.')
exec(open(os.path.join(HERE, 'register_init.py')).read().split("# initial guess")[0])
pose = np.load(OUT / 'poses_final.npy', allow_pickle=True).item()
b = np.load(OUT / 'box.npy', allow_pickle=True).item()
BOX = o3d.geometry.OrientedBoundingBox(b['center'], b['R'], b['extent'])
# organized grids + pinhole fit (x/z = (u-cx)/fx)
grid, K = {}, None
us, vs_, xz, yz = [], [], [], []
for v in VIEWS:
    d = np.load(f'{S}view_{v}.npz'); xyz = d['raw'][..., :3] * d['scale_mm'] + d['offset_mm']; ok = d['valid'] & (xyz[..., 2] > 0)
    grid[v] = (xyz, ok)
    r, c = np.nonzero(ok); s = np.random.default_rng(0).choice(len(r), min(20000, len(r)), replace=False)
    us += list(c[s]); vs_ += list(r[s]); xz += list(xyz[r[s], c[s], 0] / xyz[r[s], c[s], 2]); yz += list(xyz[r[s], c[s], 1] / xyz[r[s], c[s], 2])
us, vs_, xz, yz = map(np.array, (us, vs_, xz, yz))
ax = np.polyfit(xz, us, 1); ay = np.polyfit(yz, vs_, 1)
fx, cx, fy, cy = ax[0], ax[1], ay[0], ay[1]
res = np.hypot(us - (fx * xz + cx), vs_ - (fy * yz + cy))
print(f"pinhole fit: fx {fx:.1f} fy {fy:.1f} cx {cx:.1f} cy {cy:.1f}, residual median {np.median(res):.2f} px, 99% {np.percentile(res,99):.2f} px")
MARGIN = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0   # mm farther than the point = looked through it (noise sigma ~0.8 mm, mixed pixels at edges)
crop = {}
for v in VIEWS:
    w = copy.deepcopy(data[v]['obj']); w.transform(pose[v])
    crop[v] = np.asarray(w.points)[BOX.get_point_indices_within_bounding_box(w.points)]
flag = {}
for u in VIEWS:
    W = crop[u]; hits = np.zeros(len(W), int)
    for v in VIEWS:
        if v == u: continue
        Ti = np.linalg.inv(pose[v]); q = W @ Ti[:3, :3].T + Ti[:3, 3]
        pu = np.round(fx * q[:, 0] / q[:, 2] + cx).astype(int); pv = np.round(fy * q[:, 1] / q[:, 2] + cy).astype(int)
        xyz, ok = grid[v]; through = np.ones(len(W), bool)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                r, c = pv + dr, pu + dc; inside = (r >= 0) & (r < 480) & (c >= 0) & (c < 640)
                t = np.zeros(len(W), bool)
                rr, cc = r[inside], c[inside]
                t[inside] = ok[rr, cc] & (xyz[rr, cc, 2] > q[inside, 2] + MARGIN)
                through &= t
        hits += through
    flag[u] = hits
    print(f"view {u}: {len(W)} pts, seen-through by >=1 other view: {(hits>=1).sum()} ({100*(hits>=1).mean():.1f} %), by >=2: {(hits>=2).sum()}")
np.save(OUT / f'hole_check_{MARGIN:g}mm.npy', dict(crop=crop, flag=flag), allow_pickle=True)
