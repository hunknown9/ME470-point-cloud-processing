import os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys, copy, json, numpy as np, open3d as o3d
sys.path.insert(0, '.')
exec(open(os.path.join(HERE, 'register_init.py')).read().split("# initial guess")[0])
from pipeline import viewer
pose = np.load(OUT / 'poses_final.npy', allow_pickle=True).item()
init = np.load(OUT / 'init.npy', allow_pickle=True).item()
b = np.load(OUT / 'box.npy', allow_pickle=True).item()
BOX = o3d.geometry.OrientedBoundingBox(b['center'], b['R'], b['extent'])
tf = lambda P, T: np.asarray(P) @ T[:3,:3].T + T[:3,3]
# anchor: put the final result so view 003's centroid-aligned FK pose is unchanged (same frame for all stages)
crop = {}
for v in VIEWS:
    w = copy.deepcopy(data[v]['obj']); w.transform(pose[v])
    crop[v] = data[v]['obj'].select_by_index(BOX.get_point_indices_within_bounding_box(w.points))
C = BOX.center
L0 = [viewer.layer(f"view {v}", tf(data[v]['P'], data[v]['T']), viewer.PALETTE[i]) for i, v in enumerate(VIEWS)]
L1 = [viewer.layer(f"view {v}", tf(data[v]['obj'].points, data[v]['T']), viewer.PALETTE[i]) for i, v in enumerate(VIEWS)]
L2 = [viewer.layer(f"view {v}", tf(crop[v].points, init[v]), viewer.PALETTE[i]) for i, v in enumerate(VIEWS)]
rep = json.load(open(OUT / 'report.json'))['views']
L3 = [viewer.layer(f"view {v}", tf(crop[v].points, pose[v]), viewer.PALETTE[i],
                   info=f"rms {rep[v]['rmse_mm']:.2f} mm, overlap {rep[v]['overlap']:.2f}",
                   ghost=tf(crop[v].points, init[v])) for i, v in enumerate(VIEWS)]
fused = o3d.geometry.PointCloud()
for v in VIEWS: w = copy.deepcopy(crop[v]); w.transform(pose[v]); fused += w
n_all = len(fused.points)
fused = fused.voxel_down_sample(0.5)
fused, _ = fused.remove_statistical_outlier(20, 2.0)
fused.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=2.0, max_nn=30))
fused.orient_normals_consistent_tangent_plane(20)
o3d.io.write_point_cloud(str(OUT / 'merged.ply'), fused)
F = np.asarray(fused.points)
obb = fused.get_minimal_oriented_bounding_box()
print("fused points", len(F), "from", n_all, "; OBB extent", np.round(np.sort(obb.extent), 1))
L4 = [viewer.layer("fused (0.5 mm voxel)", F, "#378ADD", ghost=None)]
stages = [("0_raw", "0 · raw scans at FK poses", L0, "full frames, nominal FK + T_ee_cam"),
          ("1_placed", "1 · object at FK poses", L1, "object cluster per view; FK puts them up to ~60 mm apart"),
          ("2_cropped", "2 · centroid-aligned + cube crop", L2, "FK rotation, centroids matched, crop = 56 mm cube + 4 mm"),
          ("3_registered", "3 · ICP registered", L3, "rotation search within 15 deg of FK, then joint ICP 8/4/2/1.2 mm; ghost = stage 2"),
          ("4_merged", "4 · fused", L4, f"{len(F):,} pts, 0.5 mm voxel + SOR")]
for fn, title, L, note in stages:
    viewer.write(OUT / f"{fn}.html", title, L, note=note, center=C if fn != "0_raw" else None, max_points=60000)
    h = (OUT / f"{fn}.html").read_text()
    h = (h.replace("background:#111;color:#ddd", "background:#fff;color:#222").replace("rgba(0,0,0,.6)", "rgba(255,255,255,.85)")
          .replace("0x111111", "0xffffff").replace("scene.add(new THREE.AxesHelper(50));", "")
          .replace('value="1.5"', 'value="1"').replace("size:1.5", "size:1").replace("color:#999", "color:#666"))
    (OUT / f"{fn}.html").write_text(h)
rows = "".join(f"<li><a href='{fn}.html'>{t}</a> — {n}</li>" for fn, t, _, n in stages)
tab = "".join(f"<tr><td>{v}</td><td>{r['points']}</td><td>{r['overlap']:.2f}</td><td>{r['rmse_mm']:.2f}</td><td>{r['median_nn_mm']:.2f}</td><td>{r['rot_vs_fk_relative_deg']:.1f}</td></tr>" for v, r in rep.items())
(OUT / "index.html").write_text(f"""<!doctype html><meta charset=utf-8><title>{Path(S).name} manual merge</title>
<body style="font-family:-apple-system,sans-serif;margin:30px;max-width:900px;color:#222">
<h2>{Path(S).name} — manual merge</h2><ol start=0>{rows}</ol>
<table border=1 cellpadding=6 style="border-collapse:collapse"><tr><th>view</th><th>points</th><th>overlap with others</th><th>ICP rms (mm)</th><th>median gap (mm)</th><th>rotation vs FK (deg)</th></tr>{tab}</table>
<p>Fused: {len(F):,} points, oriented box {' × '.join(f'{x:.1f}' for x in np.sort(obb.extent))} mm. <a href='merged.ply'>merged.ply</a> (mm)</p></body>""")
