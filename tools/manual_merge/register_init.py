"""Step 1 of the manual merge: segment the object per view, centroid-aligned initial guess, pairwise ICP + pose graph.
The part above the initial-guess section is also exec'd by the later steps to load the data. Run from the repo root.
MM_SCAN = scan folder (view_XXX.ply/.json + job.json), MM_OUT = output folder."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys, json, copy, itertools, numpy as np, open3d as o3d
from pathlib import Path
sys.path.insert(0, '.')
from pipeline.helios import read_capture
from pipeline import viewer
S = os.environ['MM_SCAN'].rstrip('/') + '/'
OUT = Path(os.environ.get('MM_OUT') or 'results/' + os.path.basename(os.environ['MM_SCAN'].rstrip('/')) + '_manual'); OUT.mkdir(parents=True, exist_ok=True)
X = np.array([[0,0,1,39.25],[0,-1,0,0],[1,0,0,0],[0,0,0,1.0]])
VIEWS = sorted(p.stem[5:] for p in Path(S).glob('view_*.ply'))
JOB = json.load(open(S + 'job.json'))
CENTRE_XY = np.array(JOB.get('object_centre_xy_mm', [700.0, 0.0]))
REG = o3d.pipelines.registration

def pcd(P):
    p = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); return p

data = {}
for v in VIEWS:
    P = read_capture(f'{S}view_{v}.ply'); P = np.asarray(P[0] if isinstance(P, tuple) else P, float)
    T = np.array(json.load(open(f'{S}view_{v}.json'))['T_base_ee']) @ X
    # object = DBSCAN cluster (2 mm grid) nearest the job centre (object_centre_xy_mm) in the nominal base frame, extent < 150 mm
    ds = pcd(P).voxel_down_sample(2.0); Q = np.asarray(ds.points)
    lab = np.array(ds.cluster_dbscan(5.0, 10)); Qb = Q @ T[:3,:3].T + T[:3,3]
    best = None
    for l in set(lab[lab >= 0]):
        m = lab == l
        if m.sum() < 500 or np.ptp(Q[m], 0).max() > 150: continue
        dist = np.linalg.norm(Qb[m].mean(0)[:2] - CENTRE_XY)
        if best is None or dist < best[0]: best = (dist, m)
    keep = Q[best[1]]
    tree = o3d.geometry.KDTreeFlann(pcd(keep))
    near = np.array([tree.search_knn_vector_3d(p, 1)[2][0] < 3.0**2 for p in P])
    obj = pcd(P[near])
    obj, _ = obj.remove_statistical_outlier(20, 2.0)
    obj.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30))
    obj.orient_normals_towards_camera_location(np.zeros(3))
    data[v] = dict(P=P, T=T, obj=obj)
    print(f"view {v}: {len(P)} pts, object {len(obj.points)} pts, extent {np.ptp(np.asarray(obj.points),0).round(1)}")

# initial guess: FK rotation, translation so object centroids coincide (FK puts them +-60 mm apart)
cb = {v: d['T'][:3,:3] @ np.asarray(d['obj'].points).mean(0) + d['T'][:3,3] for v, d in data.items()}
target = np.mean(list(cb.values()), 0)
init = {}
for v, d in data.items():
    T = d['T'].copy(); T[:3,3] += target - cb[v]; init[v] = T

def icp(src, dst, T0, scales=(6, 3, 1.5, 0.8)):
    T = T0
    for s in scales:
        r = REG.registration_icp(src, dst, s, T, REG.TransformationEstimationPointToPlane(REG.TukeyLoss(k=s)),
                                 REG.ICPConvergenceCriteria(max_iteration=80))
        T = r.transformation
    info = REG.get_information_matrix_from_point_clouds(src, dst, scales[-1], T)
    ev = REG.evaluate_registration(src, dst, 1.5, T)
    return T, info, ev.fitness, ev.inlier_rmse

def down(v, s=1.0):
    p = data[v]['obj'].voxel_down_sample(s)
    p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30)); p.orient_normals_towards_camera_location(
        np.linalg.inv(data[v]['T'])[:3,3] * 0)  # normals already camera-facing before transform
    return p
objs = {v: down(v) for v in VIEWS}

# pairwise ICP from the initial guess; also check rotations of the prior by +-10 deg to avoid local minima
from scipy.spatial.transform import Rotation as Rot
pairs = {}
for a, b in itertools.combinations(VIEWS, 2):
    T0 = np.linalg.inv(init[b]) @ init[a]           # a -> b (camera frames)
    ca = np.asarray(objs[a].points).mean(0)
    best = None
    for rv in [np.zeros(3)] + [np.radians(10) * e for e in np.vstack([np.eye(3), -np.eye(3)])]:
        Rp = np.eye(4); Rp[:3,:3] = Rot.from_rotvec(rv).as_matrix()
        C = np.eye(4); C[:3,3] = ca; Ci = np.eye(4); Ci[:3,3] = -ca
        res = icp(objs[a], objs[b], T0 @ C @ Rp @ Ci)
        if best is None or res[2] - res[3] * 0.05 > best[2] - best[3] * 0.05: best = res
    T, info, fit, rmse = best
    dR = np.degrees(Rot.from_matrix((np.linalg.inv(T0) @ T)[:3,:3]).magnitude())
    pairs[(a, b)] = (T, info, fit, rmse)
    print(f"pair {a}-{b}: fitness {fit:.2f} rmse {rmse:.2f} mm, rotation change vs prior {dR:.1f} deg")

# pose graph (node 0 = first view, fixed); pairs with fitness < 0.15 are uncertain edges
idx = {v: i for i, v in enumerate(VIEWS)}
pg = REG.PoseGraph()
for v in VIEWS: pg.nodes.append(REG.PoseGraphNode(np.linalg.inv(init[VIEWS[0]]) @ init[v]))
for (a, b), (T, info, fit, rmse) in pairs.items():
    if fit < 0.05: continue
    pg.edges.append(REG.PoseGraphEdge(idx[a], idx[b], np.linalg.inv(T) if False else T, info, uncertain=fit < 0.15))
# edge convention: transformation maps source(a) into target(b): node_b^-1 node_a = T  -> open3d wants T_ts with source=a,target=b
o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
REG.global_optimization(pg, REG.GlobalOptimizationLevenbergMarquardt(), REG.GlobalOptimizationConvergenceCriteria(),
                        REG.GlobalOptimizationOption(max_correspondence_distance=1.5, edge_prune_threshold=0.25, reference_node=0))
pose = {v: init[VIEWS[0]] @ pg.nodes[idx[v]].pose for v in VIEWS}
for e in pg.edges: print(f"  kept edge {VIEWS[e.source_node_id]}-{VIEWS[e.target_node_id]}")

# final: each view against all others merged, a few rounds
def world(v, T): p = copy.deepcopy(objs[v]); p.transform(T); return p
for rnd in range(3):
    for v in VIEWS:
        rest = o3d.geometry.PointCloud()
        for u in VIEWS:
            if u != v: rest += world(u, pose[u])
        rest.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30))
        r = REG.registration_icp(objs[v], rest, 1.5, pose[v], REG.TransformationEstimationPointToPlane(REG.TukeyLoss(k=1.0)),
                                 REG.ICPConvergenceCriteria(max_iteration=60))
        pose[v] = r.transformation
print("\nfinal per-view vs rest:")
stats = {}
for v in VIEWS:
    rest = o3d.geometry.PointCloud()
    for u in VIEWS:
        if u != v: rest += world(u, pose[u])
    ev = REG.evaluate_registration(objs[v], rest, 1.5, pose[v])
    d = np.asarray(world(v, pose[v]).compute_point_cloud_distance(rest))
    dT = np.linalg.inv(init[v]) @ pose[v]
    stats[v] = dict(fitness=ev.fitness, rmse=ev.inlier_rmse, median_nn=float(np.median(d)),
                    rot_vs_prior_deg=float(np.degrees(Rot.from_matrix(dT[:3,:3]).magnitude())),
                    shift_vs_fk_mm=float(np.linalg.norm((np.linalg.inv(data[v]['T']) @ pose[v])[:3,3])))
    print(f"  {v}: overlap {ev.fitness:.2f}, rmse {ev.inlier_rmse:.2f} mm, median nn {np.median(d):.2f} mm, "
          f"rot vs prior {stats[v]['rot_vs_prior_deg']:.1f} deg")
np.save(OUT / 'poses.npy', {v: pose[v] for v in VIEWS}, allow_pickle=True)
np.save(OUT / 'init.npy', {v: init[v] for v in VIEWS}, allow_pickle=True)
json.dump(stats, open(OUT / 'report.json', 'w'), indent=1)
