"""Step 2: reference box from two clean views (MM_REF, default 003,004; box edge = job.json object size + 4 mm); every
other view registered with a rotation search restricted to <= 15 deg from the FK prior (the lattice cube has 90-deg
look-alikes), then joint ICP of all views. Writes poses_final.npy, box.npy, report.json."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys, copy, json, itertools, numpy as np, open3d as o3d
sys.path.insert(0, '.')
exec(open(os.path.join(HERE, 'register_init.py')).read().split("# initial guess")[0])
from scipy.spatial.transform import Rotation as Rot
pose0 = np.load(OUT / 'poses.npy', allow_pickle=True).item()
init = np.load(OUT / 'init.npy', allow_pickle=True).item()
REG = o3d.pipelines.registration
def objd(v, s=1.0):
    p = data[v]['obj'].voxel_down_sample(s)
    p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30)); p.orient_normals_towards_camera_location(np.zeros(3))
    return p
objs = {v: objd(v) for v in VIEWS}
def world(v, T, src=None): p = copy.deepcopy(src if src is not None else objs[v]); p.transform(T); return p
def merged(vs, pose, crop=True):
    m = o3d.geometry.PointCloud()
    for u in vs: m += world(u, pose[u], crop_to_box(u, pose[u]) if crop and BOX is not None else None)
    m.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3.0, max_nn=30)); return m
BOX = None
def crop_to_box(v, T):
    w = world(v, T); return objs[v].select_by_index(BOX.get_point_indices_within_bounding_box(w.points))
def rotdeg(A, B): return float(np.degrees(Rot.from_matrix((np.linalg.inv(A) @ B)[:3,:3]).magnitude()))

REF = os.environ.get('MM_REF', '003,004').split(',')   # two clean views that see the object whole (look at step 1's extents)
pose = {v: pose0[v] for v in REF}
r34 = merged(REF, pose, crop=False)
b = r34.get_minimal_oriented_bounding_box(); print("reference box extent", np.round(b.extent, 1))
EDGE = max(JOB['object'][k] for k in ('length', 'width', 'height')); MARGIN = 4.0
BOX = o3d.geometry.OrientedBoundingBox(b.center, b.R, np.minimum(b.extent, EDGE) + 2 * MARGIN)

def fit(v, T0, ref):
    T = T0
    for s in (8, 4, 2, 1.2):
        src = crop_to_box(v, T)
        if len(src.points) < 300: return T, 0, 9
        T = REG.registration_icp(src, ref, s, T, REG.TransformationEstimationPointToPlane(REG.TukeyLoss(k=s)),
                                 REG.ICPConvergenceCriteria(max_iteration=60)).transformation
    src = crop_to_box(v, T); ev = REG.evaluate_registration(src, ref, 1.5, T)
    return T, ev.fitness, ev.inlier_rmse

# prior for v relative to the reference views: FK relative pose, anchored on view 003's registered pose
def prior(v): return pose[REF[0]] @ np.linalg.inv(init[REF[0]]) @ init[v]
for v in [u for u in reversed(VIEWS) if u not in REF]:
    ref = merged(list(pose), pose)
    P0 = prior(v); c = np.asarray(objs[v].points).mean(0)
    T0 = P0.copy(); T0[:3,3] += BOX.center - (T0[:3,:3] @ c + T0[:3,3])
    C = np.eye(4); C[:3,3] = c; Ci = np.linalg.inv(C)
    res = []
    for rv in itertools.product(*[np.radians([-10, 0, 10])] * 3):
        R = np.eye(4); R[:3,:3] = Rot.from_rotvec(rv).as_matrix()
        T, f, r = fit(v, T0 @ C @ R @ Ci, ref)
        if rotdeg(P0, T) <= 15: res.append((T, f, r))
    res.sort(key=lambda x: -x[1]); T, f, r = res[0]
    print(f"view {v}: fitness {f:.3f} rmse {r:.2f} mm, rotation vs FK-relative prior {rotdeg(P0, T):.1f} deg "
          f"(next distinct: {[round(x[1],3) for x in res if rotdeg(T, x[0]) > 2][:2]})")
    pose[v] = T

for rnd in range(4):
    for v in VIEWS:
        others = merged([u for u in VIEWS if u != v], pose)
        pose[v] = REG.registration_icp(crop_to_box(v, pose[v]), others, 1.2, pose[v],
                                       REG.TransformationEstimationPointToPlane(REG.TukeyLoss(k=1.0)),
                                       REG.ICPConvergenceCriteria(max_iteration=60)).transformation
print("\nfinal, each view against the others:")
stats = {}
for v in VIEWS:
    others = merged([u for u in VIEWS if u != v], pose); src = crop_to_box(v, pose[v])
    ev = REG.evaluate_registration(src, others, 1.5, pose[v])
    d = np.asarray(world(v, pose[v], src).compute_point_cloud_distance(others))
    stats[v] = dict(points=len(src.points), overlap=round(ev.fitness, 3), rmse_mm=round(ev.inlier_rmse, 3),
                    median_nn_mm=round(float(np.median(d)), 3), rot_vs_fk_relative_deg=round(rotdeg(prior(v), pose[v]), 2))
    print(" ", v, stats[v])
np.save(OUT / 'poses_final.npy', pose, allow_pickle=True)
np.save(OUT / 'box.npy', dict(center=BOX.center, R=BOX.R, extent=BOX.extent), allow_pickle=True)
json.dump(dict(box_extent=BOX.extent.tolist(), views=stats), open(OUT / 'report.json', 'w'), indent=1)
