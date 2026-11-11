"""
Processing stages. Every stage works in the ROBOT BASE frame (mm), except `place`,
which is where camera-frame captures enter the base frame.

    place → crop_workspace (+ statistical outlier removal, optional largest_cluster)
          → prep_icp → refine_pose_graph (pairwise multiscale ICP + pose graph)
          → finalize (merge, voxel grid, outlier removal, normals)

Settings come from pipeline/config.py; run_pipeline.py wires the stages together.
"""
import copy

import numpy as np
import open3d as o3d

reg = o3d.pipelines.registration


def place(ds, T_ee_cam=None):
    """Move every view into the base frame with T_base_cam = T_base_ee @ T_ee_cam.

    Returns (clouds in base frame, T_base_cam per view)."""
    T_ee_cam = ds.T_ee_cam if T_ee_cam is None else T_ee_cam
    clouds, poses = [], []
    for v in ds.views:
        T_base_cam = v.T_base_ee @ T_ee_cam
        clouds.append(copy.deepcopy(v.cloud).transform(T_base_cam))
        poses.append(T_base_cam)
    return clouds, poses


def overlapping_pairs(clouds, max_dist, min_overlap=0.3):
    """All (i, j) whose clouds already overlap at their current placement."""
    pairs = []
    for i in range(len(clouds)):
        for j in range(i + 1, len(clouds)):
            ev = reg.evaluate_registration(clouds[i], clouds[j], max_dist, np.eye(4))
            if ev.fitness >= min_overlap:
                pairs.append((i, j))
    return pairs


def crop_workspace(pcd, workspace):
    """Background + floor removal in one step: keep points inside config.Workspace."""
    return pcd.select_by_index(np.flatnonzero(workspace.mask(np.asarray(pcd.points))))


def largest_cluster(pcd, eps, min_points):
    """Keep only the biggest connected blob (optional; deletes split-up parts of real objects)."""
    labels = np.asarray(pcd.cluster_dbscan(eps=eps, min_points=min_points))
    if len(labels) == 0 or labels.max() < 0:
        return pcd
    big = np.bincount(labels[labels >= 0]).argmax()
    return pcd.select_by_index(np.flatnonzero(labels == big))


def prep_icp(pcd, cam_pos, voxel, normal_radius, max_nn=30):
    """Downsample for ICP and estimate normals facing the camera that saw the view."""
    down = pcd.voxel_down_sample(voxel)
    down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius, max_nn=max_nn))
    down.orient_normals_towards_camera_location(cam_pos)
    return down


def icp_multiscale(src, tgt, schedule, max_iteration=30, init=np.eye(4)):
    """Point-to-plane ICP, one run per max correspondence distance (coarse → fine)."""
    T = init
    for d in schedule:
        res = reg.registration_icp(src, tgt, d, T, reg.TransformationEstimationPointToPlane(),
                                   reg.ICPConvergenceCriteria(max_iteration=max_iteration))
        T = res.transformation
    return T, res


def correction_size(T):
    """(rotation in deg, translation in mm) of a rigid transform."""
    angle = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1.0, 1.0)))
    return float(angle), float(np.linalg.norm(T[:3, 3]))


def refine_pose_graph(clouds, schedule, min_overlap=0.3, max_iteration=30,
                            edge_prune_threshold=0.25, preference_loop_closure=2.0,
                            reference="most_edges", log=print):
    """Overlap-selected pairwise multiscale ICP + global pose graph.

    clouds: ICP-prepared views, already placed in the base frame (in capture order).
    Returns (corrections C_i applied on the left in the base frame, report dict).
    """
    n = len(clouds)
    pairs = overlapping_pairs(clouds, schedule[0], min_overlap)
    pg = reg.PoseGraph()
    for _ in range(n):
        pg.nodes.append(reg.PoseGraphNode(np.eye(4)))

    edges, degree, fit_sum = [], np.zeros(n, int), np.zeros(n)
    for i, j in pairs:
        T, res = icp_multiscale(clouds[i], clouds[j], schedule, max_iteration)
        info = reg.get_information_matrix_from_point_clouds(clouds[i], clouds[j], schedule[-1], T)
        pg.edges.append(reg.PoseGraphEdge(i, j, T, info, uncertain=(j != i + 1)))
        degree[[i, j]] += 1
        fit_sum[[i, j]] += res.fitness
        rot_deg, tr_mm = correction_size(T)
        edges.append({"source": i, "target": j, "fitness": round(res.fitness, 3),
                      "inlier_rmse_mm": round(res.inlier_rmse, 3),
                      "pair_correction_deg": round(rot_deg, 3), "pair_correction_mm": round(tr_mm, 3)})
        log(f"  edge {i:2d} -> {j:2d}: fitness {res.fitness:.2f}, rmse {res.inlier_rmse:.2f} mm, "
            f"pair correction {rot_deg:.2f} deg / {tr_mm:.2f} mm")

    # most edges; ties broken by the summed overlap (fitness) of those edges
    ref = int(np.lexsort((fit_sum, degree))[-1]) if reference == "most_edges" else int(reference)
    log(f"  {len(edges)} edges from {len(pairs)} overlapping pairs; reference view {ref} ({degree[ref]} edges)")
    unlinked = [i for i in range(n) if degree[i] == 0]
    if unlinked:
        log(f"  WARNING: views {unlinked} overlap no other view and keep their pose-only placement")

    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
    reg.global_optimization(
        pg, reg.GlobalOptimizationLevenbergMarquardt(), reg.GlobalOptimizationConvergenceCriteria(),
        reg.GlobalOptimizationOption(max_correspondence_distance=schedule[-1],
                                     edge_prune_threshold=edge_prune_threshold,
                                     preference_loop_closure=preference_loop_closure,
                                     reference_node=ref))
    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Warning)
    P = [np.asarray(node.pose) for node in pg.nodes]
    P_ref_inv = np.linalg.inv(P[ref])
    C = [P_ref_inv @ p for p in P]
    return C, {"reference_view": ref, "edges": edges, "unlinked_views": unlinked}


def finalize(clouds, cam_positions, voxel, normal_radius, sor_nn=20, sor_std=2.0, max_nn=30):
    """Final merge: per-view normals toward that view's camera → combine → voxel grid
    (averages points and normals) → statistical outlier removal."""
    merged = o3d.geometry.PointCloud()
    for c, cam in zip(clouds, cam_positions):
        v = c.voxel_down_sample(voxel)
        v.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius, max_nn=max_nn))
        v.orient_normals_towards_camera_location(cam)
        merged += v
    merged = merged.voxel_down_sample(voxel)
    merged.normalize_normals()
    merged, _ = merged.remove_statistical_outlier(nb_neighbors=sor_nn, std_ratio=sor_std)
    return merged
