"""
On-disk scan format — identical for simulated and real data.

    <root>/
      poses.json              what the real system knows
      views/view_000.ply      one cloud per capture, CAMERA frame, mm
      ground_truth.json       simulation only: true poses
      reference_mesh.ply      simulation only: true surface, BASE frame, mm

poses.json:
    {
      "units": "mm",
      "T_ee_cam": 4x4,                    # hand-eye calibration result
      "workspace_mm": {"min": [x,y,z], "max": [x,y,z]},   # optional crop box, base frame
      "views": [{"id": 0, "file": "views/view_000.ply", "T_base_ee": 4x4}, ...]
    }

For real data: save each Helios cloud as views/view_XXX.ply (camera frame, mm),
record T_base_ee from FK at the moment of capture, and write poses.json.

Per-capture layout (robot writes one pair per waypoint while scanning; see load_captures):

    <scan>/
      view_000.ply            Helios capture as saved by the capture tool (camera frame;
                              units from the "comment units" header line, metres or mm)
      view_000.json           {"id": 0, "T_base_ee": 4x4 in mm, ...any extra fields
                               (timestamp, waypoint) are kept in View.meta}
      view_001.ply / .json ...

A capture with a .ply but no .json (or the reverse) is skipped with a warning, so an
interrupted scan still loads everything that was completed.
"""
import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import open3d as o3d


@dataclass
class View:
    id: int
    cloud: o3d.geometry.PointCloud      # camera frame, mm
    T_base_ee: np.ndarray               # from FK
    meta: dict = field(default_factory=dict)


@dataclass
class GroundTruth:
    T_ee_cam: np.ndarray
    T_base_ee: list                     # one 4x4 per view, same order as views
    mesh: o3d.geometry.TriangleMesh     # base frame, mm

    def T_base_cam(self, i):
        return self.T_base_ee[i] @ self.T_ee_cam


@dataclass
class Dataset:
    root: Path
    T_ee_cam: np.ndarray
    views: list
    workspace: dict = None              # {"min": [...], "max": [...]} or None
    truth: GroundTruth = None
    meta: dict = field(default_factory=dict)

    def T_base_cam(self, i):
        """Where the camera was for view i, according to FK + hand-eye."""
        return self.views[i].T_base_ee @ self.T_ee_cam


def _mat(x):
    return np.asarray(x, dtype=float).reshape(4, 4)


def save(root, views, T_ee_cam, workspace=None, truth=None, meta=None):
    root = Path(root)
    (root / "views").mkdir(parents=True, exist_ok=True)
    for old in (root / "views").glob("view_*.ply"):
        old.unlink()

    entries = []
    for v in views:
        rel = f"views/view_{v.id:03d}.ply"
        o3d.io.write_point_cloud(str(root / rel), v.cloud)
        entries.append({"id": v.id, "file": rel, "T_base_ee": v.T_base_ee.tolist()})

    doc = {"units": "mm", "T_ee_cam": np.asarray(T_ee_cam).tolist(), "views": entries}
    if workspace is not None:
        doc["workspace_mm"] = workspace
    if meta:
        doc["meta"] = meta
    (root / "poses.json").write_text(json.dumps(doc, indent=1))

    if truth is not None:
        (root / "ground_truth.json").write_text(json.dumps({
            "units": "mm",
            "T_ee_cam": truth.T_ee_cam.tolist(),
            "T_base_ee": [T.tolist() for T in truth.T_base_ee],
        }, indent=1))
        o3d.io.write_triangle_mesh(str(root / "reference_mesh.ply"), truth.mesh)


def load(root):
    root = Path(root)
    doc = json.loads((root / "poses.json").read_text())
    if doc.get("units", "mm") != "mm":
        raise ValueError(f"{root}/poses.json: expected units 'mm', got {doc['units']!r}")

    views = []
    for e in doc["views"]:
        pcd = o3d.io.read_point_cloud(str(root / e["file"]))
        if pcd.is_empty():
            raise FileNotFoundError(f"empty or missing cloud: {root / e['file']}")
        views.append(View(e["id"], pcd, _mat(e["T_base_ee"])))

    truth = None
    gt_path = root / "ground_truth.json"
    if gt_path.exists():
        gt = json.loads(gt_path.read_text())
        mesh = o3d.io.read_triangle_mesh(str(root / "reference_mesh.ply"))
        truth = GroundTruth(_mat(gt["T_ee_cam"]), [_mat(T) for T in gt["T_base_ee"]], mesh)

    return Dataset(root, _mat(doc["T_ee_cam"]), views,
                   doc.get("workspace_mm"), truth, doc.get("meta", {}))


def load_captures(root, T_ee_cam, log=print):
    """Per-capture layout: view_XXX.ply + view_XXX.json pairs in one folder (see module docstring).

    T_ee_cam comes from the system config (hand-eye calibration), not from the scan folder."""
    from .helios import read_capture

    root = Path(root)
    plys = {p.stem: p for p in root.glob("view_*.ply")}
    jsons = {p.stem: p for p in root.glob("view_*.json")}
    for stem in sorted(set(plys) ^ set(jsons)):
        log(f"  WARNING: {stem} has only a {'.ply' if stem in plys else '.json'} file, skipped")

    views = []
    for stem in sorted(set(plys) & set(jsons)):
        doc = json.loads(jsons[stem].read_text())
        xyz, _ = read_capture(plys[stem])
        pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
        extra = {k: v for k, v in doc.items() if k not in ("id", "T_base_ee")}
        views.append(View(int(doc.get("id", len(views))), pcd, _mat(doc["T_base_ee"]), extra))
    if not views:
        raise FileNotFoundError(f"{root}: no view_XXX.ply + view_XXX.json pairs")
    views.sort(key=lambda v: v.id)
    return Dataset(root, np.asarray(T_ee_cam, float).reshape(4, 4), views)
