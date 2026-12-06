"""
Configuration for the point-cloud processing pipeline (run_pipeline.py). Two JSON files:

system.json  — the scanning cell; set by engineers, changes only after recalibration or tuning
    {
      "units": "mm",
      "hand_eye": {"T_ee_cam": 4x4, "source": "how it was calibrated"},
      "table":    {"z_mm": 0.0}                  # table top height in the base frame, or
                  {"plane": [a, b, c, d]}        # a*x + b*y + c*z + d = 0, normal pointing up (from 3 touched points)
      "workspace_center_xy_mm": [x, y],          # where objects are placed (touched marker / fixture);
                                                 #   fallback when job.json has no object_centre_xy_mm
      "sensor": {"sigma_mm": 0.77,               # depth noise (datasheet precision at the working distance)
                 "pixel_pitch_mm": 0.47,         # point spacing at the working distance
                 "source": "..."},
      "processing": {...}                        # optional; any key overrides DEFAULT_PROCESSING below
    }

job.json  — one scan; written by the operator software
    {
      "units": "mm",
      "name": "my_object",
      "object": {"length": L, "width": W, "height": H},   # largest object this scan may contain
      "footprint": "box" | "cylinder",                    # cylinder if the object may sit at any rotation
      "placement_tolerance_mm": m,
      "output_voxel_mm": 1.0,
      "object_centre_xy_mm": [x, y]                       # optional: object centre for the pose set used
    }                                                     #   (written by the operator app); overrides the system value

Every processing number below states where it comes from, so it can be tuned on the real system.
"""
import copy
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

DEFAULT_PROCESSING = {
    # floor: keep points more than k * sigma above the table (3-sigma rule)
    "floor_margin_sigma": 3.0,
    # per-view stray points after the workspace crop (Open3D tutorial defaults)
    "sor": {"nb_neighbors": 20, "std_ratio": 2.0},
    # keep only the largest connected blob per view. OFF: it deletes real parts of objects that
    # appear as several separate pieces (handles, holes, several objects)
    "largest_cluster": {"enabled": False, "eps_mm": 4.0, "min_points": 10},
    "icp": {
        "voxel_pitch_multiple": 2.0,        # ICP works on a grid of 2 x sensor point spacing
        "normal_radius_mm": 3.0,            # ~30 neighbours at the ICP voxel (matches max_nn)
        "max_nn": 30,                       # Open3D tutorial default
        "schedule_mm": [8.0, 4.0, 2.0],     # max correspondence distance per stage, coarse -> fine:
                                            #   first >= expected start error (robot accuracy + hand-eye residual),
                                            #   last ~ 2-3 sigma
        "max_iteration": 30,                # Open3D default per stage
        "min_overlap": 0.3,                 # connect two views if >= 30 % of points have a partner within schedule[0]
    },
    "pose_graph": {
        "edge_prune_threshold": 0.25,       # Open3D tutorial default
        "preference_loop_closure": 2.0,     # Open3D multiway-registration tutorial
        "reference": "most_edges",          # fixed view: most edges, ties -> largest summed overlap; or a view index
    },
    "output": {
        "normal_radius_voxel_multiple": 2.0,  # output normals: radius = 2 x output voxel (tutorial pattern)
    },
}


def _merge(base, override):
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def _read(path):
    doc = json.loads(Path(path).read_text())
    if doc.get("units", "mm") != "mm":
        raise ValueError(f"{path}: expected units 'mm', got {doc['units']!r}")
    return doc


@dataclass
class Workspace:
    """Region (base frame) that may contain the object: above the table, inside a box or cylinder."""
    plane: np.ndarray        # [a, b, c, d], unit normal pointing up
    center_xy: np.ndarray
    footprint: str           # "box" | "cylinder"
    half_xy: np.ndarray      # box: half length (x), half width (y)
    radius: float            # cylinder
    z_min: float             # height above the table
    z_max: float

    def mask(self, pts):
        h = pts @ self.plane[:3] + self.plane[3]
        keep = (h > self.z_min) & (h < self.z_max)
        d = pts[:, :2] - self.center_xy
        if self.footprint == "cylinder":
            keep &= np.hypot(d[:, 0], d[:, 1]) < self.radius
        else:
            keep &= np.all(np.abs(d) < self.half_xy, axis=1)
        return keep

    def describe(self):
        foot = (f"cylinder r {self.radius:.1f} mm" if self.footprint == "cylinder"
                else f"box {2 * self.half_xy[0]:.1f} x {2 * self.half_xy[1]:.1f} mm")
        return (f"{foot} around ({self.center_xy[0]:.1f}, {self.center_xy[1]:.1f}), "
                f"height {self.z_min:.2f} … {self.z_max:.1f} mm above the table")


@dataclass
class Config:
    system: dict
    job: dict
    proc: dict
    T_ee_cam: np.ndarray
    sigma: float
    pitch: float
    workspace: Workspace

    @property
    def icp_voxel(self):
        return self.proc["icp"]["voxel_pitch_multiple"] * self.pitch

    @property
    def output_voxel(self):
        return float(self.job["output_voxel_mm"])


def load(system_path, job_path):
    sys_doc, job = _read(system_path), _read(job_path)
    proc = _merge(DEFAULT_PROCESSING, sys_doc.get("processing"))

    table = sys_doc["table"]
    if "plane" in table:
        plane = np.asarray(table["plane"], float)
        n = np.linalg.norm(plane[:3])
        plane = plane / n
        if plane[2] < 0:
            plane = -plane
    else:
        plane = np.array([0.0, 0.0, 1.0, -float(table["z_mm"])])

    sigma = float(sys_doc["sensor"]["sigma_mm"])
    obj = job["object"]
    L, W, H = float(obj["length"]), float(obj["width"]), float(obj["height"])
    m = float(job.get("placement_tolerance_mm", 0.0))
    # the object centre depends on the waypoint set chosen for this scan, so the job's value wins
    centre = job.get("object_centre_xy_mm", sys_doc.get("workspace_center_xy_mm"))
    if centre is None:
        raise ValueError("no workspace centre: job.json object_centre_xy_mm or system.json workspace_center_xy_mm")
    ws = Workspace(plane=plane,
                   center_xy=np.asarray(centre, float),
                   footprint=job.get("footprint", "box"),
                   half_xy=np.array([L / 2 + m, W / 2 + m]),
                   radius=float(np.hypot(L, W) / 2 + m),
                   z_min=proc["floor_margin_sigma"] * sigma,
                   z_max=H + m)
    if ws.footprint not in ("box", "cylinder"):
        raise ValueError(f"{job_path}: footprint must be 'box' or 'cylinder'")

    return Config(sys_doc, job, proc, np.asarray(sys_doc["hand_eye"]["T_ee_cam"], float).reshape(4, 4),
                  sigma, float(sys_doc["sensor"]["pixel_pitch_mm"]), ws)
