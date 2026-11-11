"""
Reading Helios captures saved by the capture tool:
binary PLY with float x, y, z (+ optional ushort intensity), camera frame,
units given by a "comment units metres|millimetres" header line.
"""
import re
from pathlib import Path

import numpy as np

_PLY_TYPES = {"float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8",
              "uchar": "u1", "uint8": "u1", "ushort": "<u2", "uint16": "<u2",
              "int": "<i4", "int32": "<i4", "uint": "<u4", "uint32": "<u4"}


def read_capture(path):
    """Returns (xyz in mm as (N, 3) float64, intensity as (N,) float64 or None)."""
    raw = Path(path).read_bytes()
    end = raw.index(b"end_header\n") + len(b"end_header\n")
    header = raw[:end].decode(errors="ignore")
    if "binary_little_endian" not in header:
        raise ValueError(f"{path}: only binary_little_endian PLY is supported")
    props = re.findall(r"^property\s+(\w+)\s+(\w+)\s*$", header, flags=re.M)
    dtype = np.dtype([(name, _PLY_TYPES[t]) for t, name in props])
    count = int(re.search(r"element vertex (\d+)", header).group(1))
    data = np.frombuffer(raw[end:end + count * dtype.itemsize], dtype=dtype)

    scale = 1000.0 if re.search(r"comment units (metres|meters|m)\b", header) else 1.0
    xyz = np.stack([data["x"], data["y"], data["z"]], axis=1).astype(float) * scale
    intensity = data["intensity"].astype(float) if "intensity" in dtype.names else None
    return xyz, intensity


def crop(xyz, lo, hi, *extra):
    keep = np.all((xyz >= np.asarray(lo)) & (xyz <= np.asarray(hi)), axis=1)
    return (xyz[keep],) + tuple(e[keep] if e is not None else None for e in extra)
