"""usage: crop_bottom.py CUT_MM  -> removes points lower than (bottom + CUT_MM) along the cube's up axis."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys, numpy as np, open3d as o3d
sys.path.insert(0, '.')
from pipeline import viewer
D = os.environ.get('MM_OUT') or 'results/' + os.path.basename(os.environ['MM_SCAN'].rstrip('/')) + '_manual'.rstrip('/') + '/'
cut = float(sys.argv[1])
b = np.load(D + 'box.npy', allow_pickle=True).item(); R = b['R']; C = b['center']
k = np.argmax(abs(R[2])); u = R[:, k] * np.sign(R[2, k]); side = R[:, (k + 1) % 3]
pc = o3d.io.read_point_cloud(D + 'merged.ply'); P = np.asarray(pc.points)
h = (P - C) @ u; h0 = h.min(); keep = h >= h0 + cut
o3d.io.write_point_cloud(D + f'merged_crop_{cut:02.0f}mm.ply', pc.select_by_index(np.where(keep)[0]))
Pk = P[keep]; hk = h[keep]
eye = C - 160 * side + 40 * u
L = [viewer.layer(f'kept', Pk, '#378ADD', info=f'{keep.sum():,} pts, height {hk.max()-hk.min():.1f} mm'),
     viewer.layer(f'removed (bottom {cut:.0f} mm)', P[~keep], '#E24B4A', info=f'{(~keep).sum():,} pts')]
fn = D + f'crop_{cut:02.0f}mm.html'
viewer.write(fn, f'bottom crop {cut:.0f} mm', L, note='red = removed; untick it to see the result alone', up=tuple(u.round(4)), eye=eye, center=C, max_points=60000)
t = open(fn).read()
t = (t.replace("background:#111;color:#ddd", "background:#fff;color:#222").replace("rgba(0,0,0,.6)", "rgba(255,255,255,.85)")
     .replace("0x111111", "0xffffff").replace("scene.add(new THREE.AxesHelper(50));", "").replace('value="1.5"', 'value="1"').replace("size:1.5", "size:1"))
open(fn, 'w').write(t)
print(f"cut {cut} mm: kept {keep.sum()}, removed {(~keep).sum()}, remaining height {hk.max()-hk.min():.1f} mm")
