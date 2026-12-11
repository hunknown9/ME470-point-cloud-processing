"""Step 5 (hand cleanup): mark points within DX css px of the leftmost point, below Y_MIN, as seen in a saved browser view.
usage: mark_tip.py DX [Y_MIN]. V/Pm/W/H/pos/tgt/up = camera of the viewer page, read in the browser console with
`cam.updateMatrixWorld(); [cam.matrixWorldInverse.toArray(), cam.projectionMatrix.toArray(), innerWidth, innerHeight, cam.position, ctl.target]`
(values below: the user's view of scan_20261207_160205, 2026-12-07)."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys, numpy as np, open3d as o3d
sys.path.insert(0, '.')
from pipeline import viewer
D = os.environ.get('MM_OUT') or 'results/' + os.path.basename(os.environ['MM_SCAN'].rstrip('/')) + '_manual'.rstrip('/') + '/'
V = np.array([0.9852632417334949,-0.06671518201072302,-0.1574973935596437,0,-0.16166928220075721,-0.06256371476160594,-0.9848597995592678,0,
              0.05585147877627885,0.9958086493320418,-0.07242752400847598,0,-715.2285157855774,-9.603714140546396,-187.17039283578941,1]).reshape(4,4).T
Pm = np.array([3.061238972724343,0,0,0,0,2.414213562373095,0,0,0,0,-1.00010000500025,-1,0,0,-2.00010000500025,0]).reshape(4,4).T
W, H = 597, 757
pos = [674.568803483097, -300.56792036039315, 35.95374375566604]; tgt = [722.64, 0.03, 58.06]; up = (-0.0748, -0.1136, 0.9907)
pc = o3d.io.read_point_cloud(D + os.environ.get('MM_TIP_INPUT', 'merged_crop_07mm.ply')); P = np.asarray(pc.points)
c = (Pm @ V @ np.c_[P, np.ones(len(P))].T).T; n = c[:, :3] / c[:, 3:]
sx = (n[:, 0] + 1) / 2 * W; sy = (1 - n[:, 1]) / 2 * H
dx = float(sys.argv[1])
sel = (sx < sx.min() + dx) & (sy > float(sys.argv[2]) if len(sys.argv) > 2 else True)
print(f"leftmost x {sx.min():.1f}px, selected {sel.sum()} pts, screen box x {sx[sel].min():.0f}-{sx[sel].max():.0f}, y {sy[sel].min():.0f}-{sy[sel].max():.0f}; "
      f"3D extent {np.ptp(P[sel],0).round(1)} mm")
np.save(D + f'tip_{dx:g}px.npy', np.where(sel)[0])
fn = D + f'tip_{dx:g}px' + (f'_y{sys.argv[2]}' if len(sys.argv) > 2 else '') + '.html'
viewer.write(fn, f'left-bottom tip, {sel.sum()} pts marked', [viewer.layer('kept', P[~sel], '#378ADD'), viewer.layer('to remove', P[sel], '#E24B4A')],
             note='same camera as your screenshot', up=up, eye=pos, center=tgt, max_points=60000)
t = open(fn).read()
t = (t.replace("background:#111;color:#ddd", "background:#fff;color:#222").replace("rgba(0,0,0,.6)", "rgba(255,255,255,.85)")
     .replace("0x111111", "0xffffff").replace("scene.add(new THREE.AxesHelper(50));", "").replace('value="1.5"', 'value="0.5"').replace("size:1.5", "size:0.5"))
open(fn, 'w').write(t)
