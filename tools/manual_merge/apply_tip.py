"""Remove the points marked by mark_tip.py and write merged_final.ply.
usage (repo root): python3.12 tools/manual_merge/apply_tip.py DX_PX   (uses tip_<DX>px.npy from the last mark_tip run with that DX)"""
import os, sys, numpy as np, open3d as o3d
D = os.environ.get('MM_OUT') or 'results/' + os.path.basename(os.environ['MM_SCAN'].rstrip('/')) + '_manual'.rstrip('/') + '/'
pc = o3d.io.read_point_cloud(D + os.environ.get('MM_TIP_INPUT', 'merged_crop_07mm.ply'))
idx = np.load(D + f'tip_{float(sys.argv[1]):g}px.npy')
out = pc.select_by_index(idx, invert=True)
o3d.io.write_point_cloud(D + 'merged_final.ply', out)
print(f"removed {len(idx)} points, merged_final.ply has {len(out.points)}")
