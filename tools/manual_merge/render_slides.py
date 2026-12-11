"""Slide renders of merged_final.ply at the user's iso view: still PNG + swing (+-60 deg) and 360 deg MP4s.
Object rotates about its own vertical axis through its centre; camera and headlight fixed."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys, gc, atexit, numpy as np, open3d as o3d, cv2
from open3d.visualization import rendering
D = os.environ.get('MM_OUT') or 'results/' + os.path.basename(os.environ['MM_SCAN'].rstrip('/')) + '_manual'.rstrip('/') + '/'
OUTD = D + 'presentation/'; import os; os.makedirs(OUTD, exist_ok=True)
EYE = np.array([476.0204324458341, -232.47001827678358, 217.89181275196273]); C = np.array([722.64, 0.03, 58.06])
if os.environ.get('RS_EYE'): EYE = np.array([float(x) for x in os.environ['RS_EYE'].split(',')])
U = np.array([-0.0748, -0.1136, 0.9907]); U /= np.linalg.norm(U)
SIZE = int(sys.argv[2]) if len(sys.argv) > 2 else 1200; PS = 3.0 * SIZE / 1200
BASE = np.array([0.22, 0.47, 0.80])            # blue, close to the viewer colour
pc = o3d.io.read_point_cloud(D + 'merged_final.ply'); P0 = np.asarray(pc.points); N0 = np.asarray(pc.normals)
fwd = (C - EYE) / np.linalg.norm(C - EYE); dist = np.linalg.norm(C - EYE)
right = np.cross(fwd, U); right /= np.linalg.norm(right); upc = np.cross(right, fwd)
light = -fwd * 0.8 + upc * 0.45 + right * -0.35; light /= np.linalg.norm(light)   # headlight from upper left
rmax = np.linalg.norm(P0 - C, axis=1).max()                      # same framing for every frame
FOV = np.degrees(2 * np.arctan(rmax * 1.08 / dist))
r = rendering.OffscreenRenderer(SIZE, SIZE)
r.scene.view.set_post_processing(False); r.scene.set_background([1, 1, 1, 1])
atexit.register(lambda: (globals().pop('r', None), gc.collect()))
mat = rendering.MaterialRecord(); mat.shader = 'defaultUnlit'; mat.point_size = PS
def rot(theta):
    K = np.array([[0, -U[2], U[1]], [U[2], 0, -U[0]], [-U[1], U[0], 0]])
    return np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * K @ K
def frame(theta_deg):
    R = rot(np.radians(theta_deg)); P = (P0 - C) @ R.T + C; N = N0 @ R.T
    lam = np.abs(N @ light)                                      # two-sided: normal sign is not reliable
    depth = ((P - EYE) @ fwd - dist) / rmax                      # -1 near .. +1 far
    col = BASE * (0.30 + 0.70 * lam)[:, None] * (1 - 0.18 * np.clip(depth, -1, 1))[:, None]
    g = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)); g.colors = o3d.utility.Vector3dVector(np.clip(col, 0, 1))
    r.scene.clear_geometry(); r.scene.add_geometry('p', g, mat)
    r.setup_camera(FOV, C, EYE, U)
    return np.asarray(r.render_to_image())
def video(name, angles, fps=30):
    w = cv2.VideoWriter(OUTD + name, cv2.VideoWriter_fourcc(*'avc1'), fps, (SIZE, SIZE))
    for a in angles: w.write(cv2.cvtColor(frame(a), cv2.COLOR_RGB2BGR))
    w.release(); print('wrote', name, len(angles), 'frames')
what = sys.argv[1]
if what == 'still':
    cv2.imwrite(OUTD + os.environ.get('RS_NAME', 'iso_view.png'), cv2.cvtColor(frame(0.0), cv2.COLOR_RGB2BGR)); print('wrote iso_view.png', SIZE)
elif what == 'swing':      # 8 s, +-60 deg, starts at the still view
    t = np.arange(240) / 240; video('rotation_swing_60deg.mp4', 60 * np.sin(2 * np.pi * t))
elif what == 'full':       # 10 s per turn, seamless loop
    video(os.environ.get('RS_VIDEO', 'rotation_360deg.mp4'), np.arange(300) * 360 / 300)
r = None; gc.collect()
