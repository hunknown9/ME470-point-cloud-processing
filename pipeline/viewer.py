"""
Self-contained HTML point-cloud viewer (three.js from a CDN, data embedded).

    viewer.write("out.html", "title", layers=[viewer.layer("view 0", pts, "#378ADD")], up=(0, 0, 1))

Open it through a local web server (python3.12 -m http.server), since some browsers
block CDN scripts on file:// pages. Points are subsampled for display only.
"""
import base64
import json
from pathlib import Path

import numpy as np

PALETTE = ["#378ADD", "#1D9E75", "#E24B4A", "#EF9F27", "#7F77DD", "#D4537E", "#639922", "#BA7517",
           "#5DCAA5", "#993C1D"]

_TEMPLATE = """<!doctype html>
<html><head><meta charset="utf-8"><title>__TITLE__</title>
<style>
html,body{margin:0;height:100%;background:#111;color:#ddd;font:13px -apple-system,sans-serif;overflow:hidden}
#ui{position:absolute;top:10px;left:10px;background:rgba(0,0,0,.6);padding:10px 12px;border-radius:8px;max-height:90vh;overflow:auto}
#ui label{display:block;margin:3px 0;cursor:pointer}
.sw{display:inline-block;width:10px;height:10px;border-radius:2px;margin:0 6px 0 4px}
#hint{margin-top:8px;color:#999;font-size:12px}
</style></head><body>
<div id="ui"><b>__TITLE__</b><div id="list"></div>
<label id="ghostrow"><input type="checkbox" id="ghost"> __GHOST__ (gray)</label>
point size <input type="range" id="ps" min="0.5" max="5" step="0.5" value="1.5">
<div id="hint">drag: rotate · right-drag: pan · wheel: zoom<br>__NOTE__</div></div>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/build/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<script>
const DATA = __DATA__, C = __CENTER__, UP = __UP__, EYE = __EYE__;
const renderer = new THREE.WebGLRenderer({antialias:true});
renderer.setPixelRatio(devicePixelRatio); renderer.setSize(innerWidth, innerHeight);
document.body.appendChild(renderer.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0x111111);
const cam = new THREE.PerspectiveCamera(45, innerWidth/innerHeight, 1, 20000);
cam.up.set(UP[0],UP[1],UP[2]); cam.position.set(EYE[0],EYE[1],EYE[2]);
const ctl = new THREE.OrbitControls(cam, renderer.domElement);
ctl.target.set(C[0],C[1],C[2]); ctl.update();
scene.add(new THREE.AxesHelper(50));
const dec = b => new Float32Array(Uint8Array.from(atob(b), c=>c.charCodeAt(0)).buffer);
const mk = (b, mat) => {const g=new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(dec(b),3)); const p=new THREE.Points(g,mat); scene.add(p); return p;};
const mats = [], layers = [];
const grayMat = new THREE.PointsMaterial({color:'#555', size:1, sizeAttenuation:false}); mats.push(grayMat);
let anyGhost = false;
DATA.forEach((v,i)=>{
  const mat = new THREE.PointsMaterial({color:v.color, size:1.5, sizeAttenuation:false}); mats.push(mat);
  const main = mk(v.pts, mat), ghost = v.ghost ? mk(v.ghost, grayMat) : null;
  if (ghost) { ghost.visible = false; anyGhost = true; }
  main.visible = v.on;
  layers.push({main, ghost, on:v.on});
  const lab = document.createElement('label');
  lab.innerHTML = `<input type="checkbox" ${v.on ? "checked" : ""}><span class="sw" style="background:${v.color}"></span>${v.label} <span style="color:#888">(${v.info})</span>`;
  lab.querySelector('input').onchange = e => {layers[i].on = e.target.checked; sync();};
  document.getElementById('list').appendChild(lab);
});
if (!anyGhost) document.getElementById('ghostrow').style.display = 'none';
const gBox = document.getElementById('ghost');
function sync(){layers.forEach(l=>{l.main.visible=l.on; if(l.ghost) l.ghost.visible=l.on&&gBox.checked;});}
gBox.onchange = sync;
document.getElementById('ps').oninput = e => mats.forEach((m,i)=>m.size=i?+e.target.value:Math.max(0.5,+e.target.value-0.5));
addEventListener('resize',()=>{cam.aspect=innerWidth/innerHeight; cam.updateProjectionMatrix(); renderer.setSize(innerWidth,innerHeight);});
(function loop(){requestAnimationFrame(loop); renderer.render(scene,cam);})();
</script></body></html>
"""

_rng = np.random.default_rng(0)


def _enc(pts, max_points):
    pts = np.asarray(pts, float)
    if len(pts) > max_points:
        pts = pts[_rng.choice(len(pts), max_points, replace=False)]
    return base64.b64encode(pts.astype("<f4").tobytes()).decode()


def layer(label, pts, color, info=None, on=True, ghost=None):
    return {"label": label, "pts": np.asarray(pts), "color": color, "on": on,
            "info": info if info is not None else f"{len(pts):,} pts", "ghost": ghost}


def write(path, title, layers, note="", up=(0, 0, 1), eye=None, center=None,
          ghost_label="show previous stage", max_points=40000):
    allp = np.concatenate([l["pts"] for l in layers])
    center = np.median(allp, axis=0) if center is None else np.asarray(center)
    if eye is None:
        span = np.ptp(allp, axis=0).max()
        eye = center + np.array([0, -2.5 * span, 1.0 * span]) if tuple(up) == (0, 0, 1) else np.zeros(3)
    data = [{"label": l["label"], "color": l["color"], "on": l["on"], "info": l["info"],
             "pts": _enc(l["pts"], max_points),
             "ghost": _enc(l["ghost"], max_points) if l["ghost"] is not None and len(l["ghost"]) else None}
            for l in layers]
    html = (_TEMPLATE.replace("__DATA__", json.dumps(data))
            .replace("__CENTER__", json.dumps(np.round(center, 2).tolist()))
            .replace("__UP__", json.dumps(list(up))).replace("__EYE__", json.dumps(np.round(eye, 2).tolist()))
            .replace("__TITLE__", title).replace("__NOTE__", note).replace("__GHOST__", ghost_label))
    Path(path).write_text(html)
