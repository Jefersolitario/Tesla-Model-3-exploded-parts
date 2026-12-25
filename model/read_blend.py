"""Reads the Blender file at its assembled frame and writes plain arrays to .cache/scene.pkl. The shape is not touched.

    pip install bpy && python3 model/read_blend.py path/to/Model-3-Studio.blend
or  blender -b path/to/Model-3-Studio.blend -P model/read_blend.py
"""

import pickle, sys
from pathlib import Path
import bpy, numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paths import CACHE

if not bpy.data.filepath:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    bpy.ops.wm.open_mainfile(filepath=str(Path(sys.argv[-1]).resolve()), load_ui=False, use_scripts=False)
s = bpy.data.scenes[0]
s.frame_set(1)
dg = bpy.context.evaluated_depsgraph_get()
out = {}
for o in bpy.data.objects:
    if o.type != 'MESH' or o.name.startswith(('Silk', 'Studio')):
        continue
    e = o.evaluated_get(dg)
    m = e.to_mesh()
    m.calc_loop_triangles()
    n = len(m.vertices)
    W = np.array(e.matrix_world)
    V = np.zeros(n * 3)
    m.vertices.foreach_get('co', V)
    V = V.reshape(-1, 3) @ W[:3, :3].T + W[:3, 3]
    k = len(m.loop_triangles)
    L = np.zeros(k * 3, int)
    T = np.zeros(k * 3, int)
    M = np.zeros(k, int)
    m.loop_triangles.foreach_get('loops', L)
    m.loop_triangles.foreach_get('vertices', T)
    m.loop_triangles.foreach_get('material_index', M)
    cn = np.zeros(len(m.loops) * 3)
    m.corner_normals.foreach_get('vector', cn)
    cn = cn.reshape(-1, 3) @ np.linalg.inv(W[:3, :3])
    cn /= np.linalg.norm(cn, axis=1, keepdims=True) + 1e-20
    uv = None
    if m.uv_layers.active:
        uv = np.zeros(len(m.loops) * 2)
        m.uv_layers.active.data.foreach_get('uv', uv)
        uv = uv.reshape(-1, 2)[L].reshape(-1, 3, 2)
    out[o.name] = dict(
        V=V,
        T=T.reshape(-1, 3),
        N=cn[L].reshape(-1, 3, 3),
        M=M,
        mats=[x.name if x else '' for x in o.data.materials],
        uv=uv,
        sys=o.parent.get('system') if o.parent else None,
        key=o.get('key'),
        split=list(o.get('split')) if o.get('split') is not None else None,
    )
pickle.dump(out, open(CACHE / 'scene.pkl', 'wb'))
print(len(out), 'objects,', sum(len(q['T']) for q in out.values()), 'triangles')
