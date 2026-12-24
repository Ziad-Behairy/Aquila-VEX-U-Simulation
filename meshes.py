"""Writes the gear, ring and mobile goal meshes used by the models."""
import sys
import numpy as np, trimesh
from PIL import Image, ImageDraw
IN = 0.0254


def gear(teeth, w=0.45):
    r = teeth / 24 / 2
    a = np.linspace(0, 2 * np.pi, teeth * 4, endpoint=False)
    rad = r + np.tile([-.045, .04, .04, -.045], teeth)
    ring = np.c_[rad * np.cos(a), rad * np.sin(a)]
    n = len(ring)
    v = np.vstack([np.c_[ring[:, 0], np.full(n, y), ring[:, 1]] for y in (-w/2, w/2)] + [[[0, -w/2, 0], [0, w/2, 0]]])
    i, j = np.arange(n), (np.arange(n) + 1) % n
    fc = np.vstack([np.c_[i, j, i + n], np.c_[j, j + n, i + n], np.c_[np.full(n, 2*n), j, i], np.c_[np.full(n, 2*n+1), i + n, j + n]])
    g = trimesh.Trimesh(v * IN, fc); g.fix_normals(); g.export(f"assets/gear{teeth}.stl")


for t in (36, 60, 84):
    gear(t)
trimesh.creation.torus(2.5 * IN, 1.0 * IN, 40, 20).export("assets/ring.stl")

if len(sys.argv) > 1:   # source: "High Stakes Mobile Goal" by aj.pell, CC BY 4.0
    g = trimesh.load(sys.argv[1])
    v, fc = np.asarray(g.vertices), np.asarray(g.faces)
    # The file has thousands of tiny pieces that edge collapse cannot merge, so snap vertices to a 3 mm grid.
    v, inv = np.unique(np.round(v / 3) * 3, axis=0, return_inverse=True)
    fc = inv.reshape(-1)[fc]
    fc = fc[(fc[:, 0] != fc[:, 1]) & (fc[:, 1] != fc[:, 2]) & (fc[:, 0] != fc[:, 2])]
    _, keep = np.unique(np.sort(fc, axis=1), axis=0, return_index=True)
    fc = fc[keep]
    g = trimesh.Trimesh(v, fc)
    v = g.vertices[:, [0, 2, 1]] * [1, -1, 1] / 1000        # the file is y-up in mm
    v[:, 2] -= v[:, 2].min()
    g = trimesh.Trimesh(v, g.faces, process=False); g.export("assets/goal.stl")
    print("goal", len(g.faces), "faces, size in inches", (g.extents / IN).round(2))

im = Image.new("RGB", (64, 64), (205, 208, 212))            # one 0.5 in cell of perforated metal
ImageDraw.Draw(im).rectangle((22, 22, 42, 42), fill=(45, 47, 52))
im.save("assets/holes.png")
