"""Small stand-in for the Benchy hull/deck transition.
A box with rounded vertical corners: solid (sparse infill when sliced) up to the 'deck',
then an open cup with walls only, like the hull above the Benchy deck.
Usage: make_test_box.py out.stl [width depth height deck wall radius]   (mm)"""
import sys
import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold, JoinType

out = sys.argv[1]
W, D, H, DECK, WALL, R = (float(v) for v in (sys.argv[2:8] or (25, 24, 30, 5, 2.2, 5)))


def rounded_rect(w, d, r):
    return CrossSection.square((w - 2 * r, d - 2 * r), center=True).offset(r, JoinType.Round, circular_segments=96)


body = Manifold.extrude(rounded_rect(W, D, R), H)
pocket = Manifold.extrude(rounded_rect(W - 2 * WALL, D - 2 * WALL, R - WALL), H).translate((0, 0, DECK))
box = body - pocket
m = box.to_mesh()
tm = trimesh.Trimesh(vertices=np.asarray(m.vert_properties)[:, :3], faces=np.asarray(m.tri_verts))
tm.apply_translation((W / 2, D / 2, 0))
assert tm.is_watertight and tm.is_volume
tm.export(out)
print(out, "bounds", tm.bounds.round(3).tolist(), "volume", round(tm.volume, 1), "mm3, watertight", tm.is_watertight)
