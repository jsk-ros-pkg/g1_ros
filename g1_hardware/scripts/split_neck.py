# Copyright 2026 The g1_ros contributors
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Split the stock G1 head in its original metre frame with Blender 4."""

import hashlib
import math
from pathlib import Path
import sys

import bpy

source = Path(sys.argv[sys.argv.index("--") + 1])
if hashlib.sha256(source.read_bytes()).hexdigest() != (
    "005fb67fbd3eff94aa8bf4a6e83238174e9f91b6721f7111594322f223724411"
):
    raise ValueError("Recheck the neck seam for this head_link.STL revision")

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.stl_import(filepath=str(source))
obj = bpy.context.object

# shortcut: approximate the hidden bearing with a concentric arc until CAD is available.
# A 39 mm radius clears the flared rear collar throughout the model range.
profile = [(-0.1, 0.29), (-0.1, 0.374)]
for half_degree in range(-112, 113):
    angle = math.radians(half_degree / 2)
    profile.append(
        (-0.0039635 + 0.039 * math.sin(angle), 0.354 + 0.039 * math.cos(angle))
    )
profile.extend([(0.1, 0.374), (0.1, 0.29)])
n = len(profile)
verts = [(x, y, z) for y in (-0.1, 0.1) for x, z in profile]
faces = [list(reversed(range(n))), list(range(n, 2 * n))]
for i in range(n):
    j = (i + 1) % n
    faces.append([i, j, j + n, i + n])
tool = bpy.data.meshes.new("Collar")
tool.from_pydata(verts, [], faces)
cutter = bpy.data.objects.new("Collar", tool)
bpy.context.collection.objects.link(cutter)
cutter.select_set(False)
cut = obj.modifiers.new("Pitch seam", "BOOLEAN")
cut.object = cutter
cut.solver = "EXACT"
for name, operation in [("neck_base", "INTERSECT"), ("head", "DIFFERENCE")]:
    cut.operation = operation
    path = Path(__file__).resolve().parents[1] / "meshes" / f"{name}.stl"
    bpy.ops.export_mesh.stl(filepath=str(path), use_selection=True)
