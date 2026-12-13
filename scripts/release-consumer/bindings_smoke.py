"""Python consumer of the packaged csgrs-ffi library through bindings/python.

Drills a 12-unit cube with a 4 x 4 bar in the f64 family and checks the projected
bounds and the multiplicity of directed edges in the exported index buffer.
"""

from collections import Counter
import sys

import csgrs


def paired_index_edges(triangles, vertex_count):
    """Require a nonempty surface with one traversal in each direction per indexed edge."""
    uses = Counter(
        (face[i], face[(i + 1) % 3]) for face in triangles for i in range(3)
    )
    return bool(uses) and all(
        a != b and 0 <= a < vertex_count and count == 1 and uses[b, a] == 1
        for (a, b), count in uses.items()
    )


csgrs.load(sys.argv[1])
body = csgrs.TriangleMeshF64.cube(12.0)
drill = csgrs.TriangleMeshF64.cuboid(4.0, 4.0, 16.0).translate(4.0, 4.0, -2.0)
part = body.difference(drill)

bounds = part.bounding_box()
if bounds is None:
    raise ValueError("a drilled cube must have bounds")
mins = (bounds.mins.x, bounds.mins.y, bounds.mins.z)
maxs = (bounds.maxs.x, bounds.maxs.y, bounds.maxs.z)
if mins != (0.0, 0.0, 0.0) or maxs != (12.0, 12.0, 12.0):
    raise ValueError(f"unexpected f64 bounds: {mins}, {maxs}")

buffers = part.vertices_and_indices()
raw = buffers.raw
triangles = [(raw.indices[i].a, raw.indices[i].b, raw.indices[i].c) for i in range(raw.index_len)]
if not paired_index_edges(triangles, raw.vertex_len):
    raise ValueError("exported indexed edges must be paired")
for repeated in (triangles[:1], triangles):
    if paired_index_edges(triangles + repeated, raw.vertex_len):
        raise ValueError("repeating faces must fail the indexed edge check")
print(f"python: {len(triangles)} triangles, paired indexed edges, expected f64 bounds")
