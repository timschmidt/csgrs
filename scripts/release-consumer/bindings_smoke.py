"""Python consumer of the packaged csgrs-ffi library through bindings/python.

Drills a 12-unit cube with a 4 x 4 bar in the f64 family and checks the projected
bounds, directed edge multiplicities and oriented areas on all ten boundary patches.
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


def projected_mesh(mesh):
    """Copy position and triangle rows while the binding owns both native arrays."""
    buffers = mesh.vertices_and_indices()
    raw = buffers.raw
    vertices = [(p.x, p.y, p.z) for p in raw.vertices[:raw.vertex_len]]
    triangles = [(f.a, f.b, f.c) for f in raw.indices[:raw.index_len]]
    return vertices, triangles


def drilled_cube_surface(vertices, triangles):
    """Check the outward area on each face plane of the cube and its square bore."""
    if not paired_index_edges(triangles, len(vertices)):
        return False
    areas = Counter()
    for triangle in triangles:
        points = [vertices[i] for i in triangle]
        if any(not 0 <= value <= 12 for point in points for value in point):
            return False
        a, b, c = points
        axis = next((i for i in range(3) if a[i] == b[i] == c[i]), None)
        if axis is None:
            return False
        plane = a[axis]
        if plane in (4, 8):
            if axis == 2 or any(not 4 <= p[1 - axis] <= 8 for p in points):
                return False
        elif plane not in (0, 12):
            return False
        u, v = (axis + 1) % 3, (axis + 2) % 3
        twice_area = (b[u] - a[u]) * (c[v] - a[v]) - (b[v] - a[v]) * (c[u] - a[u])
        if plane in (0, 8):
            twice_area = -twice_area
        if not twice_area > 0:
            return False
        areas[axis, plane] += twice_area
    expected = {(axis, plane): 2 * 12 * 12 for axis in (0, 1) for plane in (0, 12)}
    expected.update({(axis, plane): 2 * 4 * 12 for axis in (0, 1) for plane in (4, 8)})
    expected.update({(2, plane): 2 * (12 * 12 - 4 * 4) for plane in (0, 12)})
    return areas == expected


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

vertices, triangles = projected_mesh(part)
if not drilled_cube_surface(vertices, triangles):
    raise ValueError("unexpected oriented surface for the centered through-bore")
if drilled_cube_surface(vertices, [(a, c, b) for a, b, c in triangles]):
    raise ValueError("reversed winding passed the outward surface check")
if drilled_cube_surface(*projected_mesh(body)):
    raise ValueError("uncut cube passed the through-bore check")
shifted = body.difference(csgrs.TriangleMeshF64.cuboid(4.0, 4.0, 16.0).translate(3.0, 4.0, -2.0))
if drilled_cube_surface(*projected_mesh(shifted)):
    raise ValueError("off-center bore passed the centered through-bore check")
for repeated in (triangles[:1], triangles):
    if paired_index_edges(triangles + repeated, len(vertices)):
        raise ValueError("repeating faces must fail the indexed edge check")
print(f"python: {len(triangles)} triangles, paired edges and oriented bore walls")
