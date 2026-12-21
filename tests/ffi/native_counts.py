"""Check size_t admission, including inputs that would wrap to valid small counts."""
import ctypes
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bindings/python"))
import csgrs


def invalid(field, construct):
    """Require the wrapper's validation category and field before native publication."""
    try:
        construct()
    except csgrs.CsgrsError as error:
        assert error.status == 4 and field in str(error), error
    else:
        raise AssertionError(f"invalid {field} became geometry")


mesh = csgrs.TriangleMeshF64
region = csgrs.CurveRegionF64
empty = region.square(0)
points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
modulus = 1 << (8 * ctypes.sizeof(ctypes.c_size_t))
for bad in [modulus + 3, 3 - modulus, -1, 3.5, float("nan"), float("inf")]:
    invalid("segments", lambda: mesh.sphere(0, bad, 2))
    invalid("stacks", lambda: mesh.sphere(1, 3, bad))
    invalid("segments", lambda: mesh.cylinder(1, -1, bad))
    invalid("segments", lambda: region.circle(1, bad))
    invalid("segments", lambda: empty.revolve(90, bad))
    invalid("segments", lambda: empty.revolve_solid(90, bad))
for bad in [modulus, -modulus, -1, 0.5]:
    invalid("face index", lambda: mesh.polyhedron(points, [[bad, 1, 2]]))


class Three:
    """Support Python's exact integer protocol without a floating conversion."""
    def __index__(self):
        """Return the minimum valid circle count."""
        return 3


assert region.circle(0, Three()).bounding_box() is None
assert csgrs.I128Family.scalar(Three()).to_int() == 3
cylinder = mesh.cylinder(1, -1, Three()).vertices_and_indices()
assert cylinder.raw.index_len == 12
assert empty.revolve(90, 2).bounding_box() is None
face = mesh.polyhedron(points, iter([[0, 1, 2]]))
triangles = face.vertices_and_indices()
assert triangles.raw.index_len == 1
print("Python exact count and index transport passed")
