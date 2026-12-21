"""Exact integer profiles survive the actual Python/C extrusion boundary."""
from decimal import Decimal
from fractions import Fraction
from pathlib import Path
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'bindings/python'))
import csgrs


def conversion_failure(operation):
    """Require a typed conversion error before a scalar or geometry handle escapes."""
    try:
        operation()
    except csgrs.CsgrsError as error:
        assert error.status == 3 and str(error)
    else:
        raise AssertionError("lossy integer conversion succeeded")


for value in [1 << 128, (1 << 128) + 7, 1 - (1 << 128), 1 << 127, -(1 << 127) - 1,
              3.5, Decimal("1.0000000000000000001"), Fraction(-1, 3), float("inf"), float("nan")]:
    conversion_failure(lambda: csgrs.TriangleMeshI128.cube(value))
    conversion_failure(lambda: csgrs.CurveRegionI128.rectangle(0, value))
    conversion_failure(lambda: csgrs.I128Family.vec3((1, value, 0)))
    conversion_failure(lambda: csgrs.I128.from_int(value))
    conversion_failure(lambda: csgrs.Real.from_i128(value))

for value in [-(1 << 127), -1, 0, (1 << 64) + 7, (1 << 127) - 1]:
    assert csgrs.I128.from_int(value).to_int() == value
    assert csgrs.Real.from_i128(value).to_i128() == value
for value in [3.0, "3", Decimal("3.00"), Fraction(6, 2)]:
    assert csgrs.I128Family.scalar(value).to_int() == 3

identity = [int(i % 5 == 0) for i in range(16)]
for bad in [(0, (1 << 64) + 1), (0, -1), (1 << 63, 0), (-(1 << 63) - 1, 0),
            (0, 1.5), 1 << 127]:
    conversion_failure(lambda: csgrs.I128Family.matrix4([bad] + identity[1:]))

width = 2**53 + 1
region = csgrs.CurveRegionI128.rectangle(width, 1)
try:
    region.extrude(0)
except csgrs.CsgrsError as error:
    assert error.status == 4 and 'nonzero' in str(error)
else:
    raise AssertionError('zero extrusion published a successful model')
solid = region.extrude(2)
bounds = solid.bounding_box()
assert (bounds.maxs.x.to_int(), bounds.maxs.y.to_int(), bounds.maxs.z.to_int()) == (width, 1, 2)
identity[3] = (-1, (1 << 64) - 1)
identity[7] = csgrs.I128.from_int(width)
moved = solid.transform(csgrs.I128Family.matrix4(identity)).bounding_box()
assert moved.mins.x.to_int() == -1 and moved.maxs.x.to_int() == width - 1
assert moved.mins.y.to_int() == width and moved.maxs.y.to_int() == width + 1
del solid, region
print('Python exact linear extrusion and failure recovery passed')
