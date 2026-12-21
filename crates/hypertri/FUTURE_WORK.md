# Future work

## Earcut cost for regions with many holes

A planar region with many holes is a natural result of successive 2D
Booleans. The [linear contour adapter](../hypercurve/src/triangulation.rs)
uses `earcut` for planar triangulation and extrusion caps.
For multiple holes, [hole elimination](src/earcut.rs) splices one visible
bridge at a time into a growing boundary walk. A single rectangular annulus
can take a separate path after boundary verification.
Candidate ordering, the number of visibility tests
and the cost of their exact predicates all affect the work. If visibility
is undecided, another candidate can still succeed. If no bridge is proved,
the first undecided visibility error takes precedence over a negative result.

**Evidence.** An earlier release probe triangulated a rectangle minus k exact
squares with `csgrs::curve::try_triangulate`. It took 0.33, 0.82, 3.5 and 18 ms
for k = 4, 8, 16 and 32, giving 26, 50, 98 and 194 triangles. Doubling the
hole count increased time by a factor of 2.5 to 5.1. These four observations
from one run establish no asymptotic bound.

**Options.** Use the constrained Delaunay path for regions with many holes,
or order and index hole bridging spatially. Either must keep the exact
predicate cascade and the certified output contract.
