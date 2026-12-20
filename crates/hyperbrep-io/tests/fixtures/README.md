# STEP geometry fixtures

## Faceted inputs

These four files were originally authored for HyperBRep from the elementary
recipes below. They are distributed under the repository's Apache-2.0 license.
They contain no third-party CAD model or copied EXPRESS schema. Entity IDs and
polygon order are deliberate test data, independent of the production mapper.
Each file declares millimetres and a source uncertainty of 1e-7 mm; the latter is
metadata, never a test tolerance for native geometry.

| File | Authored solid | Exact volume, mm³ | Unique V / E / F / bodies |
| --- | --- | ---: | --- |
| [faceted-box.step](faceted-box.step) | `[0,2] × [0,3] × [0,4]` | 24 | 8 / 12 / 6 / 1 |
| [faceted-two-boxes.step](faceted-two-boxes.step) | The box and its translation by `(10,0,0)` | 48 | 16 / 24 / 12 / 2 |
| [faceted-through-hole.step](faceted-through-hole.step) | Box minus the through-hole `(0.5,1.5) × (1,2) × [0,4]`; two cap inner bounds plus four hole walls | 20 | 16 / 24 / 10 / 1 |
| [faceted-tetrahedron.step](faceted-tetrahedron.step) | Vertices `(0,0,0)`, `(4,0,0)`, `(0,3,0)`, `(0,0,6)` | 12 | 4 / 6 / 4 / 1 |

The tetrahedron's oblique plane uses axis `(3,4,2)` and reference `(-4,3,0)`,
requiring exact radical normalization. All other face axes are Cartesian.
Representation #502 owns the body items, #9003 owns the unit context, and
#9500–#9508 provide basic product/root metadata for an independent reader.
Native tests deliberately select #502 and report the untraversed product records.

[Independent OCCT reader results and file hashes](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-faceted/occt-read.json)
check each file's solid validity, unique entity counts and floating-point volume.
Exact volume assertions use the recipes above in Rust, not OCCT values.
This is four elementary original fixtures read by an independent tool; it is
not a corpus of files supplied by independent CAD exporters. The external
[writer probe](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-faceted/occt-writer-experiment.json)
records why the attempted OCCT faceted export was not used as an input oracle.

## Independently exported advanced inputs

OCP 7.9.3.1 generated three additional original fixtures using OCCT's general
STEP writer (`STEPControl_AsIs`). They contain no copied third-party CAD model.
Units are millimetres and representation #10 is explicitly selected.

| File | Construction | Volume, mm³ | V / E / F |
| --- | --- | ---: | --- |
| [occt-advanced-box.step](occt-advanced-box.step) | `BRepPrimAPI_MakeBox(2,3,4)`, surface-curve mode 1 | 24 | 8 / 12 / 6 |
| [occt-advanced-box-3d.step](occt-advanced-box-3d.step) | Same box, surface-curve mode 0 | 24 | 8 / 12 / 6 |
| [occt-advanced-hole.step](occt-advanced-hole.step) | `BRepAlgoAPI_Cut(MakeBox(4,3,2), MakeBox((1,1,0),(3,2,2)))`, mode 1 | 20 | 16 / 24 / 10 |

Mode 1 retains the writer's paired planar pcurves. The files retain original
timestamps, entity order and whitespace. Exact native tests derive expected
geometry from these dimensional recipes. Mutations operate on copies and test
master/alternate parameterizations, topology identity, orientation, units and
strict incidence. Native healing is never inferred from OCCT's tolerance policy.

## Exact analytic cylinders

These original fixtures are distributed under HyperBRep IO's Apache-2.0 license.
They declare metres and radians, with representation #10 selected by native tests.
Every cylinder has two vertices, three edges (two full circles and one seam used
twice), three faces and one solid. Expected geometry comes from these recipes:

| File | Construction | Exact volume, m³ | Exact area, m² |
| --- | --- | --- | --- |
| [exact-cylinder.step](exact-cylinder.step) | Radius 5, height 7, seam at `(3,4)` | `175*pi` | `120*pi` |
| [supplied-cylinder.step](supplied-cylinder.step) | Same solid with supplied planar circles and cylindrical lines, distinct source parameterizations and cylinder X direction `(3,4,0)` | `175*pi` | `120*pi` |
| [negative-circle-axes.step](negative-circle-axes.step) | Reverse both circle axes and edge senses | `175*pi` | `120*pi` |
| [negative-cylinder-axis.step](negative-cylinder-axis.step) | Reverse the cylindrical surface axis | `175*pi` | `120*pi` |
| [negative-cap-axes.step](negative-cap-axes.step) | Reverse cap axes and face senses | `175*pi` | `120*pi` |
| [oblique-cylinder.step](oblique-cylinder.step) | Rotate by `(x,y,z) -> (x,(3*y-4*z)/5,(4*y+3*z)/5)` | `175*pi` | `120*pi` |
| [radical-frame-cylinder.step](radical-frame-cylinder.step) | Radius 5, axis `(0,1,1)`, reference `(1,1,0)`, height `7*sqrt(2)`; rational source coordinates require irrational normalized frames | `175*sqrt(2)*pi` | `(50+70*sqrt(2))*pi` |

The [variant generator and independent OCCT reader](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-step-circles/axis_variants.py)
retain the complete source recipes and floating-point interoperability checks.
Their outputs are byte-identical to the corresponding native fixtures. The
[shared acceptance tests](../support/analytic_cylinder.rs) also construct partial
circular edges, independent frame/sense changes, unit conversions and invalid
near-incidence variants. None modifies the original files.

[occt-cylinder-off-carrier.step](occt-cylinder-off-carrier.step) is a byte-identical
copy of the original OCP 7.9.3.1 `BRepPrimAPI_MakeCylinder(2,4)` export retained in
the [periodic-cylinder research](https://github.com/timschmidt/csgrs-evidence/blob/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-15-periodic-cylinder/research/occt-cylinder.step).
It declares millimetres. Its tiny nonzero decimal seam coordinate is not exactly
on the declared circle, so native import must reject it. It remains an independent
exporter input and exact-fidelity rejection, never a healed success fixture.

## Preserved planar prism exchanges

[prism-box-cover.step](prism-box-cover.step), [prism-box-tiny-upper-gap.step](prism-box-tiny-upper-gap.step), [prism-strip-cover.step](prism-strip-cover.step)
and [prism-ring-cover.step](prism-ring-cover.step) are byte-identical copies of the four STEP outputs
captured at BREP revision `5495a63e07abee7c769969330975a4332d7c1cf4` before
native circular-prism preservation. They are original Apache-2.0 test geometry,
not external CAD models. Source recipes and hashes are retained in
[prism continuation evidence](https://github.com/timschmidt/csgrs-evidence/tree/b20000e377626a41b6ff8e6f87aee2b20ebd7865/crates/hyperbrep/docs/evidence/2026-10-16-prism-continuation).

The box occupies `[-5,5]^2 x [0,6]`. The covering cutter occupies
`[0,20] x [-20,20] x [-20,20]`; the tiny-gap variant ends at `6-10^-12`.
The strip cutter has x interval `[-1,1]`, producing two components. The ring
starts with the same box and a square through-hole `[-2,2]^2`.
Exact volumes are respectively `300`, `300+50*10^-12`, two times `240`, and
`252`; areas are `280`, `380+10*10^-12`, `496`, and `288`, in metre units.
Tests separately validate these preserved files and new exports, including
point classification, archive replay, self subtraction, and empty union.

## Revolved frusta

Select representation #60 in millimetres and radians. The two circular
caps have radii 5 and 2. The lower cap lies at z = 0 and the seam runs
from (3,4,0) to (1.2,1.6,h). At height h/2 the radius is 7/2.
For a line generator the enclosed volume is `13*h*pi` mm³ and the total
area including the caps is `(29 + 7*sqrt(h² + 9))*pi` mm².

| Input | Generator of surface #12 | Expected import |
| --- | --- | --- |
| [cone-unit-line.step](cone-unit-line.step) | Line through the apex (0,0,10), direction (1,0,−2) | h = 6, volume `78*pi` mm³ |
| [cone-shifted-unit-line.step](cone-shifted-unit-line.step) | Line through (5,0,0), direction (3,0,−7) | h = 7, volume `91*pi` mm³ |
| [cone-finite-bspline.step](cone-finite-bspline.step) | Degree-one B-spline from (5,0,0) to (2,0,6) | `Unsupported("advanced spatial curve")` |

The [line cases](../support/cone_exchange.rs) check placement, measures
and topology across re-export and native replay. The [finite spline
control](../support/cone_inputs.rs) spans the same radial interval as
the first line case. The importer declines that generator representation.

## Spline extrusions

Select representation #96 in metres and radians. Both profiles close
with a straight edge at y = 4, use source knots 2 and 4, and extrude
from z = 0 to z = 3.

- [spline-extrusion.step](spline-extrusion.step) uses the quadratic
  controls (−2,4), (0,−4), (2,4). Integrating `4 − x²` on [−2,2]
  gives a section of 32/3 m² and [volume of 32 m³](../support/spline_exchange.rs).
- [quintic-extrusion.step](quintic-extrusion.step) uses six controls
  spaced by 4/5 along x from −2 to 2. The four interior ordinates
  are −4 and the weights in order are 1, 2, 3, 4, 5, 1. The
  [measurement checks](../support/measurement_exchange.rs) use the
  exact profile midpoint (22/107,−412/107) and its adjacent sides.
  The body supports slicing and reunion. Volume returns
  `UnsupportedMeasurement`.
