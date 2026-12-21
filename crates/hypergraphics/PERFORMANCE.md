# HyperGraphics performance and reference audit

## Current workloads (2026-12-21)

Run `cargo bench -p hypergraphics --bench graphics` for the
[Criterion fixtures](benches/graphics.rs). The driver checks results inside
the measurements. Use `-- --test` for a single pass. Rebaseline both revisions
with the same driver before comparing times.

- Export 600 vertices or 3,600 interleaved scalars, and construct 201 grid
  lines per axis (804 vertices). These are CPU operations. No graphics
  context, upload, draw or frame presentation is timed.
- Query a point above a counterclockwise triangle. Strict queries must
  return a certified negative sign. The immediate loop reuses a mesh, so
  most iterations can hit its cache. Two calls prime the source even when
  only the clone benchmark runs. Criterion clones in batch setup outside
  the timed query. The collision loop visits rows 0, 0, 4, 4 on one mesh.
- Pick the center of a 1920 × 1080 viewport with the default camera.
  Projection construction is outside the loop. Each iteration inverts the
  matrix and checks the approximate ground-plane hit against the origin.
  The `1e-10` X/Y tolerance applies only to this display fixture.

## Historical measurements

The first two rows come from an optimized local build on 2026-07-15.
Percentages below describe elapsed-time reductions from the displayed
estimates. The prepared handle in the first row has since been removed.

| Path | Baseline | Retained | Result |
|---|---:|---:|---:|
| repeated triangle orientation (2026-07-15) | 279 ns direct | 122 ns caller-prepared | about 56% less time |
| exact 201-line-per-axis grid construction | 133 us | 123 us | 7.5% less time |

The 2026-07-27 immediate-API migration used saved Criterion baselines with 100
samples per path:

| Path | Baseline estimate | Retained estimate | Result |
|---|---:|---:|---:|
| repeated triangle orientation | 68.67 ns direct | 40.80 ns immediate | 40.6% less time |
| query on clone after orientation reuse | 169.73 ns | 78.76 ns | 53.6% less time |
| exact 201-line-per-axis grid construction | 53.379 us | 52.055 us | 2.5% less time |

`ExactMesh::triangle_orientation_against` admits repeated triangles to a
small thread-safe cache owned by the mesh. The first query still takes the
ordinary immediate predicate path; reuse promotes the triangle internally.
Clones share the cache while their vertices remain identical, and mutable
vertex access detaches and invalidates it. The public prepared handle and its
manual lifecycle remain removed.

The stack-wide plane-evidence rename retained the same cache and immediate
query path. A second serialized 100-sample gate measured 40.70 to 39.86 ns for
the repeated query and 79.31 to 78.08 ns for the clone fixture. Criterion measured
the first improvement as significant and classified the second within its
noise threshold.

The 2026-08-02 replacement-aware cache was checked with Criterion's quick mode:

| Path | Estimate |
|---|---:|
| repeated triangle orientation | 44.33–45.62 ns |
| query on clone after orientation reuse | 96.12–99.69 ns |
| four-query collision/promotion sequence | 2.187–2.267 us |

The cache remains a fixed four-slot structure, but a repeatedly used triangle
may now replace a colliding entry. This avoids permanently pinning the first
triangle mapped to a slot. The small synchronization cost on a cache hit is the
tradeoff for safe replacement shared across clones; rebuilding exact plane
evidence dominates the deliberately adversarial collision sequence.

Grid construction computes each exact coordinate once and reuses it for the
vertical and horizontal line with the same coordinate while preserving vertex
order. `GridSizeOverflow` covers count conversion and initial reservations
for coordinate and vertex vectors. It does not bound subsequent scalar work
or allocations.

An optional `dispatch-trace` test uses a rational point only `1/10^12` away from a
plane whose coordinates are of order `10^6`. Classification remains decided with
predicate activity and no approximation or unknown-fact events.

## OpenGL 3.3 Core Specification

The backend retains the specified interleaved `xyz rgb` layout, 24-byte stride,
attribute offsets, column-major matrix upload, signed draw count, and shader version
directives. The audit added checked conversion to OpenGL's signed vertex-count field,
explicit buffer/VAO/program destruction, and cleanup on every partially constructed
shader or object failure path that returns an error. Viewport validation
checks finite bounds, positive extents and a finite positive aspect ratio.

## WebGL specifications

Desktop GLSL 330, GLSL ES 300, and GLSL ES 100 remain separate sources selected from
the context's shading-language string. On ES 100, mesh creation requires
a recognized vertex array extension. The program binds both vertex
attributes to the layout used by the mesh uploader before linking. WebGL resource handles continue to be used only through the owning
`glow::Context`; consuming destruction makes that ownership boundary explicit. No
sampled render value is promoted to geometric evidence.

## `glow`

The local `glow` 0.16 source confirms that native objects are integer names while the
web backend uses context-managed keys/DOM handles. The wrappers therefore keep their
existing unsafe current-context contract rather than inventing a second context owner.
The manual `Send`/`Sync` implementations do not make a graphics context current.
Callers of unsafe GPU operations must make the owning context current and
serialize access. Explicit `destroy` methods release objects through the
supplied context.

## nalgebra documentation

`Projection64::to_f32_array` narrows the column-major matrix and rejects
overflow. The backend passes that array to `uniform_matrix_4_f32_slice`
with transpose disabled. The camera uses
`Perspective3`, quaternion rotation, and homogeneous translation in their documented
roles. The camera checks domain inequalities before lowering and validates
the rounded parameters again. A finite matrix can still be singular or
ill-conditioned. [Camera tests](src/camera.rs) cover finite edge and
off-screen coordinates, genuine overflow, and unstable or backward rays.
Viewport scaling cannot recover information lost during lowering or matrix
arithmetic. A successful pick carries only an `ApproxPoint3`.

An earlier `Matrix4::try_inverse` cache experiment increased repeated
unprojection from 2.64 to 2.95 us (about 11.7% using the displayed values).
The cache was removed.

## Shewchuk, adaptive robust predicates

The first orientation delegates to HyperLimit's exact/adaptive `orient3`
ladder. Repeated fixed-triangle queries use an internal oriented plane retaining
the certified determinant filter and exact fallback representation. The one
public immediate method maps both routes into the same `TriangleOrientation`;
tests compare automatic reuse with direct answers on both sides and on the
plane, and verify invalidation after vertex mutation.

## Considered but not retained

- Caching the general 4x4 inverse regressed the measured end-to-end unprojection path
  and was fully reverted.
- Exact-to-`f64` exports measured about 50 us for 600 vertices, but the cost is the
  required HyperReal lowering. Bypassing it with primitive-float geometry would break
  the crate's evidence boundary and was not attempted.
- Interleaving vertical and horizontal grid output could avoid the coordinate vector,
  but would change observable vertex order. The retained coordinate cache preserves
  order and still improves construction.
