//! Performance atlas for HyperBRep: exact B-rep construction, regularized
//! Booleans, local topology edits, solid queries, archive replay, exact
//! intersection predicates and derived tessellation.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperbrep --all-features --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
//! The tessellation group needs the `tessellation` feature (as
//! `--all-features` enables).
//!
//! Axes:
//! - profile vertices `n` of an extruded, revolved, swept or planar polygon
//!   (a convex `n`-gon prism has `n + 2` faces);
//! - operand sides `n` for Booleans of two crossing prisms, with `n` × `m`
//!   heatmaps, and the operand count of chained Booleans;
//! - coordinate bits of exact rational inputs;
//! - distance to degeneracy `2^-k` (near-coincident faces, near-tangent
//!   sections, near-parallel lines, points near a boundary);
//! - hole, void and loft-section counts; tessellation segments and levels.
//!
//! Input kinds: convex polygons with rational vertices on a common circle,
//! concave star polygons (alternating radii), axis-aligned boxes, the
//! analytic primitives (cylinder, sphere, cone frustum, torus), and left-fold
//! versus balanced Boolean trees.
//!
//! Timed queries on prebuilt solids receive a fresh copy (`transformed` by
//! the identity, which publishes a new revision with empty caches), so bounds
//! or face contours populated by an earlier query on that revision are not reused.
//! Construction and validation may populate their own caches. Kinds
//! labelled "warm" deliberately reuse one revision.
//!
//! With `--resources`, results report their structure:
//! - solids and sheets: `nodes` = faces, `depth` = deepest exact
//!   vertex-coordinate expression graph, `bits` = maximum counted scalar payload width.
//!   A selected vertex without explicit coordinates or a truncated scalar walk
//!   leaves the shape unavailable. Face counts describe the backing revision;
//! - chained Booleans: as solids, but `depth` = CSG nesting depth of the
//!   Boolean tree (the number of operations for a left fold, about `log2` of it for
//!   a balanced tree);
//! - measures (volume, area): the exact scalar's expression nodes, depth and
//!   bits;
//! - tessellations: `nodes` = triangles; `depth` and `bits` as for vertices;
//! - intersection graphs count nonempty supporting-carrier relations. Trimmed-face
//!   overlap and final Boolean topology require further evidence.
//!
//! Predicate rows retain native intersection evidence and check the expected
//! contact type and count. Bounds retain both corners, and encode retains the
//! returned JSON. Timing ceilings apply between completed calls. These sweeps
//! establish fixture outcomes only.
//!
//! Not covered: fillets, chamfers, offsets, shelling and thickening have no
//! public operation yet (they are targets in `AGENTS.md`).
use hyperbrep::{
    Aabb, ArchiveLimits, BodySet, BooleanOperation, Curve3, Curve3Kind, CurveCurveIntersection,
    CurveSurfaceContactKind, CurveSurfaceIntersection, Direction, FaceRef, LoftSection, Matrix4,
    Model, Parameter, Point2, Point3, RawModel, Real, SheetSet, SolidIntersectionGraph,
    SolidPointLocation, Surface, SurfaceSurfaceIntersection, Vector3, boolean, builder,
};
use perf_atlas::{Atlas, Rng, Shape, Shaped, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

// ---------------------------------------------------------------------------
// Exact scalars and points.

/// Embed a signed fixture integer in the exact scalar domain.
fn int(v: i64) -> Real {
    Real::from(v)
}

/// Construct a signed rational. All fixture denominators must be nonzero.
fn q(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).expect("nonzero denominator")
}

/// `2^-k`, exactly.
fn gap(k: u32) -> Real {
    let mut e = Real::one();
    let mut left = k;
    while left > 0 {
        let step = left.min(62);
        e *= q(1, 1 << step);
        left -= step;
    }
    e
}

/// Build a positive exact integer from little-endian 32-bit limbs. The RNG
/// clamps a requested width of zero to one.
fn big(rng: &mut Rng, bits: u32) -> Real {
    let mut value = Real::zero();
    for limb in rng.limbs(bits).iter().rev() {
        value = value * int(1 << 32) + int(i64::from(*limb));
    }
    value
}

/// A random exact fraction in `(0, 1/2)` whose parts have about `bits` bits.
fn fraction(rng: &mut Rng, bits: u32) -> Real {
    let numerator = big(rng, bits);
    let denominator = big(rng, bits + 1) * int(2) + int(1);
    (numerator / denominator).expect("odd denominator")
}

/// Place three already exact coordinates in world x, y, z order.
fn point(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Construct a world point from three signed integer coordinates.
fn ipoint(x: i64, y: i64, z: i64) -> Point3 {
    point(int(x), int(y), int(z))
}

/// Construct an integer direction or displacement without normalizing its length.
fn vector(x: i64, y: i64, z: i64) -> Vector3 {
    Vector3::new([int(x), int(y), int(z)])
}

/// Row-major affine map with linear part `linear` and translation `offset`.
fn affine(linear: [[Real; 3]; 3], offset: [Real; 3]) -> Matrix4 {
    let [r0, r1, r2] = linear;
    let [x, y, z] = offset;
    let [a, b, c] = r0;
    let [d, e, f] = r1;
    let [g, h, i] = r2;
    Matrix4::from_row_major([
        a,
        b,
        c,
        x,
        d,
        e,
        f,
        y,
        g,
        h,
        i,
        z,
        int(0),
        int(0),
        int(0),
        int(1),
    ])
}

/// Translate world points by the supplied exact offsets, leaving directions fixed.
fn translation(x: Real, y: Real, z: Real) -> Matrix4 {
    affine(
        [
            [int(1), int(0), int(0)],
            [int(0), int(1), int(0)],
            [int(0), int(0), int(1)],
        ],
        [x, y, z],
    )
}

/// Rigid rotation about z by the 3-4-5 angle, then a translation.
fn rotation() -> Matrix4 {
    affine(
        [
            [q(3, 5), q(-4, 5), int(0)],
            [q(4, 5), q(3, 5), int(0)],
            [int(0), int(0), int(1)],
        ],
        [int(1), int(2), int(3)],
    )
}

/// Exact rational point on the circle of radius `r` about `(cx, cy)` near
/// angle `theta`, from the rational parametrisation with `tan(theta / 2)`
/// rounded to a multiple of `2^-12`.
fn circle_point(theta: f64, r: &Real, cx: &Real, cy: &Real) -> Point2 {
    /// Fixed denominator of the quantized half-angle parameter.
    const S: i64 = 1 << 12;
    let t = ((theta / 2.0).tan() * S as f64).round() as i64;
    let d = S * S + t * t;
    let x = q(S * S - t * t, d);
    let y = q(2 * S * t, d);
    Point2::new(cx.clone() + r.clone() * x, cy.clone() + r.clone() * y)
}

/// An `n`-gon: convex with cocircular vertices, or a concave star with alternating
/// full and half radii for n >= 8. The four-vertex case inserts a reflex vertex
/// between two corners of a triangle. Fixture phases lie in [0,1) and angles
/// stay within [-2.9, 2.9) so
/// `tan(theta / 2)` stays bounded.
fn polygon(n: usize, star: bool, r: &Real, (cx, cy): (&Real, &Real), phase: f64) -> Vec<Point2> {
    if star && n == 4 {
        return [
            (0.0, r.clone()),
            (0.5, r.clone() * q(1, 4)),
            (1.0, r.clone()),
            (2.0, r.clone()),
        ]
        .into_iter()
        .map(|(i, radius)| circle_point(-2.9 + 5.8 * (i + phase) / 3.0, &radius, cx, cy))
        .collect();
    }
    (0..n)
        .map(|i| {
            let theta = -2.9 + 5.8 * (i as f64 + phase) / n as f64;
            let radius = if star && i % 2 == 1 {
                r.clone() * q(1, 2)
            } else {
                r.clone()
            };
            circle_point(theta, &radius, cx, cy)
        })
        .collect()
}

/// Counterclockwise corners of an axis-aligned rectangle for x0 < x1 and y0 < y1.
/// The closing edge runs from the last corner to the first.
fn rectangle(x0: i64, y0: i64, x1: i64, y1: i64) -> Vec<Point2> {
    vec![
        Point2::new(int(x0), int(y0)),
        Point2::new(int(x1), int(y0)),
        Point2::new(int(x1), int(y1)),
        Point2::new(int(x0), int(y1)),
    ]
}

/// Select the indented radial profile for a series labelled with the star prefix.
fn is_star(kind: &str) -> bool {
    kind.starts_with("star")
}

/// First Boolean operand: an `n`-gon prism of radius 4 about the origin, z in [0, 2].
fn left_prism(n: usize, star: bool) -> BodySet {
    let profile = polygon(n, star, &int(4), (&int(0), &int(0)), 0.0);
    builder::extrude(&profile, int(0), int(2)).expect("left prism")
}

/// Second operand: an `m`-gon prism about `offset`, z in [1, 3], so the cap
/// heights interleave with those of the first prism. Wall contacts depend on placement.
fn right_prism(m: usize, star: bool, offset: (Real, Real), phase: f64) -> BodySet {
    let profile = polygon(m, star, &int(4), (&offset.0, &offset.1), phase);
    builder::extrude(&profile, int(1), int(3)).expect("right prism")
}

/// Horizontal displacement (1/3, 1/7) used by deterministic prism pairs.
fn default_offset() -> (Real, Real) {
    (q(1, 3), q(1, 7))
}

/// Build overlapping-height prisms with separately chosen side counts and
/// a phase shift of 0.37 vertex steps in the second profile.
fn crossing_prisms(n: usize, m: usize, star: bool) -> (BodySet, BodySet) {
    (
        left_prism(n, star),
        right_prism(m, star, default_offset(), 0.37),
    )
}

/// A fresh revision of `master` (new caches), built outside the timer.
fn fresh(master: &BodySet) -> BodySet {
    master
        .transformed(&Matrix4::identity())
        .expect("identity copy")
}

/// The master for magnitude `m`, rebuilt only when the magnitude changes.
fn memo<T>(slot: &mut Option<(f64, T)>, m: f64, build: impl FnOnce() -> T) -> &T {
    if slot.as_ref().is_none_or(|(key, _)| *key != m) {
        *slot = Some((m, build()));
    }
    &slot.as_ref().expect("memoised master").1
}

/// Borrow the first selected solid. The fixtures passed to this helper contain
/// one solid. An empty selection is a fixture-construction error.
fn solid_of(bodies: &BodySet) -> hyperbrep::SolidRef<'_> {
    bodies.bodies().next().expect("one body")
}

/// Select a horizontal plane on an authored z-prism. Four-sided walls and
/// caps can have identical edge counts. Either horizontal cap admits a diagonal.
fn cap(model: &Model) -> FaceRef<'_> {
    model
        .faces()
        .find(|face| {
            face.surface()
                .plane_directions()
                .is_some_and(|(u, v)| u.0[2].definitely_zero() && v.0[2].definitely_zero())
        })
        .expect("horizontal prism cap")
}

// ---------------------------------------------------------------------------
// Shape readers (resource atlases only; public API only).

/// Measure every vertex of the backing revision. A selected point without
/// stored Cartesian coordinates leaves the shape unavailable. Empty models
/// have zero depth and width. The per-scalar traversal limit is 2^20 nodes.
fn model_shape(model: &Model) -> Option<Shape> {
    model.vertices().try_fold(
        Shape {
            nodes: model.counts().faces as u64,
            ..Shape::default()
        },
        |mut shape, vertex| {
            let p = vertex.point().try_coordinates()?;
            let size = Shape::from_scalars(
                [&p.x, &p.y, &p.z],
                1 << 20,
                perf_atlas::ScalarNodes::Maximum,
            )?;
            shape.depth = shape.depth.max(size.depth);
            shape.bits = shape.bits.max(size.bits);
            Some(shape)
        },
    )
}

/// Measure the retained body set's model on successful construction.
fn bodies_shape<E>(result: &Result<BodySet, E>) -> Option<Shape> {
    model_shape(result.as_ref().ok()?.model())
}

/// Measure the backing model of a successfully constructed sheet set.
fn sheet_shape<E>(result: &Result<SheetSet, E>) -> Option<Shape> {
    model_shape(result.as_ref().ok()?.model())
}

/// Describe a successful model revision using its faces and explicit coordinates.
fn revision_shape<E>(result: &Result<Model, E>) -> Option<Shape> {
    model_shape(result.as_ref().ok()?)
}

/// Count faces and retain the Boolean tree depth supplied by the workload.
fn chain_shape<E>(result: &Result<(BodySet, u64), E>) -> Option<Shape> {
    let (bodies, depth) = result.as_ref().ok()?;
    Some(Shape {
        depth: *depth,
        ..model_shape(bodies.model())?
    })
}

/// Report all three graph measures for a successfully constructed scalar.
fn real_shape<E>(result: &Result<Real, E>) -> Option<Shape> {
    Shape::from_scalars(
        [result.as_ref().ok()?],
        1 << 20,
        perf_atlas::ScalarNodes::Maximum,
    )
}

/// Count face pairs with a nonempty supporting-carrier intersection. Partial
/// graphs can also retain unsupported pairs or unresolved trims.
fn graph_shape<E>(result: &Result<SolidIntersectionGraph, E>) -> Option<Shape> {
    result.as_ref().ok().map(|graph| Shape {
        nodes: graph.exact_intersection_pairs() as u64,
        depth: 0,
        bits: 0,
    })
}

/// Keep the native Boolean or construction error and inspect only a returned model.
fn shaped_bodies<E>(result: Result<BodySet, E>) -> Shaped<Result<BodySet, E>> {
    Shaped::new(result, bodies_shape::<E>)
}

// ---------------------------------------------------------------------------
// Boolean trees.

/// Fold `operands` into `base` left to right (CSG depth `k`), or combine base
/// and operands pairwise as a balanced tree (depth `ceil(log2(k + 1))`).
/// Only union uses balanced evaluation. Sequential difference requires its
/// original operand order and grouping.
fn tree(
    base: &BodySet,
    operands: &[BodySet],
    operation: BooleanOperation,
    balanced: bool,
) -> Result<(BodySet, u64), hyperbrep::BooleanError> {
    if !balanced {
        let mut acc = base.clone();
        for operand in operands {
            acc = boolean::boolean(&acc, operand, operation)?;
        }
        return Ok((acc, operands.len() as u64));
    }
    let mut level: Vec<BodySet> = std::iter::once(base.clone())
        .chain(operands.iter().cloned())
        .collect();
    let mut depth = 0;
    while level.len() > 1 {
        let mut next = Vec::with_capacity(level.len().div_ceil(2));
        for pair in level.chunks(2) {
            next.push(match pair {
                [a, b] => boolean::boolean(a, b, operation)?,
                [a] => a.clone(),
                _ => unreachable!("chunks of two"),
            });
        }
        level = next;
        depth += 1;
    }
    Ok((level.pop().expect("one result"), depth))
}

/// A staircase of `k + 1` overlapping boxes, each shifted by (1/2, 1/3) and
/// one third taller than the last.
fn staircase(k: usize) -> (BodySet, Vec<BodySet>) {
    let step = |i: i64| {
        builder::cuboid(
            point(q(i, 2), q(i, 3), int(0)),
            point(q(i, 2) + int(1), q(i, 3) + int(1), q(i + 3, 3)),
        )
        .expect("staircase box")
    };
    (step(0), (1..=k as i64).map(step).collect())
}

/// A plate with `k` cutters in a row: square pockets or through drills.
fn plate_with_cutters(k: usize, drills: bool) -> (BodySet, Vec<BodySet>) {
    let plate = builder::cuboid(Point3::origin(), ipoint(3 * k as i64 + 1, 3, 1)).expect("plate");
    let cutters = (0..k as i64)
        .map(|i| {
            if drills {
                builder::cylinder(q(1, 3), int(2))
                    .expect("drill")
                    .transformed(&translation(q(6 * i + 3, 2), q(3, 2), q(-1, 2)))
                    .expect("placed drill")
            } else {
                builder::cuboid(
                    point(int(3 * i + 1), int(1), q(1, 2)),
                    ipoint(3 * i + 2, 2, 2),
                )
                .expect("pocket")
            }
        })
        .collect();
    (plate, cutters)
}

// ---------------------------------------------------------------------------
// Analytic primitives.

/// Positive-scale analytic bodies used for construction, sectioning and meshing.
const PRIMITIVES: [&str; 4] = ["cylinder", "sphere", "cone frustum", "torus"];

/// Use scale as the sphere or cylinder radius, the frustum top radius, or
/// the torus minor radius. Each builder validates its own geometry.
fn primitive(kind: &str, scale: &Real) -> Result<BodySet, hyperbrep::ConstructionError> {
    let s = || scale.clone();
    match kind {
        "cylinder" => builder::cylinder(s(), int(2) * s()),
        "sphere" => builder::sphere(s()),
        "cone frustum" => builder::cone_frustum(int(2) * s(), s(), int(2) * s()),
        "torus" => builder::torus(int(3) * s(), s()),
        _ => unreachable!("unknown primitive {kind}"),
    }
}

/// Build the named analytic fixture at scale one. Its dimensions are fixed
/// so a construction failure is a fixture error.
fn unit_primitive(kind: &str) -> BodySet {
    primitive(kind, &int(1)).expect("unit primitive")
}

/// Starting z before adding a positive fraction below one half. The entire
/// resulting interval slices the chosen unit-scale body.
fn cut_base(kind: &str) -> Real {
    match kind {
        "sphere" | "torus" => q(1, 4),
        _ => q(3, 4),
    }
}

/// A solid and a point at distance `e` inside its boundary.
fn near_boundary(kind: &str, e: Real) -> (BodySet, Point3) {
    match kind {
        "planar face" => (
            builder::cuboid(Point3::origin(), ipoint(2, 2, 2)).expect("box"),
            point(int(2) - e, int(1), int(1)),
        ),
        "cylinder" => (
            unit_primitive("cylinder"),
            point(int(1) - e, int(0), int(1)),
        ),
        "sphere" => (unit_primitive("sphere"), point(int(1) - e, int(0), int(0))),
        "torus" => (unit_primitive("torus"), point(int(4) - e, int(0), int(0))),
        _ => unreachable!("unknown boundary kind {kind}"),
    }
}

// ---------------------------------------------------------------------------
// Carrier predicates.

/// Unbounded horizontal plane at z with positive world x and y chart axes.
fn plane_z(z: Real) -> Surface {
    Surface::plane(point(int(0), int(0), z), vector(1, 0, 0), vector(0, 1, 0)).expect("plane")
}

/// Build a positively oriented axial sphere or cylinder of radius one, or a
/// ring torus with major radius three and minor radius one.
fn unit_surface(kind: &str) -> Surface {
    let (x, y, z) = (vector(1, 0, 0), vector(0, 1, 0), vector(0, 0, 1));
    match kind {
        "sphere" => Surface::sphere(Point3::origin(), x, y, z, int(1)),
        "cylinder" => Surface::cylinder(Point3::origin(), x, y, z, int(1)),
        "torus" => Surface::torus(Point3::origin(), x, y, z, int(3), int(1)),
        _ => unreachable!("unknown surface {kind}"),
    }
    .expect("surface")
}

/// Two carriers whose section degenerates to tangency (or, for two planes,
/// to parallelism) as `k` grows.
fn near_tangent_surfaces(kind: &str, k: u32) -> (Surface, Surface) {
    let e = gap(k);
    match kind {
        "plane–sphere" => (plane_z(int(1) - e), unit_surface("sphere")),
        "plane–torus" => (plane_z(int(1) - e), unit_surface("torus")),
        "plane–cylinder" => (
            Surface::plane(
                point(int(1) - e, int(0), int(0)),
                vector(0, 1, 0),
                vector(0, 0, 1),
            )
            .expect("plane"),
            unit_surface("cylinder"),
        ),
        "plane–plane" => (
            plane_z(int(0)),
            Surface::plane(
                Point3::origin(),
                Vector3::new([int(1), int(0), e]),
                vector(0, 1, 0),
            )
            .expect("tilted plane"),
        ),
        _ => unreachable!("unknown section {kind}"),
    }
}

/// Build the finite segment from a to b. The fixtures require distinct endpoints.
fn line(a: Point3, b: Point3) -> Curve3 {
    Curve3::line(a, b).expect("line")
}

/// Move the secant inward from the tangent level by 2^-k. The torus has
/// two tube cross-sections along this diameter.
fn near_tangent_line(kind: &str, k: u32) -> (Curve3, Surface) {
    let h = int(1) - gap(k);
    match kind {
        "line–sphere" => (
            line(point(int(-3), int(0), h.clone()), point(int(3), int(0), h)),
            unit_surface("sphere"),
        ),
        "line–torus" => (
            line(point(int(-5), int(0), h.clone()), point(int(5), int(0), h)),
            unit_surface("torus"),
        ),
        "line–cylinder" => (
            line(point(h.clone(), int(-3), int(1)), point(h, int(3), int(1))),
            unit_surface("cylinder"),
        ),
        _ => unreachable!("unknown contact {kind}"),
    }
}

/// The skew and crossing segments have relative slope 2^(-k-1). The
/// parallel pair shares its direction and differs by 2^-k along y.
fn near_parallel_lines(kind: &str, k: u32) -> (Curve3, Curve3) {
    let e = gap(k);
    let first = line(Point3::origin(), ipoint(4, 0, 0));
    let second = match kind {
        "crossing" => line(point(int(0), -e.clone(), int(0)), point(int(4), e, int(0))),
        "skew" => line(point(int(0), -e.clone(), int(1)), point(int(4), e, int(1))),
        "parallel offset" => line(point(int(0), e.clone(), int(0)), point(int(4), e, int(0))),
        _ => unreachable!("unknown line pair {kind}"),
    };
    (first, second)
}

// ---------------------------------------------------------------------------
// Planar sketches.

/// Join successive profile vertices and close the last edge onto the first.
/// Generated profiles must supply a valid nonempty chain of nonzero segments.
fn curve_path(profile: &[Point2]) -> hypercurve::CurvePath2 {
    let points: Vec<_> = profile
        .iter()
        .map(|p| hypercurve::Point2::new(p.x.clone(), p.y.clone()))
        .collect();
    let segments = (0..points.len())
        .map(|i| {
            hypercurve::Curve2::try_from(
                hypercurve::LineSeg2::try_new(
                    points[i].clone(),
                    points[(i + 1) % points.len()].clone(),
                )
                .expect("segment"),
            )
            .unwrap()
        })
        .collect();
    hypercurve::CurvePath2::try_new(segments).expect("closed path")
}

/// Construct a bounded planar sheet at z=0 from the radial polygon and its
/// exact line path. No interior wires are supplied.
fn sketch(n: usize, star: bool) -> Result<SheetSet, hyperbrep::ConstructionError> {
    let profile = polygon(n, star, &int(4), (&int(0), &int(0)), 0.0);
    builder::planar_face(
        &curve_path(&profile),
        &[],
        Point3::origin(),
        vector(1, 0, 0),
        vector(0, 1, 0),
    )
}

/// Register construction and Boolean cases up to 1,024 profile vertices and
/// gap exponents up to 128, plus the feature-gated tessellation group. Individual
/// rows use their own smaller axes. The shared harness writes the report.
fn main() {
    let mut atlas = Atlas::from_args("hyperbrep");
    let vertices = powers_of_two(2, 10);
    let query_vertices = powers_of_two(2, 8);
    let bits = powers_of_two(0, 10);
    let gaps: Vec<f64> = (0..=8).map(|i| f64::from(i * 16)).collect();

    construction(&mut atlas, &vertices, &bits);
    booleans(&mut atlas, &bits, &gaps);
    edits(&mut atlas, &query_vertices);
    queries(&mut atlas, &query_vertices, &gaps);
    predicates(&mut atlas, &gaps);
    #[cfg(feature = "tessellation")]
    tessellate::run(&mut atlas, &vertices);
    atlas.finish();
}

/// Register ten construction rows. The planar sheet callback includes
/// profile generation. Other factories prepare their profiles or dimensions
/// before measuring construction and validation of the returned body.
fn construction(atlas: &mut Atlas, vertices: &[f64], bits: &[f64]) {
    atlas.operation(
        "construction",
        "cuboid",
        "coordinate bits",
        "Axis-aligned box with exact corners of the given size: integers, dyadics (b-bit numerator over 2^b) or general rationals.",
    );
    for kind in ["integer", "dyadic", "rational"] {
        atlas.sweep(
            kind,
            bits,
            |b, rng| {
                let b = b as u32;
                let coordinate = |rng: &mut Rng| match kind {
                    "integer" => big(rng, b),
                    "dyadic" => big(rng, b) * gap(b),
                    _ => fraction(rng, b),
                };
                let min = point(coordinate(rng), coordinate(rng), coordinate(rng));
                let max = point(
                    min.x.clone() + int(1) + coordinate(rng),
                    min.y.clone() + int(1) + coordinate(rng),
                    min.z.clone() + int(1) + coordinate(rng),
                );
                (min, max)
            },
            |(min, max)| shaped_bodies(builder::cuboid(min.clone(), max.clone())),
        );
    }

    atlas.operation(
        "construction",
        "extrude polygon",
        "profile vertices",
        "Prism from an exact simple polygon; certifies simplicity and publishes a validated solid.",
    );
    for kind in ["convex", "star (concave)"] {
        atlas.sweep(
            kind,
            vertices,
            |n, _| polygon(n as usize, is_star(kind), &int(4), (&int(0), &int(0)), 0.0),
            |profile| shaped_bodies(builder::extrude(profile, int(0), int(2))),
        );
    }

    atlas.operation(
        "construction",
        "extrude region with holes",
        "hole count",
        "A 3 × (3k + 1) plate with k unit-square through-holes in a row (one genus-k shell).",
    );
    atlas.sweep(
        "square holes",
        &powers_of_two(0, 7),
        |k, _| {
            let k = k as i64;
            let holes: Vec<_> = (0..k)
                .map(|i| rectangle(3 * i + 1, 1, 3 * i + 2, 2))
                .collect();
            (rectangle(0, 0, 3 * k + 1, 3), holes)
        },
        |(outer, holes)| shaped_bodies(builder::extrude_region(outer, holes, int(0), int(1))),
    );

    atlas.operation(
        "construction",
        "extrude with voids",
        "void count",
        "A plate with k strictly interior prismatic cavities; certifies pairwise non-contact of the void shells.",
    );
    atlas.sweep(
        "square voids",
        &powers_of_two(0, 6),
        |k, _| {
            let k = k as i64;
            let voids: Vec<_> = (0..k)
                .map(|i| builder::ExtrusionVoid {
                    profile: rectangle(3 * i + 1, 1, 3 * i + 2, 2),
                    z_min: q(1, 4),
                    z_max: q(3, 4),
                })
                .collect();
            (rectangle(0, 0, 3 * k + 1, 3), voids)
        },
        |(outer, voids)| shaped_bodies(builder::extrude_with_voids(outer, int(0), int(1), voids)),
    );

    atlas.operation(
        "construction",
        "revolve polygon",
        "profile vertices",
        "Full-turn revolution of an exact radial/axial polygon (radius in [2, 4]) about z; each segment yields four angular faces.",
    );
    for kind in ["convex", "star (concave)"] {
        atlas.sweep(
            kind,
            vertices,
            |n, _| polygon(n as usize, is_star(kind), &int(1), (&int(3), &int(0)), 0.0),
            |profile| shaped_bodies(builder::revolve(profile)),
        );
    }

    atlas.operation(
        "construction",
        "linear sweep",
        "profile vertices",
        "Oblique linear sweep of a polygon along (1, 1, 3) in an exact affine frame (a sheared prism).",
    );
    for kind in ["convex", "star (concave)"] {
        atlas.sweep(
            kind,
            vertices,
            |n, _| polygon(n as usize, is_star(kind), &int(1), (&int(0), &int(0)), 0.0),
            |profile| {
                shaped_bodies(builder::sweep(
                    profile,
                    Point3::origin(),
                    vector(1, 0, 0),
                    vector(0, 1, 0),
                    vector(1, 1, 3),
                ))
            },
        );
    }

    atlas.operation(
        "construction",
        "loft",
        "section count",
        "Loft through k + 1 corresponding octagons: homothetic (planar ruled sides) or twisted (bilinear rational Bézier sides with an exact convexity certificate).",
    );
    for kind in ["homothetic", "twisted"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 6),
            |k, _| {
                (0..=k as i64)
                    .map(|i| LoftSection {
                        profile: polygon(
                            8,
                            false,
                            &q(8 + (i % 3), 8),
                            (&int(0), &int(0)),
                            if kind == "twisted" {
                                0.1 * (i % 2) as f64
                            } else {
                                0.0
                            },
                        ),
                        z: int(i),
                    })
                    .collect::<Vec<_>>()
            },
            |sections| shaped_bodies(builder::loft(sections)),
        );
    }

    atlas.operation(
        "construction",
        "planar face",
        "profile vertices",
        "Trimmed planar sheet face from an exact closed line path (sketch to face); Hypercurve certifies path simplicity.",
    );
    for kind in ["convex", "star (concave)"] {
        atlas.sweep(
            kind,
            vertices,
            |n, _| n as usize,
            |&n| Shaped::new(sketch(n, is_star(kind)), sheet_shape),
        );
    }

    atlas.operation(
        "construction",
        "analytic primitive",
        "scale bits",
        "Exact cylinder, sphere, cone frustum and torus whose scale is 1 + f, with f a random rational of the given size.",
    );
    for kind in PRIMITIVES {
        atlas.sweep(
            kind,
            bits,
            |b, rng| int(1) + fraction(rng, b as u32),
            |scale| shaped_bodies(primitive(kind, scale)),
        );
    }

    atlas.operation(
        "construction",
        "sphere with voids",
        "void count",
        "A sphere of radius 4k with k disjoint unit spherical cavities on a diameter; certifies non-contact and containment.",
    );
    atlas.sweep(
        "spherical voids",
        &powers_of_two(0, 6),
        |k, _| {
            let k = k as i64;
            (0..k)
                .map(|i| builder::SphereVoid {
                    center: ipoint(4 * i - 2 * (k - 1), 0, 0),
                    radius: int(1),
                })
                .collect::<Vec<_>>()
        },
        |voids| {
            shaped_bodies(builder::sphere_with_voids(
                int(4 * voids.len() as i64),
                voids,
            ))
        },
    );
}

/// Binary selectors applied to the same two input families. XOR has a separate row.
const BOOLEAN_OPS: [(&str, BooleanOperation); 3] = [
    ("union", BooleanOperation::Union),
    ("intersection", BooleanOperation::Intersection),
    ("difference", BooleanOperation::Difference),
];

/// Measure pairwise regularized operations, a balanced or sequential union,
/// sequential cuts, and the pre-selection intersection graph. Each row
/// retains the native outcome of its particular construction.
fn booleans(atlas: &mut Atlas, bits: &[f64], gaps: &[f64]) {
    let sides = powers_of_two(2, 7);
    let grid_sides = powers_of_two(2, 6);
    let operands = powers_of_two(0, 6);
    for (name, operation) in BOOLEAN_OPS {
        atlas.operation(
            "boolean",
            &format!("prism {name}"),
            "operand sides (n for both)",
            &format!(
                "Regularized {name} of an n-gon prism and an n-gon prism offset by (1/3, 1/7) and by 1 in z: their horizontal cap heights interleave. The grid varies the two side counts independently."
            ),
        );
        for kind in ["convex", "star (concave)"] {
            atlas.sweep(
                kind,
                &sides,
                |n, _| crossing_prisms(n as usize, n as usize, is_star(kind)),
                |(a, b)| shaped_bodies(boolean::boolean(a, b, operation)),
            );
        }
        if operation == BooleanOperation::Intersection {
            atlas.fuzz(
                "convex, random placement",
                &grid_sides[..4],
                |n, rng| {
                    let n = n as usize;
                    let offset = (
                        fraction(rng, 10) * int(4) - int(1),
                        fraction(rng, 10) * int(4) - int(1),
                    );
                    (
                        left_prism(n, false),
                        right_prism(n, false, offset, rng.unit()),
                    )
                },
                |(a, b)| shaped_bodies(boolean::boolean(a, b, operation)),
            );
        }
        atlas.grid(
            "convex",
            ("first operand sides", &grid_sides),
            ("second operand sides", &grid_sides),
            |n, m, _| crossing_prisms(n as usize, m as usize, false),
            |(a, b)| shaped_bodies(boolean::boolean(a, b, operation)),
        );
    }

    atlas.operation(
        "boolean",
        "prism symmetric difference",
        "operand sides (n for both)",
        "Regularized XOR of two crossing convex n-gon prisms: two directed differences and their union.",
    );
    atlas.sweep(
        "convex",
        &sides[..4],
        |n, _| crossing_prisms(n as usize, n as usize, false),
        |(a, b)| shaped_bodies(boolean::symmetric_difference(a, b)),
    );

    atlas.operation(
        "boolean",
        "box boolean by coordinate bits",
        "coordinate bits",
        "Boxes [0,2]^3 and [1+f, 3]^3 with random rational offsets f of the given size; coplanar kinds share the z = 0 and z = 2 planes.",
    );
    for kind in [
        "generic union",
        "generic intersection",
        "coplanar union",
        "coplanar intersection",
    ] {
        let operation = if kind.ends_with("union") {
            BooleanOperation::Union
        } else {
            BooleanOperation::Intersection
        };
        let coplanar = kind.starts_with("coplanar");
        atlas.sweep(
            kind,
            bits,
            |b, rng| {
                let b = b as u32;
                let first = builder::cuboid(Point3::origin(), ipoint(2, 2, 2)).expect("box");
                let (z_min, z_max) = if coplanar {
                    (int(0), int(2))
                } else {
                    (int(1) + fraction(rng, b), int(3))
                };
                let min = point(int(1) + fraction(rng, b), int(1) + fraction(rng, b), z_min);
                let second = builder::cuboid(min, point(int(3), int(3), z_max)).expect("box");
                (first, second)
            },
            |(a, b)| shaped_bodies(boolean::boolean(a, b, operation)),
        );
    }

    atlas.operation(
        "boolean",
        "near-coincident faces",
        "gap exponent k (faces 2^-k apart)",
        "Boxes [0,2]^3 and [1,3]^2 × [2^-k, 2 + 2^-k]: the horizontal faces approach coincidence as k grows.",
    );
    for (name, operation) in BOOLEAN_OPS {
        atlas.sweep(
            name,
            gaps,
            |k, _| {
                let e = gap(k as u32);
                let first = builder::cuboid(Point3::origin(), ipoint(2, 2, 2)).expect("box");
                let second = builder::cuboid(
                    point(int(1), int(1), e.clone()),
                    point(int(3), int(3), int(2) + e),
                )
                .expect("box");
                (first, second)
            },
            |(a, b)| shaped_bodies(boolean::boolean(a, b, operation)),
        );
    }

    atlas.operation(
        "boolean",
        "planar cut of curved solid",
        "cut-plane bits",
        "Difference of a unit analytic solid and a box above z = h, with h a random rational of the given size crossing the solid (a facing cut).",
    );
    for kind in PRIMITIVES {
        atlas.sweep(
            kind,
            bits,
            |b, rng| {
                let h = cut_base(kind) + fraction(rng, b as u32);
                let cutter =
                    builder::cuboid(point(int(-5), int(-5), h), ipoint(5, 5, 5)).expect("cutter");
                (unit_primitive(kind), cutter)
            },
            |(solid, cutter)| shaped_bodies(boolean::difference(solid, cutter)),
        );
    }

    atlas.operation(
        "boolean",
        "chained union",
        "operand count",
        "Union of a staircase of k + 1 overlapping boxes, as a left fold (CSG depth k) or a balanced tree (depth ceil(log2(k + 1))); the depth atlas reports the tree depth.",
    );
    for kind in ["left fold", "balanced tree"] {
        atlas.sweep(
            kind,
            &operands,
            |k, _| staircase(k as usize),
            |(base, rest)| {
                Shaped::new(
                    tree(base, rest, BooleanOperation::Union, kind == "balanced tree"),
                    chain_shape,
                )
            },
        );
    }

    atlas.operation(
        "boolean",
        "chained difference",
        "operand count",
        "A plate minus k cutters in turn (left fold, CSG depth k): rectangular pockets (planar, concave results) or through-drilled cylinders.",
    );
    for kind in ["rectangular pockets", "cylindrical drills"] {
        atlas.sweep(
            kind,
            &operands,
            |k, _| plate_with_cutters(k as usize, kind == "cylindrical drills"),
            |(plate, cutters)| {
                Shaped::new(
                    tree(plate, cutters, BooleanOperation::Difference, false),
                    chain_shape,
                )
            },
        );
    }

    atlas.operation(
        "boolean",
        "intersection graph",
        "operand sides (n for both)",
        "Exact broad phase, carrier and trim evidence for two crossing n-gon prisms, without face selection or stitching; nodes count nonempty supporting-carrier relations before trim selection.",
    );
    for kind in ["convex", "star (concave)"] {
        atlas.sweep(
            kind,
            &sides,
            |n, _| crossing_prisms(n as usize, n as usize, is_star(kind)),
            |(a, b)| {
                Shaped::new(
                    boolean::intersection_graph(solid_of(a), solid_of(b)),
                    graph_shape,
                )
            },
        );
    }
}

/// Insert the diagonal from the first directed start to the opposite start
/// of a convex prism cap. The even-sided fixtures have at least four
/// vertices. Only these two arena references are needed to publish the split.
fn split_cap(model: &Model) -> Result<Model, hyperbrep::TopologyEditError> {
    let face = cap(model);
    let wire = face.outer().expect("prism cap has an outer wire");
    let [first, opposite] = [0, wire.edge_uses().len() / 2].map(|index| {
        let edge_use = wire.edge_uses().nth(index).expect("cap vertex");
        match edge_use.direction() {
            Direction::Forward => edge_use.edge().start(),
            Direction::Reversed => edge_use.edge().end(),
        }
    });
    face.split(first, opposite).map(|split| split.into_model())
}

/// Measure an edge split at the middle of its real trim interval or a diagonal
/// across a horizontal convex prism cap. Inspect the published revision.
fn edits(atlas: &mut Atlas, vertices: &[f64]) {
    atlas.operation(
        "edit",
        "edge split",
        "profile vertices",
        "Split one edge of an n-gon prism at its parameter midpoint, publishing a new validated revision.",
    );
    for kind in ["convex", "star (concave)"] {
        let mut master = None;
        atlas.sweep(
            kind,
            vertices,
            |n, _| {
                fresh(memo(&mut master, n, || {
                    left_prism(n as usize, is_star(kind))
                }))
            },
            |bodies| {
                let edge = bodies.model().edges().next().expect("an edge");
                let (a, b) = edge.domain().try_real_endpoints().expect("real domain");
                let middle = ((a.clone() + b.clone()) / int(2)).expect("midpoint");
                Shaped::new(
                    edge.split(Parameter::from(middle))
                        .map(|split| split.into_model()),
                    revision_shape,
                )
            },
        );
    }

    atlas.operation(
        "edit",
        "face split",
        "profile vertices",
        "Split the cap of a convex n-gon prism along the diagonal between its first and middle vertices.",
    );
    let mut master = None;
    atlas.sweep(
        "convex cap",
        vertices,
        |n, _| fresh(memo(&mut master, n, || left_prism(n as usize, false))),
        |bodies| Shaped::new(split_cap(bodies.model()), revision_shape),
    );
}

/// Factory for a validated, single-body query fixture with a given profile size.
type Build = fn(usize) -> BodySet;

/// Cross-section and full-turn solids used by the measure, bounds and archive rows.
const QUERY_SOLIDS: [(&str, Build); 3] = [
    ("convex prism", |n| left_prism(n, false)),
    ("star prism", |n| left_prism(n, true)),
    ("revolved polygon", |n| {
        builder::revolve(&polygon(n, false, &int(1), (&int(3), &int(0)), 0.0)).expect("revolved")
    }),
];

/// Retain the expected fixture location, reporting a native failure or the
/// observed location when classification disagrees.
fn classified(
    bodies: &BodySet,
    target: &Point3,
    expected: SolidPointLocation,
) -> perf_atlas::Checked<SolidPointLocation> {
    let actual = solid_of(bodies)
        .classify_point(target)
        .map_err(|e| format!("{e:?}"))?;
    if actual == expected {
        Ok(actual)
    } else {
        Err(format!("expected {expected:?}, classified {actual:?}"))
    }
}

/// The three query models contain material. Missing bounds cannot complete
/// their workload. Retain both exact corners until resource observation.
fn nonempty_bounds(model: &Model) -> perf_atlas::Checked<Aabb> {
    model
        .bounds()
        .map_err(|e| format!("{e:?}"))?
        .ok_or_else(|| "nonempty fixture has no bounds".into())
}

/// Measure strict solid queries, an affine revision, archive encoding and
/// validated replay. Fixed point queries check the expected location. The
/// random series retains any classified location.
fn queries(atlas: &mut Atlas, vertices: &[f64], gaps: &[f64]) {
    atlas.operation(
        "query",
        "volume",
        "profile vertices",
        "Exact solid volume (a rational for prisms, a multiple of π for revolutions) of a fresh revision.",
    );
    for (kind, build) in QUERY_SOLIDS {
        let mut master = None;
        atlas.sweep(
            kind,
            vertices,
            |n, _| fresh(memo(&mut master, n, || build(n as usize))),
            |bodies| Shaped::new(solid_of(bodies).volume(), real_shape),
        );
    }

    atlas.operation(
        "query",
        "face area",
        "profile vertices",
        "Exact area of a horizontal prism cap or the first band of a revolved profile.",
    );
    for (kind, build) in QUERY_SOLIDS {
        let mut master = None;
        atlas.sweep(
            kind,
            vertices,
            |n, _| fresh(memo(&mut master, n, || build(n as usize))),
            |bodies| {
                let face = if kind == "revolved polygon" {
                    bodies.model().faces().next().expect("revolved band")
                } else {
                    cap(bodies.model())
                };
                Shaped::new(face.area(), real_shape)
            },
        );
    }

    atlas.operation(
        "query",
        "classify point",
        "profile vertices",
        "Exact inside/outside location of a point against a concave n-gon prism on a fresh revision. The warm series shares one revision across calls.",
    );
    let inside = || point(q(1, 3), q(1, 7), int(1));
    for (kind, target, expected) in [
        ("inside", inside(), SolidPointLocation::Inside),
        (
            "outside",
            point(q(1, 3), q(1, 7), int(3)),
            SolidPointLocation::Outside,
        ),
    ] {
        let mut master = None;
        atlas.sweep(
            kind,
            vertices,
            |n, _| fresh(memo(&mut master, n, || left_prism(n as usize, true))),
            |bodies| classified(bodies, &target, expected),
        );
    }
    let warm_target = inside();
    atlas.reuse_inputs(true);
    let mut master = None;
    atlas.sweep(
        "inside, warm",
        vertices,
        |n, _| memo(&mut master, n, || left_prism(n as usize, true)).clone(),
        |bodies| classified(bodies, &warm_target, SolidPointLocation::Inside),
    );
    atlas.reuse_inputs(false);
    let mut master = None;
    atlas.fuzz(
        "random point",
        &vertices[..5],
        |n, rng| {
            let mut coordinate = |lo: i64, hi: i64| q(rng.range(lo * 1024, hi * 1024), 1024);
            let target = point(coordinate(-5, 5), coordinate(-5, 5), coordinate(-1, 3));
            (
                fresh(memo(&mut master, n, || left_prism(n as usize, true))),
                target,
            )
        },
        |(bodies, target)| solid_of(bodies).classify_point(target),
    );

    atlas.operation(
        "query",
        "classify point near boundary",
        "gap exponent k (point 2^-k inside)",
        "Exact classification of a point 2^-k inside a planar face, a cylinder side, a sphere or a torus.",
    );
    for kind in ["planar face", "cylinder", "sphere", "torus"] {
        atlas.sweep(
            kind,
            gaps,
            |k, _| near_boundary(kind, gap(k as u32)),
            |(bodies, target)| classified(bodies, target, SolidPointLocation::Inside),
        );
    }

    atlas.operation(
        "query",
        "bounds",
        "profile vertices",
        "Exact axis-aligned bounds of a fresh revision.",
    );
    for (kind, build) in QUERY_SOLIDS {
        let mut master = None;
        atlas.sweep(
            kind,
            vertices,
            |n, _| fresh(memo(&mut master, n, || build(n as usize))),
            |bodies| nonempty_bounds(bodies.model()),
        );
    }

    atlas.operation(
        "query",
        "rigid transform",
        "profile vertices",
        "Transform a convex n-gon prism into an independent validated revision: integer translation or exact 3-4-5 rotation.",
    );
    for kind in ["translation", "3-4-5 rotation"] {
        let mut master = None;
        let map = if kind == "translation" {
            translation(int(1), int(2), int(3))
        } else {
            rotation()
        };
        atlas.sweep(
            kind,
            vertices,
            |n, _| fresh(memo(&mut master, n, || left_prism(n as usize, false))),
            |bodies| shaped_bodies(bodies.transformed(&map)),
        );
    }

    atlas.operation(
        "archive",
        "encode",
        "profile vertices",
        "Deterministic exact JSON encoding of a model.",
    );
    for (kind, build) in QUERY_SOLIDS {
        let mut master = None;
        atlas.sweep(
            kind,
            vertices,
            |n, _| fresh(memo(&mut master, n, || build(n as usize))),
            |bodies| bodies.model().to_json(),
        );
    }

    atlas.operation(
        "archive",
        "decode and validate",
        "profile vertices",
        "Parse an exact JSON archive under default limits, then replay complete validation into a new model (untrusted-input admission).",
    );
    for (kind, build) in QUERY_SOLIDS {
        let mut master = None;
        atlas.sweep(
            kind,
            vertices,
            |n, _| {
                memo(&mut master, n, || {
                    build(n as usize).model().to_json().expect("archive")
                })
                .clone()
            },
            |json| {
                Shaped::new(
                    RawModel::from_json(json, &ArchiveLimits::default())
                        .and_then(RawModel::validate),
                    revision_shape,
                )
            },
        );
    }
}

/// These finite secants have two simple contacts on a sphere or cylinder
/// and four on a ring torus. Keep the native selected points and parameters.
fn line_surface(
    curve: &Curve3,
    surface: &Surface,
    expected: usize,
) -> perf_atlas::Checked<CurveSurfaceIntersection> {
    let contacts = surface
        .intersect_curve(curve)
        .map_err(|e| format!("{e:?}"))?;
    if let CurveSurfaceIntersection::Points(points) = &contacts
        && points.len() == expected
        && points
            .iter()
            .all(|p| p.kind == CurveSurfaceContactKind::Simple)
    {
        Ok(contacts)
    } else {
        Err(format!("expected {expected} simple line/surface contacts"))
    }
}

/// A crossing occurs at the midpoint of both segments. Skew and separated
/// parallel segments have no contact. Preserve the complete parameter pair.
fn line_pair(
    a: &Curve3,
    b: &Curve3,
    crossing: bool,
) -> perf_atlas::Checked<CurveCurveIntersection> {
    let contacts = a.intersect_curve(b).map_err(|e| format!("{e:?}"))?;
    let matches = match &contacts {
        CurveCurveIntersection::Points(p) if crossing && p.len() == 1 => {
            let half = Parameter::from(q(1, 2));
            let fault = |err| format!("midpoint incidence: {err:?}");
            p[0].first.compare(&half).map_err(fault)?.is_eq()
                && p[0].second.compare(&half).map_err(fault)?.is_eq()
                && p[0]
                    .point
                    .coincides_with(&ipoint(2, 0, 0).into())
                    .map_err(fault)?
        }
        CurveCurveIntersection::None => !crossing,
        _ => false,
    };
    if matches {
        Ok(contacts)
    } else {
        Err("unexpected line/line incidence".into())
    }
}

/// Check the section of the untrimmed carriers, retaining the returned
/// operand charts for the sphere and torus latitude circles.
fn section(
    a: &Surface,
    b: &Surface,
    kind: &str,
) -> perf_atlas::Checked<SurfaceSurfaceIntersection> {
    let result = a.intersect_surface(b).map_err(|e| format!("{e:?}"))?;
    let matches = match (kind, &result) {
        ("plane–sphere", SurfaceSurfaceIntersection::Curve(c)) => {
            c.curve().kind() == Curve3Kind::CircleArc
        }
        ("plane–torus", SurfaceSurfaceIntersection::Curves(cs)) => {
            cs.len() == 2 && cs.iter().all(|c| c.curve().kind() == Curve3Kind::CircleArc)
        }
        ("plane–cylinder", SurfaceSurfaceIntersection::Lines(lines)) => lines.len() == 2,
        ("plane–plane", SurfaceSurfaceIntersection::Line(_)) => true,
        _ => false,
    };
    if matches {
        Ok(result)
    } else {
        Err(format!("unexpected section for {kind}"))
    }
}

/// Sweep gaps from one to 2^-128. The untrimmed support sections and finite
/// curve contacts have different component counts and incidence contracts.
fn predicates(atlas: &mut Atlas, gaps: &[f64]) {
    atlas.operation(
        "predicate",
        "surface section near tangency",
        "gap exponent k (2^-k from tangency)",
        "Exact surface/surface intersection whose section degenerates as k grows: a plane 2^-k from tangency with a sphere, cylinder or torus, or two planes 2^-k from parallel.",
    );
    for kind in [
        "plane–sphere",
        "plane–cylinder",
        "plane–torus",
        "plane–plane",
    ] {
        atlas.sweep(
            kind,
            gaps,
            |k, _| near_tangent_surfaces(kind, k as u32),
            |(a, b)| section(a, b, kind),
        );
    }

    atlas.operation(
        "predicate",
        "line–surface near tangency",
        "gap exponent k (2^-k from tangency)",
        "Exact line/surface contacts for a line 2^-k inside tangency with a unit sphere, cylinder or torus: two simple roots on the sphere or cylinder and four on the ring torus.",
    );
    for (kind, expected) in [("line–sphere", 2), ("line–cylinder", 2), ("line–torus", 4)] {
        atlas.sweep(
            kind,
            gaps,
            |k, _| near_tangent_line(kind, k as u32),
            |(curve, surface)| line_surface(curve, surface, expected),
        );
    }

    atlas.operation(
        "predicate",
        "line–line near parallel",
        "exponent k (slope 2^(-k-1) or parallel offset 2^-k)",
        "Exact segment/segment intersection with nearly parallel directions: crossing, skew (offset in z), or parallel and offset by 2^-k.",
    );
    for kind in ["crossing", "skew", "parallel offset"] {
        atlas.sweep(
            kind,
            gaps,
            |k, _| near_parallel_lines(kind, k as u32),
            |(a, b)| line_pair(a, b, kind == "crossing"),
        );
    }
}

#[cfg(feature = "tessellation")]
/// Derived exact triangulations of planar polygons and chordal meshes of
/// curved faces. Only the sampled vertices of a chordal mesh lie on the
/// authoritative surface by construction.
mod tessellate {
    use std::num::NonZeroUsize;

    use hyperbrep::SurfaceKind;
    use hyperbrep::tessellation::{
        self, ChordalApproximationPolicy, ChordalFaceApproximation, ExactPlanarFaceTriangulation,
    };

    use super::*;

    /// Count triangles and measure the largest depth and width of the output coordinates.
    fn mesh_shape(triangles: usize, points: &[Point3]) -> Option<Shape> {
        Some(Shape {
            nodes: triangles as u64,
            ..Shape::from_scalars(
                points.iter().flat_map(|p| [&p.x, &p.y, &p.z]),
                1 << 20,
                perf_atlas::ScalarNodes::Maximum,
            )?
        })
    }

    /// Count planar triangles and inspect their exact model-space vertices.
    fn exact_mesh_shape<E>(result: &Result<ExactPlanarFaceTriangulation, E>) -> Option<Shape> {
        result
            .as_ref()
            .ok()
            .and_then(|mesh| mesh_shape(mesh.triangles().len(), mesh.points()))
    }

    /// Count chordal triangles and inspect their source-evaluated vertices.
    /// These resource fields give no surface deviation bound.
    fn chordal_shape<E>(result: &Result<ChordalFaceApproximation, E>) -> Option<Shape> {
        result
            .as_ref()
            .ok()
            .and_then(|mesh| mesh_shape(mesh.triangles().len(), mesh.points()))
    }

    /// Borrow the first nonplanar face in arena order. Each analytic fixture
    /// supplies one or more eligible faces.
    fn first_curved(model: &Model) -> FaceRef<'_> {
        model
            .faces()
            .find(|face| face.surface().geometry().kind() != SurfaceKind::Plane)
            .expect("a curved face")
    }

    /// Set the sampling density and the number of triangle subdivisions or sphere grid doublings.
    fn policy(segments: usize, levels: u8) -> ChordalApproximationPolicy {
        ChordalApproximationPolicy::uniform(
            NonZeroUsize::new(segments).expect("positive segment count"),
            levels,
        )
    }

    /// The sphere gains latitude rings between two single pole vertices.
    /// The trimmed cylinder refines the triangles of its sampled polygon.
    #[test]
    fn refinement_rows_count_the_sphere_grid_and_trimmed_triangles() {
        for (kind, expected) in [("sphere", [224, 960]), ("cylinder", [14, 56])] {
            let body = unit_primitive(kind);
            let face = first_curved(body.model());
            for (level, triangles) in expected.into_iter().enumerate() {
                let result = tessellation::approximate_face_chordally(face, policy(4, level as u8));
                assert_eq!(chordal_shape(&result).unwrap().nodes, triangles);
            }
        }
    }

    /// Register planar triangulation and two independent chordal sweeps. One
    /// varies boundary segments at level zero, the other fixes four segments.
    pub(super) fn run(atlas: &mut Atlas, vertices: &[f64]) {
        atlas.operation(
            "tessellation",
            "triangulate planar face",
            "profile vertices",
            "Exact triangulation of an n-gon planar sheet face (exact vertices, earcut in the face chart) on a fresh revision.",
        );
        for kind in ["convex", "star (concave)"] {
            let mut master = None;
            atlas.sweep(
                kind,
                vertices,
                |n, _| {
                    memo(&mut master, n, || {
                        sketch(n as usize, is_star(kind)).expect("sketch")
                    })
                    .transformed(&Matrix4::identity())
                    .expect("copy")
                },
                |sheet| {
                    Shaped::new(
                        tessellation::triangulate_planar_face(
                            sheet.faces().next().expect("one face"),
                        ),
                        exact_mesh_shape,
                    )
                },
            );
        }

        atlas.operation(
            "tessellation",
            "chordal approximation by segments",
            "boundary segments per edge use",
            "Chordal mesh of the first curved face (whole sphere, cylinder side, cone side, torus patch) with exact surface-image vertices and no interior refinement.",
        );
        for kind in PRIMITIVES {
            atlas.sweep(
                kind,
                &powers_of_two(0, 7),
                |s, _| (unit_primitive(kind), policy(s as usize, 0)),
                |(bodies, policy)| {
                    Shaped::new(
                        tessellation::approximate_face_chordally(
                            first_curved(bodies.model()),
                            *policy,
                        ),
                        chordal_shape,
                    )
                },
            );
        }

        atlas.operation(
            "tessellation",
            "chordal refinement levels",
            "interior refinement levels",
            "Trimmed faces start with 4 segments per edge use and split each triangle into four per level. The whole sphere starts with 4 intervals per longitude quadrant and latitude hemisphere and doubles both grid dimensions per level.",
        );
        for kind in PRIMITIVES {
            atlas.sweep(
                kind,
                &(0..=7).map(f64::from).collect::<Vec<_>>(),
                |k, _| (unit_primitive(kind), policy(4, k as u8)),
                |(bodies, policy)| {
                    Shaped::new(
                        tessellation::approximate_face_chordally(
                            first_curved(bodies.model()),
                            *policy,
                        ),
                        chordal_shape,
                    )
                },
            );
        }
    }
}

/// Exact witnesses for the geometry and retained results advertised by this atlas.
#[cfg(test)]
mod tests {
    use super::*;

    /// A counterclockwise simple concave polygon must have a negative turn.
    /// The smallest advertised star has four vertices, as does its convex control.
    #[test]
    fn star_profiles_have_a_reflex_vertex_at_every_sweep_size() {
        for n in [4, 8, 16, 32, 64, 128, 256, 512, 1024] {
            for star in [false, true] {
                let profile = polygon(n, star, &int(4), (&q(1, 3), &q(1, 7)), 0.37);
                assert_eq!(profile.len(), n);
                let reflex = (0..n).any(|i| {
                    let a = &profile[i];
                    let b = &profile[(i + 1) % n];
                    let c = &profile[(i + 2) % n];
                    let cross = (&b.x - &a.x) * (&c.y - &b.y) - (&b.y - &a.y) * (&c.x - &b.x);
                    cross
                        .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                        .ordering()
                        .unwrap()
                        .is_lt()
                });
                assert_eq!(reflex, star, "n={n}");
            }
        }
    }

    /// At z=0 the unit-tube torus meets the x-axis at -4, -2, 2 and 4.
    /// At the smallest positive sweep gap it still has four simple contacts.
    #[test]
    fn secants_keep_the_fixture_contact_count_and_kind() {
        for k in [0, 128] {
            for (kind, count) in [("line–torus", 4), ("line–sphere", 2), ("line–cylinder", 2)]
            {
                let (c, s) = near_tangent_line(kind, k);
                let CurveSurfaceIntersection::Points(points) = line_surface(&c, &s, count).unwrap()
                else {
                    panic!("isolated contacts")
                };
                if kind == "line–torus" && k == 0 {
                    for x in [-4, -2, 2, 4] {
                        assert!(
                            points
                                .iter()
                                .any(|p| p.point.coincides_with(&ipoint(x, 0, 0).into()).unwrap())
                        );
                    }
                }
                assert!(line_surface(&c, &s, count - 1).is_err());
            }
        }
    }

    /// Distinguish unbounded carrier lines, two torus latitudes, one sphere
    /// latitude, a midpoint crossing and disjoint finite segments at a tiny gap.
    #[test]
    fn support_sections_and_segment_incidence_check_the_fixture() {
        for kind in [
            "plane–plane",
            "plane–cylinder",
            "plane–sphere",
            "plane–torus",
        ] {
            let (a, b) = near_tangent_surfaces(kind, 128);
            section(&a, &b, kind).unwrap();
            let wrong = if kind == "plane–plane" {
                "plane–torus"
            } else {
                "plane–plane"
            };
            assert!(section(&a, &b, wrong).is_err());
        }
        for kind in ["crossing", "skew", "parallel offset"] {
            let (a, b) = near_parallel_lines(kind, 128);
            let crosses = kind == "crossing";
            line_pair(&a, &b, crosses).unwrap();
            assert!(line_pair(&a, &b, !crosses).is_err());
        }
    }

    /// The resource reader must decline a partial shape when a later vertex
    /// retains a selected curve parameter without explicit Cartesian coordinates.
    #[test]
    fn model_shape_requires_every_coordinate() {
        // This Bernstein polynomial has x(t) = 2t^5 - 1 on [0, 1].
        let source = Curve3::rational_bezier(
            [-1, -1, -1, -1, -1, 1].map(|x| ipoint(x, 0, 0)).to_vec(),
            vec![int(1); 6],
        )
        .unwrap();
        let hyperbrep::CurveParameterLocation::Parameters(roots) =
            source.parameters_of(Point3::origin()).unwrap()
        else {
            panic!("unique real fifth root")
        };
        assert_eq!(roots.len(), 1);
        let image = line(ipoint(0, 0, 0), ipoint(1, 1, 1))
            .point_at(&roots[0])
            .unwrap();
        assert!(image.try_coordinates().is_none());
        let mut builder = hyperbrep::ModelBuilder::new();
        builder.vertex(ipoint(32, 0, 0).into()).unwrap();
        builder.vertex(image).unwrap();
        assert!(model_shape(&builder.finish().unwrap()).is_none());
        assert_eq!(
            model_shape(BodySet::empty().model()),
            Some(Shape::default())
        );
    }

    /// Nonempty query fixtures retain both bound corners. Fixed classifications
    /// distinguish a wrong expected result and a successful boundary location.
    #[test]
    fn bounds_and_locations_preserve_the_query_result() {
        let body = builder::cuboid(ipoint(-1, -2, -3), ipoint(1, 2, 3)).unwrap();
        let bounds = nonempty_bounds(body.model()).unwrap();
        assert_eq!(bounds.mins, ipoint(-1, -2, -3));
        assert_eq!(bounds.maxs, ipoint(1, 2, 3));
        assert!(nonempty_bounds(BodySet::empty().model()).is_err());
        let boundary = ipoint(0, 2, 0);
        classified(&body, &boundary, SolidPointLocation::Boundary).unwrap();
        assert!(classified(&body, &boundary, SolidPointLocation::Inside).is_err());
        let star = left_prism(4, true);
        classified(
            &star,
            &point(q(1, 3), q(1, 7), int(1)),
            SolidPointLocation::Inside,
        )
        .unwrap();
    }

    /// When all six faces have four edges, the edit still needs a horizontal cap.
    #[test]
    fn quadrilateral_cap_is_horizontal() {
        let body = left_prism(4, false);
        let face = cap(body.model());
        let (u, v) = face.surface().geometry().plane_directions().unwrap();
        assert!(u.0[2].definitely_zero() && v.0[2].definitely_zero());
        let split = split_cap(body.model()).unwrap();
        let json = split.to_json().unwrap();
        let replay = RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert!(!split.same_revision(&replay));
        for revision in [&split, &replay] {
            assert_eq!(revision.counts().faces, 7);
            let triangles: Vec<_> = revision
                .faces()
                .filter(|f| f.outer().unwrap().edge_uses().len() == 3)
                .collect();
            assert_eq!(triangles.len(), 2);
            for triangle in triangles {
                let (u, v) = triangle.surface().geometry().plane_directions().unwrap();
                assert!(u.0[2].definitely_zero() && v.0[2].definitely_zero());
            }
            assert_eq!(
                revision
                    .solids()
                    .next()
                    .unwrap()
                    .classify_point(&ipoint(0, 0, 1))
                    .unwrap(),
                SolidPointLocation::Inside
            );
        }
    }
}
