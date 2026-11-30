//! Performance atlas for Hypertri: exact polygon triangulation, Delaunay and
//! constrained Delaunay triangulation, and the D-dimensional oracle, across
//! input shapes, sizes, coordinate representations, coordinate bit lengths,
//! near-degenerate perturbations, hole counts and constraint counts.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hypertri --all-features --example perf_atlas -- --out atlas.json`.
//!
//! Integer point clouds use a frame of side 2^20. Other fixtures include
//! rational circles, a near-unit circle in binary64, translated lattices,
//! dyadics in [0, 1), and D-dimensional integer coordinates up to 2^16.
//! A polygon returns indices into the input. Its shape counts triangles and
//! leaves coordinate depth and width at zero. Meshes that own output points
//! measure the maximum scalar depth and width, including Steiner vertices.
//! A truncated scalar traversal suppresses the shape. The policy sweep checks
//! its requested certainty and keeps strict predicate errors visible.
use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use hypertri::cdt::{self, CollinearPointFacts, ConstrainedTriangulation, DelaunayTriangulation};
use hypertri::nd::{self, BistellarFlipD, DelaunayComplex, PointD, Simplex};
use hypertri::{
    Cell, CellHandle, Constraint, Point2, PolygonInput, PolygonTriangulationAlgorithm,
    PredicatePolicy, QualityPolicy, Rational, Real, TdsBoundaryPolicyD, TriangulationCertainty,
    TriangulationContext, TriangulationD, TriangulationDataStructureD, TriangulationOptions,
};
use perf_atlas::{Atlas, Checked, Rng, Shaped, ladder, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

// ---------------------------------------------------------------------------
// Result shapes for resource atlases. Readers run after the measured call.

/// Independent maxima of scalar graph size, depth and stored width, absent if a traversal exceeds 2^20 nodes.
fn reals_shape<'a>(values: impl IntoIterator<Item = &'a Real>) -> Option<perf_atlas::Shape> {
    perf_atlas::Shape::from_scalars(values, 1 << 20, perf_atlas::ScalarNodes::Maximum)
}

/// `nodes`: triangles (or D-cells); `depth`, `bits`: the largest output vertex
/// coordinate expression, which covers inserted intersection vertices.
trait Mesh {
    /// Count retained cells and measure explicit output points when the result owns them.
    fn mesh(&self) -> Option<perf_atlas::Shape>;
}

/// Combine the retained cell count with coordinate depth and width over all output points.
fn mesh_of(cells: usize, points: &[Point2]) -> Option<perf_atlas::Shape> {
    Some(perf_atlas::Shape {
        nodes: cells as u64,
        ..reals_shape(points.iter().flat_map(|p| [&p.x, &p.y]))?
    })
}

/// Count triangles in a flat index array whose vertices belong to the input.
fn indices_shape(indices: &hypertri::TriangleIndices) -> perf_atlas::Shape {
    perf_atlas::Shape {
        nodes: indices.len() as u64 / 3,
        ..perf_atlas::Shape::default()
    }
}

impl Mesh for hypertri::TriangleIndices {
    /// Count flat index triples into caller-owned points.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        Some(indices_shape(self))
    }
}
impl Mesh for hypertri::EarcutReport {
    /// Count the output triangles alongside the retained ear-clipping diagnostics.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        Some(indices_shape(&self.triangles))
    }
}
impl Mesh for hypertri::SimpleRingTriangulation {
    /// Count the winding-preserving index triangles selected for the ring.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        Some(indices_shape(&self.triangles))
    }
}
/// Triangles as index triples (vertices are the input points).
impl Mesh for Vec<[usize; 3]> {
    /// Count index triples produced by the binary64 adapter.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        Some(perf_atlas::Shape {
            nodes: self.len() as u64,
            ..perf_atlas::Shape::default()
        })
    }
}
impl<R> Mesh for (hypertri::TriangleIndices, R) {
    /// Measure the index buffer accompanying a runtime selection report.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        Some(indices_shape(&self.0))
    }
}
impl Mesh for DelaunayTriangulation {
    /// Measure finite Delaunay triangles and their retained exact coordinates.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        mesh_of(self.triangles().len(), self.points())
    }
}
impl Mesh for ConstrainedTriangulation {
    /// Include planarized constraint intersections among the measured vertices.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        mesh_of(self.triangles().len(), self.points())
    }
}
impl Mesh for DelaunayComplex {
    /// Count simplices and inspect every coordinate in the ambient dimension.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        Some(perf_atlas::Shape {
            nodes: self.cells().len() as u64,
            ..reals_shape(self.points().iter().flat_map(|p| p.coordinates()))?
        })
    }
}

impl Mesh for hypertri::DelaunayInsertionReportD {
    /// Count cells and coordinates of the rebuilt complex retained by the insertion receipt.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        self.result().mesh()
    }
}
impl Mesh for hypertri::BistellarFlipApplyReportD {
    /// Count cells and coordinates after replacing the selected side of the circuit.
    fn mesh(&self) -> Option<perf_atlas::Shape> {
        self.result().mesh()
    }
}

/// Own the completed triangulation and defer its structural measurement until after timing.
type Meshed<T> = Shaped<Checked<hypertri::TriangulationOutcome<T>>>;

/// Check the receipt consumed in producing the value, including the hidden-zero policy workload.
fn require_certainty<T>(
    result: hypertri::Result<hypertri::TriangulationOutcome<T>>,
    expected: TriangulationCertainty,
) -> Checked<hypertri::TriangulationOutcome<T>> {
    let outcome = result.map_err(|error| error.to_string())?;
    if outcome.certainty != expected {
        return Err(format!(
            "expected {expected:?}, consumed {:?}",
            outcome.certainty
        ));
    }
    Ok(outcome)
}

/// Attach a resource reader to a triangulation with the requested certainty.
fn measured_mesh<T: Mesh>(
    result: hypertri::Result<hypertri::TriangulationOutcome<T>>,
    expected: TriangulationCertainty,
) -> Meshed<T> {
    Shaped::new(require_certainty(result, expected), |r| {
        r.as_ref().ok().and_then(|o| o.value.mesh())
    })
}

/// Measure a completed mesh whose decisions were all certified.
fn meshed<T: Mesh>(result: hypertri::Result<hypertri::TriangulationOutcome<T>>) -> Meshed<T> {
    measured_mesh(result, TriangulationCertainty::Certified)
}

/// Permit the 512-bit terminal on workloads that monitor the resulting receipt.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);
/// Require every consumed geometric decision to be certified.
const STRICT: TriangulationContext = TriangulationContext::new(PredicatePolicy::STRICT);

/// Side of the integer coordinate frame.
const FRAME: i64 = 1 << 20;

/// Planar point-cloud families sharing the part-count axis.
const POINT_KINDS: [&str; 4] = ["uniform", "clustered", "lattice", "circle"];
/// Ordered ring families exercising convexity, reflex vertices and collinear boundary sites.
const POLYGON_KINDS: [&str; 4] = ["convex (cocircular)", "star", "comb", "collinear square"];

/// Rational fixture coordinates before lifting into exact geometric points.
type Xy = (Rational, Rational);

/// Embed a signed fixture integer as a rational with unit denominator.
fn int(v: i64) -> Rational {
    Rational::new(v)
}

/// Lift the two integer coordinates without changing grid position.
fn xy((x, y): (i64, i64)) -> Xy {
    (int(x), int(y))
}

/// Construct owned exact 2D points in source order from rational coordinates.
fn lift(points: &[Xy]) -> Vec<Point2> {
    points
        .iter()
        .map(|(x, y)| Point2::new(Real::new(x.clone()), Real::new(y.clone())))
        .collect()
}

/// Convert fixture integers in the 20-bit frame exactly to binary64 for adapter benchmarks.
fn to_f64(points: &[(i64, i64)]) -> Vec<[f64; 2]> {
    points.iter().map(|&(x, y)| [x as f64, y as f64]).collect()
}

/// `2^k` as an exact rational, for any `k >= 0`.
fn pow2(k: u32) -> Rational {
    let mut out = int(1);
    let mut left = k;
    while left > 0 {
        let step = left.min(62);
        out = &out * &int(1 << step);
        left -= step;
    }
    out
}

/// Draw a positive integer with the requested magnitude width (at least one bit).
fn big(bits: u32, rng: &mut Rng) -> Rational {
    rng.decimal(bits).parse().expect("decimal digits")
}

/// Draw unique sites, failing fixture setup if the retry allowance cannot realize the stated count.
fn distinct(
    n: usize,
    rng: &mut Rng,
    mut sample: impl FnMut(&mut Rng) -> (i64, i64),
) -> Vec<(i64, i64)> {
    let mut seen = HashSet::new();
    let mut out = Vec::with_capacity(n);
    let mut attempts = 0;
    while out.len() < n && attempts < n * 64 + 1024 {
        attempts += 1;
        let p = sample(rng);
        if seen.insert(p) {
            out.push(p);
        }
    }
    assert_eq!(out.len(), n, "insufficient distinct fixture points");
    out
}

/// Sample distinct grid sites across the frame with the supplied seed.
fn uniform_ints(n: usize, rng: &mut Rng) -> Vec<(i64, i64)> {
    distinct(n, rng, |r| (r.range(0, FRAME - 1), r.range(0, FRAME - 1)))
}

/// Draw distinct points around seeded centers, summing two bounded offsets per axis.
fn clustered_ints(n: usize, rng: &mut Rng) -> Vec<(i64, i64)> {
    let clusters = (n / 64).max(1);
    let centres: Vec<(i64, i64)> = (0..clusters)
        .map(|_| {
            (
                rng.range(FRAME / 8, FRAME * 7 / 8),
                rng.range(FRAME / 8, FRAME * 7 / 8),
            )
        })
        .collect();
    distinct(n, rng, |r| {
        let (cx, cy) = centres[r.below(clusters as u64) as usize];
        (
            cx + r.range(-512, 512) + r.range(-512, 512),
            cy + r.range(-512, 512) + r.range(-512, 512),
        )
    })
}

/// The first `n` points of a square lattice spanning the frame, with spacing.
fn lattice_ints(n: usize) -> (Vec<(i64, i64)>, i64, usize) {
    let side = (n as f64).sqrt().ceil().max(1.0) as usize;
    let spacing = (FRAME / side as i64).max(1);
    let points = (0..n)
        .map(|i| ((i % side) as i64 * spacing, (i / side) as i64 * spacing))
        .collect();
    (points, spacing, side)
}

/// `n` exactly cocircular rational points in counter-clockwise order, from
/// `((1 - t^2) / (1 + t^2), 2t / (1 + t^2))` with `t = m / 2^16`.
fn circle(n: usize) -> Vec<Xy> {
    let d: i64 = 1 << 16;
    let mut seen = HashSet::new();
    let mut out = Vec::with_capacity(n);
    let radius = int(FRAME / 2);
    let centre = int(FRAME / 2);
    for i in 0..n {
        let theta = -PI + TAU * (i as f64 + 0.5) / n as f64;
        let m = (d as f64 * (theta / 2.0).tan()).round() as i64;
        assert!(seen.insert(m), "circle chart resolution exhausted");
        let den = int(d * d + m * m);
        let x = &centre + &(&(&radius * &int(d * d - m * m)) / &den);
        let y = &centre + &(&(&radius * &int(2 * d * m)) / &den);
        out.push((x, y));
    }
    out
}

/// Select the named rational point cloud for the requested count.
fn points_of(kind: &str, n: usize, rng: &mut Rng) -> Vec<Xy> {
    match kind {
        "uniform" => uniform_ints(n, rng).into_iter().map(xy).collect(),
        "clustered" => clustered_ints(n, rng).into_iter().map(xy).collect(),
        "lattice" => lattice_ints(n).0.into_iter().map(xy).collect(),
        "circle" => circle(n),
        other => unreachable!("unknown point kind {other}"),
    }
}

/// Integer points for kinds that have them, for the `f64` entry points; the
/// circle kind becomes nearly (not exactly) cocircular after rounding.
fn f64_points_of(kind: &str, n: usize, rng: &mut Rng) -> Vec<[f64; 2]> {
    match kind {
        "uniform" => to_f64(&uniform_ints(n, rng)),
        "clustered" => to_f64(&clustered_ints(n, rng)),
        "lattice" => to_f64(&lattice_ints(n).0),
        "near-circle" => (0..n)
            .map(|i| {
                let theta = TAU * i as f64 / n as f64;
                [theta.cos(), theta.sin()]
            })
            .collect(),
        other => unreachable!("unknown f64 kind {other}"),
    }
}

/// Add an independent jitter of `j * 2^-k`, `|j| <= 8`, to every coordinate.
fn perturb(points: &[Xy], k: u32, rng: &mut Rng) -> Vec<Xy> {
    let epsilon = &int(1) / &pow2(k);
    points
        .iter()
        .map(|(x, y)| {
            (
                x + &(&epsilon * &int(rng.range(-8, 8))),
                y + &(&epsilon * &int(rng.range(-8, 8))),
            )
        })
        .collect()
}

/// `n - 2` points on the diagonal `y = x` plus two anchors off it.
fn collinear(n: usize) -> Vec<Xy> {
    let count = n.saturating_sub(2).max(1) as i64;
    let spacing = FRAME / count;
    let mut out: Vec<Xy> = (0..count).map(|i| xy((i * spacing, i * spacing))).collect();
    out.push(xy((0, FRAME)));
    out.push(xy((FRAME, 0)));
    out
}

/// Apply dyadic jitter to a cocircular, lattice or predominantly collinear seed.
fn degenerate_of(kind: &str, n: usize, k: u32, rng: &mut Rng) -> Vec<Point2> {
    let base = match kind {
        "circle + 2^-k" => circle(n),
        "lattice + 2^-k" => points_of("lattice", n, rng),
        "collinear + 2^-k" => collinear(n),
        other => unreachable!("unknown degenerate kind {other}"),
    };
    lift(&perturb(&base, k, rng))
}

/// Exact zero by angle addition, used to exercise the current strict resolver frontier.
fn hidden_zero() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// Points in one coordinate representation.
fn represented(kind: &str, n: usize, rng: &mut Rng) -> Vec<Point2> {
    match kind {
        "integer" => lift(&points_of("uniform", n, rng)),
        "f64 dyadic" => (0..n)
            .map(|_| {
                Point2::new(
                    Real::try_from(rng.unit()).unwrap(),
                    Real::try_from(rng.unit()).unwrap(),
                )
            })
            .collect(),
        "rational" => {
            let coordinate = |rng: &mut Rng| {
                let q = rng.range(1 << 15, 1 << 16);
                Real::new(Rational::fraction(rng.range(0, q * FRAME), q as u64).unwrap())
            };
            (0..n)
                .map(|_| Point2::new(coordinate(rng), coordinate(rng)))
                .collect()
        }
        "irrational (+pi)" => {
            let pi = Real::pi();
            lift(&points_of("uniform", n, rng))
                .into_iter()
                .map(|p| Point2::new(&p.x + &pi, &p.y + &pi))
                .collect()
        }
        other => unreachable!("unknown representation {other}"),
    }
}

/// Draw distinct coordinate pairs from exact-width positive integers. Dividing
/// by 2^bits or another draw can reduce the stored numerator and denominator.
fn with_bits(kind: &str, n: usize, bits: u32, rng: &mut Rng) -> Vec<Point2> {
    let mut seen = HashSet::new();
    let mut out = Vec::with_capacity(n);
    let scale = pow2(bits);
    let mut attempts = 0;
    while out.len() < n && attempts < n * 64 {
        attempts += 1;
        let (x, y) = (big(bits, rng), big(bits, rng));
        let (x, y) = match kind {
            "integer" => (x, y),
            "dyadic" => (&x / &scale, &y / &scale),
            "rational" => (&x / &big(bits, rng), &y / &big(bits, rng)),
            other => unreachable!("unknown bit kind {other}"),
        };
        if !seen.insert((x.to_string(), y.to_string())) {
            continue;
        }
        out.push(Point2::new(Real::new(x), Real::new(y)));
    }
    assert_eq!(out.len(), n, "insufficient distinct bit-width points");
    out
}

// ---------------------------------------------------------------- polygons

/// Counter-clockwise simple polygon of `n` vertices.
fn polygon(kind: &str, n: usize, rng: &mut Rng) -> Vec<Xy> {
    if kind == "convex (cocircular)" {
        circle(n.max(4))
    } else {
        polygon_ints(kind, n, rng).into_iter().map(xy).collect()
    }
}

/// Counter-clockwise integer polygon of `n` vertices for the integer kinds.
fn polygon_ints(kind: &str, n: usize, rng: &mut Rng) -> Vec<(i64, i64)> {
    let n = n.max(4);
    let c = FRAME / 2;
    match kind {
        "star" => (0..n)
            .map(|i| {
                let theta = TAU * i as f64 / n as f64;
                let r = rng.range(FRAME / 8, FRAME / 2) as f64;
                (
                    c + (r * theta.cos()).round() as i64,
                    c + (r * theta.sin()).round() as i64,
                )
            })
            .collect(),
        "comb" => {
            let teeth = n - 2;
            let w = (FRAME / teeth as i64).max(1);
            let mut out: Vec<(i64, i64)> = (0..teeth as i64)
                .map(|i| (i * w, if i % 2 == 0 { 0 } else { FRAME / 4 }))
                .collect();
            out.push(((teeth as i64 - 1) * w, FRAME / 2));
            out.push((0, FRAME / 2));
            out
        }
        "collinear square" => {
            let mut out = Vec::with_capacity(n);
            for side in 0..4 {
                let count = n / 4 + usize::from(side < n % 4);
                for i in 0..count {
                    let along = i as i64 * FRAME / count as i64;
                    out.push(match side {
                        0 => (along, 0),
                        1 => (FRAME, along),
                        2 => (FRAME - along, FRAME),
                        _ => (0, FRAME - along),
                    });
                }
            }
            out
        }
        other => unreachable!("unknown polygon kind {other}"),
    }
}

/// An exterior ring followed by `holes` clockwise square holes laid out on a
/// grid inside `[lo, hi]^2`, with earcut-style hole start indices.
fn with_holes(mut exterior: Vec<Xy>, holes: usize, lo: i64, hi: i64) -> (Vec<Xy>, Vec<usize>) {
    let g = (holes as f64).sqrt().ceil().max(1.0) as i64;
    let cell = (hi - lo) / g;
    let (a, b) = (cell / 4, cell * 3 / 4);
    let mut starts = Vec::with_capacity(holes);
    for j in 0..holes as i64 {
        let (x0, y0) = (lo + (j % g) * cell, lo + (j / g) * cell);
        starts.push(exterior.len());
        exterior.extend(
            [
                (x0 + a, y0 + a),
                (x0 + a, y0 + b),
                (x0 + b, y0 + b),
                (x0 + b, y0 + a),
            ]
            .map(xy),
        );
    }
    (exterior, starts)
}

/// Place four-corner clockwise holes inside a square or the central portion of the star.
fn holed(kind: &str, vertices: usize, holes: usize, rng: &mut Rng) -> (Vec<Point2>, Vec<usize>) {
    let (points, starts) = match kind {
        "square exterior" => with_holes(
            [(0, 0), (FRAME, 0), (FRAME, FRAME), (0, FRAME)]
                .map(xy)
                .to_vec(),
            holes,
            FRAME / 8,
            FRAME * 7 / 8,
        ),
        "star exterior" => with_holes(
            polygon("star", vertices, rng),
            holes,
            FRAME / 2 - FRAME / 12,
            FRAME / 2 + FRAME / 12,
        ),
        other => unreachable!("unknown holed kind {other}"),
    };
    (lift(&points), starts)
}

// ------------------------------------------------------------- constraints

/// Integer source geometry, its exact lift, and undirected segment endpoint indices.
struct Pslg {
    /// Source coordinates used by the finite binary64 adapter.
    ints: Vec<(i64, i64)>,
    /// Exact planar points in the same order as the integer coordinates.
    points: Vec<Point2>,
    /// Pairs indexing the two point buffers.
    constraints: Vec<Constraint>,
}

impl Pslg {
    /// Derive the exact point buffer once while retaining the integer adapter inputs.
    fn new(ints: Vec<(i64, i64)>, constraints: Vec<Constraint>) -> Self {
        let points = lift(&ints.iter().copied().map(xy).collect::<Vec<_>>());
        Self {
            ints,
            points,
            constraints,
        }
    }
}

/// Build a chain, seeded sample of unique random edges, closed square rings,
/// or horizontal lattice edges. Open chains and rows stop at their last edge.
/// Rings use four edges and four points apiece. The nesting sweep requests
/// multiples of four. A complete graph bounds the number of random edges.
fn pslg(kind: &str, n: usize, c: usize, rng: &mut Rng) -> Pslg {
    match kind {
        "chain" => {
            let ints = uniform_ints(n, rng);
            let mut order: Vec<usize> = (0..ints.len()).collect();
            order.sort_by_key(|&i| ints[i]);
            let constraints = order
                .windows(2)
                .take(c)
                .map(|w| Constraint::new(w[0], w[1]))
                .collect();
            Pslg::new(ints, constraints)
        }
        "crossing segments" => {
            let ints = uniform_ints(n, rng);
            let mut seen = HashSet::new();
            let mut constraints = Vec::with_capacity(c);
            let mut attempts = 0;
            while constraints.len() < c && attempts < c * 16 + 64 {
                attempts += 1;
                let (a, b) = (
                    rng.below(ints.len() as u64) as usize,
                    rng.below(ints.len() as u64) as usize,
                );
                if a != b && seen.insert((a.min(b), a.max(b))) {
                    constraints.push(Constraint::new(a, b));
                }
            }
            // Finish dense requests without repeatedly drawing occupied pairs.
            if constraints.len() < c {
                'pairs: for a in 0..n {
                    for b in a + 1..n {
                        if seen.insert((a, b)) {
                            constraints.push(Constraint::new(a, b));
                        }
                        if constraints.len() == c {
                            break 'pairs;
                        }
                    }
                }
            }
            Pslg::new(ints, constraints)
        }
        "nested squares" => {
            let rings = (c / 4).max(1) as i64;
            let mut points = Vec::new();
            let mut constraints = Vec::new();
            for i in 0..rings {
                // Concentric squares: corners are collinear along both
                // diagonals, and every ring is cocircular.
                let half = FRAME / 2 * (i + 1) / (rings + 1);
                let c0 = FRAME / 2;
                let start = points.len();
                points.extend([
                    (c0 - half, c0 - half),
                    (c0 + half, c0 - half),
                    (c0 + half, c0 + half),
                    (c0 - half, c0 + half),
                ]);
                for k in 0..4 {
                    constraints.push(Constraint::new(start + k, start + (k + 1) % 4));
                }
            }
            Pslg::new(points, constraints)
        }
        "lattice rows" => {
            let (ints, _, side) = lattice_ints(n);
            let constraints = (0..ints.len().saturating_sub(1))
                .filter(|&i| (i + 1) % side != 0)
                .take(c)
                .map(|i| Constraint::new(i, i + 1))
                .collect();
            Pslg::new(ints, constraints)
        }
        other => unreachable!("unknown constraint kind {other}"),
    }
}

/// Constraint count tied to the point count for sweeps over points.
fn tied_constraints(kind: &str, n: usize) -> usize {
    match kind {
        "crossing segments" => (n as f64).sqrt() as usize,
        "nested squares" => n,
        _ => n / 2,
    }
}

/// Collinear facts for every row and column of a lattice.
fn lattice_facts(n: usize) -> CollinearPointFacts {
    let side = (n as f64).sqrt().ceil().max(1.0) as usize;
    let mut facts = CollinearPointFacts::new(TriangulationCertainty::Certified);
    for row in 0..side {
        let line: Vec<usize> = (row * side..((row + 1) * side).min(n)).collect();
        facts.push_line(&line).unwrap();
    }
    for column in 0..side {
        let line: Vec<usize> = (column..n).step_by(side).collect();
        facts.push_line(&line).unwrap();
    }
    facts
}

// -------------------------------------------------------------- nd / TDS

/// Copy planar coordinates in x, y order into the dynamic-dimension point carrier.
fn point_d(p: &Point2) -> PointD {
    PointD::new(vec![p.x.clone(), p.y.clone()])
}

/// Draw distinct vectors from the inclusive 16-bit grid for the 2D through 4D workloads.
fn uniform_d(dimension: usize, n: usize, rng: &mut Rng) -> Vec<PointD> {
    let mut seen = HashSet::new();
    let mut out = Vec::with_capacity(n);
    while out.len() < n {
        let coordinates: Vec<i64> = (0..dimension).map(|_| rng.range(0, 1 << 16)).collect();
        if seen.insert(coordinates.clone()) {
            out.push(PointD::new(
                coordinates.into_iter().map(Real::from).collect(),
            ));
        }
    }
    out
}

/// Build the chosen integer cloud or lift the exact rational circle into two dimensions.
fn nd_points(kind: &str, n: usize, rng: &mut Rng) -> Vec<PointD> {
    match kind {
        "2D uniform" => uniform_d(2, n, rng),
        "3D uniform" => uniform_d(3, n, rng),
        "4D uniform" => uniform_d(4, n, rng),
        "2D circle" => lift(&circle(n)).iter().map(point_d).collect(),
        other => unreachable!("unknown nd kind {other}"),
    }
}

/// Require a strict triangulation of the rational fixture for downstream validation.
fn delaunay_2d(points: &[Point2]) -> DelaunayTriangulation {
    cdt::delaunay(&STRICT, points)
        .expect("delaunay input")
        .value
}

/// A 2D Delaunay complex from the fast incremental triangulator.
fn complex_2d(points: &[Point2]) -> DelaunayComplex {
    complex_from_triangulation(delaunay_2d(points))
}

/// Preserve the selected planar cells and point order when moving into the D-dimensional carrier.
fn complex_from_triangulation(triangulation: DelaunayTriangulation) -> DelaunayComplex {
    let (points, triangles) = triangulation.into_parts();
    DelaunayComplex::from_parts(
        2,
        points.iter().map(point_d).collect(),
        triangles
            .into_iter()
            .map(|t| Simplex::new(t.to_vec()))
            .collect(),
    )
}

/// Find a convex interior quadrilateral in canonical edge order. A lattice
/// diagonal must span one cell. The uniform workload requires a nonzero
/// incircle sign so exchanging its Delaunay diagonal must be blocked.
fn interior_flip(
    triangles: &[[usize; 3]],
    points: &[Point2],
    lattice: Option<(&[(i64, i64)], i64)>,
) -> hypertri::Result<BistellarFlipD> {
    let mut edges: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for t in triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            edges
                .entry((a.min(b), a.max(b)))
                .or_default()
                .push(t[(k + 2) % 3]);
        }
    }
    let mut keys: Vec<_> = edges.keys().copied().collect();
    keys.sort_unstable();
    for (a, b) in keys {
        let [c, d] = edges[&(a, b)][..] else { continue };
        if let Some((ints, diagonal)) = lattice {
            if (ints[a].0 - ints[b].0).abs() != diagonal
                || (ints[a].1 - ints[b].1).abs() != diagonal
            {
                continue;
            }
        } else {
            let orientation = |v: usize| {
                hyperlimit::orient2(&points[c], &points[d], &points[v], PredicatePolicy::STRICT)
                    .value()
            };
            let (Some(left), Some(right)) = (orientation(a), orientation(b)) else {
                continue;
            };
            if left == hyperlimit::Sign::Zero || right != left.reversed() {
                continue;
            }
            if !matches!(
                hyperlimit::incircle2(
                    &points[a],
                    &points[b],
                    &points[c],
                    &points[d],
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(hyperlimit::Sign::Positive | hyperlimit::Sign::Negative)
            ) {
                continue;
            }
        }
        return Ok(BistellarFlipD::new(vec![a, b, c, d], vec![c, d]));
    }
    Err(hypertri::Error::InvalidInput {
        reason: "no interior edge with the requested flip geometry",
    })
}

/// Construct a selected 2D triangulation and choose the legal lattice or blocked convex flip before timing.
fn flip_fixture(
    lattice: bool,
    n: usize,
    rng: &mut Rng,
) -> hypertri::Result<(DelaunayComplex, BistellarFlipD)> {
    let (ints, spacing) = if lattice {
        let (pts, step, _) = lattice_ints(n);
        (pts, Some(step))
    } else {
        (uniform_ints(n, rng), None)
    };
    let points = lift(&ints.iter().copied().map(xy).collect::<Vec<_>>());
    let triangulation = cdt::delaunay(&STRICT, &points)?.value;
    let flip = interior_flip(
        triangulation.triangles(),
        &points,
        spacing.map(|step| (ints.as_slice(), step)),
    )?;
    Ok((complex_from_triangulation(triangulation), flip))
}

/// Require the expected certified verdict, distinguishing a Delaunay block from a malformed move.
fn check_flip(
    input: &hypertri::Result<(DelaunayComplex, BistellarFlipD)>,
    blocked: bool,
) -> Checked<hypertri::BistellarFlipReportD> {
    let (complex, flip) = input.as_ref().map_err(ToString::to_string)?;
    let outcome = complex.validate_bistellar_flip(&STRICT, flip);
    let report = outcome.value;
    if let Some(reason) = report.reason() {
        return Err(reason.into());
    }
    if outcome.certainty != TriangulationCertainty::Certified || report.blocks_delaunay() != blocked
    {
        return Err(format!(
            "expected blocked={blocked}, received {report:?} with {:?}",
            outcome.certainty
        ));
    }
    Ok(report)
}

/// A 2D TDS with reciprocal neighbours from a Delaunay triangulation.
fn tds_2d(points: &[Point2]) -> TriangulationDataStructureD {
    let triangulation = delaunay_2d(points);
    let mut tds = TriangulationDataStructureD::new(2).unwrap();
    let handles: Vec<_> = points
        .iter()
        .map(|p| tds.add_finite_vertex(point_d(p)).unwrap())
        .collect();
    let triangles = triangulation.triangles();
    let mut by_edge: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (index, t) in triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[(k + 1) % 3], t[(k + 2) % 3]);
            by_edge.entry((a.min(b), a.max(b))).or_default().push(index);
        }
    }
    for (index, t) in triangles.iter().enumerate() {
        let neighbors = (0..3)
            .map(|k| {
                let (a, b) = (t[(k + 1) % 3], t[(k + 2) % 3]);
                by_edge[&(a.min(b), a.max(b))]
                    .iter()
                    .copied()
                    .find(|&other| other != index)
                    .map(CellHandle::new)
            })
            .collect();
        tds.add_cell(Cell::new(
            t.iter().map(|&v| handles[v]).collect(),
            neighbors,
        ))
        .unwrap();
    }
    tds
}

/// Largest power-of-two size at which an input that needs a full Delaunay
/// triangulation (or more) before the timer is still built. Construction time
/// is not bounded by the per-call ceiling, so these sweeps stop here; exactly
/// cocircular inputs are far slower to triangulate and stop earlier.
fn build_cap(atlas: &Atlas, kind: &str) -> i32 {
    let base = if atlas.config().quick { 10 } else { 11 };
    if kind.contains("circle") {
        base - 2
    } else {
        base
    }
}

/// Pair an algorithm request with the quality preference consumed by runtime selection.
fn options(
    algorithm: PolygonTriangulationAlgorithm,
    quality: QualityPolicy,
) -> TriangulationOptions {
    TriangulationOptions { algorithm, quality }
}

/// Run the CLI-selected sweeps, grids and seeded samples, then emit the atlas.
fn main() {
    let mut atlas = Atlas::from_args("hypertri");
    polygons(&mut atlas);
    delaunay(&mut atlas);
    constrained(&mut atlas);
    dimensional(&mut atlas);
    atlas.finish();
}

/// Measure ring triangulation, bridging holes, binary64 lifting and runtime polygon selection.
fn polygons(atlas: &mut Atlas) {
    let vertices = powers_of_two(2, 14);
    let ring_vertices = powers_of_two(2, 12);

    atlas.operation(
        "polygon",
        "earcut",
        "polygon vertices",
        "Exact ear clipping of one simple ring: cocircular convex, random star, sawtooth comb (reflex teeth, collinear tips), and a square with collinear vertices on every side.",
    );
    for kind in POLYGON_KINDS {
        atlas.sweep(
            kind,
            &vertices,
            |m, rng| lift(&polygon(kind, m as usize, rng)),
            |p| meshed(hypertri::earcut(&APPROX, p, &[])),
        );
    }
    atlas.fuzz(
        "random star",
        &powers_of_two(3, 11),
        |m, rng| {
            let n = rng.range(m as i64 / 2, m as i64) as usize;
            lift(&polygon("star", n, rng))
        },
        |p| meshed(hypertri::earcut(&APPROX, p, &[])),
    );
    atlas.grid(
        "star exterior + square holes",
        ("holes", &powers_of_two(0, 8)),
        ("exterior vertices", &powers_of_two(3, 12)),
        |h, v, rng| holed("star exterior", v as usize, h as usize, rng),
        |(p, holes)| meshed(hypertri::earcut(&APPROX, p, holes)),
    );

    atlas.operation(
        "polygon",
        "earcut_report",
        "polygon vertices",
        "Ear clipping with hot-loop diagnostics (ear tests, containment candidates, split fallbacks).",
    );
    for kind in ["star", "comb"] {
        atlas.sweep(
            kind,
            &vertices,
            |m, rng| lift(&polygon(kind, m as usize, rng)),
            |p| meshed(hypertri::earcut_report(&APPROX, p, &[])),
        );
    }

    atlas.operation(
        "polygon",
        "earcut with holes",
        "holes",
        "Ear clipping of a polygon with square holes (4 vertices each) bridged into the exterior; hole count grows on a fixed square or 256-vertex star exterior.",
    );
    for kind in ["square exterior", "star exterior"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |h, rng| holed(kind, 256, h as usize, rng),
            |(p, holes)| meshed(hypertri::earcut(&APPROX, p, holes)),
        );
    }

    atlas.operation(
        "polygon",
        "rings_from_hole_indices",
        "holes",
        "Validate earcut-style hole indices into ring ranges (structural, no predicates).",
    );
    atlas.sweep(
        "square exterior",
        &powers_of_two(0, 14),
        |h, rng| holed("square exterior", 4, h as usize, rng),
        |(p, holes)| hypertri::polygon::rings_from_hole_indices(p, holes).map(|r| r.holes().len()),
    );

    atlas.operation(
        "polygon",
        "triangulate_simple_ring",
        "polygon vertices",
        "Validated simple-ring triangulation: quadratic edge-pair simplicity check, then ear clipping and orientation.",
    );
    for kind in POLYGON_KINDS {
        atlas.sweep(
            kind,
            &ring_vertices,
            |m, rng| lift(&polygon(kind, m as usize, rng)),
            |p| meshed(hypertri::triangulate_simple_ring(&APPROX, p)),
        );
    }

    atlas.operation(
        "polygon",
        "triangulate_simple_ring_around",
        "polygon vertices",
        "Simple-ring triangulation that fans from vertex 0 wherever it is visible (cubic clipping at worst).",
    );
    for kind in POLYGON_KINDS {
        atlas.sweep(
            kind,
            &ring_vertices,
            |m, rng| lift(&polygon(kind, m as usize, rng)),
            |p| meshed(hypertri::triangulate_simple_ring_around(&APPROX, p, 0)),
        );
    }

    atlas.operation(
        "polygon",
        "f64::earcut",
        "polygon vertices",
        "Ear clipping of finite f64 input lifted exactly to dyadic reals (lifting is inside the timer).",
    );
    for kind in ["star", "comb", "near-circle"] {
        atlas.sweep(
            kind,
            &vertices,
            |m, rng| {
                let n = m as usize;
                if kind == "near-circle" {
                    f64_points_of("near-circle", n.max(4), rng)
                } else {
                    to_f64(&polygon_ints(kind, n, rng))
                }
            },
            |p: &Vec<[f64; 2]>| meshed(hypertri::f64::earcut(&APPROX, p, &[])),
        );
    }

    let algorithms = [
        (
            "auto, preserve boundary",
            options(
                PolygonTriangulationAlgorithm::Auto,
                QualityPolicy::PreserveBoundary,
            ),
        ),
        (
            "auto, prefer Delaunay",
            options(
                PolygonTriangulationAlgorithm::Auto,
                QualityPolicy::PreferDelaunay,
            ),
        ),
        (
            "earcut",
            options(
                PolygonTriangulationAlgorithm::Earcut,
                QualityPolicy::PreserveBoundary,
            ),
        ),
        (
            "constrained Delaunay",
            options(
                PolygonTriangulationAlgorithm::ConstrainedDelaunay,
                QualityPolicy::PreferDelaunay,
            ),
        ),
    ];
    atlas.operation(
        "polygon",
        "triangulate_polygon (runtime select)",
        "polygon vertices",
        "Runtime algorithm selection on a random star polygon: each kind is one TriangulationOptions setting.",
    );
    for (kind, option) in algorithms {
        atlas.sweep(
            kind,
            &ring_vertices,
            |m, rng| PolygonInput::new(lift(&polygon("star", m as usize, rng)), Vec::new()),
            |input| meshed(hypertri::triangulate_polygon(&APPROX, input, option)),
        );
    }

    atlas.operation(
        "polygon",
        "triangulate_polygon with holes",
        "holes",
        "Runtime polygon triangulation of a square exterior with square holes, earcut versus the constrained-Delaunay path.",
    );
    for (kind, option) in [algorithms[2], algorithms[3]] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 10),
            |h, rng| {
                let (p, holes) = holed("square exterior", 4, h as usize, rng);
                PolygonInput::new(p, holes)
            },
            |input| meshed(hypertri::triangulate_polygon(&APPROX, input, option)),
        );
    }

    atlas.operation(
        "polygon",
        "triangulate_polygon_with_report",
        "polygon vertices",
        "Runtime selection plus the selection report (clones the polygon facts).",
    );
    for kind in ["star", "comb"] {
        atlas.sweep(
            kind,
            &ring_vertices,
            |m, rng| PolygonInput::new(lift(&polygon(kind, m as usize, rng)), Vec::new()),
            |input| {
                meshed(hypertri::triangulate_polygon_with_report(
                    &APPROX,
                    input,
                    TriangulationOptions::default(),
                ))
            },
        );
    }

    atlas.operation(
        "polygon",
        "PolygonInput::new (facts)",
        "polygon vertices",
        "Build a polygon input and its structural facts (exact-rational, dyadic, shared denominators, axis-aligned edges) in one coordinate representation; the vertex buffer is cloned inside the timer.",
    );
    for kind in ["integer", "f64 dyadic", "rational", "irrational (+pi)"] {
        atlas.sweep(
            kind,
            &vertices,
            |m, rng| represented(kind, m as usize, rng),
            |p| {
                let input = PolygonInput::new(p.clone(), Vec::new());
                input.facts().known_degenerate_edge_count() + input.facts().vertex_count
            },
        );
    }
}

/// Measure incremental and spatial insertion, representation and policy costs, and replay.
fn delaunay(atlas: &mut Atlas) {
    let counts = powers_of_two(3, 14);
    let perturbations: Vec<f64> = [
        1, 4, 8, 16, 24, 32, 40, 48, 52, 56, 60, 64, 80, 96, 128, 192, 256, 384, 512,
    ]
    .map(f64::from)
    .to_vec();

    for (name, run) in [
        (
            "delaunay",
            cdt::delaunay as fn(&TriangulationContext, &[Point2]) -> _,
        ),
        ("delaunay_spatial", cdt::delaunay_spatial),
    ] {
        atlas.operation(
            "delaunay",
            name,
            "points",
            &format!(
                "Exact 2D Delaunay triangulation ({}) of uniform, clustered, lattice (cocircular cells, collinear rows) and exactly cocircular rational points.",
                if name == "delaunay" {
                    "incremental insertion in caller order"
                } else {
                    "BRIO-style spatial insertion order"
                }
            ),
        );
        for kind in POINT_KINDS {
            atlas.sweep(
                kind,
                &counts,
                |m, rng| lift(&points_of(kind, m as usize, rng)),
                |p| meshed(run(&APPROX, p)),
            );
        }
        atlas.fuzz(
            "mixed kinds, jittered",
            &powers_of_two(3, 10),
            |m, rng| {
                let kind = POINT_KINDS[rng.below(4) as usize];
                let n = rng.range(m as i64 / 2, m as i64) as usize;
                let base = points_of(kind, n, rng);
                let k = rng.range(1, 128) as u32;
                lift(&if rng.coin() {
                    perturb(&base, k, rng)
                } else {
                    base
                })
            },
            |p| meshed(run(&APPROX, p)),
        );
    }

    atlas.operation(
        "delaunay",
        "delaunay by representation",
        "points",
        "Delaunay triangulation of uniform points in one coordinate representation: integers, f64 values lifted to dyadics, rationals with denominators from 2^15 through 2^16, and integers translated by pi.",
    );
    for kind in ["integer", "f64 dyadic", "rational", "irrational (+pi)"] {
        atlas.sweep(
            kind,
            &counts,
            |m, rng| represented(kind, m as usize, rng),
            |p| meshed(cdt::delaunay(&APPROX, p)),
        );
    }

    atlas.operation(
        "delaunay",
        "delaunay by coordinate bits",
        "coordinate bits",
        "Delaunay triangulation of 128 random points whose coordinates are b-bit integers, b-bit dyadics (x / 2^b) or b-bit / b-bit rationals; shows the predicate cost of big coordinates.",
    );
    let bits = powers_of_two(3, 12);
    for kind in ["integer", "dyadic", "rational"] {
        atlas.sweep(
            kind,
            &bits,
            |b, rng| with_bits(kind, 128, b as u32, rng),
            |p| meshed(cdt::delaunay(&APPROX, p)),
        );
    }
    atlas.grid(
        "integer",
        ("points", &powers_of_two(3, 11)),
        ("coordinate bits", &powers_of_two(3, 11)),
        |n, b, rng| with_bits("integer", n as usize, b as u32, rng),
        |p| meshed(cdt::delaunay(&APPROX, p)),
    );

    atlas.operation(
        "delaunay",
        "delaunay near degeneracy",
        "perturbation exponent k (jitter j * 2^-k, |j| <= 8)",
        "Delaunay triangulation of 256 points obtained by jittering a cocircular rational circle, lattice, or collinear diagonal plus two anchors: as k grows, cheap filters stop deciding and predicates escalate to exact big-rational arithmetic.",
    );
    for kind in ["circle + 2^-k", "lattice + 2^-k", "collinear + 2^-k"] {
        atlas.sweep(
            kind,
            &perturbations,
            |k, rng| degenerate_of(kind, 256, k as u32, rng),
            |p| meshed(cdt::delaunay(&APPROX, p)),
        );
    }
    atlas.fuzz(
        "lattice + 2^-k, random k",
        &perturbations,
        |k, rng| {
            let k = rng.range((k as i64 / 2).max(1), k as i64) as u32;
            degenerate_of("lattice + 2^-k", 128, k, rng)
        },
        |p| meshed(cdt::delaunay(&APPROX, p)),
    );
    let grid_perturbations = [1.0, 8.0, 24.0, 48.0, 64.0, 128.0, 256.0, 512.0];
    for kind in ["circle + 2^-k", "lattice + 2^-k"] {
        atlas.grid(
            kind,
            ("points", &powers_of_two(3, 10)),
            ("perturbation exponent k", &grid_perturbations),
            |n, k, rng| degenerate_of(kind, n as usize, k as u32, rng),
            |p| meshed(cdt::delaunay(&APPROX, p)),
        );
    }

    atlas.operation(
        "delaunay",
        "delaunay by predicate policy",
        "points",
        "Delaunay triangulation under STRICT and APPROXIMATE_512 policies, for a rational lattice and for a lattice whose every 8th point is shifted by a trigonometric identity unresolved by the current certified paths (sin(e+1) - sin e cos 1 - cos e sin 1). STRICT refuses that input (error points are expected); APPROXIMATE_512 decides it with the 512-bit terminal.",
    );
    for (kind, context, hidden) in [
        ("STRICT, rational lattice", STRICT, false),
        ("APPROXIMATE_512, rational lattice", APPROX, false),
        ("STRICT, lattice + hidden zero", STRICT, true),
        ("APPROXIMATE_512, lattice + hidden zero", APPROX, true),
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(3, 12),
            |m, rng| {
                let mut points = lift(&points_of("lattice", m as usize, rng));
                if hidden {
                    let zero = hidden_zero();
                    for p in points.iter_mut().step_by(8) {
                        p.x = &p.x + &zero;
                    }
                }
                points
            },
            |p| {
                measured_mesh(
                    cdt::delaunay(&context, p),
                    if hidden && context == APPROX {
                        TriangulationCertainty::Approximate512Consumed
                    } else {
                        TriangulationCertainty::Certified
                    },
                )
            },
        );
    }

    let f64_kinds = ["uniform", "clustered", "lattice", "near-circle"];
    for (name, run) in [
        (
            "f64::delaunay",
            hypertri::f64::delaunay as fn(&TriangulationContext, &[[f64; 2]]) -> _,
        ),
        ("f64::delaunay_spatial", hypertri::f64::delaunay_spatial),
    ] {
        atlas.operation(
            "delaunay",
            name,
            "points",
            "Delaunay triangulation of finite f64 points lifted exactly to dyadics (lifting is inside the timer). Near-circle points (cos, sin) are rounded, so nearly but not exactly cocircular.",
        );
        for kind in f64_kinds {
            atlas.sweep(
                kind,
                &counts,
                |m, rng| f64_points_of(kind, m as usize, rng),
                |p| meshed(run(&APPROX, p)),
            );
        }
        atlas.fuzz(
            "uniform, random exponent span",
            &powers_of_two(3, 10),
            |m, rng| {
                // Coordinates spanning 2^-e .. 2^e stress the dyadic lifts.
                let e = rng.range(0, 60) as i32;
                (0..m as usize)
                    .map(|_| {
                        [
                            (rng.unit() - 0.5) * 2f64.powi(rng.range(-e as i64, e as i64) as i32),
                            (rng.unit() - 0.5) * 2f64.powi(rng.range(-e as i64, e as i64) as i32),
                        ]
                    })
                    .collect::<Vec<_>>()
            },
            |p| meshed(run(&APPROX, p)),
        );
    }

    atlas.operation(
        "delaunay",
        "DelaunayTriangulation::validate",
        "points",
        "Re-validate a completed Delaunay triangulation (orientation and empty-circle of every edge); the triangulation is built outside the timer.",
    );
    for kind in ["uniform", "lattice", "circle"] {
        atlas.sweep(
            kind,
            &powers_of_two(3, build_cap(atlas, kind)),
            |m, rng| delaunay_2d(&lift(&points_of(kind, m as usize, rng))),
            |t| t.validate(&STRICT).map(|_| t.triangles().len()),
        );
    }
}

/// Measure segment planarization, hull construction, reusable collinearity facts and validation.
fn constrained(atlas: &mut Atlas) {
    let fixed_points = 1024;
    let point_counts = powers_of_two(3, 12);
    let kinds = [
        "chain",
        "crossing segments",
        "nested squares",
        "lattice rows",
    ];
    let planar = ["chain", "nested squares", "lattice rows"];

    atlas.operation(
        "constrained",
        "constrained_delaunay by constraints",
        "constraints",
        "Constrained Delaunay triangulation of 1024 points with c constraints: an x-monotone chain, random crossing segments (exact intersection vertices are inserted), nested closed squares (the closed-ring workload consists of c ring corners), and collinear lattice-row edges.",
    );
    for kind in kinds {
        // Random crossing segments grow intersection vertices quadratically;
        // past 128 segments a single call takes tens of seconds.
        let counts = match kind {
            "crossing segments" => powers_of_two(0, 7),
            "nested squares" => powers_of_two(2, 10),
            _ => {
                let mut counts = powers_of_two(0, 9);
                counts.push(if kind == "chain" {
                    fixed_points - 1
                } else {
                    fixed_points - 32
                } as f64);
                counts
            }
        };
        atlas.sweep(
            kind,
            &counts,
            |c, rng| pslg(kind, fixed_points, c as usize, rng),
            |g| {
                meshed(cdt::constrained_delaunay(
                    &APPROX,
                    &g.points,
                    &g.constraints,
                ))
            },
        );
    }
    atlas.fuzz(
        "crossing segments",
        &powers_of_two(0, 7),
        |c, rng| {
            let n = rng.range(17, 512) as usize;
            pslg("crossing segments", n, c as usize, rng)
        },
        |g| {
            meshed(cdt::constrained_delaunay(
                &APPROX,
                &g.points,
                &g.constraints,
            ))
        },
    );
    atlas.grid(
        "crossing segments",
        ("constraints", &powers_of_two(0, 8)),
        ("points", &powers_of_two(4, 11)),
        |c, n, rng| {
            (
                pslg("crossing segments", n as usize, c as usize, rng),
                c as usize,
            )
        },
        |(g, count)| {
            if g.constraints.len() != *count {
                return meshed(Err(hypertri::Error::InvalidInput {
                    reason: "requested more distinct edges than the complete graph",
                }));
            }
            meshed(cdt::constrained_delaunay(
                &APPROX,
                &g.points,
                &g.constraints,
            ))
        },
    );

    atlas.operation(
        "constrained",
        "constrained_delaunay by points",
        "points",
        "Constrained Delaunay triangulation with the constraint count tied to the point count: chain (n/2 edges), crossing segments (sqrt n), nested squares (n corners), lattice rows (n/2 edges).",
    );
    for kind in kinds {
        atlas.sweep(
            kind,
            &point_counts,
            |n, rng| pslg(kind, n as usize, tied_constraints(kind, n as usize), rng),
            |g| {
                meshed(cdt::constrained_delaunay(
                    &APPROX,
                    &g.points,
                    &g.constraints,
                ))
            },
        );
    }

    atlas.operation(
        "constrained",
        "constrained_delaunay_convex_hull",
        "points",
        "Constrained Delaunay over the full convex hull of an already planar PSLG (chain and lattice rows with n/2 edges, nested squares with n corners): closed rings separate cells instead of cutting holes.",
    );
    for kind in planar {
        atlas.sweep(
            kind,
            &point_counts,
            |n, rng| pslg(kind, n as usize, tied_constraints(kind, n as usize), rng),
            |g| {
                meshed(cdt::constrained_delaunay_convex_hull(
                    &APPROX,
                    &g.points,
                    &g.constraints,
                ))
            },
        );
    }

    atlas.operation(
        "constrained",
        "constrained_triangulation_convex_hull",
        "points",
        "Topology-only constrained triangulation of a planar PSLG (greedy endpoint-pair diagonals, no Delaunay legalization; chain and lattice rows with n/2 edges, nested squares with n corners).",
    );
    for kind in planar {
        atlas.sweep(
            kind,
            &point_counts,
            |n, rng| pslg(kind, n as usize, tied_constraints(kind, n as usize), rng),
            |g| {
                meshed(cdt::constrained_triangulation_convex_hull(
                    &APPROX,
                    &g.points,
                    &g.constraints,
                ))
            },
        );
    }

    atlas.operation(
        "constrained",
        "convex hull triangulation with collinear facts",
        "points",
        "Topology-only triangulation of a lattice with its row edges protected, with and without caller-proved collinear facts for every row and column, for a rational lattice and for one translated by pi (where proving orientation zero is costly).",
    );
    for (kind, irrational, facts) in [
        ("rational, no facts", false, false),
        ("rational, row/column facts", false, true),
        ("+pi, no facts", true, false),
        ("+pi, row/column facts", true, true),
    ] {
        atlas.sweep(
            kind,
            &point_counts,
            |n, rng| {
                let n = n as usize;
                let mut g = pslg("lattice rows", n, n, rng);
                if irrational {
                    let pi = Real::pi();
                    for p in &mut g.points {
                        *p = Point2::new(&p.x + &pi, &p.y + &pi);
                    }
                }
                let facts = if facts {
                    lattice_facts(n)
                } else {
                    CollinearPointFacts::new(TriangulationCertainty::Certified)
                };
                (g, facts)
            },
            |(g, facts)| {
                meshed(
                    cdt::constrained_triangulation_convex_hull_with_collinear_facts(
                        &APPROX,
                        &g.points,
                        &g.constraints,
                        facts,
                    ),
                )
            },
        );
    }

    atlas.operation(
        "constrained",
        "ConstrainedTriangulation::validate",
        "points",
        "Re-validate a completed constrained Delaunay triangulation (the triangulation is built outside the timer); the 'unconstrained edges' kinds run validate_unconstrained_edges_are_delaunay instead.",
    );
    for (kind, shape, unconstrained) in [
        ("chain", "chain", false),
        ("crossing segments", "crossing segments", false),
        ("chain, unconstrained edges", "chain", true),
        ("crossing, unconstrained edges", "crossing segments", true),
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(3, build_cap(atlas, kind)),
            |n, rng| {
                let n = n as usize;
                let g = pslg(shape, n, tied_constraints(shape, n), rng);
                cdt::constrained_delaunay(&STRICT, &g.points, &g.constraints)
                    .expect("constrained input")
                    .value
            },
            |t| {
                if unconstrained {
                    t.validate_unconstrained_edges_are_delaunay(&STRICT)
                } else {
                    t.validate(&STRICT)
                }
                .map(|_| t.triangles().len())
            },
        );
    }

    atlas.operation(
        "constrained",
        "f64::constrained_delaunay",
        "points",
        "Constrained Delaunay of f64 points lifted exactly (inside the timer): x-monotone chain (n/2 edges) and crossing segments (sqrt n).",
    );
    for kind in ["chain", "crossing segments"] {
        atlas.sweep(
            kind,
            &point_counts,
            |n, rng| {
                let n = n as usize;
                let g = pslg(kind, n, tied_constraints(kind, n), rng);
                (to_f64(&g.ints), g.constraints)
            },
            |(p, c)| meshed(hypertri::f64::constrained_delaunay(&APPROX, p, c)),
        );
    }
}

/// Measure exhaustive simplex decisions, circuit rewrites and validation of prebuilt cell data.
fn dimensional(atlas: &mut Atlas) {
    let small = ladder(4, 96, 12);

    atlas.operation(
        "nd",
        "nd::delaunay_complex",
        "points",
        "Exhaustive D-dimensional Delaunay oracle: every (d+1)-subset gets an exact orientation and empty-sphere test (O(n^(d+2)) predicates). The 2D circle kind is exactly cospherical, so every triangle passes.",
    );
    for kind in ["2D uniform", "3D uniform", "4D uniform", "2D circle"] {
        atlas.sweep(
            kind,
            &small,
            |n, rng| nd_points(kind, n as usize, rng),
            |p| meshed(nd::delaunay_complex(&APPROX, p)),
        );
    }
    atlas.fuzz(
        "random dimension 2-4",
        &ladder(4, 24, 6),
        |n, rng| {
            let kind = ["2D uniform", "3D uniform", "4D uniform"][rng.below(3) as usize];
            nd_points(kind, n as usize, rng)
        },
        |p| meshed(nd::delaunay_complex(&APPROX, p)),
    );

    atlas.operation(
        "nd",
        "DelaunayComplex::validate",
        "points",
        "Validate a Delaunay complex (affine independence and empty sphere for every cell against every point, plus pairwise duplicate checks). 2D complexes come from the incremental triangulator, 3D from the oracle; both are built outside the timer.",
    );
    for kind in ["2D uniform", "2D lattice", "3D uniform"] {
        let sizes = if kind == "3D uniform" {
            ladder(5, 24, 6)
        } else {
            powers_of_two(3, build_cap(atlas, kind))
        };
        atlas.sweep(
            kind,
            &sizes,
            |n, rng| {
                let n = n as usize;
                match kind {
                    "2D uniform" => complex_2d(&lift(&points_of("uniform", n, rng))),
                    "2D lattice" => complex_2d(&lift(&points_of("lattice", n, rng))),
                    _ => {
                        nd::delaunay_complex(&STRICT, &uniform_d(3, n, rng))
                            .unwrap()
                            .value
                    }
                }
            },
            |c| c.validate(&STRICT).map(|_| c.cells().len()),
        );
    }

    atlas.operation(
        "nd",
        "DelaunayComplex::insert_point_oracle",
        "points in the complex",
        "Insert one point into a Delaunay complex: validation, exact conflict cells, then an exhaustive oracle rebuild.",
    );
    for kind in ["2D uniform", "3D uniform"] {
        atlas.sweep(
            kind,
            &small,
            |n, rng| {
                let dimension = if kind == "2D uniform" { 2 } else { 3 };
                let mut points = uniform_d(dimension, n as usize + 1, rng);
                let extra = points.pop().unwrap();
                let complex = nd::delaunay_complex(&STRICT, &points).unwrap().value;
                (complex, extra)
            },
            |(complex, extra)| meshed(complex.insert_point_oracle(&STRICT, extra.clone())),
        );
    }

    atlas.operation(
        "nd",
        "DelaunayComplex::validate_bistellar_flip",
        "points in the complex",
        "Validate the local star, affine circuit partition and replacement empty circles for a 2-2 flip. On a lattice the flipped cell is cocircular (legal); on uniform points a convex noncocircular quadrilateral is selected and the flip is blocked by Delaunay legality (a successful 'blocked' report).",
    );
    for (kind, lattice) in [
        ("2D lattice (legal flip)", true),
        ("2D uniform (blocked flip)", false),
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(3, build_cap(atlas, kind)),
            |n, rng| flip_fixture(lattice, n as usize, rng),
            |input| check_flip(input, !lattice),
        );
    }

    atlas.operation(
        "nd",
        "DelaunayComplex::flip_oracle",
        "points in the complex",
        "Apply a legal 2-2 flip on a lattice complex and re-validate the whole result (O(cells * n)).",
    );
    atlas.sweep(
        "2D lattice (legal flip)",
        &powers_of_two(3, build_cap(atlas, "lattice")),
        |n, rng| flip_fixture(true, n as usize, rng),
        |input| {
            meshed(
                input
                    .as_ref()
                    .map_err(Clone::clone)
                    .and_then(|(complex, flip)| complex.flip_oracle(&STRICT, flip)),
            )
        },
    );

    let tds_kinds = ["uniform", "lattice", "circle"];
    // The same TDS inputs serve every TDS operation; build each once.
    let mut tds_cache: HashMap<(&str, u64), TriangulationDataStructureD> = HashMap::new();
    let tds_seed = atlas.rng("TDS input", "point count").next_u64();
    let mut tds = |kind: &'static str, n: f64| {
        tds_cache
            .entry((kind, n as u64))
            .or_insert_with(|| {
                tds_2d(&lift(&points_of(
                    kind,
                    n as usize,
                    &mut Rng::new(tds_seed ^ n.to_bits()),
                )))
            })
            .clone()
    };
    atlas.operation(
        "nd",
        "TDS validate_combinatorial_report",
        "points",
        "Combinatorial validation of a 2D triangulation data structure (arity, reciprocal neighbours, facet degrees) built from a Delaunay triangulation outside the timer.",
    );
    for kind in tds_kinds {
        atlas.sweep(
            kind,
            &powers_of_two(3, build_cap(atlas, kind)),
            |n, _| tds(kind, n),
            |tds| tds.validate_combinatorial_report().is_valid(),
        );
    }
    atlas.operation(
        "nd",
        "TDS validate_manifold_report",
        "points",
        "Finite-facet manifold validation (facet incidences and induced orientations) of a 2D TDS.",
    );
    for kind in tds_kinds {
        atlas.sweep(
            kind,
            &powers_of_two(3, build_cap(atlas, kind)),
            |n, _| tds(kind, n),
            |tds| {
                tds.validate_manifold_report(TdsBoundaryPolicyD::AllowBoundary)
                    .is_valid()
            },
        );
    }
    atlas.operation(
        "nd",
        "TDS validate_geometric_report",
        "points",
        "Geometric validation of a 2D TDS: exact orientation of every finite cell and cospherical boundary counts.",
    );
    for kind in tds_kinds {
        atlas.sweep(
            kind,
            &powers_of_two(3, build_cap(atlas, kind)),
            |n, _| tds(kind, n),
            |tds| tds.validate_geometric_report(&STRICT).value.is_valid(),
        );
    }
    atlas.operation(
        "nd",
        "TriangulationD::new",
        "points",
        "Wrap a TDS as a triangulation (combinatorial validation); the TDS clone is inside the timer.",
    );
    atlas.sweep(
        "uniform",
        &powers_of_two(3, build_cap(atlas, "uniform")),
        |n, _| tds("uniform", n),
        |tds| TriangulationD::new(tds.clone()).map(|t| t.tds().cells().len()),
    );
}

/// Check measured outcomes and fixture cardinalities independently of adaptive timing.
#[cfg(test)]
mod tests {
    use super::*;
    use perf_atlas::Outcome;

    /// Both expected verdicts must be observed; a structural failure is a third outcome.
    #[test]
    fn flip_series_require_the_named_decision() {
        for lattice in [false, true] {
            let fixture = flip_fixture(lattice, 16, &mut Rng::new(7));
            let report = check_flip(&fixture, !lattice).unwrap();
            assert_eq!(report.is_valid(), lattice);
            assert_eq!(report.blocks_delaunay(), !lattice);
            assert!(check_flip(&fixture, lattice).is_err());
            let (complex, _) = fixture.unwrap();
            assert!(check_flip(&Ok((complex, BistellarFlipD::new(vec![], vec![]))), true).is_err());
        }
    }

    /// Exact rational coordinates stay certified; the unresolved angle identity requires
    /// the configured terminal. A mismatched receipt must fail even if triangles exist.
    #[test]
    fn mesh_outcomes_check_consumed_policy() {
        let mut points = lift(&points_of("lattice", 8, &mut Rng::new(1)));
        let exact = cdt::delaunay(&APPROX, &points);
        assert!(meshed(exact.clone()).succeeded());
        assert!(!measured_mesh(exact, TriangulationCertainty::Approximate512Consumed).succeeded());
        points[0].x = &points[0].x + &hidden_zero();
        assert!(matches!(
            cdt::delaunay(&STRICT, &points),
            Err(hypertri::Error::PredicateUndecided { .. })
        ));
        let approximate = cdt::delaunay(&APPROX, &points);
        assert!(!meshed(approximate.clone()).succeeded());
        assert!(
            measured_mesh(approximate, TriangulationCertainty::Approximate512Consumed).succeeded()
        );
    }

    /// Every square-ring site is on the promised boundary even when four does not divide n.
    #[test]
    fn boundary_fixture_retains_requested_count() {
        for n in 4..24 {
            let sites = polygon_ints("collinear square", n, &mut Rng::new(1));
            assert_eq!(sites.len(), n);
            assert_eq!(sites.iter().collect::<HashSet<_>>().len(), n);
            for (x, y) in sites {
                assert!(x == 0 || x == FRAME || y == 0 || y == FRAME);
            }
        }
    }

    /// The densest feasible sample includes every pair once; oversized requests
    /// cannot produce measurements labeled with the unattainable edge count.
    #[test]
    fn edge_counts_match_graph_capacity() {
        let mut rng = Rng::new(7);
        for request in [119, 120, 121, 256] {
            let g = pslg("crossing segments", 16, request, &mut rng);
            assert_eq!(g.constraints.len(), request.min(120));
            let edges = g
                .constraints
                .iter()
                .map(|c| (c.from.min(c.to), c.from.max(c.to)))
                .collect::<HashSet<_>>();
            assert_eq!(edges.len(), g.constraints.len());
        }
    }
}
