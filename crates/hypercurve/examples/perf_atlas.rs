//! Performance atlas for Hypercurve: exact planar curve construction,
//! evaluation, bounds, curve/curve intersection, parameter location,
//! offsets, region arrangements and Booleans, spline editing, flattening and
//! SVG exchange, across curve families, coordinate representations and sizes,
//! curve degree, near-tangency, intersection multiplicity, offset distance
//! relative to curvature and rational weight magnitude. Run through
//! `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hypercurve --all-features --example perf_atlas -- --out atlas.json`.
//!
//! Placement axes specify the bit width of generated integer inputs before
//! arithmetic and reduction. Rational and irrational frames are unit rotations
//! with rational translations. Integer frames also scale lengths by the sum of
//! two squares, so curvature scales inversely. Rational template coordinates
//! can remain rational under an integer frame.
//!
//! Cold callbacks include construction. Prebuilt recipes construct operands
//! outside the timed callback. The harness regenerates these inputs for each
//! call, so reuse of a prior query's object-local cache is not assured.
//!
//! Guarded callbacks use strict predicates and unlimited instrumented work
//! counts. A worker requests cancellation at twice the single-call ceiling.
//! Cancellation takes effect at a checked stage. Setup and unguarded operations
//! can overrun the ceiling. If a host cannot start the worker, guarded calls
//! report that limitation. A failed probe can still have a timing.
//!
//! Resource runs count contact, overlap and collapsed-image records, region
//! boundary fragments, spline controls, or the explicitly named output count.
//! Scalar depth and bit width concern stored coordinates available to the reader.
//! A finite display probe of a selected point can use its enclosure.
#[cfg(feature = "svg")]
#[path = "perf_atlas/svg.rs"]
mod svg;

use std::f64::consts::PI;
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

use hypercurve::{
    BezierFlatteningOptions, BooleanOp, BulgeVertex2, CancellationToken, CircularArc2, Contour2,
    CubicBezier2, Curve2, CurveGeometry2, CurveIntersectionResult2, CurveParameter2,
    CurveParameterRange2, CurvePath2, CurvePoint2, CurvePointLocations2, CurveRegion2,
    CurveString2, FillRule, FiniteProjectionOptions, LineSeg2, MarchingSquaresGrid, NurbsCurve2,
    OffsetCap, OffsetCornerStyle2, Point2, PolynomialSplineCurve2, PredicatePolicy,
    QuadraticBezier2, Rational, RationalBezier2, RationalQuadraticBezier2, Real, Segment2,
    WorkBudget, evaluate_with_cancellable_budget, marching_squares,
};
use num::{BigInt, BigUint};
use perf_atlas::{Atlas, Rng, Shaped, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

// ---------------------------------------------------------------------------
// Watchdog and budgeted evaluation.

/// Current serial callback deadline and cooperative cancellation flag.
static WATCH: Mutex<Option<(Instant, CancellationToken)>> = Mutex::new(None);
/// Startup result of the watchdog used by guarded geometry callbacks.
static LIMIT: OnceLock<Result<Duration, std::io::Error>> = OnceLock::new();

/// Atlas completion or the kernel, setup or workload diagnostic that prevented it.
type Sample<T> = Result<T, Box<dyn std::error::Error>>;

/// Run the atlas with a polling worker. Dropping its channel on return or unwind
/// wakes it for the scoped join. Threadless hosts can still run unguarded series.
fn with_watchdog(run: impl FnOnce(std::io::Result<()>)) {
    std::thread::scope(|scope| {
        let (stop, running) = std::sync::mpsc::channel::<()>();
        let worker = std::thread::Builder::new().spawn_scoped(scope, move || {
            while let Err(std::sync::mpsc::RecvTimeoutError::Timeout) =
                running.recv_timeout(Duration::from_millis(2))
            {
                if let Some((deadline, token)) = WATCH.lock().unwrap().as_ref()
                    && Instant::now() >= *deadline
                {
                    token.cancel();
                }
            }
        });
        run(worker.map(|_| ()));
        drop(stop);
    });
}

/// Disarm the token on normal completion and when the harness catches a panic.
struct WatchRegistration;
impl Drop for WatchRegistration {
    /// Release the shared token before the next serial measurement.
    fn drop(&mut self) {
        *WATCH.lock().unwrap() = None;
    }
}

/// Run with strict predicate certification and no instrumented unit ceiling.
/// A registered watchdog requests cancellation at the next checked stage.
/// Setup, uninstrumented arithmetic and elapsed time have no hard limit.
fn guarded<T, E: Into<Box<dyn std::error::Error>>>(
    work: impl FnOnce() -> Result<T, E>,
) -> Sample<T> {
    let token = CancellationToken::new();
    let _registration = if let Some(limit) = LIMIT.get() {
        let limit = limit
            .as_ref()
            .map_err(|e| format!("watchdog unavailable: {e}"))?;
        *WATCH.lock().unwrap() = Some((Instant::now() + *limit, token.clone()));
        Some(WatchRegistration)
    } else {
        None
    };
    evaluate_with_cancellable_budget(PredicatePolicy::STRICT, WorkBudget::UNLIMITED, &token, work)
        .result?
        .certified()
        .ok_or("uncertified predicate outcome")?
        .map_err(Into::into)
}

/// Borrow a validated prebuilt operand or report its construction failure.
fn prebuilt<T>(input: &Sample<T>) -> Sample<&T> {
    input
        .as_ref()
        .map_err(|e| format!("fixture construction: {e:?}").into())
}

// ---------------------------------------------------------------------------
// Exact numbers.

/// Draw a positive exact integer with max(bits,1) bits directly from little-endian limbs.
fn big(rng: &mut Rng, bits: u32) -> BigInt {
    BigInt::from(BigUint::new(rng.limbs(bits)))
}

/// Choose a sign for the sampled magnitude using the fixture RNG.
fn signed(rng: &mut Rng, value: BigInt) -> BigInt {
    if rng.coin() { -value } else { value }
}

/// Lift a signed machine integer to an exact rational template coordinate.
fn int(value: i64) -> Rational {
    Rational::new(value)
}

/// Construct an exact small ratio. Fixture denominators must be positive.
fn ratio(numerator: i64, denominator: u64) -> Rational {
    Rational::fraction(numerator, denominator).expect("nonzero denominator")
}

/// Divide a signed integer by the nonzero denominator magnitude used in a placement.
fn fraction(numerator: BigInt, denominator: &BigInt) -> Rational {
    Rational::from_bigint_fraction(numerator, denominator.magnitude().clone())
        .expect("nonzero denominator")
}

/// Divide independent signed-numerator and positive-denominator draws of the requested width. Reduction can shorten both.
fn random_rational(rng: &mut Rng, bits: u32) -> Rational {
    let numerator = big(rng, bits);
    let numerator = signed(rng, numerator);
    let denominator = big(rng, bits);
    fraction(numerator, &denominator)
}

/// Exact `2^exponent`.
fn pow2(exponent: i32) -> Rational {
    if exponent >= 0 {
        Rational::from_bigint(BigInt::from(1) << exponent as usize)
    } else {
        Rational::from_bigint_fraction(BigInt::from(1), BigUint::from(1u8) << (-exponent) as usize)
            .expect("nonzero denominator")
    }
}

/// A non-dyadic parameter in (0, 1) with about 30 bits.
fn unit_parameter(rng: &mut Rng) -> Rational {
    ratio(1 + rng.below(1_000_000_006) as i64, 1_000_000_007)
}

/// Lift an exact fixture rational into the scalar kernel without changing its value.
fn real(value: &Rational) -> Real {
    Real::new(value.clone())
}

/// Lift ordered knot or weight coefficients to exact real scalars.
fn reals(values: &[Rational]) -> Vec<Real> {
    values.iter().map(real).collect()
}

/// Probe both explicit coordinates or two enclosure extrema for a selected point.
/// The returned binary64 pair is only an evaluation sink.
fn force(point: &CurvePoint2) -> Sample<[f64; 2]> {
    if let Some(p) = point.coordinates() {
        return Ok([approximate(p.x())?, approximate(p.y())?]);
    }
    let bounds = point.bounds()?;
    Ok([approximate(bounds.min_x())?, approximate(bounds.max_y())?])
}

/// Request a finite display probe, retrying after exact downscaling of a
/// large value. These two scale conventions are used only to exercise evaluation.
fn approximate(value: &Real) -> Sample<f64> {
    value
        .to_f64_lossy()
        .filter(|v| v.is_finite())
        .or_else(|| {
            (value * &real(&pow2(-1200)))
                .to_f64_lossy()
                .filter(|v| v.is_finite())
        })
        .ok_or_else(|| "finite scalar probe unavailable".into())
}

// ---------------------------------------------------------------------------
// Coordinate representations.

/// Select the algebraic form of the placement coefficients.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Num {
    /// Scaled Pythagorean pair and integer translation.
    Integer,
    /// Unit Pythagorean pair and rational translation.
    Rational,
    /// Positive irrational sine and cosine and rational translation.
    Irrational,
}

/// Series labels paired with their exact placement constructions.
const NUMS: [(&str, Num); 3] = [
    ("integer", Num::Integer),
    ("rational", Num::Rational),
    ("irrational", Num::Irrational),
];

/// An exact similarity `p -> R p + t` placing a template shape. For
/// [`Num::Irrational`], `c` and `s` hold the squares of the rotation entries.
#[derive(Clone, Debug)]
struct Embed {
    /// Interpretation of the two stored rotation entries.
    num: Num,
    /// Cosine times scale, or its square in a radical placement.
    c: Rational,
    /// Sine times scale, or its square in a radical placement.
    s: Rational,
    /// Horizontal translation after rotation.
    tx: Rational,
    /// Vertical translation after rotation.
    ty: Rational,
    /// Factor by which the similarity scales lengths.
    scale: Rational,
}

impl Embed {
    /// Preserve template coordinates, directions and distances.
    fn identity() -> Self {
        Self {
            num: Num::Rational,
            c: int(1),
            s: int(0),
            tx: int(0),
            ty: int(0),
            scale: int(1),
        }
    }

    /// Build a positive-scale orientation-preserving similarity from the requested random input widths.
    fn random(num: Num, bits: u32, rng: &mut Rng) -> Self {
        let half = (bits / 2).max(1);
        match num {
            Num::Integer | Num::Rational => {
                let a = big(rng, half);
                let b = big(rng, half);
                let c = &a * &a - &b * &b;
                let s = BigInt::from(2) * &a * &b;
                let norm = &a * &a + &b * &b;
                if num == Num::Integer {
                    let tx = big(rng, bits);
                    let tx = signed(rng, tx);
                    let ty = big(rng, bits);
                    let ty = signed(rng, ty);
                    Self {
                        num,
                        c: Rational::from_bigint(c),
                        s: Rational::from_bigint(s),
                        tx: Rational::from_bigint(tx),
                        ty: Rational::from_bigint(ty),
                        scale: Rational::from_bigint(norm),
                    }
                } else {
                    Self {
                        num,
                        c: fraction(c, &norm),
                        s: fraction(s, &norm),
                        tx: random_rational(rng, bits),
                        ty: random_rational(rng, bits),
                        scale: int(1),
                    }
                }
            }
            Num::Irrational => {
                // For widths >= 2, p is odd and r is 2 modulo 4. Then
                // p/(p+r) is 3 modulo 4 in the odd-denominator rationals,
                // and r/(p+r) has odd 2-adic valuation. Neither is a square.
                // Width one gives the two radicands 1/2.
                let p = big(rng, bits) | BigInt::from(1u8);
                let raw = big(rng, bits);
                let r = if bits < 2 {
                    raw
                } else {
                    ((raw >> 2usize) << 2usize) + 2u8
                };
                let norm = &p + &r;
                Self {
                    num,
                    c: fraction(p, &norm),
                    s: fraction(r, &norm),
                    tx: random_rational(rng, bits),
                    ty: random_rational(rng, bits),
                    scale: int(1),
                }
            }
        }
    }

    /// Choose a unit Pythagorean rotation with rational translation.
    fn rational(bits: u32, rng: &mut Rng) -> Self {
        Self::random(Num::Rational, bits, rng)
    }

    /// Materialize the placement coefficients, taking positive square roots for the radical frame.
    fn frame(&self) -> Frame {
        let (c, s) = if self.num == Num::Irrational {
            (
                real(&self.c).sqrt().expect("positive"),
                real(&self.s).sqrt().expect("positive"),
            )
        } else {
            (real(&self.c), real(&self.s))
        };
        Frame {
            c,
            s,
            tx: real(&self.tx),
            ty: real(&self.ty),
        }
    }

    /// Apply the positive similarity scale to a template distance.
    fn length(&self, length: &Rational) -> Rational {
        length * &self.scale
    }
}

/// Real-valued rotation/scale and translation coefficients for one fixture placement.
struct Frame {
    /// First column horizontal component of the scaled rotation.
    c: Real,
    /// First column vertical component of the scaled rotation.
    s: Real,
    /// Horizontal translation in output coordinates.
    tx: Real,
    /// Vertical translation in output coordinates.
    ty: Real,
}

impl Frame {
    /// Apply the exact linear map (cx−sy, sx+cy) and add the translation.
    fn point(&self, p: &P) -> Point2 {
        let (x, y) = (real(&p.0), real(&p.1));
        let cx = &self.c * &x;
        let sy = &self.s * &y;
        let sx = &self.s * &x;
        let cy = &self.c * &y;
        let px = &(&cx - &sy) + &self.tx;
        let py = &(&sx + &cy) + &self.ty;
        Point2::new(px, py)
    }

    /// Transform a control net in its original order.
    fn points(&self, points: &[P]) -> Vec<Point2> {
        points.iter().map(|p| self.point(p)).collect()
    }
}

// ---------------------------------------------------------------------------
// Template shapes.

/// Two exact rational coordinates in the template frame.
type P = (Rational, Rational);

/// Create a rational template point from integer coordinates.
fn pt(x: i64, y: i64) -> P {
    (int(x), int(y))
}

/// Translate a template point by the two supplied exact rational offsets.
fn shift(p: &P, dx: &Rational, dy: &Rational) -> P {
    (&p.0 + dx, &p.1 + dy)
}

/// Authored control data for rebuilding one native curve in a selected frame.
#[derive(Clone, Debug)]
enum Shape {
    /// Straight segment.
    Line(
        /// Start point.
        P,
        /// End point.
        P,
    ),
    /// Circular arc from signed chord bulge.
    Arc(
        /// Start point.
        P,
        /// End point.
        P,
        /// Signed bulge.
        Rational,
    ),
    /// Circular arc selected by center and direction.
    ArcCenter(
        /// Start point.
        P,
        /// End point.
        P,
        /// Circle center.
        P,
        /// Clockwise traversal flag.
        bool,
    ),
    /// Polynomial quadratic Bézier.
    Quadratic(
        /// Three ordered Bernstein controls.
        [P; 3],
    ),
    /// Polynomial cubic Bézier.
    Cubic(
        /// Four ordered Bernstein controls.
        [P; 4],
    ),
    /// Rational quadratic Bézier.
    Conic(
        /// Three affine controls.
        [P; 3],
        /// Corresponding homogeneous weights.
        [Rational; 3],
    ),
    /// Arbitrary-degree rational Bézier.
    RationalBezier(
        /// Ordered affine controls.
        Vec<P>,
        /// Weight per control.
        Vec<Rational>,
    ),
    /// Polynomial B-spline.
    Spline(
        /// Polynomial degree.
        usize,
        /// Ordered de Boor controls.
        Vec<P>,
        /// Expanded knot vector.
        Vec<Rational>,
    ),
    /// Nonuniform rational B-spline.
    Nurbs(
        /// Rational span degree.
        usize,
        /// Ordered affine de Boor controls.
        Vec<P>,
        /// Weight per control.
        Vec<Rational>,
        /// Expanded knot vector.
        Vec<Rational>,
    ),
}

impl Shape {
    /// Construct the selected native family and preserve any validation failure.
    fn geometry(&self, f: &Frame) -> Sample<CurveGeometry2> {
        Ok(match self {
            Shape::Line(a, b) => CurveGeometry2::Line(LineSeg2::try_new(f.point(a), f.point(b))?),
            Shape::Arc(a, b, bulge) => CurveGeometry2::CircularArc(CircularArc2::from_bulge(
                f.point(a),
                f.point(b),
                real(bulge),
            )?),
            Shape::ArcCenter(a, b, c, clockwise) => CurveGeometry2::CircularArc(
                CircularArc2::try_from_center(f.point(a), f.point(b), f.point(c), *clockwise)?,
            ),
            Shape::Quadratic([a, b, c]) => CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(
                f.point(a),
                f.point(b),
                f.point(c),
            )),
            Shape::Cubic([a, b, c, d]) => CurveGeometry2::CubicBezier(CubicBezier2::new(
                f.point(a),
                f.point(b),
                f.point(c),
                f.point(d),
            )),
            Shape::Conic([a, b, c], [wa, wb, wc]) => {
                CurveGeometry2::RationalQuadraticBezier(RationalQuadraticBezier2::try_new(
                    f.point(a),
                    f.point(b),
                    f.point(c),
                    real(wa),
                    real(wb),
                    real(wc),
                )?)
            }
            Shape::RationalBezier(points, weights) => CurveGeometry2::RationalBezier(
                RationalBezier2::try_new(f.points(points), reals(weights))?,
            ),
            Shape::Spline(degree, points, knots) => CurveGeometry2::PolynomialBSpline(
                PolynomialSplineCurve2::try_new(*degree, f.points(points), reals(knots))?,
            ),
            Shape::Nurbs(degree, points, weights, knots) => CurveGeometry2::Nurbs(
                NurbsCurve2::try_new(*degree, f.points(points), reals(weights), reals(knots))?,
            ),
        })
    }

    /// Wrap validated geometry as an exact curve for public operations.
    fn curve(&self, f: &Frame) -> Sample<Curve2> {
        Ok(Curve2::try_from(self.geometry(f)?)?)
    }

    /// Construct a straight or circular contour segment and reject other templates.
    fn segment(&self, f: &Frame) -> Sample<Segment2> {
        match self.geometry(f)? {
            CurveGeometry2::Line(line) => Ok(Segment2::Line(line)),
            CurveGeometry2::CircularArc(arc) => Ok(Segment2::Arc(arc)),
            _ => Err("template is neither a line nor an arc".into()),
        }
    }

    /// Return a validated NURBS for the degree-elevation series.
    fn nurbs(&self, f: &Frame) -> Sample<NurbsCurve2> {
        match self.geometry(f)? {
            CurveGeometry2::Nurbs(nurbs) => Ok(nurbs),
            _ => Err("template is not a NURBS".into()),
        }
    }
}

/// Construct a unit knot vector with equally spaced spans and degree+1 copies of each end.
fn clamped(degree: usize, spans: usize) -> Vec<Rational> {
    let mut knots = vec![int(0); degree + 1];
    knots.extend((1..spans).map(|i| ratio(i as i64, spans as u64)));
    knots.extend(vec![int(1); degree + 1]);
    knots
}

/// An x-monotone cubic with controls on opposite sides of the endpoint chord.
fn s_cubic() -> Shape {
    Shape::Cubic([pt(-4, 0), pt(-1, 8), pt(1, -8), pt(4, 0)])
}

/// A second x-monotone cubic that crosses the S-shaped template.
fn wave_cubic() -> Shape {
    Shape::Cubic([pt(-4, 1), pt(-1, -3), pt(1, 3), pt(4, -1)])
}

/// A cubic with two distinct parameters at a self-intersection.
fn loop_cubic() -> Shape {
    Shape::Cubic([pt(-2, 0), pt(4, 4), pt(-4, 4), pt(2, 0)])
}

/// Weight the four S-shaped controls by 1, 2, 3 and 1.
fn rational_cubic() -> Shape {
    Shape::RationalBezier(
        vec![pt(-4, 0), pt(-1, 8), pt(1, -8), pt(4, 0)],
        vec![int(1), int(2), int(3), int(1)],
    )
}

/// Return the circular arc authored with bulge one half between opposite quadrant endpoints.
fn arc_family() -> Shape {
    Shape::Arc(pt(-4, -1), pt(4, 1), ratio(1, 2))
}

/// A cubic NURBS zigzag with `spans` spans and alternating weights.
fn nurbs_zigzag(spans: usize, sign: i64) -> Shape {
    let count = spans + 3;
    let points = (0..count)
        .map(|i| {
            let y = if i % 2 == 0 { 3 } else { -3 };
            pt(2 * i as i64 - count as i64, sign * y)
        })
        .collect();
    let weights = (0..count).map(|i| int(1 + (i % 2) as i64)).collect();
    Shape::Nurbs(3, points, weights, clamped(3, spans))
}

/// Draw the requested number of integer controls at x spacing two, alternating y = ±2.
fn zigzag_points(count: usize) -> Vec<P> {
    (0..count)
        .map(|i| pt(2 * i as i64 - count as i64, if i % 2 == 0 { 2 } else { -2 }))
        .collect()
}

/// Build a clamped one-span polynomial, weighted Bézier or four-span NURBS with the requested degree.
fn degree_shape(kind: &str, degree: usize) -> Shape {
    match kind {
        "Bézier (polynomial)" => {
            Shape::Spline(degree, zigzag_points(degree + 1), clamped(degree, 1))
        }
        "rational Bézier" => Shape::RationalBezier(
            zigzag_points(degree + 1),
            (0..=degree).map(|i| int(1 + (i % 3) as i64)).collect(),
        ),
        "NURBS" | "NURBS (4 spans)" => {
            let count = degree + 4;
            Shape::Nurbs(
                degree,
                zigzag_points(count),
                (0..count).map(|i| int(1 + (i % 2) as i64)).collect(),
                clamped(degree, 4),
            )
        }
        _ => unreachable!("unregistered degree family {kind}"),
    }
}

/// Registered families for the degree axis.
const DEGREE_KINDS: [&str; 3] = ["Bézier (polynomial)", "rational Bézier", "NURBS (4 spans)"];

/// Resolve a registered family to its fixed low-degree geometry.
fn family_shape(kind: &str) -> Shape {
    match kind {
        "line" => Shape::Line(pt(-4, -1), pt(4, 1)),
        "arc" => arc_family(),
        "cubic Bézier" => s_cubic(),
        "rational cubic" => rational_cubic(),
        "NURBS" => nurbs_zigzag(4, 1),
        _ => unreachable!("unregistered curve family {kind}"),
    }
}

/// Nonlinear families used for evaluation, location and finite projection.
const FAMILIES: [&str; 4] = ["arc", "cubic Bézier", "rational cubic", "NURBS"];

/// Cubic with a single minimum at the origin, y = x²/6 + x³/72 on [-6, 6];
/// radius of curvature 3 there.
fn valley_cubic() -> [P; 4] {
    [pt(-6, 3), pt(-2, 1), pt(2, -5), pt(6, 9)]
}

/// Bernstein controls of y = x^m over x in [-1, 1].
fn power_controls(m: usize, sign: i64) -> Vec<P> {
    (0..=m)
        .map(|i| {
            let x = ratio(2 * i as i64 - m as i64, m as u64);
            let y = if (m - i).is_multiple_of(2) {
                sign
            } else {
                -sign
            };
            (x, int(y))
        })
        .collect()
}

/// Vertices sampled at the given binary64 radius and rounded to integers, with
/// angular phase `phase` (in steps).
fn polygon(n: usize, phase: f64, radius: f64) -> Vec<P> {
    (0..n)
        .map(|i| {
            let theta = 2.0 * PI * (i as f64 + phase) / n as f64;
            pt(
                (radius * theta.cos()).round() as i64,
                (radius * theta.sin()).round() as i64,
            )
        })
        .collect()
}

/// Radius of the unrounded polygon templates in coordinate units.
const RADIUS: f64 = 16_777_216.0;

/// Close rounded polygon vertices with lines, fixed-bulge arcs, or rounded
/// quadratic/cubic controls. Rounding can change tangent continuity.
fn closed_loop(kind: &str, n: usize, phase: f64) -> Vec<Shape> {
    let vertices = polygon(n, phase, RADIUS);
    let half = PI / n as f64;
    (0..n)
        .map(|i| {
            let a = vertices[i].clone();
            let b = vertices[(i + 1) % n].clone();
            let mid = 2.0 * PI * (i as f64 + phase + 0.5) / n as f64;
            match kind {
                "lines" => Shape::Line(a, b),
                "arcs" => Shape::Arc(a, b, ratio(1, 8)),
                "quadratic Béziers" => {
                    let r = RADIUS / half.cos();
                    let c = pt(
                        (r * mid.cos()).round() as i64,
                        (r * mid.sin()).round() as i64,
                    );
                    Shape::Quadratic([a, c, b])
                }
                _ => {
                    let h = 4.0 / 3.0 * (half / 2.0).tan() * RADIUS;
                    let ta = 2.0 * PI * (i as f64 + phase) / n as f64;
                    let tb = 2.0 * PI * (i as f64 + 1.0 + phase) / n as f64;
                    let c1 = pt(
                        (RADIUS * ta.cos() - h * ta.sin()).round() as i64,
                        (RADIUS * ta.sin() + h * ta.cos()).round() as i64,
                    );
                    let c2 = pt(
                        (RADIUS * tb.cos() + h * tb.sin()).round() as i64,
                        (RADIUS * tb.sin() - h * tb.cos()).round() as i64,
                    );
                    Shape::Cubic([a, c1, c2, b])
                }
            }
        })
        .collect()
}

/// Closed-loop boundary families generated from the same rounded vertex recipe.
const LOOP_KINDS: [&str; 4] = ["lines", "arcs", "quadratic Béziers", "cubic Béziers"];

/// Admit a closed template path under the nonzero fill rule, retaining arrangement failures.
fn region_from(shapes: &[Shape], f: &Frame) -> Sample<CurveRegion2> {
    Ok(CurveRegion2::try_from_boundary_paths(
        &[path_from(shapes, f)?],
        FillRule::NonZero,
    )?)
}

/// Construct an ordered path of validated curves, checking connectivity at adjoining ends.
fn path_from(shapes: &[Shape], f: &Frame) -> Sample<CurvePath2> {
    let curves = shapes
        .iter()
        .map(|s| s.curve(f))
        .collect::<Sample<Vec<_>>>()?;
    Ok(CurvePath2::try_new(curves)?)
}

/// Star polygon {n/k} with k = n/2 - 1, whose edges cross O(n²) times.
fn star(n: usize) -> Vec<Shape> {
    let vertices = polygon(n, 0.0, RADIUS);
    let step = (n / 2).saturating_sub(1).max(1);
    (0..n)
        .map(|i| {
            Shape::Line(
                vertices[(i * step) % n].clone(),
                vertices[((i + 1) * step) % n].clone(),
            )
        })
        .collect()
}

/// Star-shaped random polygon with radii in [R/2, R].
fn random_polygon(n: usize, rng: &mut Rng, dx: i64) -> Vec<Shape> {
    let vertices: Vec<P> = (0..n)
        .map(|i| {
            let theta = 2.0 * PI * i as f64 / n as f64;
            let r = RADIUS * (0.5 + 0.5 * rng.unit());
            pt(
                (r * theta.cos()).round() as i64 + dx,
                (r * theta.sin()).round() as i64,
            )
        })
        .collect();
    (0..n)
        .map(|i| Shape::Line(vertices[i].clone(), vertices[(i + 1) % n].clone()))
        .collect()
}

/// Create an open string of n alternating slopes with the given bulge on each segment.
fn zigzag_string(n: usize, inverted: bool, dy: i64, bulge: &Rational) -> Sample<CurveString2> {
    let vertices: Vec<BulgeVertex2> = (0..=n)
        .map(|i| {
            let up = (i % 2 == 1) != inverted;
            BulgeVertex2::new(
                Point2::new(Real::from(i as i32), Real::from(dy as i32 + i32::from(up))),
                real(bulge),
            )
        })
        .collect();
    Ok(CurveString2::from_bulge_vertices(&vertices)?)
}

// ---------------------------------------------------------------------------
// Result shapes for resource atlases. Readers run after the measured call.

/// Take independent maxima of scalar node count, depth and stored payload bits.
/// Decline shape when any individual traversal exceeds its node cap.
fn reals_shape<'a>(values: impl IntoIterator<Item = &'a Real>) -> Option<perf_atlas::Shape> {
    perf_atlas::Shape::from_scalars(values, 1 << 20, perf_atlas::ScalarNodes::Maximum)
}

/// Coordinates of a point given by coordinates (none for implicit points).
fn point_reals(point: &CurvePoint2) -> impl Iterator<Item = &Real> {
    point.coordinates().into_iter().flat_map(|p| [p.x(), p.y()])
}

/// An evaluated point, forced inside the call: its coordinates' expression size.
fn point_shaped(point: Sample<CurvePoint2>) -> Shaped<Sample<CurvePoint2>> {
    let point = point.and_then(|p| {
        std::hint::black_box(force(&p)?);
        Ok(p)
    });
    Shaped::new(point, |p| {
        let coordinates = p.as_ref().ok()?.coordinates()?;
        reals_shape([coordinates.x(), coordinates.y()])
    })
}

/// Count isolated contacts, overlaps and collapsed-image parameter components.
/// Measure explicit point coordinates of the isolated and collapsed images.
fn intersection_shaped(
    result: Sample<CurveIntersectionResult2>,
) -> Shaped<Sample<CurveIntersectionResult2>> {
    let result = result.and_then(|r| {
        if let Some(blocker) = r.blockers().first() {
            Err(format!(
                "{} blocked span pairs; first {blocker:?}",
                r.blockers().len()
            )
            .into())
        } else {
            Ok(r)
        }
    });
    Shaped::new(result, |r| {
        let r = r.as_ref().ok()?;
        Some(perf_atlas::Shape {
            nodes: (r.contacts().len() + r.overlaps().len() + r.parameter_components().len())
                as u64,
            ..reals_shape(
                r.contacts()
                    .iter()
                    .map(|c| c.point())
                    .chain(r.parameter_components().iter().map(|c| c.point()))
                    .flat_map(point_reals),
            )?
        })
    })
}

/// `nodes`: boundary fragments over every loop of the region.
fn region_shaped(region: Sample<CurveRegion2>) -> Shaped<Sample<CurveRegion2>> {
    Shaped::new(region, |r| {
        r.as_ref().ok().map(|r| perf_atlas::Shape {
            nodes: r.boundary_loops().iter().map(|l| l.len() as u64).sum(),
            ..perf_atlas::Shape::default()
        })
    })
}

/// A count already computed by the call (pieces, events, points): `nodes`.
fn counted(count: Sample<usize>) -> Shaped<Sample<usize>> {
    Shaped::new(count, |c| {
        c.as_ref().ok().map(|&n| perf_atlas::Shape {
            nodes: n as u64,
            ..perf_atlas::Shape::default()
        })
    })
}

/// `nodes`: control points; `depth`, `bits`: the largest stored weight, knot
/// or affine or homogeneous control coordinate. A blocked projection
/// withholds the shape. A zero weight leaves the homogeneous row available.
fn nurbs_shape(n: &NurbsCurve2) -> Option<perf_atlas::Shape> {
    let affine = n.affine_control_points().ok()?.unwrap_or(&[]);
    Some(perf_atlas::Shape {
        nodes: n.weights().len() as u64,
        ..reals_shape(
            n.homogeneous_controls()
                .iter()
                .flat_map(|p| [p.x(), p.y(), p.weight()])
                .chain(n.knots())
                .chain(affine.iter().flat_map(|p| [p.x(), p.y()])),
        )?
    })
}

/// Count polynomial controls and measure both knots and explicit control coordinates.
fn spline_shape(s: &PolynomialSplineCurve2) -> Option<perf_atlas::Shape> {
    Some(perf_atlas::Shape {
        nodes: s.control_points().len() as u64,
        ..reals_shape(
            s.knots()
                .iter()
                .chain(s.control_points().iter().flat_map(|p| [p.x(), p.y()])),
        )?
    })
}

/// A spline result of either family, kept for its shape.
enum Spline {
    /// Rational spline after knot insertion, elevation or interpolation.
    Nurbs(
        /// Retained curve for the deferred control-net reader.
        NurbsCurve2,
    ),
    /// Polynomial spline after exact knot insertion.
    Polynomial(
        /// Retained curve for the deferred control-net reader.
        PolynomialSplineCurve2,
    ),
}

/// Defer measurement of the retained spline until the resource reader runs.
fn spline_shaped(spline: Sample<Spline>) -> Shaped<Sample<Spline>> {
    Shaped::new(spline, |s| {
        s.as_ref().ok().and_then(|s| match s {
            Spline::Nurbs(n) => nurbs_shape(n),
            Spline::Polynomial(p) => spline_shape(p),
        })
    })
}

/// Intersect both authored templates in one exact frame under the strict measurement guard.
fn intersect(a: &Shape, b: &Shape, embed: &Embed) -> Shaped<Sample<CurveIntersectionResult2>> {
    let f = embed.frame();
    intersection_shaped(guarded(|| -> Sample<_> {
        Ok(a.curve(&f)?.intersect_curve(&b.curve(&f)?)?)
    }))
}

/// Fixed isolated-contact recipes must return the advertised count, with no
/// overlaps or continuous parameter components. Preserve any prior kernel error.
fn expect_isolated(
    mut report: Shaped<Sample<CurveIntersectionResult2>>,
    count: usize,
) -> Shaped<Sample<CurveIntersectionResult2>> {
    if let Ok(r) = &report.value
        && (r.contacts().len() != count
            || !r.overlaps().is_empty()
            || !r.parameter_components().is_empty())
    {
        report.value = Err(format!("expected {count} isolated contacts; got {} contacts, {} overlaps and {} collapsed components",
            r.contacts().len(), r.overlaps().len(), r.parameter_components().len()).into());
    }
    report
}

/// Keep the complete parameter locus, requiring presence or absence as specified by the fixture.
fn locations(
    curve: &Curve2,
    point: &CurvePoint2,
    expect_present: bool,
) -> Sample<CurvePointLocations2> {
    let locus = curve.point_locations(point)?;
    let present = match &locus {
        CurvePointLocations2::EntireCurve => true,
        CurvePointLocations2::Locations(found) => !found.is_empty(),
        CurvePointLocations2::Components(found) => !found.is_empty(),
    };
    if present == expect_present {
        Ok(locus)
    } else {
        Err("point preimage disagrees with fixture membership".into())
    }
}

/// Evaluate at t. Copy explicit coordinates into a new point when available,
/// otherwise retain the selected point and its construction evidence.
fn on_curve(curve: &Curve2, t: &Rational) -> Sample<CurvePoint2> {
    let point = curve.point_at(&CurveParameter2::from(real(t)))?;
    Ok(match point.coordinates() {
        Some(p) => CurvePoint2::from(p.clone()),
        None => point,
    })
}

/// Use the exact unrounded rational as the source parameter.
fn parameter(t: &Rational) -> CurveParameter2 {
    CurveParameter2::from(real(t))
}

// ---------------------------------------------------------------------------

/// Register the CLI-selected atlas workloads and write the timing or resource report.
fn main() {
    let mut atlas = Atlas::from_args("hypercurve");
    with_watchdog(|worker| {
        LIMIT
            .set(worker.map(|()| atlas.config().single_ceiling * 2))
            .expect("one atlas run");
        let bits = powers_of_two(0, 10);
        let few_bits = powers_of_two(0, 8);
        let degrees: Vec<f64> = [1, 2, 3, 4, 5, 6, 8, 10, 12, 16, 20, 24, 32]
            .map(f64::from)
            .to_vec();
        let segments = powers_of_two(2, 10);

        construction(&mut atlas, &bits, &degrees);
        evaluation(&mut atlas, &bits, &degrees);
        intersection(&mut atlas, &bits, &few_bits);
        location(&mut atlas, &bits, &degrees);
        offsets(&mut atlas, &segments);
        regions(&mut atlas, &segments);
        weights(&mut atlas);
        splines(&mut atlas, &degrees);
        projection(&mut atlas);
        #[cfg(feature = "svg")]
        svg::register(&mut atlas, &segments);
        atlas.finish();
    });
}

/// Benchmark native construction as placement input width and polynomial degree vary.
fn construction(atlas: &mut Atlas, bits: &[f64], degrees: &[f64]) {
    atlas.operation(
        "construction",
        "construct and validate",
        "coordinate bits",
        "Build exact points from rationals and construct a validated Curve2 (cold); these series time representative constructors.",
    );
    for kind in ["line", "arc", "cubic Bézier", "NURBS"] {
        let shape = family_shape(kind);
        atlas.sweep(
            kind,
            bits,
            |m, rng| Embed::rational(m as u32, rng),
            |embed| shape.curve(&embed.frame()),
        );
    }
    atlas.fuzz(
        "mixed family and representation",
        &powers_of_two(0, 8),
        |m, rng| {
            let kind =
                ["line", "arc", "cubic Bézier", "rational cubic", "NURBS"][rng.below(5) as usize];
            let num = NUMS[rng.below(3) as usize].1;
            let size = rng.range(1, m as i64) as u32;
            (family_shape(kind), Embed::random(num, size, rng))
        },
        |(shape, embed)| shape.curve(&embed.frame()),
    );

    atlas.operation(
        "construction",
        "construct by degree",
        "curve degree",
        "Construct and validate a zigzag curve of growing degree with 16-bit rational coordinates (NURBS: 4 spans, clamped knots).",
    );
    for kind in DEGREE_KINDS {
        atlas.sweep(
            kind,
            degrees,
            |d, rng| (degree_shape(kind, d as usize), Embed::rational(16, rng)),
            |(shape, embed)| shape.curve(&embed.frame()),
        );
    }
}

/// Measure evaluation, derivatives, bounds and subdivision of authored curves.
fn evaluation(atlas: &mut Atlas, bits: &[f64], degrees: &[f64]) {
    let prebuilt_point = |shape: &Shape, embed: &Embed, rng: &mut Rng| {
        let curve = shape.curve(&embed.frame());
        (curve, parameter(&unit_parameter(rng)))
    };

    atlas.operation(
        "evaluation",
        "point_at by representation",
        "coordinate bits",
        "Evaluate a prebuilt cubic Bézier at a 30-bit rational parameter and probe its coordinates or selected enclosure in binary64.",
    );
    for (kind, num) in NUMS {
        atlas.sweep(
            kind,
            bits,
            |m, rng| prebuilt_point(&s_cubic(), &Embed::random(num, m as u32, rng), rng),
            |(curve, t)| point_shaped(prebuilt(curve).and_then(|curve| Ok(curve.point_at(t)?))),
        );
    }

    atlas.operation(
        "evaluation",
        "point_at by family",
        "coordinate bits",
        "Evaluate a prebuilt curve with rational placements at a 30-bit rational parameter and approximate the point to f64.",
    );
    for kind in FAMILIES {
        atlas.sweep(
            kind,
            bits,
            |m, rng| prebuilt_point(&family_shape(kind), &Embed::rational(m as u32, rng), rng),
            |(curve, t)| point_shaped(prebuilt(curve).and_then(|curve| Ok(curve.point_at(t)?))),
        );
    }
    atlas.fuzz(
        "random family, representation and parameter",
        &powers_of_two(0, 8),
        |m, rng| {
            let kind = FAMILIES[rng.below(4) as usize];
            let num = NUMS[rng.below(3) as usize].1;
            let size = rng.range(1, m as i64) as u32;
            prebuilt_point(&family_shape(kind), &Embed::random(num, size, rng), rng)
        },
        |(curve, t)| point_shaped(prebuilt(curve).and_then(|curve| Ok(curve.point_at(t)?))),
    );

    atlas.operation(
        "evaluation",
        "point_at by degree",
        "curve degree",
        "Evaluate a prebuilt zigzag curve of growing degree (16-bit rational placement inputs) and approximate the point.",
    );
    for kind in DEGREE_KINDS {
        atlas.sweep(
            kind,
            degrees,
            |d, rng| {
                prebuilt_point(
                    &degree_shape(kind, d as usize),
                    &Embed::rational(16, rng),
                    rng,
                )
            },
            |(curve, t)| point_shaped(prebuilt(curve).and_then(|curve| Ok(curve.point_at(t)?))),
        );
    }
    atlas.grid(
        "NURBS (4 spans)",
        ("curve degree", &[1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0]),
        ("coordinate bits", &[1.0, 4.0, 16.0, 64.0, 256.0, 1024.0]),
        |d, b, rng| {
            prebuilt_point(
                &degree_shape("NURBS", d as usize),
                &Embed::rational(b as u32, rng),
                rng,
            )
        },
        |(curve, t)| point_shaped(prebuilt(curve).and_then(|curve| Ok(curve.point_at(t)?))),
    );

    atlas.operation(
        "evaluation",
        "derivative_at by degree",
        "curve degree",
        "First derivative of a prebuilt zigzag curve of growing degree at a 30-bit rational parameter, approximated to f64.",
    );
    for kind in DEGREE_KINDS {
        atlas.sweep(
            kind,
            degrees,
            |d, rng| {
                prebuilt_point(
                    &degree_shape(kind, d as usize),
                    &Embed::rational(16, rng),
                    rng,
                )
            },
            |(curve, t)| {
                let v = prebuilt(curve)?.derivative_at(t)?;
                let (dx, dy) = v
                    .represented_coordinates()
                    .ok_or("derivative has no represented coordinates")?;
                Ok::<_, Box<dyn std::error::Error>>([approximate(dx)?, approximate(dy)?])
            },
        );
    }

    atlas.operation(
        "bounds",
        "bounds (cold)",
        "coordinate bits",
        "Rebuild the curve and compute its cached conservative enclosure (the enclosure depends on the source family).",
    );
    for kind in FAMILIES {
        let shape = family_shape(kind);
        atlas.sweep(
            kind,
            bits,
            |m, rng| Embed::rational(m as u32, rng),
            |embed| {
                let curve = shape.curve(&embed.frame())?;
                let b = curve.bounds()?;
                Ok::<_, Box<dyn std::error::Error>>([
                    approximate(b.min_x())?,
                    approximate(b.max_y())?,
                ])
            },
        );
    }
    atlas.sweep(
        "cubic Bézier, irrational",
        bits,
        |m, rng| Embed::random(Num::Irrational, m as u32, rng),
        |embed| {
            let curve = s_cubic().curve(&embed.frame())?;
            let b = curve.bounds()?;
            Ok::<_, Box<dyn std::error::Error>>([approximate(b.min_x())?, approximate(b.max_y())?])
        },
    );

    atlas.operation(
        "subdivision",
        "split_at (cold)",
        "coordinate bits",
        "Rebuild the curve and split it exactly at a 30-bit rational parameter.",
    );
    for kind in FAMILIES {
        let shape = family_shape(kind);
        atlas.sweep(
            kind,
            bits,
            |m, rng| {
                (
                    Embed::rational(m as u32, rng),
                    parameter(&unit_parameter(rng)),
                )
            },
            |(embed, t)| {
                let curve = shape.curve(&embed.frame())?;
                curve
                    .split_at(t.clone())
                    .map_err(Box::<dyn std::error::Error>::from)
            },
        );
    }
}

/// Exercise family dispatch, small separations, contact order, self-contact and line/arc strings.
fn intersection(atlas: &mut Atlas, bits: &[f64], few_bits: &[f64]) {
    let pairs: [(&str, Shape, Shape); 4] = [
        ("line × cubic", Shape::Line(pt(-5, -1), pt(5, 1)), s_cubic()),
        ("cubic × cubic", s_cubic(), wave_cubic()),
        ("arc × cubic", arc_family(), s_cubic()),
        ("NURBS × NURBS", nurbs_zigzag(4, 1), nurbs_zigzag(3, -1)),
    ];
    atlas.operation(
        "intersection",
        "intersect_curve by family",
        "coordinate bits",
        "Exact contacts between two transversally crossing curves (cold), placed by a shared random rational similarity. Incomplete results (blockers) are errors.",
    );
    for (kind, a, b) in &pairs {
        atlas.sweep(
            kind,
            bits,
            |m, rng| Embed::rational(m as u32, rng),
            |embed| intersect(a, b, embed),
        );
    }
    atlas.fuzz(
        "random cubic pairs",
        &powers_of_two(0, 7),
        |m, rng| {
            let mut cubic = || {
                let mut p = || pt(rng.range(-8, 8), rng.range(-8, 8));
                Shape::Cubic([p(), p(), p(), p()])
            };
            let (a, b) = (cubic(), cubic());
            let size = rng.range(1, m as i64) as u32;
            (a, b, Embed::rational(size, rng))
        },
        |(a, b, embed)| intersect(a, b, embed),
    );

    atlas.operation(
        "intersection",
        "intersect_curve by representation",
        "coordinate bits",
        "Exact contacts between two crossing cubic Béziers (cold) under integer, rational and irrational placements.",
    );
    for (kind, num) in NUMS {
        atlas.sweep(
            kind,
            bits,
            |m, rng| Embed::random(num, m as u32, rng),
            |embed| intersect(&s_cubic(), &wave_cubic(), embed),
        );
    }

    // Near tangency: separations of 2^-k around a valley of curvature 1/3 at x=0.
    let valley = valley_cubic();
    let near = move |kind: &str, k: i32| {
        let eps = pow2(-k);
        let zero = int(0);
        let pair = match kind {
            "line × cubic, crossing (+2^-k)" => (
                Shape::Line((int(-7), eps.clone()), (int(7), eps)),
                Shape::Cubic(valley.clone()),
            ),
            "line × cubic, near miss (−2^-k)" => (
                Shape::Line((int(-7), &zero - &eps), (int(7), &zero - &eps)),
                Shape::Cubic(valley.clone()),
            ),
            "cubic × mirrored cubic, crossing" => {
                let mirrored = valley
                    .clone()
                    .map(|p| shift(&(p.0.clone(), &zero - &p.1), &zero, &eps));
                (Shape::Cubic(valley.clone()), Shape::Cubic(mirrored))
            }
            _ => {
                let cy = &int(2) + &eps;
                (
                    Shape::ArcCenter(pt(1, 0), pt(-1, 0), pt(0, 0), false),
                    Shape::ArcCenter(
                        (int(-1), cy.clone()),
                        (int(1), cy.clone()),
                        (int(0), cy),
                        false,
                    ),
                )
            }
        };
        let count = match kind {
            "line × cubic, near miss (−2^-k)" | "arc × arc, gap 2^-k" => 0,
            _ => 2,
        };
        (pair, count)
    };
    /// Crossing and separated pairs used around a nominal tangency.
    const NEAR_KINDS: [&str; 4] = [
        "line × cubic, crossing (+2^-k)",
        "line × cubic, near miss (−2^-k)",
        "cubic × mirrored cubic, crossing",
        "arc × arc, gap 2^-k",
    ];
    let separations = powers_of_two(0, 11);
    atlas.operation(
        "intersection",
        "near-tangency",
        "separation exponent k (gap 2^-k)",
        "Curves separated by 2^-k near a tangency (radius of curvature 3; unit circles): two crossings that merge as k grows, or a near miss that must be proven disjoint. Exact rational coordinates, cold.",
    );
    for kind in NEAR_KINDS {
        atlas.sweep(
            kind,
            &separations,
            |k, _| (near(kind, k as i32), Embed::identity()),
            |(((a, b), count), embed)| expect_isolated(intersect(a, b, embed), *count),
        );
    }
    atlas.fuzz(
        "line × cubic, random sign and jittered k",
        &separations,
        |k, rng| {
            let kind = NEAR_KINDS[rng.below(2) as usize];
            let k = (k * (0.75 + rng.unit() / 2.0)).round() as i32;
            (near(kind, k), Embed::identity())
        },
        |(((a, b), count), embed)| expect_isolated(intersect(a, b, embed), *count),
    );
    atlas.grid(
        "line × cubic, crossing (+2^-k)",
        (
            "separation exponent k",
            &[1.0, 4.0, 16.0, 64.0, 256.0, 1024.0],
        ),
        ("coordinate bits", few_bits),
        |k, b, rng| {
            (
                near("line × cubic, crossing (+2^-k)", k as i32),
                Embed::rational(b as u32, rng),
            )
        },
        |(((a, b), count), embed)| expect_isolated(intersect(a, b, embed), *count),
    );

    atlas.operation(
        "intersection",
        "intersection multiplicity",
        "contact multiplicity m",
        "Contact of order m at the origin: y=0 against y=x^m (degree-m Bézier) and y=x^m against y=−x^m. Exact rational coordinates, cold.",
    );
    let axis = Shape::Line(pt(-2, 0), pt(2, 0));
    let multiplicities: Vec<f64> = (1..=20).map(f64::from).collect();
    atlas.sweep(
        "line × x^m (polynomial Bézier)",
        &multiplicities,
        |m, _| {
            Shape::Spline(
                m as usize,
                power_controls(m as usize, 1),
                clamped(m as usize, 1),
            )
        },
        |curve| expect_isolated(intersect(&axis, curve, &Embed::identity()), 1),
    );
    atlas.sweep(
        "line × x^m (rational Bézier, unit weights)",
        &multiplicities,
        |m, _| Shape::RationalBezier(power_controls(m as usize, 1), vec![int(1); m as usize + 1]),
        |curve| expect_isolated(intersect(&axis, curve, &Embed::identity()), 1),
    );
    atlas.sweep(
        "x^m × −x^m (polynomial Béziers)",
        &multiplicities,
        |m, _| {
            let m = m as usize;
            (
                Shape::Spline(m, power_controls(m, 1), clamped(m, 1)),
                Shape::Spline(m, power_controls(m, -1), clamped(m, 1)),
            )
        },
        |(a, b)| expect_isolated(intersect(a, b, &Embed::identity()), 1),
    );

    atlas.operation(
        "intersection",
        "self_intersections",
        "coordinate bits",
        "Exact off-diagonal self-contacts of one curve (cold): a looped cubic, an S-shaped cubic without a loop and a looped rational cubic.",
    );
    let selves = [
        ("cubic with loop", loop_cubic()),
        ("S cubic, no loop", s_cubic()),
        (
            "rational cubic with loop",
            Shape::RationalBezier(
                vec![pt(-2, 0), pt(4, 4), pt(-4, 4), pt(2, 0)],
                vec![int(1), int(2), int(2), int(1)],
            ),
        ),
    ];
    for (kind, shape) in &selves {
        atlas.sweep(
            kind,
            bits,
            |m, rng| Embed::rational(m as u32, rng),
            |embed| {
                intersection_shaped(
                    shape
                        .curve(&embed.frame())
                        .and_then(|curve| guarded(|| curve.self_intersections())),
                )
            },
        );
    }

    atlas.operation(
        "intersection",
        "intersect_curve_string",
        "segments per string",
        "Line/arc strings of n segments (cold): separated zigzags, inverted zigzags crossing once per segment, and the same with arcs (bulge 1/4).",
    );
    let segments = powers_of_two(1, 10);
    for (kind, dy, bulge) in [
        ("separated line zigzags", 100, int(0)),
        ("crossing line zigzags", 0, int(0)),
        ("crossing arc zigzags", 0, ratio(1, 4)),
    ] {
        atlas.sweep(
            kind,
            &segments,
            |n, _| n as usize,
            |&n| {
                counted((|| {
                    let a = zigzag_string(n, false, 0, &bulge)?;
                    let b = zigzag_string(n, true, dy, &bulge)?;
                    guarded(|| a.intersect_curve_string(&b)).map(|r| r.len())
                })())
            },
        );
    }
}

/// Query full parameter preimages of source points and displaced points on x-monotone fixtures.
fn location(atlas: &mut Atlas, bits: &[f64], degrees: &[f64]) {
    let make = |shape: &Shape, embed: &Embed, rng: &mut Rng| -> Sample<_> {
        let curve = shape.curve(&embed.frame())?;
        let point = on_curve(&curve, &unit_parameter(rng))?;
        Ok((curve, point))
    };
    let found = |input: &Sample<(Curve2, CurvePoint2)>| {
        let (curve, point) = prebuilt(input)?;
        locations(curve, point, true)
    };

    atlas.operation(
        "parameter location",
        "point_locations by family",
        "coordinate bits",
        "Every exact parameter at which a prebuilt curve with rational placements passes through one of its points given by coordinates. An empty answer is an error.",
    );
    for kind in FAMILIES {
        atlas.sweep(
            kind,
            bits,
            |m, rng| make(&family_shape(kind), &Embed::rational(m as u32, rng), rng),
            found,
        );
    }
    atlas.fuzz(
        "random family and representation",
        &powers_of_two(0, 7),
        |m, rng| {
            let kind = FAMILIES[rng.below(4) as usize];
            let num = NUMS[rng.below(3) as usize].1;
            let size = rng.range(1, m as i64) as u32;
            make(&family_shape(kind), &Embed::random(num, size, rng), rng)
        },
        found,
    );

    atlas.operation(
        "parameter location",
        "point_locations by representation",
        "coordinate bits",
        "Locate an on-curve point of a prebuilt cubic Bézier under integer, rational and irrational placements.",
    );
    for (kind, num) in NUMS {
        atlas.sweep(
            kind,
            bits,
            |m, rng| make(&s_cubic(), &Embed::random(num, m as u32, rng), rng),
            found,
        );
    }

    atlas.operation(
        "parameter location",
        "point_locations by degree",
        "curve degree",
        "Locate an on-curve point of a prebuilt zigzag curve of growing degree (16-bit rational placement inputs).",
    );
    for kind in DEGREE_KINDS {
        atlas.sweep(
            kind,
            degrees,
            |d, rng| {
                make(
                    &degree_shape(kind, d as usize),
                    &Embed::rational(16, rng),
                    rng,
                )
            },
            found,
        );
    }

    atlas.operation(
        "parameter location",
        "point_locations near miss",
        "offset exponent k (point 2^-k off the curve)",
        "Locate a point displaced vertically by 2^-k from a prebuilt curve with rational placements; the exact answer is empty.",
    );
    for kind in ["cubic Bézier", "rational cubic", "NURBS"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 11),
            |k, rng| -> Sample<_> {
                let curve = family_shape(kind).curve(&Embed::identity().frame())?;
                let point = on_curve(&curve, &unit_parameter(rng))?;
                let p = point
                    .coordinates()
                    .ok_or("expected explicit fixture coordinates")?;
                let moved = Point2::new(p.x().clone(), p.y() + &real(&pow2(-(k as i32))));
                Ok((curve, CurvePoint2::from(moved)))
            },
            |input| {
                let (curve, point) = prebuilt(input)?;
                locations(curve, point, false)
            },
        );
    }
}

/// Round half-octave samples onto a 16-fractional-bit lattice before publishing
/// the axis. Every reported coordinate is exactly representable in binary64.
fn offset_ratios() -> Vec<f64> {
    (-12..=4)
        .map(|h| (2f64.powf(f64::from(h) / 2.0) * 65_536.0).round() / 65_536.0)
        .collect()
}

/// Use the nearest 2^-16 lattice point for a positive ratio or jittered fuzz input.
fn exact_ratio(r: f64) -> Rational {
    ratio((r * 65_536.0).round() as i64, 65_536)
}

/// Measure stationary parallels, regularized region offsets and strokes with explicit cap/join conventions.
fn offsets(atlas: &mut Atlas, segments: &[f64]) {
    let ratios = offset_ratios();
    atlas.operation(
        "offset",
        "Bézier parallel and cusp analysis",
        "offset distance / radius at the vertex",
        "Exact procedural parallel of a Bézier at distance d, then certified cusp isolation over the unit range. Distances use the radius at x=0. The quadratic has its minimum radius there. The cubic changes curvature sign at x=−4, so either normal side can have stationary offsets.",
    );
    let parabola = [pt(-2, 4), pt(0, -4), pt(2, 4)];
    let valley = valley_cubic();
    for (kind, rho, left) in [
        ("quadratic, concave side (ρ=1/2)", ratio(1, 2), true),
        ("cubic, left normal (ρ at x=0 is 3)", int(3), true),
        ("cubic, right normal (ρ at x=0 is 3)", int(3), false),
    ] {
        let parabola = parabola.clone();
        let valley = valley.clone();
        atlas.sweep(
            kind,
            &ratios,
            |r, _| &exact_ratio(r) * &rho,
            |d| {
                let f = Embed::identity().frame();
                let unit = CurveParameterRange2::unit();
                let distance = real(d);
                let cusps = guarded(|| -> Sample<_> {
                    let parallel = if kind.starts_with("quadratic") {
                        let [a, b, c] = &parabola;
                        QuadraticBezier2::new(f.point(a), f.point(b), f.point(c))
                            .parallel_left(distance)
                    } else {
                        let [a, b, c, e] = &valley;
                        let cubic =
                            CubicBezier2::new(f.point(a), f.point(b), f.point(c), f.point(e));
                        if left {
                            cubic.parallel_left(distance)
                        } else {
                            cubic.parallel_right(distance)
                        }
                    }?;
                    Ok(parallel.singularity_analysis(&unit)?)
                })
                .map(|analysis| analysis.parallel_cusps().len());
                counted(cusps)
            },
        );
    }

    // Regions for offsetting: parabolic cap {x² ≤ y ≤ 4} (ρ=1/2 at the vertex),
    // unit disk and square of inradius 1.
    let cap = vec![
        Shape::Quadratic([pt(-2, 4), pt(0, -4), pt(2, 4)]),
        Shape::Line(pt(2, 4), pt(-2, 4)),
    ];
    let disk = vec![
        Shape::Arc(pt(-1, 0), pt(1, 0), int(1)),
        Shape::Arc(pt(1, 0), pt(-1, 0), int(1)),
    ];
    let square = vec![
        Shape::Line(pt(-1, -1), pt(1, -1)),
        Shape::Line(pt(1, -1), pt(1, 1)),
        Shape::Line(pt(1, 1), pt(-1, 1)),
        Shape::Line(pt(-1, 1), pt(-1, -1)),
    ];
    let offset = |region: &Sample<CurveRegion2>,
                  distance: &Rational,
                  style: &OffsetCornerStyle2| {
        region_shaped(
            prebuilt(region).and_then(|region| guarded(|| region.offset(real(distance), style))),
        )
    };
    atlas.operation(
        "offset",
        "region offset by distance",
        "offset distance / feature size",
        "Exact regularized region offset of a prebuilt region (round joins unless noted). Feature size: radius of curvature 1/2 at the parabolic cap's vertex, the unit disk's radius, the square's inradius. Inward offsets collapse or develop trimmed cusps near ratio 1.",
    );
    let identity = Embed::identity();
    for (kind, shapes, size, sign, style) in [
        (
            "parabolic cap, inward",
            &cap,
            ratio(1, 2),
            -1,
            OffsetCornerStyle2::Round,
        ),
        (
            "parabolic cap, outward",
            &cap,
            ratio(1, 2),
            1,
            OffsetCornerStyle2::Round,
        ),
        (
            "unit disk, inward",
            &disk,
            int(1),
            -1,
            OffsetCornerStyle2::Round,
        ),
        (
            "square, inward (miter 4)",
            &square,
            int(1),
            -1,
            OffsetCornerStyle2::Miter {
                limit: Real::from(4),
            },
        ),
    ] {
        let region = region_from(shapes, &identity.frame());
        atlas.sweep(
            kind,
            &ratios,
            |r, _| &(&exact_ratio(r) * &size) * &int(sign),
            |d| offset(&region, d, &style),
        );
    }
    atlas.fuzz(
        "parabolic cap, random signed ratio",
        &ratios,
        |r, rng| {
            let jitter = 1.0 + (rng.unit() - 0.5) / 4.0;
            let sign = if rng.coin() { 1 } else { -1 };
            &(&exact_ratio(r * jitter) * &ratio(1, 2)) * &int(sign)
        },
        {
            let region = region_from(&cap, &identity.frame());
            move |d| offset(&region, d, &OffsetCornerStyle2::Round)
        },
    );

    atlas.operation(
        "offset",
        "region offset by representation",
        "coordinate bits",
        "Inward round offset of the parabolic cap by a quarter of its vertex radius of curvature, under integer, rational and irrational placements (prebuilt region).",
    );
    for (kind, num) in NUMS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 7),
            |m, rng| {
                let embed = Embed::random(num, m as u32, rng);
                let region = region_from(&cap, &embed.frame());
                let d = &int(0) - &embed.length(&ratio(1, 8));
                (region, d)
            },
            |(region, d)| offset(region, d, &OffsetCornerStyle2::Round),
        );
    }
    atlas.grid(
        "parabolic cap, inward",
        (
            "offset distance / radius of curvature",
            &[0.125, 0.5, 1.0, 2.0, 4.0],
        ),
        ("coordinate bits", &[1.0, 4.0, 16.0, 64.0]),
        |r, b, rng| {
            let embed = Embed::rational(b as u32, rng);
            let region = region_from(&cap, &embed.frame());
            let d = &int(0) - &embed.length(&(&exact_ratio(r) * &ratio(1, 2)));
            (region, d)
        },
        |(region, d)| offset(region, d, &OffsetCornerStyle2::Round),
    );

    atlas.operation(
        "offset",
        "stroke_path",
        "segments in the path",
        "Exact stroke region (half-width 1/4) of a prebuilt open zigzag line path with n segments and n−1 right-angle corners; overlapping joins go through the authoritative arrangement.",
    );
    for (kind, style, cap) in [
        (
            "round joins, round caps",
            OffsetCornerStyle2::Round,
            OffsetCap::Round,
        ),
        (
            "miter joins (limit 4), butt caps",
            OffsetCornerStyle2::Miter {
                limit: Real::from(4),
            },
            OffsetCap::Butt,
        ),
        (
            "bevel joins, square caps",
            OffsetCornerStyle2::Bevel,
            OffsetCap::Square,
        ),
    ] {
        atlas.sweep(
            kind,
            segments,
            |n, _| {
                let n = n as usize;
                let shapes: Vec<Shape> = (0..n)
                    .map(|i| {
                        Shape::Line(
                            pt(i as i64, (i % 2) as i64),
                            pt(i as i64 + 1, ((i + 1) % 2) as i64),
                        )
                    })
                    .collect();
                path_from(&shapes, &Embed::identity().frame())
            },
            |path| {
                region_shaped(prebuilt(path).and_then(|path| {
                    guarded(|| CurveRegion2::stroke_path(path, real(&ratio(1, 4)), &style, cap))
                }))
            },
        );
    }
}

/// Register arrangement, regularized Boolean, classification, skeleton and sampled-field workloads.
fn regions(atlas: &mut Atlas, segments: &[f64]) {
    let identity = Embed::identity();
    atlas.operation(
        "regions",
        "region from boundary path",
        "boundary segments",
        "Arrange and regularize one closed boundary path (cold) into a CurveRegion2 under NonZero: convex polygons, a {n/(n/2−1)} star (a square at n=4) with O(n²) crossings, arc polygons and quadratic loops with rounded controls (vertex coordinates bounded by 2^24).",
    );
    for (kind, shapes) in [
        ("convex polygon (lines)", None),
        ("self-crossing star (lines)", Some("star")),
        ("arc polygon", Some("arcs")),
        ("quadratic Bézier loop", Some("quadratic Béziers")),
    ] {
        let frame_embed = identity.clone();
        atlas.sweep(
            kind,
            segments,
            |n, _| match shapes {
                None => closed_loop("lines", n as usize, 0.0),
                Some("star") => star(n as usize),
                Some(kind) => closed_loop(kind, n as usize, 0.0),
            },
            |shapes| {
                region_shaped((|| {
                    let f = frame_embed.frame();
                    let curves = shapes
                        .iter()
                        .map(|s| s.curve(&f))
                        .collect::<Sample<Vec<_>>>()?;
                    guarded(|| {
                        let path = CurvePath2::try_new(curves)?;
                        CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero)
                    })
                })())
            },
        );
    }

    let pair = |kind: &str, n: usize| {
        let f = Embed::identity().frame();
        (
            region_from(&closed_loop(kind, n, 0.0), &f),
            region_from(&closed_loop(kind, n, 0.5), &f),
        )
    };
    atlas.operation(
        "regions",
        "boolean union",
        "boundary segments per operand",
        "Regularized union of two prebuilt regions: an n-segment loop and a second loop built from independently rounded vertices at a half-step phase.",
    );
    for kind in LOOP_KINDS {
        atlas.sweep(
            kind,
            segments,
            |n, _| pair(kind, n as usize),
            |(a, b)| {
                region_shaped(guarded(|| -> Sample<_> {
                    Ok(prebuilt(a)?.boolean_region(prebuilt(b)?, BooleanOp::Union)?)
                }))
            },
        );
    }
    atlas.fuzz(
        "random star-shaped polygons",
        &powers_of_two(2, 7),
        |n, rng| {
            let f = Embed::identity().frame();
            let dx = (RADIUS * (rng.unit() - 0.5)) as i64;
            (
                region_from(&random_polygon(n as usize, rng, 0), &f),
                region_from(&random_polygon(n as usize, rng, dx), &f),
            )
        },
        |(a, b)| {
            region_shaped(guarded(|| -> Sample<_> {
                Ok(prebuilt(a)?.boolean_region(prebuilt(b)?, BooleanOp::Union)?)
            }))
        },
    );
    atlas.grid(
        "lines",
        ("first operand segments", &powers_of_two(2, 8)),
        ("second operand segments", &powers_of_two(2, 8)),
        |x, y, _| {
            let f = Embed::identity().frame();
            (
                region_from(&closed_loop("lines", x as usize, 0.0), &f),
                region_from(&closed_loop("lines", y as usize, 0.37), &f),
            )
        },
        |(a, b)| {
            region_shaped(guarded(|| -> Sample<_> {
                Ok(prebuilt(a)?.boolean_region(prebuilt(b)?, BooleanOp::Union)?)
            }))
        },
    );

    atlas.operation(
        "regions",
        "boolean all four (batched)",
        "boundary segments per operand",
        "Union, intersection, difference and xor of the same rotated pair from one shared evaluation.",
    );
    for kind in ["lines", "arcs", "cubic Béziers"] {
        atlas.sweep(
            kind,
            segments,
            |n, _| pair(kind, n as usize),
            |(a, b)| {
                let results =
                    guarded(|| -> Sample<_> { Ok(prebuilt(a)?.boolean_regions(prebuilt(b)?)?) });
                // `nodes`: boundary fragments of the largest of the four regions.
                Shaped::new(results, |r| {
                    r.as_ref().ok().map(|r| perf_atlas::Shape {
                        nodes: [r.union(), r.intersection(), r.difference(), r.xor()]
                            .iter()
                            .map(|region| {
                                region
                                    .boundary_loops()
                                    .iter()
                                    .map(|l| l.len() as u64)
                                    .sum::<u64>()
                            })
                            .max()
                            .unwrap_or(0),
                        ..perf_atlas::Shape::default()
                    })
                })
            },
        );
    }

    atlas.operation(
        "regions",
        "classify_point",
        "boundary segments",
        "Classify a random point against a prebuilt n-segment region.",
    );
    for kind in LOOP_KINDS {
        atlas.sweep(
            kind,
            segments,
            |n, rng| {
                let region = region_from(&closed_loop(kind, n as usize, 0.0), &identity.frame());
                let r = RADIUS as i64;
                let point = Point2::new(real(&int(rng.range(-r, r))), real(&int(rng.range(-r, r))));
                (region, CurvePoint2::from(point))
            },
            |(region, point)| prebuilt(region).and_then(|r| Ok(r.classify_point(point)?)),
        );
    }

    atlas.operation(
        "regions",
        "straight skeleton",
        "polygon edges",
        "Staged exact straight skeleton of a line contour (cold). Vertex trajectories and global contact events of an orthogonal comb (many reflex vertices), and the full skeleton of the comb and of a rounded regular polygon. The report retains a stage error or the blocker from an incomplete skeleton.",
    );
    let comb = |teeth: i64| -> Vec<P> {
        let width = 4 * teeth + 2;
        let height = 4 * teeth + 4;
        let mut points = vec![pt(0, 0), pt(width, 0), pt(width, height)];
        for tooth in (0..teeth).rev() {
            let right = 4 * tooth + 4;
            let left = 4 * tooth + 2;
            let depth = tooth + 1;
            points.extend([
                pt(right, height),
                pt(right, depth),
                pt(left, depth),
                pt(left, height),
            ]);
        }
        points.push(pt(0, height));
        points
    };
    /// Close the ordered polygon using validated straight segments for the skeleton stages.
    fn contour(points: &[P]) -> Sample<Contour2> {
        let f = Embed::identity().frame();
        let n = points.len();
        let segments = (0..n)
            .map(|i| Shape::Line(points[i].clone(), points[(i + 1) % n].clone()).segment(&f))
            .collect::<Sample<Vec<_>>>()?;
        Ok(Contour2::try_new(segments)?)
    }
    let full = |points: &Vec<P>| {
        counted(contour(points).and_then(|contour| {
            guarded(|| contour.straight_skeleton()).and_then(|r| {
                if let Some(blocker) = r.blocker() {
                    Err(format!("straight skeleton blocked: {blocker:?}").into())
                } else {
                    Ok(r.event_count())
                }
            })
        }))
    };
    let edges = powers_of_two(3, 9);
    atlas.sweep(
        "comb: vertex trajectories",
        &edges,
        |n, _| comb(((n as i64) - 4) / 4),
        |points| {
            counted(contour(points).and_then(|contour| {
                guarded(|| contour.straight_skeleton_vertex_trajectories()).map(|t| t.len())
            }))
        },
    );
    atlas.sweep(
        "comb: global contact events",
        &edges,
        |n, _| comb(((n as i64) - 4) / 4),
        |points| {
            counted(contour(points).and_then(|contour| {
                guarded(|| contour.straight_skeleton_global_contact_events()).map(|t| t.len())
            }))
        },
    );
    atlas.sweep(
        "comb: full skeleton",
        &edges,
        |n, _| comb(((n as i64) - 4) / 4),
        full,
    );
    atlas.sweep(
        "near-regular polygon: full skeleton",
        &edges,
        |n, _| polygon(n as usize, 0.0, RADIUS),
        full,
    );

    atlas.operation(
        "regions",
        "marching_squares",
        "grid samples per axis",
        "Piecewise-linear marching-squares region from n×n samples of x²+y²−r² (prebuilt samples): integer samples, and rational samples on a 1/3-scaled grid.",
    );
    for (kind, scale) in [
        ("disk, integer samples", int(1)),
        ("disk, rational samples", ratio(1, 3)),
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(2, 9),
            |n, _| {
                // Odd integers symmetric about 0; the disk of radius n-2 keeps
                // every boundary sample (|coordinate| = n-1, corner farther) outside.
                let n = n as i64;
                let at = |i: i64| &int(2 * i - (n - 1)) * &scale;
                let axis: Vec<Real> = (0..n).map(|i| real(&at(i))).collect();
                let r = &int(n - 2) * &scale;
                let mut values = Vec::new();
                for y in 0..n {
                    for x in 0..n {
                        let (px, py) = (at(x), at(y));
                        values.push(real(&(&(&(&px * &px) + &(&py * &py)) - &(&r * &r))));
                    }
                }
                (axis.clone(), axis, values)
            },
            |(x, y, values)| {
                region_shaped(
                    marching_squares(&MarchingSquaresGrid { x, y, values }).map_err(Into::into),
                )
            },
        );
    }
}

/// Vary the positive interior or alternating weights of curves with fixed controls.
fn weights(atlas: &mut Atlas) {
    let exponents: Vec<f64> = (-32..=32).step_by(4).map(f64::from).collect();
    let weighted = |kind: &str, k: i32| -> Shape {
        let w = pow2(k);
        match kind {
            "conic (1, w, 1)" => Shape::Conic([pt(-2, 0), pt(0, 2), pt(2, 0)], [int(1), w, int(1)]),
            "rational cubic (1, w, w, 1)" => Shape::RationalBezier(
                vec![pt(-3, 0), pt(-1, 3), pt(1, 3), pt(3, 0)],
                vec![int(1), w.clone(), w, int(1)],
            ),
            _ => Shape::Nurbs(
                3,
                (0..7)
                    .map(|i| pt(i - 3, if i % 2 == 0 { 1 } else { 3 }))
                    .collect(),
                (0..7)
                    .map(|i| if i % 2 == 0 { int(1) } else { w.clone() })
                    .collect(),
                clamped(3, 4),
            ),
        }
    };
    /// Positive weight patterns for conic, cubic and spline inputs.
    const WEIGHT_KINDS: [&str; 3] = [
        "conic (1, w, 1)",
        "rational cubic (1, w, w, 1)",
        "NURBS (alternating 1, w)",
    ];
    let make = |kind: &str, k: i32, rng: &mut Rng| {
        let curve = weighted(kind, k).curve(&Embed::identity().frame());
        (curve, unit_parameter(rng))
    };

    atlas.operation(
        "rational weights",
        "point_at by weight",
        "weight exponent k (w = 2^k)",
        "Evaluate a prebuilt rational curve with a weight pattern selected by the series and w = 2^k; probe the resulting point in binary64.",
    );
    for kind in WEIGHT_KINDS {
        atlas.sweep(
            kind,
            &exponents,
            |k, rng| make(kind, k as i32, rng),
            |(curve, t)| point_shaped(prebuilt(curve).and_then(|c| Ok(c.point_at(&parameter(t))?))),
        );
    }

    atlas.operation(
        "rational weights",
        "bounds by weight",
        "weight exponent k (w = 2^k)",
        "Rebuild a rational curve with interior weights 2^k and compute its enclosure from the actual denominator (cold).",
    );
    for kind in WEIGHT_KINDS {
        atlas.sweep(
            kind,
            &exponents,
            |k, _| weighted(kind, k as i32),
            |shape| {
                let curve = shape.curve(&Embed::identity().frame())?;
                let b = curve.bounds()?;
                Ok::<_, Box<dyn std::error::Error>>([
                    approximate(b.min_y())?,
                    approximate(b.max_y())?,
                ])
            },
        );
    }

    atlas.operation(
        "rational weights",
        "line intersection by weight",
        "weight exponent k (w = 2^k)",
        "Exact contacts of a rational curve with interior weights 2^k and the vertical line x = 1/3 (cold).",
    );
    let vertical = Shape::Line((ratio(1, 3), int(-1)), (ratio(1, 3), int(4)));
    for kind in WEIGHT_KINDS {
        atlas.sweep(
            kind,
            &exponents,
            |k, _| weighted(kind, k as i32),
            |shape| intersect(&vertical, shape, &Embed::identity()),
        );
    }

    atlas.operation(
        "rational weights",
        "point_locations by weight",
        "weight exponent k (w = 2^k)",
        "Locate an on-curve point of a prebuilt rational curve with interior weights 2^k. An empty answer is an error.",
    );
    for kind in WEIGHT_KINDS {
        atlas.sweep(
            kind,
            &exponents,
            |k, rng| {
                let (curve, t) = make(kind, k as i32, rng);
                let curve = curve?;
                let point = on_curve(&curve, &t)?;
                Ok((curve, point))
            },
            |input| {
                let (curve, point) = prebuilt(input)?;
                locations(curve, point, true)
            },
        );
    }
}

/// Measure exact knot insertion, degree elevation, interpolation and native span extraction.
fn splines(atlas: &mut Atlas, degrees: &[f64]) {
    atlas.operation(
        "splines",
        "insert_knot by degree",
        "curve degree",
        "Rebuild a 4-span spline of growing degree (16-bit rational coordinates) and insert one 30-bit rational knot exactly (cold).",
    );
    for kind in ["polynomial B-spline", "NURBS"] {
        atlas.sweep(
            kind,
            degrees,
            |d, rng| {
                let d = d as usize;
                let count = d + 4;
                let shape = if kind == "NURBS" {
                    degree_shape("NURBS", d)
                } else {
                    Shape::Spline(d, zigzag_points(count), clamped(d, 4))
                };
                (shape, Embed::rational(16, rng), unit_parameter(rng))
            },
            |(shape, embed, knot)| {
                spline_shaped(match shape.geometry(&embed.frame()) {
                    Ok(CurveGeometry2::Nurbs(n)) => n
                        .insert_knot(real(knot))
                        .map_err(Into::into)
                        .map(Spline::Nurbs),
                    Ok(CurveGeometry2::PolynomialBSpline(s)) => s
                        .insert_knot(real(knot))
                        .map_err(Into::into)
                        .map(Spline::Polynomial),
                    Err(error) => Err(error),
                    Ok(_) => Err("expected a spline".into()),
                })
            },
        );
    }

    atlas.operation(
        "splines",
        "elevate degree",
        "curve degree",
        "Rebuild a NURBS of degree d (16-bit rational coordinates) and elevate it exactly to degree d+1 (cold).",
    );
    for (kind, spans) in [("NURBS, 1 span", 1usize), ("NURBS, 4 spans", 4)] {
        atlas.sweep(
            kind,
            degrees,
            |d, rng| {
                let d = d as usize;
                let count = d + spans;
                let shape = Shape::Nurbs(
                    d,
                    zigzag_points(count),
                    (0..count).map(|i| int(1 + (i % 2) as i64)).collect(),
                    clamped(d, spans),
                );
                (shape, Embed::rational(16, rng), d)
            },
            |(shape, embed, d)| {
                spline_shaped(
                    shape
                        .nurbs(&embed.frame())
                        .and_then(|nurbs| Ok(nurbs.elevated_to_degree(d + 1)?))
                        .map(Spline::Nurbs),
                )
            },
        );
    }

    atlas.operation(
        "splines",
        "global interpolation",
        "data points",
        "Exact uniform cubic NURBS interpolation through n data points on a 16-bit placement (solves the exact collocation system).",
    );
    for (kind, num) in NUMS {
        atlas.sweep(
            kind,
            &powers_of_two(2, 8),
            |n, rng| {
                let data: Vec<P> = (0..n as i64).map(|i| pt(i, rng.range(-4, 4))).collect();
                (data, Embed::random(num, 16, rng))
            },
            |(data, embed)| {
                let points = embed.frame().points(data);
                spline_shaped(
                    guarded(|| NurbsCurve2::interpolate_uniform(3, points)).map(Spline::Nurbs),
                )
            },
        );
    }

    atlas.operation(
        "splines",
        "Bézier extraction",
        "spans",
        "Rebuild a cubic spline with n spans and extract every span as an exact native Bézier (cold).",
    );
    for kind in ["polynomial B-spline", "NURBS"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 9),
            |s, rng| {
                let s = s as usize;
                let shape = if kind == "NURBS" {
                    nurbs_zigzag(s, 1)
                } else {
                    Shape::Spline(3, zigzag_points(s + 3), clamped(3, s))
                };
                (shape, Embed::rational(16, rng))
            },
            |(shape, embed)| {
                counted(
                    shape
                        .curve(&embed.frame())
                        .and_then(|curve| Ok(curve.native_bezier_fragments()?.len())),
                )
            },
        );
    }
}

/// Count vertices produced by certified polynomial flattening and finite display projections.
fn projection(atlas: &mut Atlas) {
    let tolerances: Vec<f64> = (0..=40).step_by(2).map(f64::from).collect();
    atlas.operation(
        "flattening",
        "flatten_certified",
        "tolerance exponent k (max error 2^-k)",
        "Certified Bézier-to-polyline flattening with an exact error budget 2^-k (depth limit 64), 16-bit rational coordinates (cold); segment count grows like 2^(k/2).",
    );
    for kind in ["quadratic Bézier", "cubic Bézier"] {
        atlas.sweep(
            kind,
            &tolerances,
            |k, rng| (pow2(-(k as i32)), Embed::rational(16, rng)),
            |(tolerance, embed)| {
                counted((|| {
                    let options = BezierFlatteningOptions::try_new(real(tolerance), 64)?;
                    let f = embed.frame();
                    if kind.starts_with("quadratic") {
                        QuadraticBezier2::new(
                            f.point(&pt(-2, 4)),
                            f.point(&pt(0, -4)),
                            f.point(&pt(2, 4)),
                        )
                        .flatten_certified(&options)
                        .map_err(Into::into)
                        .map(|p| p.points().len())
                    } else {
                        let Shape::Cubic([a, b, c, d]) = s_cubic() else {
                            return Err("expected a cubic".into());
                        };
                        CubicBezier2::new(f.point(&a), f.point(&b), f.point(&c), f.point(&d))
                            .flatten_certified(&options)
                            .map_err(Into::into)
                            .map(|p| p.points().len())
                    }
                })())
            },
        );
    }

    atlas.operation(
        "flattening",
        "project_to_finite_polyline",
        "tolerance exponent k (chord error 2^-k)",
        "Lossy finite f64 polyline of a rebuilt one-curve path at chord error 2^-k (cold).",
    );
    for kind in FAMILIES {
        let shape = family_shape(kind);
        atlas.sweep(
            kind,
            &tolerances,
            |k, rng| (2f64.powi(-(k as i32)), Embed::rational(16, rng)),
            |(tolerance, embed)| {
                counted((|| {
                    let options = FiniteProjectionOptions::try_new(*tolerance)?;
                    let path = path_from(std::slice::from_ref(&shape), &embed.frame())?;
                    path.project_to_finite_polyline(&options)
                        .map_err(Into::into)
                        .map(|p| p.points().len())
                })())
            },
        );
    }
}

/// Acceptance witnesses for the geometry and evidence published by atlas callbacks.
#[cfg(test)]
mod tests {
    use super::*;
    use perf_atlas::Outcome;

    /// Seed 1087 formerly chose the rational direction (4/5, 3/5).
    #[test]
    fn irrational_placement_has_two_irrational_rotation_entries() {
        let placement = Embed::random(Num::Irrational, 8, &mut Rng::new(1087));
        assert_eq!(&placement.c + &placement.s, int(1));
        let frame = placement.frame();
        assert!(frame.c.exact_rational_ref().is_none());
        assert!(frame.s.exact_rational_ref().is_none());
    }

    /// A whole interval of parameters at one point contributes one intersection record.
    #[test]
    fn constant_curve_contact_is_visible_in_the_resource_shape() {
        let constant = Shape::Quadratic([pt(0, 0), pt(0, 0), pt(0, 0)]);
        let line = Shape::Line(pt(-1, 0), pt(1, 0));
        for (a, b) in [(&constant, &line), (&line, &constant)] {
            let report = intersect(a, b, &Embed::identity());
            assert!(report.succeeded());
            assert_eq!(report.shape().unwrap().nodes, 1);
        }
    }
    /// A constant span has a whole-domain preimage, and cannot satisfy an isolated-contact recipe.
    #[test]
    fn fixture_mismatches_report_errors_and_whole_curve_locations_survive() {
        let constant = Shape::Quadratic([pt(0, 0), pt(0, 0), pt(0, 0)]);
        let curve = constant.curve(&Embed::identity().frame()).unwrap();
        let point = Point2::from_values(0, 0).into();
        assert!(matches!(
            locations(&curve, &point, true).unwrap(),
            CurvePointLocations2::EntireCurve
        ));
        assert!(locations(&curve, &point, false).is_err());
        let contact = intersect(
            &constant,
            &Shape::Line(pt(-1, 0), pt(1, 0)),
            &Embed::identity(),
        );
        assert!(expect_isolated(contact, 0).value.is_err());
    }

    /// On the right at distance 12, 1+12k changes sign between x=-6 and the inflection x=-4.
    #[test]
    fn offset_axis_matches_submitted_distances_and_includes_right_cusp() {
        for r in offset_ratios() {
            assert_eq!((r * 65_536.0).fract(), 0.0);
            assert_eq!(exact_ratio(r), ratio((r * 65_536.0) as i64, 65_536));
        }
        let [a, b, c, d] = valley_cubic().map(|p| Embed::identity().frame().point(&p));
        let parallel = CubicBezier2::new(a, b, c, d)
            .parallel_right(12.into())
            .unwrap();
        assert_eq!(
            parallel
                .singularity_analysis(&CurveParameterRange2::unit())
                .unwrap()
                .parallel_cusps()
                .len(),
            1
        );
    }
    /// A control at infinity still carries measurable homogeneous coordinates.
    /// A work refusal withholds the whole shape and permits a later retry.
    #[test]
    fn nurbs_shape_includes_nonprojectable_homogeneous_controls() {
        use hypercurve::{HomogeneousControl2, SplinePeriodicity2};
        let curve = NurbsCurve2::from_homogeneous_controls(
            2,
            vec![
                HomogeneousControl2::new(0.into(), 0.into(), 1.into()),
                HomogeneousControl2::new(real(&pow2(200)), 0.into(), 0.into()),
                HomogeneousControl2::new(2.into(), 0.into(), 1.into()),
            ],
            reals(&clamped(2, 1)),
            SplinePeriodicity2::NonPeriodic,
        )
        .unwrap();
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(nurbs_shape(&curve).is_none());
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let shape = nurbs_shape(&curve).unwrap();
        assert_eq!(shape.nodes, 3);
        assert!(shape.bits >= 201);
    }
    /// Run the callback even on a WASI Preview 1 host that cannot start the worker.
    #[test]
    fn watchdog_reports_startup_and_runs_the_callback() {
        let mut reached = false;
        with_watchdog(|worker| {
            if cfg!(all(
                target_arch = "wasm32",
                target_os = "wasi",
                target_env = "p1",
                not(target_feature = "atomics")
            )) {
                assert!(worker.is_err());
            }
            reached = true;
        });
        assert!(reached);
    }

    /// A guarded kernel failure keeps its typed source through atlas reporting.
    #[test]
    fn guard_preserves_the_geometry_error() {
        let error =
            guarded(|| Err::<(), _>(hypercurve::CurveError::InvalidBezierRange)).unwrap_err();
        assert!(matches!(
            error.downcast_ref::<hypercurve::CurveError>(),
            Some(hypercurve::CurveError::InvalidBezierRange)
        ));
    }
}
