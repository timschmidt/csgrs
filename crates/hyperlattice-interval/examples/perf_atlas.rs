//! Performance atlas for Cartesian interval algebra across scalar backends.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperlattice-interval --all-features --example perf_atlas -- --out atlas.json`.
//! The shared runner accepts `--quick`, `--filter TEXT` and `--seed U64` as well.
//!
//! # Input and timing contracts
//!
//! Factories build owned fixtures outside callback timing. A callback creates fresh
//! backend contexts and performs its specified workload. Each completed call owns
//! its output in a type-erased box through the runner's heap-retention reading.
//! Shape inspection borrows that same output. Preparation and evaluation failures
//! retain their native diagnostics. A completed predicate may have answered false.
//!
//! Fixed-grid nonpoints enclose the unperturbed dyadic recipe. Point recipes use
//! the lower representable grid point. Binary64 fixtures use the native outward
//! dyadic conversion and select its lower endpoint when a singleton is required.
//! Dyadics preserve the unperturbed recipe exactly; rationals apply extra fractions.
//! Benchmark success is relative to these admitted backend inputs. The series label
//! "narrow (one source step)" denotes one source-mantissa step before perturbation/conversion,
//! not necessarily one representable step of the destination backend.
//!
//! Only dyadic callbacks have an arithmetic size/work budget, freshly initialized
//! per call; this does not bound factory allocation or whole-process work/memory.
//! The runner catches unwinding panics and checks timing ceilings after calls; it
//! cannot interrupt a hung call or prevent allocation failure. Axis settings and
//! finite seeded samples are a cost exploration, not a conformance or closure proof.
//!
//! # Workload catalog
//!
//! The generated marker types and their Op implementations select these factories:
//!
//! - `VectorAdd`: sum two independent vectors lane by lane.
//! - `VectorScale`: multiply each lane by one independently generated scalar interval.
//! - `Dot`: ordered products and sums of independent vector lanes in one context.
//! - `Hull`: Cartesian hull of two vectors.
//! - `Intersection`: intersect a with a precomputed hull containing a.
//! - `Subset`: return the Boolean inclusion decision for a and its containing hull.
//! - `VectorNormOne`: enclose the sum of absolute lane values.
//! - `VectorNormInfinity`: enclose the largest absolute lane value.
//! - `Widths`: compute every lane width on the backend's width carrier.
//! - `WidestAxis`: compare widths and select the earliest widest lane.
//! - `VectorMidpointRadius`: retain the source outside timing, then query midpoint and
//!   radius with one context, skipping radius if midpoint fails.
//! - `CenteredVectorEnclosure`: clone center/radius, validate the authored form, then
//!   project it; cloning and validation occur inside the callback.
//! - `MatrixAdd`: entrywise sum of two square matrices.
//! - `MatrixVector`: a square matrix acting on independent input lanes.
//! - `MatrixMatrix`: ordered dot products for a square matrix product.
//! - `AffineEnclosure`: enclose A*x+t with independently generated interval entries.
//! - `Transpose`: owned transpose through backend copying/accounting.
//! - `MatrixNormOne`: enclose the maximum absolute column sum.
//! - `MatrixNormInfinity`: enclose the maximum absolute row sum.
//! - `MeasureInfinity`: diagonal entries plus off-diagonal absolute row sums, then maximum.
//! - `RowDominance`: absolute diagonal minus off-diagonal absolute row sum per row.
//! - `IdentityMinus`: form I-A without asserting that A is a particular remainder.
//! - `ContractionMargin`: compute 1 minus the infinity-norm enclosure; no positivity test.
//! - `MatrixMidpointRadius`: midpoint then radius queries, sharing context and short-circuiting.
//! - `CenteredMatrixEnclosure`: clone and validate point-center/nonnegative-point-radius
//!   matrices in the callback, then project their Cartesian enclosure.
//! - `AffineImageEnclosure`: project a retained point-map image built outside timing.
//! - `AffineImageRestrict`: restrict to a precomputed containing hull, then project
//!   with the same context. This exercises restriction without shrinking the source.
//! - `TranslatedBoxImage`: prepare an authored center/radius source and its point-map
//!   image outside timing, then project that retained definition.
//! - `Chain`: prepare up to 64 square point maps, then project their retained composition.
//!   Reducing map-entry exponents by two is not a contraction or overflow guarantee.
//! - `Krawczyk`: compute residual, correction, remainder, contraction margin and
//!   K=c-Y(Ac-b)+(I-YA)(X-c), then test interior inclusion. The job accepts Ok even
//!   when inclusion is false or the margin is not positive; no root theorem is asserted.
//!   Shape sweeps vary the perturbation E in A = I + E. Other sweeps use narrow E.
//!   Signed point offsets are hulled about the center to construct X.
//! - `Bisect`: choose the widest axis during preparation, then require a successful
//!   Some pair of halves; explicit point fixtures can produce an unsuccessful job.
//! - `Regrid`: project outward to the grid 2^(spec.exp-16), without changing the source.
//!
//! Resource runs (`--resources`) report result shapes: `nodes` counts interval
//! entries, `bits` is the largest endpoint (dyadic mantissa bits, rational
//! numerator plus denominator; 0 for fixed-point and binary64 backends). The
//! result box is part of the measured cost. Width arrays count one scalar per
//! lane. Boolean and index results have zero interval entries.
use hyperlattice_interval::hyperinterval::{
    DyadicBudget, DyadicInterval, F64Enclosure, F64Width, FixedInterval, FixedWidth, IntervalError,
    RationalInterval,
};
use hyperlattice_interval::{
    AffineChain, AffineMap, CenteredMatrix, CenteredVector, IntervalArithmetic,
    IntervalLatticeError, IntervalMatrix, IntervalVector,
};
use num_bigint::{BigInt, Sign};
use perf_atlas::{Atlas, Outcome, Rng, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// Signed i32 fixed intervals with 16 fractional bits; generated points may be quantized.
type Q16 = FixedInterval<i32, 16>;
/// Signed i64 fixed intervals with 32 fractional bits for the wider fixed backend.
type Q32 = FixedInterval<i64, 32>;
/// Native Cartesian error used while preparing or executing jobs, with its scalar or Cartesian diagnostic.
type Error = IntervalLatticeError;

/// Exact series/dispatch label for Q16; used in magnitude sweeps.
const FIXED16: &str = "fixed i32 Q16";
/// Exact series/dispatch label for Q32; also used in dimension and range sweeps.
const FIXED32: &str = "fixed i64 Q32";
/// Exact series/dispatch label for the admitted F64Enclosure backend.
const FLOAT: &str = "f64 enclosure";
/// Exact series/dispatch label for arbitrary-mantissa dyadic intervals.
const DYADIC: &str = "dyadic";
/// Exact series/dispatch label for independently perturbed rational endpoints.
const RATIONAL: &str = "rational";
/// The four backends of the dimension sweeps.
const BACKENDS: [&str; 4] = [FIXED32, FLOAT, DYADIC, RATIONAL];
/// Every instantiated const-generic dimension.
const DIMS: [usize; 10] = [1, 2, 3, 4, 6, 8, 12, 16, 24, 32];

#[derive(Clone, Copy, Debug, PartialEq)]
/// Source-mantissa shape, before backend quantization or rational perturbation.
enum Shape {
    /// One mantissa value; rational perturbations also match, preserving singleton input.
    Point,
    /// Adjacent mantissas with width one at the recipe scale, before conversion.
    Narrow,
    /// Same-sign interval with an independently drawn positive width.
    Wide,
    /// Independent negative/positive mantissas; overrides the nonnegative sign request.
    Straddle,
}

/// Stable display labels and generator choices; their order also drives random selection.
const SHAPES: [(&str, Shape); 4] = [
    ("point", Shape::Point),
    ("narrow (one source step)", Shape::Narrow),
    ("wide", Shape::Wide),
    ("zero-straddling", Shape::Straddle),
];

/// How to draw interval entries. Endpoints are `m·2^scale` with `bits`-bit
/// mantissas `m` and magnitude about `2^exp`; positive `spread` selects each
/// entry's exponent from the inclusive range `exp ± spread` by remainder reduction.
/// `shape: None` draws a shape per entry. Rational endpoints add perturbations
/// over an odd denominator. Width is clamped to two; arbitrary settings are unvalidated.
#[derive(Clone, Copy, Debug)]
struct Spec {
    /// Requested source shape; None selects a shape per entry unless the caller overrides it.
    shape: Option<Shape>,
    /// Requested mantissa width, clamped to at least two by pair.
    bits: u32,
    /// Nominal leading-bit exponent before per-entry spread and rational perturbation.
    exp: i32,
    /// Positive values draw an inclusive exponent offset in ±spread; nonpositive values add zero.
    spread: i32,
    /// Chain length for affine chains.
    count: usize,
}

/// Defaults for a random-shape fixture recipe; this is not a validated configuration type.
impl Spec {
    /// Store requested width/exponent, random shapes, zero spread and one map.
    /// No range/resource checks are performed; callers keep arithmetic and shifts in range.
    fn new(bits: u32, exp: i32) -> Self {
        Self {
            shape: None,
            bits,
            exp,
            spread: 0,
            count: 1,
        }
    }
}

/// An exact endpoint pair `[lo, hi]·2^scale`, plus a rational perturbation:
/// rational backends use `(lo·den + r_lo) / den` and `(hi·den + r_hi) / den`,
/// each multiplied by `2^scale`. Other backends ignore the perturbations.
struct Pair {
    /// Lower unperturbed source mantissa, ordered with hi by pair.
    lo: BigInt,
    /// Upper unperturbed source mantissa, equal to lo for a point recipe.
    hi: BigInt,
    /// Shared power-of-two exponent applied to both unperturbed and rational endpoints.
    scale: i64,
    /// Positive odd denominator used only by the rational backend.
    den: BigInt,
    /// Positive rational lower-endpoint numerator perturbation, smaller than den.
    r_lo: BigInt,
    /// Positive rational upper perturbation; equals r_lo for points.
    r_hi: BigInt,
}

/// Draw a positive BigInt of max(bits,1) bits through the shared deterministic RNG.
/// Limb allocation scales with width and has no separate preparation budget.
fn big(bits: u32, rng: &mut Rng) -> BigInt {
    BigInt::from_slice(Sign::Plus, &rng.limbs(bits))
}

/// Generate ordered source mantissas and rational perturbations from the shared RNG.
/// An explicit shape overrides spec.shape; otherwise selection uses remainder reduction,
/// not an exact-uniform distribution guarantee. Width is clamped to two. Positive
/// spread draws an inclusive exponent offset. Nonnegative suppresses random sign
/// selection for point/narrow/wide, but Straddle still crosses zero. Even backends
/// that ignore rational perturbations consume their RNG draws. Within the configured
/// sweep ranges, positive sub-denominator perturbations preserve endpoint ordering;
/// there is no validation of arbitrary Spec overflow, huge shifts or allocation.
fn pair(spec: &Spec, shape: Option<Shape>, nonnegative: bool, rng: &mut Rng) -> Pair {
    let bits = spec.bits.max(2);
    let shape = shape
        .or(spec.shape)
        .unwrap_or_else(|| SHAPES[rng.below(4) as usize].1);
    let exp = spec.exp
        + if spec.spread > 0 {
            rng.range(-i64::from(spec.spread), i64::from(spec.spread)) as i32
        } else {
            0
        };
    let negative = !nonnegative && rng.coin();
    let one = BigInt::from(1);
    let (lo, hi) = match shape {
        Shape::Point => {
            let m = big(bits, rng);
            let m = if negative { -m } else { m };
            (m.clone(), m)
        }
        Shape::Narrow => {
            let m = big(bits, rng);
            if negative {
                (-&m - &one, -m)
            } else {
                (m.clone(), m + one)
            }
        }
        Shape::Wide => {
            let c = big(bits, rng);
            let w = big(bits - 1, rng);
            if negative {
                (-(&c + &w), -c)
            } else {
                (c.clone(), c + w)
            }
        }
        Shape::Straddle => (-big(bits, rng), big(bits, rng)),
    };
    let r_lo = big(bits - 1, rng);
    let r_hi = if shape == Shape::Point {
        r_lo.clone()
    } else {
        big(bits - 1, rng)
    };
    Pair {
        lo,
        hi,
        scale: i64::from(exp) - i64::from(bits) + 1,
        den: big(bits, rng) | BigInt::from(1),
        r_lo,
        r_hi,
    }
}

/// Compute `floor(m*2^shift)` or `ceil(m*2^shift)` exactly with BigInt shifts.
/// Negative right shifts round toward negative infinity; double negation produces
/// ceiling. Callers bound shifts to fit usize and avoid i64::MIN negation.
/// Allocation grows with a positive shift, without arithmetic-budget admission.
fn shifted(m: &BigInt, shift: i64, up: bool) -> BigInt {
    if shift >= 0 {
        m << shift as usize
    } else if up {
        -((-m) >> (-shift) as usize)
    } else {
        m >> (-shift) as usize
    }
}

/// Atlas-only fixture conversion and fresh-context interface over native interval arithmetic.
/// Conversions may quantize the recipe; successful operations are exact/enclosing only
/// relative to the resulting backend carrier. This trait is not a lossless adapter contract.
trait Backend: IntervalArithmetic<Width: Measure + 'static> + Measure + 'static {
    /// Create a new context for one callback or explicit preparation operation.
    fn context() -> Self::Context;
    /// Admit one generated recipe under this backend's conversion rules; native failures propagate.
    fn from_pair(p: &Pair) -> Result<Self, IntervalError>;
    /// Largest stored endpoint, in bits: mantissa bits for dyadic intervals,
    /// numerator plus denominator for rationals, 0 for fixed-size backends.
    fn bits(&self) -> u64 {
        0
    }
}

/// Structure of a result, for resource atlases: `nodes` counts interval
/// entries, `bits` is the largest stored endpoint.
trait Measure {
    /// Count retained entries and find the largest variable-size endpoint in the stored value.
    fn measure(&self) -> perf_atlas::Shape;
}

/// Fold nonempty Cartesian lanes into an entry count and the maximum backend bit measure.
fn entries<'a, B: Backend>(lanes: impl IntoIterator<Item = &'a B>) -> perf_atlas::Shape {
    lanes
        .into_iter()
        .fold(perf_atlas::Shape::default(), |shape, x| perf_atlas::Shape {
            nodes: shape.nodes + 1,
            depth: 0,
            bits: shape.bits.max(x.bits()),
        })
}

/// Combine disjoint results by adding entry counts and keeping the larger endpoint cost.
fn either(a: perf_atlas::Shape, b: perf_atlas::Shape) -> perf_atlas::Shape {
    perf_atlas::Shape {
        nodes: a.nodes + b.nodes,
        depth: a.depth.max(b.depth),
        bits: a.bits.max(b.bits),
    }
}

/// Count a scalar interval as one stored entry using its backend-specific size measure.
macro_rules! scalar_measure {
    ($($t:ty),*) => {$(
        impl Measure for $t {
            /// Report this interval as one scalar result.
            fn measure(&self) -> perf_atlas::Shape {
                entries([self])
            }
        }
    )*};
}
scalar_measure!(Q16, Q32, F64Enclosure, DyadicInterval, RationalInterval);

impl<B: Backend, const N: usize> Measure for IntervalVector<B, N> {
    /// Count stored lanes of a nonempty Cartesian product.
    fn measure(&self) -> perf_atlas::Shape {
        self.lanes()
            .map_or(perf_atlas::Shape::default(), |l| entries(l))
    }
}
impl<B: Backend, const R: usize, const C: usize> Measure for IntervalMatrix<B, R, C> {
    /// Traverse stored entries in row order and measure their maximum endpoint size.
    fn measure(&self) -> perf_atlas::Shape {
        self.rows().map_or(perf_atlas::Shape::default(), |r| {
            entries(r.iter().flatten())
        })
    }
}
impl<T: Measure> Measure for Option<T> {
    /// Measure a present payload, with zero entries for an absent value.
    fn measure(&self) -> perf_atlas::Shape {
        self.as_ref()
            .map_or(perf_atlas::Shape::default(), T::measure)
    }
}
impl<T: Measure, const K: usize> Measure for [T; K] {
    /// Accumulate all element counts and retain the largest endpoint.
    fn measure(&self) -> perf_atlas::Shape {
        self.iter()
            .map(T::measure)
            .fold(perf_atlas::Shape::default(), either)
    }
}
impl<A: Measure, C: Measure> Measure for (A, C) {
    /// Combine both returned components without rerunning their computations.
    fn measure(&self) -> perf_atlas::Shape {
        either(self.0.measure(), self.1.measure())
    }
}
/// Answers without interval entries.
impl Measure for bool {
    /// A truth value carries zero interval entries.
    fn measure(&self) -> perf_atlas::Shape {
        perf_atlas::Shape::default()
    }
}

/// An axis index has no stored scalar interval entries.
impl Measure for usize {
    /// Return the empty interval census for a machine index.
    fn measure(&self) -> perf_atlas::Shape {
        perf_atlas::Shape::default()
    }
}

/// One fixed-size exact width counts as a scalar with zero variable-size endpoint bits.
impl<const F: u32> Measure for FixedWidth<F> {
    /// Count the stored unsigned fixed-grid difference.
    fn measure(&self) -> perf_atlas::Shape {
        perf_atlas::Shape {
            nodes: 1,
            ..Default::default()
        }
    }
}

/// The retained binary64 endpoint difference is one fixed-size width.
impl Measure for F64Width {
    /// Count the width without projecting it to a rounded floating interval.
    fn measure(&self) -> perf_atlas::Shape {
        perf_atlas::Shape {
            nodes: 1,
            ..Default::default()
        }
    }
}

/// Implement fixed-grid fixture conversion for the two selected storage/scale pairs.
/// The template is an atlas adapter, not the native exact scalar conversion authority.
macro_rules! fixed_backend {
    ($t:ty, $int:ty, $frac:expr) => {
        /// Quantize unperturbed mantissas to this fixed grid and discard rational perturbations.
        impl Backend for $t {
            /// Use the unit context; fixed arithmetic has no caller budget.
            fn context() {}
            /// Floor the scaled lower mantissa and narrow to endpoint storage. A point returns
            /// that single value; a nonpoint also ceilings/narrows the upper bound. Conversion
            /// errors are Overflow, and native constructors validate scale/order.
            fn from_pair(p: &Pair) -> Result<Self, IntervalError> {
                let shift = p.scale + $frac;
                let lo = <$int>::try_from(shifted(&p.lo, shift, false))
                    .map_err(|_| IntervalError::Overflow)?;
                // A point rounds to one lattice point, so it stays a point.
                if p.lo == p.hi {
                    return Self::point(lo);
                }
                let hi = <$int>::try_from(shifted(&p.hi, shift, true))
                    .map_err(|_| IntervalError::Overflow)?;
                Self::new(lo, hi)
            }
        }
    };
}
fixed_backend!(Q16, i32, 16);
fixed_backend!(Q32, i64, 32);

/// Admit the dyadic recipe through Hyperinterval's qualified directed binary64 conversion.
impl Backend for F64Enclosure {
    /// Ordinary binary64 operations need no caller-owned arithmetic context.
    fn context() {}
    /// Enclose both recipe endpoints. For a point fixture choose the lower binary64
    /// endpoint explicitly to keep singleton map coefficients and centers admissible.
    fn from_pair(p: &Pair) -> Result<Self, IntervalError> {
        let dyadic = DyadicInterval::from_pair(p)?;
        let enclosure = Self::from_dyadic(&dyadic, &mut DyadicInterval::context())?;
        if p.lo == p.hi {
            let (lower, _) = enclosure.bounds().expect("nonempty dyadic recipe");
            Self::point(lower)
        } else {
            Ok(enclosure)
        }
    }
}

/// Preserve unperturbed exact dyadic endpoints and use an explicit fresh arithmetic budget.
impl Backend for DyadicInterval {
    /// Create a 2^24-bit size budget with u64::MAX work units. This is fresh per call,
    /// not a total atlas/factory resource bound.
    fn context() -> DyadicBudget {
        DyadicBudget::new(1 << 24, u64::MAX)
    }
    /// Check the shared exponent fits i32, clone mantissas and construct exact dyadic
    /// bounds. Native normalization/validation applies; preparation is outside this budget.
    fn from_pair(p: &Pair) -> Result<Self, IntervalError> {
        let scale = i32::try_from(p.scale).map_err(|_| IntervalError::Overflow)?;
        Self::new(p.lo.clone(), p.hi.clone(), scale)
    }
    /// Largest magnitude bit count of the two canonical dyadic mantissas.
    fn bits(&self) -> u64 {
        self.bounds()
            .map_or(0, |(lo, hi, _)| lo.bits().max(hi.bits()))
    }
}

/// Apply rational perturbations before exact power-of-two scaling and native admission.
impl Backend for RationalInterval {
    /// Use the unit context; this atlas imposes no rational arithmetic budget.
    fn context() {}
    /// Form perturbed integer numerators and shift numerators or denominator exactly.
    /// Parse generated numerator/positive-denominator strings, then validate endpoint
    /// order. Parse expects rely on generated integer syntax; allocations are unbudgeted.
    fn from_pair(p: &Pair) -> Result<Self, IntervalError> {
        let mut lo = &p.lo * &p.den + &p.r_lo;
        let mut hi = &p.hi * &p.den + &p.r_hi;
        let mut den = p.den.clone();
        if p.scale >= 0 {
            lo <<= p.scale as usize;
            hi <<= p.scale as usize;
        } else {
            den <<= (-p.scale) as usize;
        }
        Self::new(
            format!("{lo}/{den}").parse().expect("generated rational"),
            format!("{hi}/{den}").parse().expect("generated rational"),
        )
    }
    /// Maximum numerator-plus-denominator size of the two reduced rational endpoints.
    fn bits(&self) -> u64 {
        self.bounds().map_or(0, |(lo, hi)| {
            (lo.numerator().bits() + lo.denominator().bits())
                .max(hi.numerator().bits() + hi.denominator().bits())
        })
    }
}

/// Generate a recipe, convert it, and wrap any native scalar error as the atlas Error.
/// This advances the RNG even when conversion later fails.
fn scalar<B: Backend>(
    spec: &Spec,
    shape: Option<Shape>,
    nonnegative: bool,
    rng: &mut Rng,
) -> Result<B, Error> {
    Ok(B::from_pair(&pair(spec, shape, nonnegative, rng))?)
}

/// Build N values in order via a temporary Vec, stopping and dropping the prefix
/// on the first error. Successful length is exactly N, justifying conversion to the
/// array; N=0 invokes no callback. This allocating helper runs in fixture preparation.
fn array<T, const N: usize>(mut f: impl FnMut() -> Result<T, Error>) -> Result<[T; N], Error> {
    let items = (0..N).map(|_| f()).collect::<Result<Vec<T>, Error>>()?;
    Ok(items.try_into().unwrap_or_else(|_| unreachable!("N items")))
}

/// Prepare independently generated lanes with one optional shape override and validate
/// the Cartesian vector. The first scalar/constructor error aborts preparation.
fn vector<B: Backend, const N: usize>(
    spec: &Spec,
    shape: Option<Shape>,
    rng: &mut Rng,
) -> Result<IntervalVector<B, N>, Error> {
    IntervalVector::new(array(|| scalar(spec, shape, false, rng))?)
}

/// Prepare point radii with nonnegative sign selection and native vector validation.
/// Explicit point shape prevents a random Straddle from overriding nonnegativity.
fn radius_vector<B: Backend, const N: usize>(
    spec: &Spec,
    rng: &mut Rng,
) -> Result<IntervalVector<B, N>, Error> {
    IntervalVector::new(array(|| scalar(spec, Some(Shape::Point), true, rng))?)
}

/// Prepare independent entries in row-major order, using nested temporary vectors,
/// then validate the Cartesian matrix; errors stop before a job is returned.
fn matrix<B: Backend, const R: usize, const C: usize>(
    spec: &Spec,
    shape: Option<Shape>,
    rng: &mut Rng,
) -> Result<IntervalMatrix<B, R, C>, Error> {
    IntervalMatrix::new(array(|| array(|| scalar(spec, shape, false, rng)))?)
}

/// Prepare a square singleton map `x -> A*x+b` with the requested nominal exponent.
/// Shape is explicitly Point; the recipe's remaining fields, including spread, are
/// retained. Build matrix before translation and propagate map validation failure.
fn point_map<B: Backend, const N: usize>(
    spec: &Spec,
    exp: i32,
    rng: &mut Rng,
) -> Result<AffineMap<B, N, N>, Error> {
    let spec = Spec { exp, ..*spec };
    AffineMap::new(
        matrix(&spec, Some(Shape::Point), rng)?,
        vector(&spec, Some(Shape::Point), rng)?,
    )
}

/// Prepared callback whose return value survives through the resource observer.
type Job = Box<dyn Fn() -> Ran>;

/// Outcome from one measured call. The erased success value owns its full native representation.
enum Ran {
    /// A completed computation. The shape reader borrows this same allocation.
    Completed(
        /// Native output kept alive until the runner has read its allocation and shape.
        Box<dyn Measure>,
    ),
    /// Input conversion or fixture construction failed before timing.
    Preparation(
        /// Error returned while generating or admitting the requested fixture.
        Error,
    ),
    /// The requested arithmetic failed in the measured callback.
    Evaluation(
        /// Error raised while performing the operation on its admitted fixture.
        Error,
    ),
    /// Bisection returned no children for a singleton or empty coordinate.
    NoSplit,
}

impl Outcome for Ran {
    /// Count completed payloads, including decided negative predicate answers.
    fn succeeded(&self) -> bool {
        matches!(self, Self::Completed(_))
    }

    /// Format the native fault and its stage after the measured call.
    fn reason(&self) -> Option<String> {
        match self {
            Self::Completed(_) => None,
            Self::Preparation(error) => Some(format!("preparation: {error:?}")),
            Self::Evaluation(error) => Some(format!("evaluation: {error:?}")),
            Self::NoSplit => Some("bisection produced no children".into()),
        }
    }

    /// Read the returned representation after sampling its retained heap.
    fn shape(&self) -> Option<perf_atlas::Shape> {
        match self {
            Self::Completed(value) => Some(value.measure()),
            _ => None,
        }
    }
}

/// Capture native inputs in a repeatable callback. Box a successful result exactly once.
fn timed<T: Measure + 'static>(f: impl Fn() -> Result<T, Error> + 'static) -> Result<Job, Error> {
    Ok(Box::new(move || match f() {
        Ok(value) => Ran::Completed(Box::new(value)),
        Err(error) => Ran::Evaluation(error),
    }))
}

/// Keep the failed preparation stage and error available to the runner.
fn failed(error: Error) -> Job {
    Box::new(move || Ran::Preparation(error))
}

/// An operation instantiated per backend and dimension.
trait Op {
    /// Prepare a repeatable owned job for this backend/dimension outside callback timing.
    /// Return preparation failures before execution; dispatch retains their diagnostic in the job.
    fn build<B: Backend, const N: usize>(&self, spec: &Spec, rng: &mut Rng) -> Result<Job, Error>;
}

/// Generate a workload marker and a non-inlined generic factory for each catalog entry.
/// Keeping build in separate frames limits dispatcher stack accumulation; it is not
/// a uniform stack/memory bound for all instantiations.
macro_rules! op {
    ($name:ident, |$spec:ident, $rng:ident| $body:block) => {
        /// Prepared-workload selector implementing Op. Its mathematical operation and timed
        /// boundary are specified by name in the [workload catalog](index.html#workload-catalog).
        struct $name;
        /// Bind this catalog workload to the shared backend/dimension factory interface.
        impl Op for $name {
            // Separate frames keep large instantiations off the dispatcher's stack.
            #[inline(never)]
            /// Build the catalog workload's owned inputs, then return its repeatable callback.
            /// This non-inlined factory can allocate and fail before timing; its particular
            /// operation, context sharing and output-completion rule are in the workload catalog.
            fn build<B: Backend, const N: usize>(
                &self,
                $spec: &Spec,
                $rng: &mut Rng,
            ) -> Result<Job, Error> {
                $body
            }
        }
    };
}

/// Dispatch the exact backend label and one instantiated dimension to its factory.
/// Unknown labels/dimensions panic as caller invariant failures. A preparation Err
/// becomes a callback carrying its preparation diagnostic. Setup is outside timing.
fn job<O: Op>(op: &O, backend: &str, n: usize, spec: &Spec, rng: &mut Rng) -> Job {
    /// Instantiate only DIMS for the selected backend; an unsupported dimension panics.
    macro_rules! dims {
        ($b:ty) => {
            match n {
                1 => op.build::<$b, 1>(spec, rng),
                2 => op.build::<$b, 2>(spec, rng),
                3 => op.build::<$b, 3>(spec, rng),
                4 => op.build::<$b, 4>(spec, rng),
                6 => op.build::<$b, 6>(spec, rng),
                8 => op.build::<$b, 8>(spec, rng),
                12 => op.build::<$b, 12>(spec, rng),
                16 => op.build::<$b, 16>(spec, rng),
                24 => op.build::<$b, 24>(spec, rng),
                32 => op.build::<$b, 32>(spec, rng),
                other => unreachable!("dimension {other} is not instantiated"),
            }
        };
    }
    let built = match backend {
        FIXED16 => dims!(Q16),
        FIXED32 => dims!(Q32),
        FLOAT => dims!(F64Enclosure),
        DYADIC => dims!(DyadicInterval),
        RATIONAL => dims!(RationalInterval),
        other => unreachable!("unknown backend {other}"),
    };
    built.unwrap_or_else(failed)
}

/// Invoke the prepared callback and return its status/shape wrapper.
fn run(job: &Job) -> Ran {
    job()
}

/// Owned sweep axes represented as f64 for the atlas plotting interface.
/// Factories cast them back to dimensions/widths/exponents; the hardcoded caller
/// supplies exactly representable integers, not arbitrary validated user axes.
struct Settings {
    /// All ten compiled dimensions for sweeps and randomized timing samples.
    dims: Vec<f64>,
    /// Dimension subset for two-axis grids.
    grid_dims: Vec<f64>,
    /// Powers of two from two through 4,096 mantissa bits for one-dimensional sweeps.
    bits: Vec<f64>,
    /// Requested widths for dimension/bit grids and selected randomized samples.
    grid_bits: Vec<f64>,
    /// Sorted, deduplicated nominal magnitudes for overflow/conversion exploration.
    exponents: Vec<f64>,
    /// Nonnegative dynamic-range offsets around a zero nominal exponent.
    spreads: Vec<f64>,
}

/// Default sweeps: backends by dimension, 32-bit mantissas near 1 with random
/// shapes; rational and dyadic grids of dimension × endpoint bits; fuzzed
/// shapes, sizes and magnitudes per dimension.
fn by_dimension<O: Op>(
    atlas: &mut Atlas,
    s: &Settings,
    group: &str,
    name: &str,
    description: &str,
    op: &O,
) {
    atlas.operation(group, name, "dimension N", description);
    for backend in BACKENDS {
        atlas.sweep(
            backend,
            &s.dims,
            |n, rng| job(op, backend, n as usize, &Spec::new(32, 0), rng),
            run,
        );
    }
    for backend in [RATIONAL, DYADIC] {
        atlas.grid(
            backend,
            ("dimension N", &s.grid_dims),
            ("endpoint bits", &s.grid_bits),
            |n, bits, rng| job(op, backend, n as usize, &Spec::new(bits as u32, 0), rng),
            run,
        );
    }
    for backend in [RATIONAL, DYADIC, FLOAT] {
        atlas.fuzz(
            backend,
            &s.dims,
            |n, rng| {
                let spec = Spec::new(rng.range(1, 256) as u32, rng.range(-16, 16) as i32);
                job(op, backend, n as usize, &spec, rng)
            },
            run,
        );
    }
}

/// Register four rational shape series at N=4 and draw one dyadic shape per fuzz fixture.
/// An operation's explicit shape override can supersede a series request; labels
/// alone do not establish that its actual operands vary by the requested shape.
fn by_shape<O: Op>(
    atlas: &mut Atlas,
    s: &Settings,
    group: &str,
    name: &str,
    description: &str,
    op: &O,
) {
    atlas.operation(group, &format!("{name} by shape"), "endpoint bits", &format!("{description} Rational recipes with odd perturbation denominators before binary scaling, dimension 4, one interval shape per series."));
    for (kind, shape) in SHAPES {
        atlas.sweep(
            kind,
            &s.bits,
            |bits, rng| {
                let spec = Spec {
                    shape: Some(shape),
                    ..Spec::new(bits as u32, 0)
                };
                job(op, RATIONAL, 4, &spec, rng)
            },
            run,
        );
    }
    atlas.fuzz(
        "dyadic, random shapes",
        &s.grid_bits,
        |bits, rng| {
            let spec = Spec {
                shape: Some(SHAPES[rng.below(SHAPES.len() as u64) as usize].1),
                ..Spec::new(rng.range(1, bits as i64) as u32, 0)
            };
            job(op, DYADIC, 4, &spec, rng)
        },
        run,
    );
}

/// Register magnitude sweeps at N=4 and 24 requested mantissa bits for both fixed
/// families, float and dyadic. Each failure carries
/// a diagnostic identifying whether the recipe or the measured operation failed.
fn by_magnitude<O: Op>(
    atlas: &mut Atlas,
    s: &Settings,
    group: &str,
    name: &str,
    description: &str,
    op: &O,
) {
    atlas.operation(group, &format!("{name} by magnitude"), "magnitude exponent e (entries ≈ 2^e)", &format!("{description} 24-bit mantissas scaled to about 2^e, dimension 4, random shapes; overflow and unrepresentable inputs fail."));
    for backend in [FIXED16, FIXED32, FLOAT, DYADIC] {
        atlas.sweep(
            backend,
            &s.exponents,
            |e, rng| job(op, backend, 4, &Spec::new(24, e as i32), rng),
            run,
        );
    }
}

/// Dynamic range: entries with exponents drawn from ±R, allowing larger dyadic
/// alignment shifts and rational denominators as R grows. Individual samples
/// need not show monotone cost or size, and fixed conversion may quantize or fail.
fn by_range<O: Op>(
    atlas: &mut Atlas,
    s: &Settings,
    group: &str,
    name: &str,
    description: &str,
    op: &O,
) {
    atlas.operation(
        group,
        &format!("{name} by dynamic range"),
        "exponent spread R (entries ≈ 2^[-R, R])",
        &format!(
            "{description} 24-bit mantissas whose exponents are drawn from [-R, R], dimension 8."
        ),
    );
    for backend in BACKENDS {
        atlas.sweep(
            backend,
            &s.spreads,
            |r, rng| {
                let spec = Spec {
                    spread: r as i32,
                    ..Spec::new(24, 0)
                };
                job(op, backend, 8, &spec, rng)
            },
            run,
        );
    }
}

op!(VectorAdd, |spec, rng| {
    let (a, b) = (
        vector::<B, N>(spec, None, rng)?,
        vector::<B, N>(spec, None, rng)?,
    );
    timed(move || a.add(&b, &mut B::context()))
});
op!(VectorScale, |spec, rng| {
    let a = vector::<B, N>(spec, None, rng)?;
    let s = scalar::<B>(spec, None, false, rng)?;
    timed(move || a.scale(&s, &mut B::context()))
});
op!(Dot, |spec, rng| {
    let (a, b) = (
        vector::<B, N>(spec, None, rng)?,
        vector::<B, N>(spec, None, rng)?,
    );
    timed(move || a.dot(&b, &mut B::context()))
});
op!(Hull, |spec, rng| {
    let (a, b) = (
        vector::<B, N>(spec, None, rng)?,
        vector::<B, N>(spec, None, rng)?,
    );
    timed(move || a.hull(&b, &mut B::context()))
});
op!(Intersection, |spec, rng| {
    let (a, b) = (
        vector::<B, N>(spec, None, rng)?,
        vector::<B, N>(spec, None, rng)?,
    );
    let c = a.hull(&b, &mut B::context())?;
    timed(move || a.intersection(&c, &mut B::context()))
});
op!(Subset, |spec, rng| {
    let (a, b) = (
        vector::<B, N>(spec, None, rng)?,
        vector::<B, N>(spec, None, rng)?,
    );
    let c = a.hull(&b, &mut B::context())?;
    timed(move || a.subset_of(&c, &mut B::context()))
});
op!(VectorNormOne, |spec, rng| {
    let a = vector::<B, N>(spec, None, rng)?;
    timed(move || a.norm_one(&mut B::context()))
});
op!(VectorNormInfinity, |spec, rng| {
    let a = vector::<B, N>(spec, None, rng)?;
    timed(move || a.norm_infinity(&mut B::context()))
});
op!(Widths, |spec, rng| {
    let a = vector::<B, N>(spec, None, rng)?;
    timed(move || a.widths(&mut B::context()))
});
op!(WidestAxis, |spec, rng| {
    let a = vector::<B, N>(spec, None, rng)?;
    timed(move || a.widest_axis(&mut B::context()))
});
op!(VectorMidpointRadius, |spec, rng| {
    let form = vector::<B, N>(spec, None, rng)?.midpoint_radius();
    timed(move || {
        let ctx = &mut B::context();
        Ok((form.midpoint_enclosure(ctx)?, form.radius_enclosure(ctx)?))
    })
});
op!(CenteredVectorEnclosure, |spec, rng| {
    let center = vector::<B, N>(spec, Some(Shape::Point), rng)?;
    let radius = radius_vector::<B, N>(spec, rng)?;
    timed(move || {
        let centered = CenteredVector::new(center.clone(), radius.clone());
        centered.and_then(|c| c.enclosure(&mut B::context()))
    })
});
op!(MatrixAdd, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    let b = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.add(&b, &mut B::context()))
});
op!(MatrixVector, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    let x = vector::<B, N>(spec, None, rng)?;
    timed(move || a.mul_vector(&x, &mut B::context()))
});
op!(MatrixMatrix, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    let b = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.mul_matrix(&b, &mut B::context()))
});
op!(AffineEnclosure, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    let x = vector::<B, N>(spec, None, rng)?;
    let t = vector::<B, N>(spec, None, rng)?;
    timed(move || a.affine_enclosure(&x, &t, &mut B::context()))
});
op!(Transpose, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.transpose(&mut B::context()))
});
op!(MatrixNormOne, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.norm_one(&mut B::context()))
});
op!(MatrixNormInfinity, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.norm_infinity(&mut B::context()))
});
op!(MeasureInfinity, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.measure_infinity(&mut B::context()))
});
op!(RowDominance, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.row_dominance_margins(&mut B::context()))
});
op!(IdentityMinus, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.identity_minus(&mut B::context()))
});
op!(ContractionMargin, |spec, rng| {
    let a = matrix::<B, N, N>(spec, None, rng)?;
    timed(move || a.contraction_margin_infinity(&mut B::context()))
});
op!(MatrixMidpointRadius, |spec, rng| {
    let form = matrix::<B, N, N>(spec, None, rng)?.midpoint_radius();
    timed(move || {
        let ctx = &mut B::context();
        Ok((form.midpoint_enclosure(ctx)?, form.radius_enclosure(ctx)?))
    })
});
op!(CenteredMatrixEnclosure, |spec, rng| {
    let center = matrix::<B, N, N>(spec, Some(Shape::Point), rng)?;
    let radius = IntervalMatrix::<B, N, N>::new(array(|| {
        array(|| scalar(spec, Some(Shape::Point), true, rng))
    })?)?;
    timed(move || {
        let centered = CenteredMatrix::new(center.clone(), radius.clone());
        centered.and_then(|c| c.enclosure(&mut B::context()))
    })
});
op!(AffineImageEnclosure, |spec, rng| {
    let map = point_map::<B, N>(spec, spec.exp, rng)?;
    let image = map.image(vector::<B, N>(spec, None, rng)?);
    timed(move || image.enclosure(&mut B::context()))
});
op!(AffineImageRestrict, |spec, rng| {
    let map = point_map::<B, N>(spec, spec.exp, rng)?;
    let source = vector::<B, N>(spec, None, rng)?;
    let restriction = source.hull(&vector::<B, N>(spec, None, rng)?, &mut B::context())?;
    let image = map.image(source);
    timed(move || {
        let mut context = B::context();
        image
            .restrict_parameters(&restriction, &mut context)
            .and_then(|r| r.enclosure(&mut context))
    })
});
op!(TranslatedBoxImage, |spec, rng| {
    let map = point_map::<B, N>(spec, spec.exp, rng)?;
    let centered = CenteredVector::new(
        vector::<B, N>(spec, Some(Shape::Point), rng)?,
        radius_vector::<B, N>(spec, rng)?,
    )?;
    let image = map.image(centered.affine_source(&mut B::context())?);
    timed(move || image.enclosure(&mut B::context()))
});
op!(Chain, |spec, rng| {
    // Map entries near 1/4 keep row sums near 1 at small dimensions.
    let mut chain =
        AffineChain::<B, IntervalVector<B, N>, N, 64>::new(vector::<B, N>(spec, None, rng)?);
    for _ in 0..spec.count {
        chain.push(point_map::<B, N>(spec, spec.exp - 2, rng)?)?;
    }
    timed(move || chain.enclosure(&mut B::context()))
});
/// Prepare the coefficient matrix A = I + E and the point preconditioner Y for
/// the Krawczyk workload. A specified shape controls every perturbation entry;
/// dimension and magnitude sweeps use narrow entries by default.
fn krawczyk_matrices<B: Backend, const N: usize>(
    spec: &Spec,
    rng: &mut Rng,
) -> Result<[IntervalMatrix<B, N, N>; 2], Error> {
    let small = Spec {
        exp: spec.exp - 4 - (usize::BITS - N.leading_zeros()) as i32,
        ..*spec
    };
    let identity =
        IntervalMatrix::<B, N, N>::new(array(|| array(|| B::zero().map_err(Error::from)))?)?
            .identity_minus(&mut B::context())?;
    let a = identity.add(
        &matrix::<B, N, N>(&small, Some(spec.shape.unwrap_or(Shape::Narrow)), rng)?,
        &mut B::context(),
    )?;
    let y = identity.sub(
        &matrix::<B, N, N>(&small, Some(Shape::Point), rng)?,
        &mut B::context(),
    )?;
    Ok([a, y])
}

op!(Krawczyk, |spec, rng| {
    let [a, y] = krawczyk_matrices::<B, N>(spec, rng)?;
    let unit = Spec {
        shape: Some(Shape::Point),
        bits: 1,
        exp: 0,
        ..*spec
    };
    let b = vector::<B, N>(spec, Some(Shape::Point), rng)?;
    let c = vector::<B, N>(spec, Some(Shape::Point), rng)?;
    let radius = vector::<B, N>(&unit, Some(Shape::Point), rng)?;
    let x = c
        .sub(&radius, &mut B::context())?
        .hull(&c.add(&radius, &mut B::context())?, &mut B::context())?;
    timed(move || {
        let ctx = &mut B::context();
        // K(X) = c - Y (A c - b) + (I - Y A)(X - c), accepted if K ⊂ int X.
        let residual = a.mul_vector(&c, ctx)?.sub(&b, ctx)?;
        let correction = y.mul_vector(&residual, ctx)?;
        let remainder = y.mul_matrix(&a, ctx)?.identity_minus(ctx)?;
        let margin = remainder.contraction_margin_infinity(ctx)?;
        let spread = remainder.mul_vector(&x.sub(&c, ctx)?, ctx)?;
        let k = c.sub(&correction, ctx)?.add(&spread, ctx)?;
        Ok((k.interior_subset_of(&x, ctx)?, margin))
    })
});

/// Dyadic-only partition helpers, by dimension.
trait DyadicOp {
    /// Prepare one dimension-specific dyadic job, reporting construction/selection errors.
    fn build<const N: usize>(&self, spec: &Spec, rng: &mut Rng) -> Result<Job, Error>;
}

/// Dispatch a dyadic operation over DIMS; unknown dimensions panic and preparation
/// errors remain available as preparation diagnostics.
fn dyadic_job<O: DyadicOp>(op: &O, n: usize, spec: &Spec, rng: &mut Rng) -> Job {
    let built = match n {
        1 => op.build::<1>(spec, rng),
        2 => op.build::<2>(spec, rng),
        3 => op.build::<3>(spec, rng),
        4 => op.build::<4>(spec, rng),
        6 => op.build::<6>(spec, rng),
        8 => op.build::<8>(spec, rng),
        12 => op.build::<12>(spec, rng),
        16 => op.build::<16>(spec, rng),
        24 => op.build::<24>(spec, rng),
        32 => op.build::<32>(spec, rng),
        other => unreachable!("dimension {other} is not instantiated"),
    };
    built.unwrap_or_else(failed)
}

/// Select a widest-axis exact dyadic split; callback success requires two returned halves.
struct Bisect;
/// Prepare the source and axis before timing, leaving only bisection in the callback.
impl DyadicOp for Bisect {
    /// Choose an explicit shape or one of the three nonpoint shapes, construct the
    /// box and select its widest axis outside timing. The callback uses a fresh budget;
    /// a singleton returns a distinct no-split diagnostic. Both returned children
    /// survive through the resource measurement.
    fn build<const N: usize>(&self, spec: &Spec, rng: &mut Rng) -> Result<Job, Error> {
        // Random shapes exclude points, which have no axis to split.
        let shape = spec
            .shape
            .unwrap_or_else(|| SHAPES[1 + rng.below(3) as usize].1);
        let a = vector::<DyadicInterval, N>(spec, Some(shape), rng)?;
        let axis = a.widest_axis(&mut DyadicInterval::context())?.unwrap_or(0);
        Ok(Box::new(move || {
            match a.bisect_axis(axis, &mut DyadicInterval::context()) {
                Ok(Some(children)) => Ran::Completed(Box::new(children)),
                Ok(None) => Ran::NoSplit,
                Err(error) => Ran::Evaluation(error),
            }
        }))
    }
}

/// Select outward dyadic regridding at a fixed offset from the recipe exponent.
struct Regrid;
/// Prepare source bounds once and regrid with a fresh dyadic context on every call.
impl DyadicOp for Regrid {
    /// Construct the source and retain precision=spec.exp-16 outside timing. Each
    /// callback projects outward on that grid with a fresh budget; its output stays alive through measurement.
    /// Per-entry exponent spread means this is not always 16 bits below every leading bit.
    fn build<const N: usize>(&self, spec: &Spec, rng: &mut Rng) -> Result<Job, Error> {
        let a = vector::<DyadicInterval, N>(spec, None, rng)?;
        // Keep 16 bits below the leading bit.
        let precision = spec.exp - 16;
        timed(move || a.regrid(precision, &mut DyadicInterval::context()))
    }
}

/// Register nonpoint shape series at N=4, a dimension/bit grid, and seeded randomized
/// samples. Explicit nonpoint shape applies only to series; other requests delegate
/// shape selection to the operation. Runner filtering and stop rules can omit points.
fn dyadic_operation<O: DyadicOp>(
    atlas: &mut Atlas,
    s: &Settings,
    name: &str,
    description: &str,
    op: &O,
) {
    atlas.operation("subdivision", name, "endpoint bits", description);
    for (kind, shape) in SHAPES.into_iter().skip(1) {
        atlas.sweep(
            kind,
            &s.bits,
            |bits, rng| {
                let spec = Spec {
                    shape: Some(shape),
                    ..Spec::new(bits as u32, 0)
                };
                dyadic_job(op, 4, &spec, rng)
            },
            run,
        );
    }
    atlas.grid(
        "random shapes",
        ("dimension N", &s.grid_dims),
        ("endpoint bits", &s.grid_bits),
        |n, bits, rng| dyadic_job(op, n as usize, &Spec::new(bits as u32, 0), rng),
        run,
    );
    atlas.fuzz(
        "random shapes",
        &s.dims,
        |n, rng| {
            let spec = Spec::new(rng.range(2, 512) as u32, rng.range(-64, 64) as i32);
            dyadic_job(op, n as usize, &spec, rng)
        },
        run,
    );
}

/// Parse runner options, register all workloads and sweep axes, then emit the JSON atlas.
/// Dimensions range from one to 32; shape widths reach 4096 bits, grid widths 1024,
/// and magnitude/spread axes reach 1024. Chain sweeps reach the stored capacity 64.
/// Operation and series labels seed the input streams. Registration orders the output; filters may leave declarations
/// without measured series. Runner output is stdout or the requested path; invalid
/// arguments and output I/O errors panic. No process-wide timeout is installed.
fn main() {
    let mut atlas = Atlas::from_args("hyperlattice-interval");
    let mut exponents: Vec<f64> = (-1024..=1024)
        .step_by(64)
        .chain((-48..=48).step_by(8))
        .map(f64::from)
        .collect();
    exponents.sort_by(f64::total_cmp);
    exponents.dedup();
    let s = Settings {
        dims: DIMS.iter().map(|&n| n as f64).collect(),
        grid_dims: vec![1.0, 2.0, 4.0, 8.0, 16.0, 32.0],
        bits: powers_of_two(1, 12),
        grid_bits: powers_of_two(1, 10),
        exponents,
        spreads: [0, 1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024]
            .map(f64::from)
            .to_vec(),
    };
    let s = &s;
    let a = &mut atlas;

    by_dimension(
        a,
        s,
        "vector",
        "vector add",
        "Lanewise interval sum a + b.",
        &VectorAdd,
    );
    by_shape(
        a,
        s,
        "vector",
        "vector add",
        "Lanewise interval sum.",
        &VectorAdd,
    );
    by_dimension(
        a,
        s,
        "vector",
        "vector scale",
        "Every lane times one interval scalar.",
        &VectorScale,
    );
    by_dimension(
        a,
        s,
        "vector",
        "dot",
        "Interval dot product: N products and N sums in one context.",
        &Dot,
    );
    by_shape(a, s, "vector", "dot", "Interval dot product.", &Dot);
    by_magnitude(a, s, "vector", "dot", "Interval dot product.", &Dot);
    by_range(a, s, "vector", "dot", "Interval dot product.", &Dot);
    by_dimension(
        a,
        s,
        "vector",
        "hull",
        "Lanewise smallest enclosing box of two boxes.",
        &Hull,
    );
    by_dimension(
        a,
        s,
        "vector",
        "intersection",
        "Lanewise intersection of a box with a box containing it.",
        &Intersection,
    );
    by_dimension(
        a,
        s,
        "vector",
        "subset of",
        "Inclusion test of a box in a box containing it (every lane checked).",
        &Subset,
    );
    by_dimension(
        a,
        s,
        "norms",
        "vector norm one",
        "Enclosure of the sum of lane absolute values.",
        &VectorNormOne,
    );
    by_dimension(
        a,
        s,
        "norms",
        "vector norm infinity",
        "Enclosure of the largest lane absolute value.",
        &VectorNormInfinity,
    );
    by_dimension(
        a,
        s,
        "widths",
        "widths",
        "Exact width of every lane.",
        &Widths,
    );
    by_shape(a, s, "widths", "widths", "Exact lane widths.", &Widths);
    by_dimension(
        a,
        s,
        "widths",
        "widest axis",
        "Index of the widest lane by exact width comparison.",
        &WidestAxis,
    );
    by_dimension(
        a,
        s,
        "center-radius",
        "midpoint-radius vector",
        "Outward midpoint and radius enclosures of every lane.",
        &VectorMidpointRadius,
    );
    by_shape(
        a,
        s,
        "center-radius",
        "midpoint-radius vector",
        "Outward midpoint and radius enclosures.",
        &VectorMidpointRadius,
    );
    by_dimension(
        a,
        s,
        "center-radius",
        "centered vector enclosure",
        "Validate an exact center/radius box (point center, nonnegative point radius) and project it to its Cartesian enclosure.",
        &CenteredVectorEnclosure,
    );

    by_dimension(
        a,
        s,
        "matrix",
        "matrix add",
        "Entrywise interval sum of two N×N matrices.",
        &MatrixAdd,
    );
    by_dimension(
        a,
        s,
        "matrix",
        "matrix × vector",
        "N×N interval matrix times an interval vector.",
        &MatrixVector,
    );
    by_shape(
        a,
        s,
        "matrix",
        "matrix × vector",
        "Interval matrix-vector product.",
        &MatrixVector,
    );
    by_magnitude(
        a,
        s,
        "matrix",
        "matrix × vector",
        "Interval matrix-vector product.",
        &MatrixVector,
    );
    by_range(
        a,
        s,
        "matrix",
        "matrix × vector",
        "Interval matrix-vector product.",
        &MatrixVector,
    );
    by_dimension(
        a,
        s,
        "matrix",
        "matrix multiply",
        "N×N interval matrix product (N³ scalar products).",
        &MatrixMatrix,
    );
    by_shape(
        a,
        s,
        "matrix",
        "matrix multiply",
        "Interval matrix product.",
        &MatrixMatrix,
    );
    by_magnitude(
        a,
        s,
        "matrix",
        "matrix multiply",
        "Interval matrix product.",
        &MatrixMatrix,
    );
    by_dimension(
        a,
        s,
        "matrix",
        "affine enclosure",
        "Cartesian enclosure A·x + t of an interval affine expression.",
        &AffineEnclosure,
    );
    by_dimension(
        a,
        s,
        "matrix",
        "transpose",
        "Owned transpose through the arithmetic context.",
        &Transpose,
    );
    by_dimension(
        a,
        s,
        "norms",
        "matrix norm one",
        "Enclosure of the induced 1-norm (largest absolute column sum).",
        &MatrixNormOne,
    );
    by_dimension(
        a,
        s,
        "norms",
        "matrix norm infinity",
        "Enclosure of the induced ∞-norm (largest absolute row sum).",
        &MatrixNormInfinity,
    );
    by_shape(
        a,
        s,
        "norms",
        "matrix norm infinity",
        "Induced ∞-norm enclosure.",
        &MatrixNormInfinity,
    );
    by_dimension(
        a,
        s,
        "norms",
        "measure infinity",
        "Enclosure of the logarithmic ∞-norm (diagonal plus off-diagonal absolute row sums).",
        &MeasureInfinity,
    );
    by_dimension(
        a,
        s,
        "norms",
        "row dominance margins",
        "Per-row |a_ii| minus off-diagonal absolute sums.",
        &RowDominance,
    );
    by_dimension(
        a,
        s,
        "contraction",
        "identity minus",
        "Subtract each entry of the supplied matrix from the corresponding identity entry.",
        &IdentityMinus,
    );
    by_dimension(
        a,
        s,
        "contraction",
        "contraction margin infinity",
        "1 - ‖A‖∞, a contraction certificate margin.",
        &ContractionMargin,
    );
    by_dimension(
        a,
        s,
        "center-radius",
        "midpoint-radius matrix",
        "Outward midpoint and radius enclosures of every entry.",
        &MatrixMidpointRadius,
    );
    by_dimension(
        a,
        s,
        "center-radius",
        "centered matrix enclosure",
        "Validate an exact center/radius matrix and project it to its Cartesian enclosure.",
        &CenteredMatrixEnclosure,
    );

    by_dimension(
        a,
        s,
        "affine",
        "affine image enclosure",
        "Cartesian enclosure of the exact image of a box under a point map x -> A x + b.",
        &AffineImageEnclosure,
    );
    by_shape(
        a,
        s,
        "affine",
        "affine image enclosure",
        "Exact affine image enclosure.",
        &AffineImageEnclosure,
    );
    by_dimension(
        a,
        s,
        "affine",
        "affine image restrict",
        "Restrict an affine image's parameter box, then enclose the image.",
        &AffineImageRestrict,
    );
    by_dimension(
        a,
        s,
        "affine",
        "translated-box image enclosure",
        "Enclosure of the image of a center/offset source under a point map.",
        &TranslatedBoxImage,
    );

    a.operation("affine", "affine chain enclosure", "chain length (maps)", "Enclosure of a box pushed through k retained point maps (entries near 1/4), dimension 3; the chain composes maps before evaluating the source.");
    let lengths = [
        1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0, 48.0, 64.0,
    ];
    let chain = |backend: &str, n: usize, k: f64, rng: &mut Rng| {
        let spec = Spec {
            count: k as usize,
            ..Spec::new(32, 0)
        };
        job(&Chain, backend, n, &spec, rng)
    };
    for backend in BACKENDS {
        a.sweep(backend, &lengths, |k, rng| chain(backend, 3, k, rng), run);
    }
    for backend in [RATIONAL, FLOAT] {
        a.grid(
            backend,
            ("chain length", &lengths),
            ("dimension N", &[1.0, 2.0, 3.0, 4.0, 8.0]),
            |k, n, rng| chain(backend, n as usize, k, rng),
            run,
        );
    }

    by_dimension(
        a,
        s,
        "contraction",
        "krawczyk step",
        "One Krawczyk test for A x = b: K = c - Y(Ac - b) + (I - YA)(X - c) and K ⊂ int X, with the ∞-norm contraction margin of I - YA.",
        &Krawczyk,
    );
    by_shape(
        a,
        s,
        "contraction",
        "krawczyk step",
        "Evaluate the inclusion and margin. Shape selects the coefficient perturbation E in A = I + E; Y remains a point matrix.",
        &Krawczyk,
    );
    by_magnitude(
        a,
        s,
        "contraction",
        "krawczyk step",
        "One Krawczyk test.",
        &Krawczyk,
    );

    dyadic_operation(
        a,
        s,
        "bisect axis",
        "Split a dyadic box at the midpoint of its widest axis (dimension 4 in the series; random shapes exclude points, which cannot be split).",
        &Bisect,
    );
    dyadic_operation(
        a,
        s,
        "regrid",
        "Round every lane outward to the grid 2^(e-16) (dimension 4 in the series).",
        &Regrid,
    );
    atlas.finish();
}

/// Regression fixtures for the boundary between prepared jobs and recorded outcomes.
#[cfg(test)]
mod tests {
    use super::*;
    use perf_atlas::Outcome;
    use std::cell::Cell;
    use std::rc::Rc;

    /// Shape inspection reads the returned value even when a later call would differ.
    #[test]
    fn resource_shape_belongs_to_the_timed_call() {
        let count = Rc::new(Cell::new(0u32));
        let calls = count.clone();
        let job = timed(move || {
            let n = calls.get() + 1;
            calls.set(n);
            let x = (BigInt::from(1) << n) + 1;
            Ok(DyadicInterval::new(x, BigInt::from(1) << (n + 1), 0)?)
        })
        .unwrap();
        let first = job();
        let second = job();
        assert_eq!(first.shape().unwrap().bits, 3);
        assert_eq!(second.shape().unwrap().bits, 4);
        assert_eq!(first.shape().unwrap().bits, 3);
        assert_eq!(count.get(), 2);
    }

    /// The neighboring binary64 grid points enclose both exact endpoints at the first lost integer bit.
    #[test]
    fn float_fixture_respects_outward_rounding() {
        let base = 1_i64 << 53;
        let mut p = pair(&Spec::new(2, 0), None, false, &mut Rng::new(1));
        p.lo = (base + 3).into();
        p.hi = (base + 5).into();
        p.scale = 0;
        if !F64Enclosure::backend_supported() {
            assert_eq!(
                F64Enclosure::from_pair(&p),
                Err(IntervalError::UnqualifiedEnvironment)
            );
            return;
        }
        assert_eq!(
            F64Enclosure::from_pair(&p).unwrap().bounds(),
            Some(((base + 2) as f64, (base + 6) as f64))
        );
        p.hi = p.lo.clone();
        assert_eq!(
            F64Enclosure::from_pair(&p).unwrap().bounds(),
            Some(((base + 2) as f64, (base + 2) as f64))
        );

        // Negative half of the least subnormal rounds toward -infinity for a point fixture.
        p.lo = (-1).into();
        p.hi = (-1).into();
        p.scale = -1075;
        assert_eq!(
            F64Enclosure::from_pair(&p).unwrap().bounds(),
            Some((-f64::from_bits(1), -f64::from_bits(1)))
        );
    }

    /// Arbitrary-sized exact widths count as returned scalars and retain their mantissa lengths.
    #[test]
    fn widths_are_measured_when_returned() {
        let op = job(
            &Widths,
            DYADIC,
            4,
            &Spec {
                shape: Some(Shape::Straddle),
                ..Spec::new(64, 0)
            },
            &mut Rng::new(1),
        );
        let shape = op().shape().unwrap();
        assert_eq!(shape.nodes, 4);
        assert!(shape.bits > 1);
    }

    /// An off-diagonal entry of I + E equals E. Inspect it exactly for each shape,
    /// and require the preconditioner to retain singleton entries in every case.
    #[test]
    fn krawczyk_series_selects_the_coefficient_geometry() {
        for (_, shape) in SHAPES {
            let spec = Spec {
                shape: Some(shape),
                ..Spec::new(12, 0)
            };
            let [a, y] = krawczyk_matrices::<DyadicInterval, 2>(&spec, &mut Rng::new(7)).unwrap();
            let (lo, hi, _) = a.rows().unwrap()[0][1].bounds().unwrap();
            let zero = BigInt::from(0);
            match shape {
                Shape::Point => assert_eq!(lo, hi),
                Shape::Narrow => assert_eq!(hi - lo, BigInt::from(1)),
                Shape::Wide => {
                    assert!(hi - lo > BigInt::from(1));
                    assert!(hi < &zero || lo > &zero);
                }
                Shape::Straddle => assert!(lo < &zero && hi > &zero),
            }
            assert!(
                y.rows()
                    .unwrap()
                    .iter()
                    .flatten()
                    .all(DyadicInterval::is_singleton)
            );
        }
    }

    /// Distinguish a valid singleton with no partition from a completed two-child split.
    #[test]
    fn bisection_reports_both_children_or_its_no_split_reason() {
        for (shape, split) in [(Shape::Point, false), (Shape::Narrow, true)] {
            let spec = Spec {
                shape: Some(shape),
                ..Spec::new(8, 0)
            };
            let result = dyadic_job(&Bisect, 3, &spec, &mut Rng::new(1))();
            assert_eq!(result.succeeded(), split);
            if split {
                assert_eq!(result.shape().unwrap().nodes, 6);
            } else {
                assert_eq!(
                    result.reason().as_deref(),
                    Some("bisection produced no children")
                );
            }
        }
    }

    /// A prepared job can still exhaust arithmetic. Preserve that separate stage and
    /// avoid advertising output storage when the computation returned an error.
    #[test]
    fn evaluation_failure_keeps_its_cause() {
        let op = timed(|| Err::<Q16, _>(Error::Scalar(IntervalError::WorkExhausted))).unwrap();
        let result = op();
        assert!(!result.succeeded());
        assert_eq!(
            result.reason().as_deref(),
            Some("evaluation: Scalar(WorkExhausted)")
        );
        assert_eq!(result.shape(), None);
    }

    /// A fixed-grid exponent beyond storage must retain its input-stage overflow diagnostic.
    #[test]
    fn preparation_failure_keeps_its_cause() {
        let op = job(&VectorAdd, FIXED16, 2, &Spec::new(32, 80), &mut Rng::new(0));
        let result = op();
        assert!(!result.succeeded());
        let reason = result.reason().unwrap();
        assert!(reason.contains("Overflow"), "{reason}");
        assert!(reason.contains("repar"), "{reason}");
    }
}
