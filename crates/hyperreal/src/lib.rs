//! Exact rational, symbolic real, and computable real arithmetic.
//!
//! [`Rational`] owns exact signed fractions with arbitrary-width integer magnitudes.
//! [`Real`] combines rational scales, recognized symbolic forms and retained
//! computable expressions, exposing checked operations and conservative facts for
//! higher layers. [`Computable`] is the lower-level shared expression graph: its
//! native constructors have operation-specific domain obligations and are not all
//! checked admission points. Retaining an exact recipe does not prove that every
//! query on it terminates or that every mathematical equality is recognized.
//!
//! The crate root reexports these scalar types, structural fact/decision carriers,
//! exact dyadic line constructions, and reusable determinant/linear-form filters.
//! Those specialized carriers retain the domains of their owning implementations;
//! a failed fast filter is not proof of a geometric classification. This facade
//! adds no region topology, fill rule or predicate-policy authority.
//!
//! # Exact input and explicit decisions
//!
//! Finite float ingress retains the exact binary value, so `0.1_f64` differs from
//! one tenth. Use a ratio or parsed decimal for that value. NaN and infinity are
//! rejected by checked scalar conversion. Display and explicitly lossy primitive
//! exports are numerical views, not native exact interchange or predicate evidence.
//!
//! ```
//! use hyperreal::{CertifiedRealSign, Problem, Rational, Real, RealSign};
//!
//! let tenth = Rational::fraction(1, 10)?;
//! assert_eq!("0.1".parse::<Rational>()?, tenth);
//! assert_ne!(Rational::try_from(0.1_f64)?, tenth);
//! assert_eq!(&tenth + &tenth, Rational::fraction(1, 5)?);
//! assert_eq!(Rational::try_from(f64::NAN), Err(Problem::NotANumber));
//!
//! let root = Real::from(2).sqrt()?;
//! let sign = root.certified_sign_until(-64);
//! assert!(matches!(sign, CertifiedRealSign::Known { sign: RealSign::Positive, .. }));
//! # Ok::<(), Problem>(())
//! ```
//!
//! Structural facts may remain unknown, and `Real`'s structural equality is not a
//! complete mathematical decision procedure. Certificate-bearing methods such as
//! [`Real::certified_sign_until`] and [`Real::certified_eq_until`] preserve a known
//! result's proof route or explicit uncertainty. Keep those receipts when downstream
//! work needs their evidence; an unknown result is not zero, false or permanent
//! undecidability. Precision floors limit requested refinement, not total work,
//! expression size, memory or elapsed time; cached evidence may already be finer.
//!
//! [`Problem`] is a payload-free error category, not a complete resource receipt.
//! Consult individual operations for failure behavior: not every API returns
//! `Result`, and some operator/domain violations panic. Exact storage does not make
//! all inputs valid or establish a uniform resource bound.
//!
//! # Features and implementation documentation
//!
//! There are no default features. Optional features add:
//!
//! - `simple`: the `Simple` prefix-expression parser/evaluator and calculator binary.
//! - `serde`: scalar/graph Serde implementations and Real JSON/CBOR convenience APIs.
//!   Import rechecks supported certificate/domain obligations and can fail; live
//!   caches and allocation identity are not preserved by serialization.
//! - `dispatch-trace`: the public collector and compiled dispatch instrumentation.
//!   Recording still requires a thread-local scope; counts are not proof receipts.
//! - `cached-f32-approx` and `cached-f64-approx`: selected primitive-view cache paths.
//!   These are not global on/off switches for every cache: binary64 projection
//!   caching also exists without them. Cached views do not replace exact storage.
//!
//! From the workspace root, build private implementation documentation with:
//!
//! ```text
//! cargo doc -p hyperreal --lib --all-features --no-deps --document-private-items
//! ```
//!
//! Existing doc-hidden items additionally need an unstable-capable Rustdoc with
//! `-Z unstable-options --document-hidden-items`, for example via `RUSTDOCFLAGS`.
//! Private/hidden documentation flags do not admit `cfg(test)` helpers or Verus-only
//! declarations to an ordinary library build. Those need
//! separate configuration review; successful Rustdoc generation alone does not
//! establish full item coverage, semantic review or formal verification.
//!
//! The private trace macro is reexported crate-locally for instrumentation callers;
//! its visibility and feature-dependent argument evaluation remain unchanged.
//! Test-only MPFR cleanup supports Rug-based oracles and is absent from the normal
//! library dependency graph.

mod rational;
mod verified;
/// Keeps a dyadic origin and direction for repeated supporting-line calculations.
///
pub use crate::rational::ExactDyadicLine2;
/// Retains both line parameters as exact quotients for later materialization.
///
pub use crate::rational::ExactDyadicLineParameters2;
/// Defers both intersection coordinates over one native dyadic determinant.
///
pub use crate::rational::ExactDyadicLinePoint2;
/// Retains parameter quotients when a four-limb dyadic determinant is needed.
///
pub use crate::rational::ExactDyadicWideLineParameters2;
/// Shares a four-limb determinant between deferred exact planar coordinates.
///
pub use crate::rational::ExactDyadicWideLinePoint2;
/// Represents exact fractions with arbitrary-width integers and a positive denominator.
///
pub use crate::rational::Rational;
/// Limits rational cache publication during synchronous temporary arithmetic.
///
pub use crate::rational::TransientArithmetic;

mod structural;
/// Separates proved equality and inequality from a bounded query that did not decide.
///
pub use crate::structural::CertifiedRealEquality;
/// Keeps the proof route for a known ordering or the requested floor on failure to decide.
///
pub use crate::structural::CertifiedRealOrdering;
/// Pairs a proved sign with its certificate or reports an unresolved query.
///
pub use crate::structural::CertifiedRealSign;
/// Summarizes recognized domain conditions before applying unary operations.
///
pub use crate::structural::DomainFacts;
/// Distinguishes an unresolved domain check from a proved violation.
///
pub use crate::structural::DomainStatus;
/// Identifies structural constants and leaves other degrees unknown.
///
pub use crate::structural::ExpressionDegree;
/// Collects recognized identities without treating unrecognized cases as inequalities.
///
pub use crate::structural::IdentityFacts;
/// Describes the leading binary position of a nonzero value and whether it is exact.
///
pub use crate::structural::MagnitudeBits;
/// Collects structural comparisons against common scalar thresholds.
///
pub use crate::structural::OrderingFacts;
/// Provides range information for planning explicit primitive conversions.
///
pub use crate::structural::PrimitiveFacts;
/// Classifies exponent range without guaranteeing a correctly rounded float.
///
pub use crate::structural::PrimitiveFloatStatus;
/// Summarizes recognized numerator and denominator properties without approximation.
///
pub use crate::structural::RationalFacts;
/// Groups stored rational representations by cost for arithmetic planning.
///
pub use crate::structural::RationalStorageClass;
/// Adds opt-in identity, domain and representation detail to basic scalar inspection.
///
pub use crate::structural::RealDetailedFacts;
/// Identifies the proof route for a mathematical equality or inequality decision.
///
pub use crate::structural::RealEqualityCertificate;
/// Records how the order of two exact expressions was established.
///
pub use crate::structural::RealOrderingCertificate;
/// Describes a known negative, zero or positive value.
///
pub use crate::structural::RealSign;
/// Identifies the evidence used to decide a scalar sign.
///
pub use crate::structural::RealSignCertificate;
/// Collects available sign, zero, magnitude and rational representation information.
///
pub use crate::structural::RealStructuralFacts;
/// Summarizes graph depth, node counts and payload sizes subject to traversal limits.
///
pub use crate::structural::RepresentationSize;
/// Reports an exact threshold comparison when available and leaves other cases open.
///
pub use crate::structural::StructuralComparison;
/// Classifies the retained symbolic form, which can differ between equal values.
///
pub use crate::structural::StructuralKind;
/// Tracks families of symbolic dependencies without recording individual node identities.
///
pub use crate::structural::SymbolicDependencyMask;
/// Reports recognized properties of the retained basis before further simplification.
///
pub use crate::structural::SymbolicFacts;
/// Distinguishes known zero, proved nonzero and missing evidence.
///
pub use crate::structural::ZeroKnowledge;
/// Recognizes zero and signed units with a common fallback for all other cases.
///
pub use crate::structural::ZeroOneMinusOneStatus;
/// Identifies zero and one when the stored form supplies the required evidence.
///
pub use crate::structural::ZeroOneStatus;

mod trace;
/// Forward the feature-selected trace macro for crate-local path-based invocations.
/// This alias neither exports a public macro nor starts a recording scope.
pub(crate) use trace::trace_dispatch;

#[cfg(feature = "dispatch-trace")]
pub mod dispatch_trace;

mod computable;
/// Retains a real expression for demand-driven approximation with cooperative stopping.
///
pub use crate::computable::Computable;

mod real;
/// Tests planar orientation with checked integer line coefficients for rational inputs.
///
pub use crate::real::AffineDet2ExactWordFilter;
/// Shares exact homogeneous query coordinates across checked planar orientation tests.
///
pub use crate::real::AffineDet2ExactWordQuery;
/// Reuses a fixed planar direction and its rounding bounds for orientation queries.
///
pub use crate::real::AffineDet2Filter;
/// Shares endpoint conversion between directed line tests on a pair of segments.
///
pub use crate::real::AffineDet2PairFilter;
/// Reuses homogeneous cofactors for checked rational orientation tests in space.
///
pub use crate::real::AffineDet3ExactWordFilter;
/// Filters translated orientation determinants against three fixed binary64 points.
///
pub use crate::real::AffineDet3Filter;
/// Attempts to certify the translated in-circle determinant sign for a query point.
///
pub use crate::real::Incircle2Filter;
/// Attempts to certify the translated in-sphere determinant sign for a query point.
///
pub use crate::real::Insphere3Filter;
/// Tests a spatial linear form with fixed, losslessly represented binary64 coefficients.
///
pub use crate::real::LinearForm3Filter;
/// Uses certified coordinate bounds to filter orientation against a directed line.
///
pub use crate::real::RationalLine2Filter;
/// Filters four-term dot products with scaled coefficient approximations and error bounds.
///
pub use crate::real::RationalLinearForm4Filter;
/// Shares bounded approximations at a common scale across homogeneous dot products.
///
pub use crate::real::RationalLinearForm4Query;
/// Retains three coordinate enclosures for repeated spatial queries.
///
pub use crate::real::RationalPoint3Query;
/// Combines rational scaling with a symbolic or computable basis for exact arithmetic.
///
pub use crate::real::Real;
/// Distinguishes dyadic coordinates from a shared non-dyadic denominator.
///
pub use crate::real::RealExactSetDenominatorKind;
/// Groups sets by the largest binary denominator shift needed for their values.
///
pub use crate::real::RealExactSetDyadicExponentClass;
/// Collects common rational structure across borrowed real values for kernel selection.
///
pub use crate::real::RealExactSetFacts;
/// Summarizes known signs for scheduling arithmetic on a collection.
///
pub use crate::real::RealExactSetSignPattern;
/// Selects a lowercase or uppercase exponent marker when formatting a real.
///
pub use crate::real::ScientificCase;
/// Borrow a scalar directly or with its sign reversed without constructing a new scale.
///
pub use crate::real::SignedRealRef;

#[cfg(feature = "simple")]
mod simple;
#[cfg(feature = "simple")]
/// Parses prefix expressions with exact rational leaves and deferred symbol lookup.
///
pub use crate::simple::Simple;

mod problem;
/// Distinguishes scalar failure categories without retaining operands or a cause chain.
///
pub use crate::problem::Problem;

#[cfg(feature = "serde")]
mod serde;

/// Test-only interval oracle for integer samples checked against directed MPFR bounds.
#[cfg(test)]
#[path = "../tests/support/mpfr_enclosure.rs"]
mod mpfr_enclosure;

/// Register thread-local MPFR cleanup for library test oracles.
#[cfg(test)]
#[path = "../tests/support/mpfr.rs"]
mod mpfr_test;
