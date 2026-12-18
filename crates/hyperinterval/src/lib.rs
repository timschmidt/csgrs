//! Scalar sets with explicit empty states, exact endpoints and checked ingress.
//!
//! Hyperinterval encloses; Hyperlimit decides; Hypersolve certifies. A set
//! containing zero is not evidence that an exact point equals zero. Set carriers
//! do not implement scalar ordering or implicitly select a midpoint. Exact width
//! values have a separate measurement contract and mathematical value ordering.
//!
//! The default build is allocation-free `no_std`. `integer` enables discrete
//! integer sets; `fixed` enables closed real intervals on an exact binary
//! lattice. Neither feature depends on Hyperreal. Optional `serde` validates
//! endpoint order and scale on import. There is no ambient rounding state.
//!
//! With `dyadic`, interval arithmetic uses integer mantissas, a binary
//! exponent and an explicit size/work budget. With `rational`, finite bounds
//! retain exact ratios. Extended and split carriers represent unbounded or
//! disconnected images where the operation supports them. Functions with a
//! restricted real domain can return a range together with its domain coverage.
//! The `float-proposal` types retain candidate endpoints. For directed
//! finite IEEE enclosures use `float-enclosure`, which checks target
//! qualification at nonempty ingress. The `real-ball` feature retains an
//! exact real center and rational radius for later enclosure requests.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

#[cfg(feature = "dyadic")]
mod arctangent;
#[cfg(any(
    feature = "integer",
    feature = "fixed",
    feature = "rational",
    feature = "dyadic",
    feature = "float-proposal",
    feature = "float-enclosure"
))]
mod bounds;
#[cfg(feature = "dyadic")]
mod dyadic;
#[cfg(feature = "dyadic")]
mod dyadic_order;
#[cfg(feature = "dyadic")]
mod exponential;
mod extended;
#[cfg(feature = "dyadic")]
mod extended_dyadic;
#[cfg(feature = "fixed")]
mod fixed;
#[cfg(feature = "fixed")]
mod fixed_arithmetic;
#[cfg(feature = "float-enclosure")]
mod float;
#[cfg(feature = "dyadic")]
mod fractional_power;
#[cfg(any(feature = "float-proposal", feature = "float-enclosure"))]
mod ieee;
#[cfg(feature = "integer")]
mod integer;
#[cfg(feature = "integer")]
mod integer_arithmetic;
#[cfg(any(feature = "integer", feature = "fixed"))]
mod integer_quotient;
#[cfg(feature = "dyadic")]
mod inverse_functions;
#[cfg(feature = "dyadic")]
mod logarithm;
#[cfg(feature = "float-proposal")]
mod proposal;
#[cfg(feature = "rational")]
mod rational;
#[cfg(all(feature = "rational", feature = "dyadic"))]
mod rational_admission;
#[cfg(feature = "real-ball")]
mod real_ball;
mod split;
#[cfg(any(feature = "fixed", feature = "float-enclosure"))]
mod sqrt;
mod state;
#[cfg(feature = "dyadic")]
mod tangent;
#[cfg(feature = "dyadic")]
mod trigonometry;
/// Represents closed finite intervals, rays, the entire real line and the empty set.
///
pub use extended::ExtendedInterval;
/// Inspects which bounds are finite without copying the underlying endpoints.
///
pub use extended::ExtendedIntervalView;
/// Restricts extended and split sets to certified finite real interval backends.
///
pub use extended::FiniteRealInterval;
/// Keeps up to two disjoint components so a gap survives enclosure.
///
pub use split::IntervalSet2;

#[cfg(feature = "dyadic")]
/// Tracks bit limits and shared arithmetic work charges across dyadic operations.
///
pub use dyadic::DyadicBudget;
#[cfg(feature = "dyadic")]
/// Stores two integer bounds at one binary exponent for exact endpoint arithmetic.
///
pub use dyadic::DyadicInterval;
#[cfg(feature = "fixed")]
/// Selects the signed numerator storage for binary fixed-point bounds.
///
pub use fixed::FixedEndpoint;
#[cfg(feature = "fixed")]
/// Includes every real between the scaled endpoints, even values off the lattice.
///
pub use fixed::FixedInterval;
#[cfg(feature = "fixed")]
/// Measures a fixed-point span even when its numerator exceeds the signed range.
///
pub use fixed::FixedWidth;
#[cfg(feature = "integer")]
/// Selects the primitive integer type used to store and compare discrete bounds.
///
pub use integer::IntegerEndpoint;
#[cfg(feature = "integer")]
/// Includes the integers between its bounds, with a separate empty state.
///
pub use integer::IntegerRange;
#[cfg(any(feature = "integer", feature = "fixed"))]
/// Brackets a signed ratio with adjacent integers or one repeated exact quotient.
///
pub use integer_quotient::integer_quotient_bounds;
#[cfg(feature = "float-proposal")]
/// Uses binary32 estimates to propose work that still requires verification.
///
pub use proposal::F32ProposalInterval;
#[cfg(feature = "float-proposal")]
/// Uses binary64 estimates without promising outward rounding or containment.
///
pub use proposal::F64ProposalInterval;
#[cfg(feature = "rational")]
/// Keeps exact fractional endpoints without imposing a cumulative arithmetic budget.
///
pub use rational::RationalInterval;
#[cfg(all(feature = "rational", feature = "dyadic"))]
/// Charges selected rational operations against a borrowed size and work budget.
///
pub use rational_admission::RationalArithmetic;
#[cfg(feature = "real-ball")]
/// Distinguishes certified membership and exclusion from unresolved point queries.
///
pub use real_ball::BallRelation;
#[cfg(feature = "real-ball")]
/// Retains an exact real center across enclosure requests at a fixed rational radius.
///
pub use real_ball::RealBall;
/// Records whether a function’s real domain covers all or only part of the source.
///
pub use state::DomainCoverage;
/// Reports invalid data, arithmetic failures and limits separately from empty sets.
///
pub use state::IntervalError;
/// Chooses between neighboring lattice points when a midpoint falls off the grid.
///
pub use state::MidpointRounding;
/// Pairs the defined image’s enclosure with coverage of the input domain.
///
pub use state::RangeEnclosure;
/// Lists the signs possible for set members without choosing a representative.
///
pub use state::SignSet;

#[cfg(feature = "float-enclosure")]
/// Uses finite binary32 bounds and checks target support on nonempty input.
///
pub use float::F32Enclosure;
#[cfg(feature = "float-enclosure")]
/// Compares exact binary32 endpoint distances even when the difference exceeds `f32`.
///
pub use float::F32Width;
#[cfg(feature = "float-enclosure")]
/// Uses finite binary64 bounds and checks target support on nonempty input.
///
pub use float::F64Enclosure;
#[cfg(feature = "float-enclosure")]
/// Compares exact binary64 endpoint distances even when the difference exceeds `f64`.
///
pub use float::F64Width;
