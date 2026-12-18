//! Symbolic real representation, scalar operations and their internal module boundaries.
//!
//! The public `Real` surface and arithmetic support types are re-exported from
//! `arithmetic`; aggregate sequence facts come from `exact_set`. The crate root
//! selects the externally accessible exports. The module path itself is private,
//! and internal class/wire carriers do not become public merely by appearing in
//! this facade. With `serde`, `RealWire` is available within the crate for checked
//! admission of decoded definitions; it is not an alternative public constructor.
//!
//! `arithmetic` assembles implementation files in one shared scope so constructors,
//! class certificates, predicates and operators use the same representation
//! invariants. `convert` owns exact numeric ingress and explicit float egress.
//! `approximation`, `constructors`, `facts` and `linear_combination` are
//! documentation anchors, not duplicate implementations or proof authorities.
//!
//! Private-doc builds expose these implementation boundaries, but ordinary
//! Rustdoc does not include `cfg(test)` bodies. The `tests` module remains an empty
//! shell outside test builds; its nested suite, the immediate-equality regressions
//! and the generated normal reference data are test-only. Item documentation and
//! validation of those configurations require separate review.

mod approximation;
mod arithmetic;
mod constructors;
mod convert;
mod exact_set;
mod facts;
mod linear_combination;
/// Generated decimal reference data for the normal-distribution regression suite.
///
/// Each exact rational argument is paired with a 1,000-place decimal truncation.
/// The test checks the complete certified enclosure against that decimal cell.
#[cfg(test)]
mod normal_reference;
/// Semantic and regression test namespace for the public scalar surface.
///
/// The file's nested test module is gated by `cfg(test)`, so this outer namespace
/// contains no runtime implementation in ordinary builds. It exercises exact
/// identities, uncertainty, conversions and operation compositions; each fixture's
/// assertions, oracle and resource assumptions must be reviewed in that file.
mod tests;

#[cfg(test)]
mod immediate_equality_tests;

#[cfg(feature = "serde")]
/// Share the decoded scalar representation with checked native replay.
pub(crate) use arithmetic::RealWire;
/// Keep the original scalar inputs for exact work after a filter declines or a display conversion rounds.
///
pub use arithmetic::*;
/// Choose between shift-based and shared non-dyadic schedules.
pub use exact_set::RealExactSetDenominatorKind;
/// Expose a shift-size category without copying denominator storage.
pub use exact_set::RealExactSetDyadicExponentClass;
/// Expose aggregate facts without transferring ownership of the queried scalars.
pub use exact_set::RealExactSetFacts;
/// Preserve uncertainty when summarizing the signs of a group.
pub use exact_set::RealExactSetSignPattern;
