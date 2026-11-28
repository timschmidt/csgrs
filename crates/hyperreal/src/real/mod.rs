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
/// The generator supplies pnorm/qnorm cases as argument fractions and decimal
/// strings truncated to 1000 fractional digits. Tests consume these as independent
/// reference values, not authoritative Real inputs or universal error bounds.
/// The data and its generator require their own audit beyond this module boundary.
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
pub(crate) use arithmetic::RealWire;
pub use arithmetic::*;
pub use exact_set::{
    RealExactSetDenominatorKind, RealExactSetDyadicExponentClass, RealExactSetFacts,
    RealExactSetSignPattern,
};
