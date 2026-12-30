//! Shared implementation scope for exact symbolic real construction and operations.
//!
//! The included source files define the Real representation, class certificates,
//! constant recipes, facts, reducers, algebraic and analytic operations, parsing,
//! operators and comparisons in this module. `include!` is source assembly, not
//! an additional runtime dispatch or a second arithmetic authority. Included
//! private helpers share access to the same fields and invariants. Each file's
//! items and macro expansions need their own documentation review; reviewing this
//! assembly list does not establish their completeness or correctness.
//!
//! The child `decimal` and `scientific` modules provide checked decimal formatting;
//! `ScientificCase` is re-exported for selecting the exponent marker. Numeric
//! conversion implementations live in the sibling `convert` module. The `serde`
//! imports support feature-gated wire serialization/admission in the included
//! representation implementation. The included test file gates its suite with
//! `cfg(test)`, so normal private Rustdoc does not expose those test bodies.
//!
//! Constructors and operation-specific APIs own domain checks, uncertainty,
//! cache/signal behavior and any resource guards. Sharing this scope adds no
//! universal decision guarantee, policy receipt or total-work/memory budget.
//! Use each method's contract when consuming generated scalar expressions.

use crate::computable::Precision;
use crate::{
    CertifiedRealEquality, CertifiedRealOrdering, CertifiedRealSign, Computable, DomainFacts,
    DomainStatus, ExpressionDegree, IdentityFacts, MagnitudeBits, OrderingFacts, PrimitiveFacts,
    PrimitiveFloatStatus, Problem, Rational, RationalFacts, RationalStorageClass,
    RealDetailedFacts, RealEqualityCertificate, RealOrderingCertificate, RealSign,
    RealSignCertificate, RealStructuralFacts, RepresentationSize, StructuralComparison,
    StructuralKind, SymbolicDependencyMask, SymbolicFacts, ZeroKnowledge, ZeroOneMinusOneStatus,
    ZeroOneStatus,
};
use core::cmp::Ordering;
use num::ToPrimitive;
use num::bigint::{BigInt, BigUint, Sign};
#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

mod decimal;
mod decimal_digits;
mod scientific;
/// Select the letter used for the exponent in checked scientific output.
pub use scientific::ScientificCase;

include!("arithmetic/classification.rs");
include!("arithmetic/canonical_constants.rs");
include!("arithmetic/representation.rs");
include!("arithmetic/facts.rs");
include!("arithmetic/representation_size.rs");
include!("arithmetic/pi_laurent_compaction.rs");
include!("arithmetic/quadratic_tower_sign.rs");
include!("arithmetic/linear_algebra.rs");
include!("arithmetic/inversion.rs");
include!("arithmetic/elementary_functions.rs");
include!("arithmetic/isometric_latitude.rs");
include!("arithmetic/elliptic_integrals.rs");
include!("arithmetic/legendre_integrals.rs");
include!("arithmetic/inverse_legendre.rs");
include!("arithmetic/jacobi.rs");
include!("arithmetic/structural_helpers.rs");
include!("arithmetic/format_parse.rs");
include!("arithmetic/add_sub.rs");
include!("arithmetic/mul_div.rs");
include!("arithmetic/comparison.rs");
include!("arithmetic/tests.rs");
