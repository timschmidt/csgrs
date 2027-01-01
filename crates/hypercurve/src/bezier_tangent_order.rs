//! Order Bézier endpoint derivatives for arrangement traversal.
//!
//! Cross and dot signs place each candidate in a half-turn from the base.
//! When first-order directions coincide, higher derivatives can distinguish
//! the outgoing branches. Represented roots use Hypersolve arithmetic or
//! interval bounds. Retained derivative maps can be evaluated together in a
//! selected parameter field when the parameter relation and denominators admit it.
//!
//! Scalar sign tests follow the curve policy. A caller that permits a terminal
//! decision needs its enclosing certainty receipt. Read the report status even
//! for a decided classification. It can carry a tie, a stationary tangent or an
//! unresolved construction. A work or storage refusal instead returns an
//! uncertain classification before a geometric fallback or order is published.

use hypersolve::RealInterval;
use std::{borrow::Cow, cmp::Ordering};
use triomphe::Arc;

use crate::UncertaintyReason;
use crate::classify::compare_reals;
use crate::policy::decided_after_work;
use crate::{Classification, CurveContext, RationalBezierAlgebraicTangentImage2};
use hyperreal::{Real, RealSign};
use hypersolve::{
    AlgebraicField, AlgebraicFieldError, AlgebraicFieldValue, AlgebraicRootArithmeticOp,
    AlgebraicRootArithmeticReport, AlgebraicRootArithmeticStatus, AlgebraicRootRepresentation,
};

/// An exact tangent vector with represented coordinate roots or a shared
/// selected-source derivative image. Coordinate projection is optional.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicTangentVector2 {
    /// Cartesian roots or a derivative image sharing the original parameter selection.
    definition: TangentVectorDefinition,
}

#[derive(Clone, Debug, PartialEq)]
/// Data retained for ordering and reversing a tangent.
enum TangentVectorDefinition {
    /// Independent selected roots in the Cartesian frame.
    Coordinates(
        /// Shared horizontal and vertical components, in that order.
        Arc<(AlgebraicRootRepresentation, AlgebraicRootRepresentation)>,
    ),
    /// Derivative evaluated at one selected curve parameter.
    Image(
        /// Retains the coordinate maps for joint predicates.
        RationalBezierAlgebraicTangentImage2,
    ),
}

impl BezierAlgebraicTangentVector2 {
    /// Build the scaled derivative as a point at the original parameter. Standalone Cartesian
    /// roots lack the source map and yield `Unsupported`. Image construction propagates its
    /// error or uncertainty.
    pub(crate) fn coordinate_image(
        &self,
        scale: &Real,
        policy: &CurveContext,
    ) -> crate::CurveResult<Classification<crate::CurvePoint2>> {
        let Some(image) = self.image() else {
            return Ok(Classification::Uncertain(
                crate::UncertaintyReason::Unsupported,
            ));
        };
        image.coordinate_image(scale, policy)
    }

    /// Share both coordinate presentations without changing their selections.
    /// Construction does not replay them. Predicates validate the evidence
    /// they consume. A refused pair allocation yields storage uncertainty.
    pub fn new(
        dx: AlgebraicRootRepresentation,
        dy: AlgebraicRootRepresentation,
    ) -> Result<Self, UncertaintyReason> {
        let coordinates =
            crate::storage::share((dx, dy)).map_err(|_| UncertaintyReason::StorageUnavailable)?;
        Ok(Self {
            definition: TangentVectorDefinition::Coordinates(coordinates),
        })
    }

    /// Retains an exact derivative image, including its selected source when
    /// independent coordinate roots are unavailable. This does not project it.
    pub fn from_image(image: &RationalBezierAlgebraicTangentImage2) -> Self {
        Self {
            definition: TangentVectorDefinition::Image(image.clone()),
        }
    }

    /// Borrows both coordinate roots when already represented.
    /// An absent Cartesian view does not make the vector inexact.
    pub fn represented_coordinates(
        &self,
    ) -> Option<(&AlgebraicRootRepresentation, &AlgebraicRootRepresentation)> {
        match &self.definition {
            TangentVectorDefinition::Coordinates(coordinates) => {
                Some((&coordinates.0, &coordinates.1))
            }
            TangentVectorDefinition::Image(image) => {
                Some((image.dx()?.representation()?, image.dy()?.representation()?))
            }
        }
    }

    /// Borrow the derivative image when this vector retains its source parameter and coordinate
    /// maps.
    fn image(&self) -> Option<&RationalBezierAlgebraicTangentImage2> {
        match &self.definition {
            TangentVectorDefinition::Image(image) => Some(image),
            TangentVectorDefinition::Coordinates(_) => None,
        }
    }

    /// Sign one image coordinate under the curve policy. Standalone root pairs
    /// yield Unsupported because this query requires the derivative image.
    pub(crate) fn coordinate_sign(
        &self,
        use_x: bool,
        policy: &CurveContext,
    ) -> crate::CurveResult<Classification<RealSign>> {
        match self.image() {
            Some(image) => image.coordinate_sign(use_x, policy),
            None => Ok(Classification::Uncertain(
                crate::UncertaintyReason::Unsupported,
            )),
        }
    }

    /// Reverse the retained expression when present. Otherwise negate the
    /// represented coordinates in order. Missing evidence permits a geometric
    /// decline, while a work refusal stops reversal at the failed component.
    pub(crate) fn negated(&self, policy: &CurveContext) -> Classification<Option<Self>> {
        decided!(decided_after_work(()));
        if let Some(image) = self.image()
            && let Some(image) = decided!(image.negated_retained_expression())
        {
            return decided_after_work(Some(Self::from_image(&image)));
        }
        let Some((x, y)) = self.represented_coordinates() else {
            return Classification::Decided(None);
        };
        let Some(x) = decided!(negate_algebraic_root(x, policy)) else {
            return Classification::Decided(None);
        };
        let y = decided!(negate_algebraic_root(y, policy));
        let result = decided!(Classification::from(y.map(|y| Self::new(x, y)).transpose()));
        decided_after_work(result)
    }
}

/// Relative traversal order under the caller’s angular convention and predicate policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierTangentTurnOrdering2 {
    /// Traverse the first candidate before the second.
    FirstBeforeSecond,
    /// Traverse the second candidate before the first.
    SecondBeforeFirst,
}

/// Status for algebraic tangent-order comparison.
#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) enum BezierAlgebraicTangentOrderStatus {
    /// The two candidate turns were ordered.
    Ordered,
    /// The candidates occupy the same half-turn and their determinant compares equal to zero.
    SameDirection,
    /// The applicable speed or collinearity checks classified a tangent as zero.
    ZeroTangent,
    /// Exact algebraic arithmetic failed to construct a needed scalar.
    ArithmeticFailed,
    /// The active predicate policy did not decide a required sign.
    SignUndecided,
}

/// Status for comparing two same-direction algebraic tangent branches with
/// second- or third-order local evidence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) enum BezierAlgebraicSameTangentOrderStatus {
    /// The side witnesses or their normalized difference distinguished the branches.
    Ordered,
    /// This derivative comparison did not distinguish the branches, including a vanishing side witness.
    SameDirection,
    /// A first derivative was classified as stationary.
    ZeroTangent,
    /// Exact algebraic arithmetic failed to construct a needed scalar.
    ArithmeticFailed,
    /// The active predicate policy did not decide a required sign.
    SignUndecided,
}

/// Reserve a diagnostic in bytes before copying its UTF-8 contents.
fn owned_message(text: &str) -> Result<String, std::collections::TryReserveError> {
    let mut result = String::new();
    result.try_reserve_exact(text.len())?;
    result.push_str(text);
    Ok(result)
}

/// Preserve the original report and its explanation when a containing
/// comparison also needs the diagnostic after the report is moved.
fn copy_diagnostic(message: Option<&str>) -> Classification<Option<Cow<'static, str>>> {
    crate::storage::coefficient_storage(message.map(owned_message).transpose())
        .map(|message| message.map(Cow::Owned))
}

/// Dynamic diagnostics include the actual failed predicate or field
/// operation. Grow the buffer fallibly at each formatter write.
fn diagnostic(args: std::fmt::Arguments<'_>) -> Classification<Cow<'static, str>> {
    /// A formatting sink that stops at the first refused fragment.
    struct Buffer(
        /// Already accepted text, discarded on failure.
        String,
    );

    impl std::fmt::Write for Buffer {
        /// Append a complete fragment or refuse before modifying the text.
        fn write_str(&mut self, text: &str) -> std::fmt::Result {
            self.0
                .try_reserve(text.len())
                .map_err(|_| std::fmt::Error)?;
            self.0.push_str(text);
            Ok(())
        }
    }
    let mut buffer = Buffer(String::new());
    match std::fmt::write(&mut buffer, args) {
        Ok(()) => Classification::Decided(Cow::Owned(buffer.0)),
        Err(_) => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
    }
}

/// Sign construction evidence for a cross, dot, or norm-squared scalar.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicScalarSignEvidence {
    /// Represented arithmetic steps, in evaluation order. Source and interval filters leave this empty.
    arithmetic: Vec<AlgebraicRootArithmeticReport>,
    /// Reusable scalar when constructed. A sign-only enclosure can decide without one.
    value: Option<TangentScalar>,
    /// Sign relative to zero, with scalar predicate certainty tracked by the enclosing operation.
    pub sign: Option<Ordering>,
    /// Compact diagnostic for construction or sign failure.
    pub message: Option<Cow<'static, str>>,
}

// Each scalar has one exact definition. Bilinear inputs are retained lazily
// for sign-only predicates; normalization consumes them in a selected field.
#[derive(Clone, Debug, PartialEq)]
/// Scalar evidence available to a later curvature or graph-derivative comparison.
enum TangentScalar {
    /// The final arithmetic report already owns the selected root.
    Reported,
    /// A successful scalar witness needed a separate point equation.
    Point(
        /// Polynomial, selection and local evidence for the constructed scalar.
        AlgebraicRootRepresentation,
    ),
    /// An expression reduced in a selected parameter field.
    Selected(
        /// Value retaining the base root needed for sign replay.
        AlgebraicFieldValue,
    ),
    /// A product sum or difference deferred until its value is needed.
    Bilinear(
        /// Original ordered vectors and choice of product.
        Box<RetainedTangentBilinear>,
    ),
}

impl BezierAlgebraicScalarSignEvidence {
    /// Borrows the scalar root when independently represented.
    pub fn represented_scalar(&self) -> Option<&AlgebraicRootRepresentation> {
        match self.value.as_ref()? {
            TangentScalar::Reported => self.arithmetic.last()?.result_representation.as_ref(),
            TangentScalar::Point(value) => Some(value),
            _ => None,
        }
    }

    /// Borrows a normalized selected-field value, with finite denominator and
    /// selected-root evidence available for exact arithmetic and sign replay.
    pub fn selected_scalar(&self) -> Option<&AlgebraicFieldValue> {
        match self.value.as_ref()? {
            TangentScalar::Selected(value) => Some(value),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
/// Replay a dot product or planar determinant in a compatible selected field.
struct RetainedTangentBilinear {
    /// Left operand, whose order fixes the sign of a determinant.
    first: BezierAlgebraicTangentVector2,
    /// Right operand with its original coordinate or source definition.
    second: BezierAlgebraicTangentVector2,
    /// True selects the inner product. False selects the oriented determinant.
    dot: bool,
}

/// Outcome and sign witnesses for angular ordering of selected algebraic derivatives.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicTangentOrderEvidence {
    /// Final predicate status.
    pub status: BezierAlgebraicTangentOrderStatus,
    /// Traversal choice when `status == Ordered`. The enclosing operation tracks certainty.
    pub ordering: Option<BezierTangentTurnOrdering2>,
    /// Base/first cross-product sign evidence.
    pub base_first_cross: Option<BezierAlgebraicScalarSignEvidence>,
    /// Base/second cross-product sign evidence.
    pub base_second_cross: Option<BezierAlgebraicScalarSignEvidence>,
    /// Candidate determinant within a shared half, or the collinear dot-product diagnostic when assigning a half fails.
    pub first_second_cross: Option<BezierAlgebraicScalarSignEvidence>,
    /// Compact diagnostic for unresolved predicates.
    pub message: Option<Cow<'static, str>>,
}

/// Outcome and derivative witnesses for branches with the same first-order direction.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicSameTangentOrderEvidence {
    /// Final predicate status.
    pub status: BezierAlgebraicSameTangentOrderStatus,
    /// Traversal choice when `status == Ordered`. The enclosing operation tracks certainty.
    pub ordering: Option<BezierTangentTurnOrdering2>,
    /// First candidate's signed normal derivative witness at the compared order.
    pub first_side_witness: Option<BezierAlgebraicScalarSignEvidence>,
    /// Second candidate's signed normal derivative witness at the compared order.
    pub second_side_witness: Option<BezierAlgebraicScalarSignEvidence>,
    /// Difference of normalized derivative witnesses after clearing positive
    /// speed denominators, squared when comparing curvature magnitudes.
    pub normalized_difference: Option<BezierAlgebraicScalarSignEvidence>,
    /// Compact diagnostic for unresolved predicates.
    pub message: Option<Cow<'static, str>>,
}

#[cfg(test)]
/// Compares two candidate tangent turns from a base tangent.
///
/// The result matches the native branch-order predicate: first classify each
/// candidate into the positive or negative half-turn from `base` using cross
/// and dot signs, then order candidates in the same half by the sign of
/// `first x second`. Represented roots use exact `hypersolve` arithmetic or
/// certified interval bounds. Retained images can use a proved common selected
/// parameter or an exact constant operand, with their denominator signs checked
/// separately. No isolating interval is sampled as a coordinate.
pub(crate) fn compare_algebraic_tangent_turn_from_base(
    base: &BezierAlgebraicTangentVector2,
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicTangentOrderEvidence> {
    compare_algebraic_tangent_turn_from_base_impl(base, first, second, policy, true, false)
}

/// Order outgoing candidates counterclockwise from the base. Enclosure signs suffice when they
/// decide the turn. Read the report status to distinguish an order from a tie or failed
/// comparison.
pub(crate) fn compare_algebraic_tangent_turn_from_base_sign_only(
    base: &BezierAlgebraicTangentVector2,
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicTangentOrderEvidence> {
    compare_algebraic_tangent_turn_from_base_impl(base, first, second, policy, false, false)
}

/// Order outgoing candidates for filled-left face traversal. Keep the base-relative half
/// ordering and reverse the candidate comparison within a half.
pub(crate) fn compare_algebraic_tangent_filled_left_face_sign_only(
    base: &BezierAlgebraicTangentVector2,
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicTangentOrderEvidence> {
    compare_algebraic_tangent_turn_from_base_impl(base, first, second, policy, false, true)
}

/// Determine the orientation of two endpoint derivatives. A missing scalar yields Unsupported
/// and a retained scalar with unresolved sign yields RealSign. Resource failures
/// propagate separately, including when both tangents share a parameter.
pub(crate) fn algebraic_endpoint_tangent_cross_sign(
    first: &RationalBezierAlgebraicTangentImage2,
    second: &RationalBezierAlgebraicTangentImage2,
    policy: &CurveContext,
) -> Classification<RealSign> {
    let first = BezierAlgebraicTangentVector2::from_image(first);
    let second = BezierAlgebraicTangentVector2::from_image(second);
    tangent_cross_sign(&first, &second, policy)
}

/// Sign the determinant, preserving retained common-source evidence.
pub(crate) fn tangent_cross_sign(
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<RealSign> {
    classified_product_sign(decided!(cross_sign(first, second, policy, false)))
}

/// Distinguish the forward and backward collinear rays using their dot product.
pub(crate) fn tangent_dot_sign(
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<RealSign> {
    classified_product_sign(decided!(dot_sign(first, second, policy, false)))
}

/// Translate represented product evidence into a traversal sign or its failure.
fn classified_product_sign(
    evidence: BezierAlgebraicScalarSignEvidence,
) -> Classification<RealSign> {
    match sign_status(&evidence) {
        ScalarSignStatus::Positive => Classification::Decided(RealSign::Positive),
        ScalarSignStatus::Negative => Classification::Decided(RealSign::Negative),
        ScalarSignStatus::Zero => Classification::Decided(RealSign::Zero),
        ScalarSignStatus::Undecided => {
            Classification::Uncertain(crate::UncertaintyReason::RealSign)
        }
        ScalarSignStatus::ArithmeticFailed => {
            Classification::Uncertain(crate::UncertaintyReason::Unsupported)
        }
    }
}

/// Check regular directions, partition candidates at the base and opposite rays, then compare
/// their determinant within a shared half. The flags request scalar witnesses and choose the
/// within-half traversal convention.
fn compare_algebraic_tangent_turn_from_base_impl(
    base: &BezierAlgebraicTangentVector2,
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
    retain_scalar: bool,
    reverse_within_half: bool,
) -> Classification<BezierAlgebraicTangentOrderEvidence> {
    for tangent in [base, first, second] {
        match decided!(tangent_nonzero(tangent, policy)) {
            AlgebraicTangentNonzero::Nonzero => {}
            AlgebraicTangentNonzero::Zero(evidence) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::ZeroTangent,
                    None,
                    None,
                    None,
                    None,
                    Some(decided!(diagnostic(format_args!(
                        "zero tangent certified by {:?}",
                        evidence.sign
                    )))),
                ));
            }
            AlgebraicTangentNonzero::Undecided(evidence) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::SignUndecided,
                    None,
                    None,
                    None,
                    None,
                    evidence.message,
                ));
            }
            AlgebraicTangentNonzero::ArithmeticFailed(evidence) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::ArithmeticFailed,
                    None,
                    None,
                    None,
                    None,
                    evidence.message,
                ));
            }
        }
    }

    let (first_half, base_first_cross) =
        match decided!(turn_half(base, first, policy, retain_scalar)) {
            AlgebraicHalfTurn::Half(half, cross) => (half, cross),
            AlgebraicHalfTurn::ZeroTangent(cross, dot) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::ZeroTangent,
                    None,
                    Some(cross),
                    None,
                    Some(dot),
                    Some(Cow::Borrowed(
                        "first tangent has zero direction relative to base",
                    )),
                ));
            }
            AlgebraicHalfTurn::Undecided(cross, dot) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::SignUndecided,
                    None,
                    Some(cross),
                    None,
                    dot,
                    Some(Cow::Borrowed("could not certify first candidate half-turn")),
                ));
            }
            AlgebraicHalfTurn::ArithmeticFailed(cross, dot) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::ArithmeticFailed,
                    None,
                    Some(cross),
                    None,
                    dot,
                    Some(Cow::Borrowed(
                        "could not construct first candidate half-turn scalar",
                    )),
                ));
            }
        };
    let (second_half, base_second_cross) =
        match decided!(turn_half(base, second, policy, retain_scalar)) {
            AlgebraicHalfTurn::Half(half, cross) => (half, cross),
            AlgebraicHalfTurn::ZeroTangent(cross, dot) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::ZeroTangent,
                    None,
                    Some(base_first_cross),
                    Some(cross),
                    Some(dot),
                    Some(Cow::Borrowed(
                        "second tangent has zero direction relative to base",
                    )),
                ));
            }
            AlgebraicHalfTurn::Undecided(cross, dot) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::SignUndecided,
                    None,
                    Some(base_first_cross),
                    Some(cross),
                    dot,
                    Some(Cow::Borrowed(
                        "could not certify second candidate half-turn",
                    )),
                ));
            }
            AlgebraicHalfTurn::ArithmeticFailed(cross, dot) => {
                return Classification::Decided(order_evidence(
                    BezierAlgebraicTangentOrderStatus::ArithmeticFailed,
                    None,
                    Some(base_first_cross),
                    Some(cross),
                    dot,
                    Some(Cow::Borrowed(
                        "could not construct second candidate half-turn scalar",
                    )),
                ));
            }
        };

    if first_half != second_half {
        return Classification::Decided(order_evidence(
            BezierAlgebraicTangentOrderStatus::Ordered,
            Some(if first_half < second_half {
                BezierTangentTurnOrdering2::FirstBeforeSecond
            } else {
                BezierTangentTurnOrdering2::SecondBeforeFirst
            }),
            Some(base_first_cross),
            Some(base_second_cross),
            None,
            None,
        ));
    }

    let first_second_cross = decided!(cross_sign(first, second, policy, retain_scalar));
    match sign_status(&first_second_cross) {
        ScalarSignStatus::Positive => Classification::Decided(order_evidence(
            BezierAlgebraicTangentOrderStatus::Ordered,
            Some(if reverse_within_half {
                BezierTangentTurnOrdering2::SecondBeforeFirst
            } else {
                BezierTangentTurnOrdering2::FirstBeforeSecond
            }),
            Some(base_first_cross),
            Some(base_second_cross),
            Some(first_second_cross),
            None,
        )),
        ScalarSignStatus::Negative => Classification::Decided(order_evidence(
            BezierAlgebraicTangentOrderStatus::Ordered,
            Some(if reverse_within_half {
                BezierTangentTurnOrdering2::FirstBeforeSecond
            } else {
                BezierTangentTurnOrdering2::SecondBeforeFirst
            }),
            Some(base_first_cross),
            Some(base_second_cross),
            Some(first_second_cross),
            None,
        )),
        ScalarSignStatus::Zero => Classification::Decided(order_evidence(
            BezierAlgebraicTangentOrderStatus::SameDirection,
            None,
            Some(base_first_cross),
            Some(base_second_cross),
            Some(first_second_cross),
            Some(Cow::Borrowed(
                "candidate tangent directions are collinear with the same half-turn",
            )),
        )),
        ScalarSignStatus::Undecided => Classification::Decided(order_evidence(
            BezierAlgebraicTangentOrderStatus::SignUndecided,
            None,
            Some(base_first_cross),
            Some(base_second_cross),
            Some(first_second_cross),
            Some(Cow::Borrowed(
                "could not certify candidate tangent order sign",
            )),
        )),
        ScalarSignStatus::ArithmeticFailed => Classification::Decided(order_evidence(
            BezierAlgebraicTangentOrderStatus::ArithmeticFailed,
            None,
            Some(base_first_cross),
            Some(base_second_cross),
            Some(first_second_cross),
            Some(Cow::Borrowed(
                "could not construct candidate tangent order scalar",
            )),
        )),
    }
}

/// Compares same-direction algebraic tangent branches by second-order evidence.
///
/// This is the exact signed-curvature tie breaker used by retained Bezier traversal. Given two candidates already
/// known to have the same first-order direction, it compares the signs of
/// `cross(B'(t), B''(t))`; branches departing on opposite sides are ordered by
/// that sign. When both depart on the same side it compares
/// `cross^2 / |B'|^6` by clearing positive speed denominators. Side witnesses
/// may be signed directly in their selected source. Same-side normalization
/// retains reduced field values when independent scalar roots are unavailable.
/// A common selected field must be certified. The derivatives are with respect to the
/// source parameter, and normalization removes positive parameter-speed factors.
pub(crate) fn compare_algebraic_same_tangent_second_order(
    first_tangent: &BezierAlgebraicTangentVector2,
    first_second_derivative: &BezierAlgebraicTangentVector2,
    second_tangent: &BezierAlgebraicTangentVector2,
    second_second_derivative: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicSameTangentOrderEvidence> {
    for tangent in [first_tangent, second_tangent] {
        match decided!(tangent_nonzero(tangent, policy)) {
            AlgebraicTangentNonzero::Nonzero => {}
            AlgebraicTangentNonzero::Zero(evidence) => {
                return Classification::Decided(same_tangent_evidence(
                    BezierAlgebraicSameTangentOrderStatus::ZeroTangent,
                    None,
                    None,
                    None,
                    None,
                    Some(decided!(diagnostic(format_args!(
                        "zero tangent certified by {:?}",
                        evidence.sign
                    )))),
                ));
            }
            AlgebraicTangentNonzero::Undecided(evidence) => {
                return Classification::Decided(same_tangent_evidence(
                    BezierAlgebraicSameTangentOrderStatus::SignUndecided,
                    None,
                    None,
                    None,
                    None,
                    evidence.message,
                ));
            }
            AlgebraicTangentNonzero::ArithmeticFailed(evidence) => {
                return Classification::Decided(same_tangent_evidence(
                    BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed,
                    None,
                    None,
                    None,
                    None,
                    evidence.message,
                ));
            }
        }
    }

    let first_cross = decided!(cross_sign(
        first_tangent,
        first_second_derivative,
        policy,
        true
    ));
    let second_cross = decided!(cross_sign(
        second_tangent,
        second_second_derivative,
        policy,
        true
    ));
    match (sign_status(&first_cross), sign_status(&second_cross)) {
        (ScalarSignStatus::ArithmeticFailed, _) | (_, ScalarSignStatus::ArithmeticFailed) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed,
                None,
                Some(first_cross),
                Some(second_cross),
                None,
                Some(Cow::Borrowed(
                    "could not construct algebraic curvature cross scalar",
                )),
            ))
        }
        (ScalarSignStatus::Undecided, _) | (_, ScalarSignStatus::Undecided) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::SignUndecided,
                None,
                Some(first_cross),
                Some(second_cross),
                None,
                Some(Cow::Borrowed(
                    "could not certify algebraic curvature cross sign",
                )),
            ))
        }
        (ScalarSignStatus::Zero, ScalarSignStatus::Zero) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::SameDirection,
                None,
                Some(first_cross),
                Some(second_cross),
                None,
                Some(Cow::Borrowed(
                    "both algebraic second-order side witnesses vanished",
                )),
            ))
        }
        (ScalarSignStatus::Zero, _) | (_, ScalarSignStatus::Zero) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::SameDirection,
                None,
                Some(first_cross),
                Some(second_cross),
                None,
                Some(Cow::Borrowed(
                    "one algebraic second-order side witness vanished",
                )),
            ))
        }
        (ScalarSignStatus::Positive, ScalarSignStatus::Negative) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::Ordered,
                Some(BezierTangentTurnOrdering2::FirstBeforeSecond),
                Some(first_cross),
                Some(second_cross),
                None,
                None,
            ))
        }
        (ScalarSignStatus::Negative, ScalarSignStatus::Positive) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::Ordered,
                Some(BezierTangentTurnOrdering2::SecondBeforeFirst),
                Some(first_cross),
                Some(second_cross),
                None,
                None,
            ))
        }
        (ScalarSignStatus::Positive, ScalarSignStatus::Positive)
        | (ScalarSignStatus::Negative, ScalarSignStatus::Negative) => {
            compare_algebraic_same_side_curvature_magnitude(
                first_tangent,
                first_cross,
                second_tangent,
                second_cross,
                policy,
            )
        }
    }
}

/// Compares same-direction algebraic tangent branches by third-order evidence.
///
/// This is used only after first-order tangents agree and both second-order
/// side witnesses have vanished.  For a cubic Bezier branch the next Taylor
/// witness is `cross(B'(t), B'''(t))`; opposite signs identify the side of
/// departure, and same-side magnitudes are compared as `cross^2 / |B'|^8` by
/// clearing positive speed denominators. Source-side witnesses may be signed
/// in their selected parameter; same-side magnitudes retain reduced selected-field
/// values or represented scalar roots. Scalar sign decisions follow the curve policy.
pub(crate) fn compare_algebraic_same_tangent_third_order(
    first_tangent: &BezierAlgebraicTangentVector2,
    first_third_derivative: &BezierAlgebraicTangentVector2,
    second_tangent: &BezierAlgebraicTangentVector2,
    second_third_derivative: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicSameTangentOrderEvidence> {
    for tangent in [first_tangent, second_tangent] {
        match decided!(tangent_nonzero(tangent, policy)) {
            AlgebraicTangentNonzero::Nonzero => {}
            AlgebraicTangentNonzero::Zero(evidence) => {
                return Classification::Decided(same_tangent_evidence(
                    BezierAlgebraicSameTangentOrderStatus::ZeroTangent,
                    None,
                    None,
                    None,
                    None,
                    Some(decided!(diagnostic(format_args!(
                        "zero tangent certified by {:?}",
                        evidence.sign
                    )))),
                ));
            }
            AlgebraicTangentNonzero::Undecided(evidence) => {
                return Classification::Decided(same_tangent_evidence(
                    BezierAlgebraicSameTangentOrderStatus::SignUndecided,
                    None,
                    None,
                    None,
                    None,
                    evidence.message,
                ));
            }
            AlgebraicTangentNonzero::ArithmeticFailed(evidence) => {
                return Classification::Decided(same_tangent_evidence(
                    BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed,
                    None,
                    None,
                    None,
                    None,
                    evidence.message,
                ));
            }
        }
    }

    let first_cross = decided!(cross_sign(
        first_tangent,
        first_third_derivative,
        policy,
        true
    ));
    let second_cross = decided!(cross_sign(
        second_tangent,
        second_third_derivative,
        policy,
        true
    ));
    match (sign_status(&first_cross), sign_status(&second_cross)) {
        (ScalarSignStatus::ArithmeticFailed, _) | (_, ScalarSignStatus::ArithmeticFailed) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed,
                None,
                Some(first_cross),
                Some(second_cross),
                None,
                Some(Cow::Borrowed(
                    "could not construct algebraic third-order cross scalar",
                )),
            ))
        }
        (ScalarSignStatus::Undecided, _) | (_, ScalarSignStatus::Undecided) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::SignUndecided,
                None,
                Some(first_cross),
                Some(second_cross),
                None,
                Some(Cow::Borrowed(
                    "could not certify algebraic third-order cross sign",
                )),
            ))
        }
        (ScalarSignStatus::Zero, _) | (_, ScalarSignStatus::Zero) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::SameDirection,
                None,
                Some(first_cross),
                Some(second_cross),
                None,
                Some(Cow::Borrowed(
                    "an algebraic third-order side witness vanished",
                )),
            ))
        }
        (ScalarSignStatus::Positive, ScalarSignStatus::Negative) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::Ordered,
                Some(BezierTangentTurnOrdering2::FirstBeforeSecond),
                Some(first_cross),
                Some(second_cross),
                None,
                None,
            ))
        }
        (ScalarSignStatus::Negative, ScalarSignStatus::Positive) => {
            Classification::Decided(same_tangent_evidence(
                BezierAlgebraicSameTangentOrderStatus::Ordered,
                Some(BezierTangentTurnOrdering2::SecondBeforeFirst),
                Some(first_cross),
                Some(second_cross),
                None,
                None,
            ))
        }
        (ScalarSignStatus::Positive, ScalarSignStatus::Positive)
        | (ScalarSignStatus::Negative, ScalarSignStatus::Negative) => {
            compare_algebraic_same_side_magnitude(
                first_tangent,
                first_cross,
                second_tangent,
                second_cross,
                4,
                "third-order",
                policy,
            )
        }
    }
}

/// Compares regular branches whose common nonzero signed curvature has
/// already been certified. Each jet contains the first three derivatives.
pub(crate) fn compare_algebraic_equal_curvature_third_order(
    first: [&BezierAlgebraicTangentVector2; 3],
    second: [&BezierAlgebraicTangentVector2; 3],
    policy: &CurveContext,
) -> Classification<BezierAlgebraicSameTangentOrderEvidence> {
    let first_speed = decided!(norm_squared_sign(first[0], policy));
    let second_speed = decided!(norm_squared_sign(second[0], policy));
    for speed in [&first_speed, &second_speed] {
        let status = match sign_status(speed) {
            ScalarSignStatus::Positive => continue,
            ScalarSignStatus::Zero => BezierAlgebraicSameTangentOrderStatus::ZeroTangent,
            ScalarSignStatus::ArithmeticFailed => {
                BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed
            }
            ScalarSignStatus::Negative | ScalarSignStatus::Undecided => {
                BezierAlgebraicSameTangentOrderStatus::SignUndecided
            }
        };
        return Classification::Decided(same_tangent_evidence(
            status,
            None,
            None,
            None,
            None,
            decided!(copy_diagnostic(speed.message.as_deref())),
        ));
    }
    let first_witness = decided!(graph_third_derivative_witness(first, &first_speed, policy));
    let second_witness = decided!(graph_third_derivative_witness(
        second,
        &second_speed,
        policy
    ));
    let difference = decided!(normalized_graph_third_difference(
        &first_witness,
        &second_witness,
        &first_speed,
        &second_speed,
        policy,
    ));
    let (status, ordering) = match sign_status(&difference) {
        ScalarSignStatus::Negative => (
            BezierAlgebraicSameTangentOrderStatus::Ordered,
            Some(BezierTangentTurnOrdering2::FirstBeforeSecond),
        ),
        ScalarSignStatus::Positive => (
            BezierAlgebraicSameTangentOrderStatus::Ordered,
            Some(BezierTangentTurnOrdering2::SecondBeforeFirst),
        ),
        ScalarSignStatus::Zero => (BezierAlgebraicSameTangentOrderStatus::SameDirection, None),
        ScalarSignStatus::Undecided => (BezierAlgebraicSameTangentOrderStatus::SignUndecided, None),
        ScalarSignStatus::ArithmeticFailed => (
            BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed,
            None,
        ),
    };
    let message = decided!(copy_diagnostic(difference.message.as_deref()));
    Classification::Decided(same_tangent_evidence(
        status,
        ordering,
        Some(first_witness),
        Some(second_witness),
        Some(difference),
        message,
    ))
}

/// Construct S cross(v,j) − 3 cross(v,a) (v·a), where S = v·v. Division by S³ later gives the
/// third graph derivative with tangential acceleration removed.
fn graph_third_derivative_witness(
    [tangent, acceleration, jerk]: [&BezierAlgebraicTangentVector2; 3],
    speed: &BezierAlgebraicScalarSignEvidence,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    // If S=v.v, the graph derivative along the common unit tangent is
    // [S*cross(v,j)-3*cross(v,a)*(v.a)]/S^3. The second term removes
    // tangential parameter acceleration; its sign is not a side-of-curve
    // decision when the already-equal curvature is nonzero.
    let jerk_cross = decided!(cross_sign(tangent, jerk, policy, true));
    let acceleration_cross = decided!(cross_sign(tangent, acceleration, policy, true));
    let acceleration_dot = decided!(dot_sign(tangent, acceleration, policy, true));
    if let Some(evidence) = decided!(selected_scalar_calculation(
        &[speed, &jerk_cross, &acceleration_cross, &acceleration_dot],
        |field, values| {
            let normal = field.multiply(&values[0], &values[1])?;
            let along = field.multiply(&values[2], &values[3])?;
            let correction = field.multiply(&field.constant(Real::from(3))?, &along)?;
            field.subtract(&normal, &correction)
        },
    )) {
        return Classification::Decided(evidence);
    }
    let normal = binary_from_roots(
        speed.represented_scalar(),
        jerk_cross.represented_scalar(),
        AlgebraicRootArithmeticOp::Multiply,
        policy,
    );
    let along = binary_from_roots(
        acceleration_cross.represented_scalar(),
        acceleration_dot.represented_scalar(),
        AlgebraicRootArithmeticOp::Multiply,
        policy,
    );
    let correction = binary_from_roots(
        decided!(crate::storage::coefficient_storage(computed_root(&along))).as_deref(),
        Some(&decided!(crate::storage::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(&Real::from(3,))
        ))),
        AlgebraicRootArithmeticOp::Multiply,
        policy,
    );
    let difference = decided!(crate::storage::coefficient_storage(combine_products(
        &normal,
        &correction,
        AlgebraicRootArithmeticOp::Subtract,
        policy,
    )));
    let mut arithmetic = jerk_cross.arithmetic;
    decided!(crate::storage::reserve_for_append(
        &mut arithmetic,
        acceleration_cross.arithmetic.len() + acceleration_dot.arithmetic.len() + 4,
    ));
    arithmetic.extend(acceleration_cross.arithmetic);
    arithmetic.extend(acceleration_dot.arithmetic);
    arithmetic.extend([normal, along, correction, difference]);
    scalar_sign_evidence(arithmetic, policy)
}

/// Subtract the two graph-derivative numerators after multiplying each by the other squared
/// speed cubed. Positive speeds preserve the sign when clearing denominators.
fn normalized_graph_third_difference(
    first: &BezierAlgebraicScalarSignEvidence,
    second: &BezierAlgebraicScalarSignEvidence,
    first_speed: &BezierAlgebraicScalarSignEvidence,
    second_speed: &BezierAlgebraicScalarSignEvidence,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    if let Some(evidence) = decided!(selected_scalar_calculation(
        &[first, second, first_speed, second_speed],
        |field, values| {
            let first_scaled = field.multiply(&values[0], &field.pow(&values[3], 3)?)?;
            let second_scaled = field.multiply(&values[1], &field.pow(&values[2], 3)?)?;
            field.subtract(&first_scaled, &second_scaled)
        },
    )) {
        return Classification::Decided(evidence);
    }
    let (Some(first), Some(second), Some(first_speed), Some(second_speed)) = (
        first.represented_scalar(),
        second.represented_scalar(),
        first_speed.represented_scalar(),
        second_speed.represented_scalar(),
    ) else {
        return scalar_sign_evidence(
            decided!(crate::storage::singleton(missing_operand_evidence(
                AlgebraicRootArithmeticOp::Multiply,
                "normalized graph derivative requires represented witnesses and speeds",
            ))),
            policy,
        );
    };
    let first_power = decided!(crate::storage::coefficient_storage(power_representation(
        first_speed,
        3,
        policy
    )));
    let second_power = decided!(crate::storage::coefficient_storage(power_representation(
        second_speed,
        3,
        policy
    )));
    let first_scaled = binary_from_roots(
        Some(first),
        second_power.representation(),
        AlgebraicRootArithmeticOp::Multiply,
        policy,
    );
    let second_scaled = binary_from_roots(
        Some(second),
        first_power.representation(),
        AlgebraicRootArithmeticOp::Multiply,
        policy,
    );
    let difference = decided!(crate::storage::coefficient_storage(combine_products(
        &first_scaled,
        &second_scaled,
        AlgebraicRootArithmeticOp::Subtract,
        policy,
    )));
    let mut arithmetic = first_power.arithmetic;
    decided!(crate::storage::reserve_for_append(
        &mut arithmetic,
        second_power.arithmetic.len() + 3
    ));
    arithmetic.extend(second_power.arithmetic);
    arithmetic.extend([first_scaled, second_scaled, difference]);
    scalar_sign_evidence(arithmetic, policy)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Decision consumed by tangent branching after inspecting a scalar report.
enum ScalarSignStatus {
    /// Strictly above zero under the active predicate policy.
    Positive,
    /// Strictly below zero under the active predicate policy.
    Negative,
    /// Equal to zero under the active predicate policy.
    Zero,
    /// A retained scalar has no decided sign.
    Undecided,
    /// Neither a usable scalar nor a sign was obtained.
    ArithmeticFailed,
}

/// Direction-existence check performed before comparing angular turns.
enum AlgebraicTangentNonzero {
    /// A component excludes zero or the squared speed is positive.
    Nonzero,
    /// The squared speed vanishes.
    Zero(
        /// Evidence used to classify the stationary tangent.
        BezierAlgebraicScalarSignEvidence,
    ),
    /// The squared-speed evidence could not establish regularity or a stationary point.
    Undecided(
        /// Includes an unexpected negative squared speed.
        BezierAlgebraicScalarSignEvidence,
    ),
    /// Construction of a required scalar failed.
    ArithmeticFailed(
        /// Retained arithmetic and diagnostic from the speed check.
        BezierAlgebraicScalarSignEvidence,
    ),
}

/// Position of a candidate relative to the directed base and its opposite ray.
enum AlgebraicHalfTurn {
    /// The cross sign places the ray, using the dot sign to break collinearity.
    Half(
        /// Zero covers the counterclockwise half starting at the base, one the remaining half.
        u8,
        /// Base-cross-candidate evidence.
        BezierAlgebraicScalarSignEvidence,
    ),
    /// Both the determinant and inner product vanished.
    ZeroTangent(
        /// Collinearity evidence.
        BezierAlgebraicScalarSignEvidence,
        /// Vanishing dot product after the collinearity check.
        BezierAlgebraicScalarSignEvidence,
    ),
    /// An available scalar did not yield the sign needed to place the ray.
    Undecided(
        /// Determinant evidence gathered first.
        BezierAlgebraicScalarSignEvidence,
        /// Inner product evidence when the determinant vanished.
        Option<BezierAlgebraicScalarSignEvidence>,
    ),
    /// A required scalar could not be constructed.
    ArithmeticFailed(
        /// Attempted determinant, including available diagnostics.
        BezierAlgebraicScalarSignEvidence,
        /// Attempted inner product if collinearity required one.
        Option<BezierAlgebraicScalarSignEvidence>,
    ),
}

/// A nonzero component establishes regularity. Otherwise classify the squared norm and retain
/// evidence for a zero, unresolved or unconstructible speed.
fn tangent_nonzero(
    tangent: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<AlgebraicTangentNonzero> {
    decided!(decided_after_work(()));
    if tangent.represented_coordinates().is_some_and(|(x, y)| {
        [x, y].into_iter().any(|coordinate| {
            representation_sign(coordinate, policy).is_some_and(|sign| sign != Ordering::Equal)
        })
    }) {
        return decided_after_work(AlgebraicTangentNonzero::Nonzero);
    }
    let norm = decided!(norm_squared_sign(tangent, policy));
    decided_after_work(match sign_status(&norm) {
        ScalarSignStatus::Positive => AlgebraicTangentNonzero::Nonzero,
        ScalarSignStatus::Zero => AlgebraicTangentNonzero::Zero(norm),
        ScalarSignStatus::Negative | ScalarSignStatus::Undecided => {
            AlgebraicTangentNonzero::Undecided(norm)
        }
        ScalarSignStatus::ArithmeticFailed => AlgebraicTangentNonzero::ArithmeticFailed(norm),
    })
}

/// Use the base-cross-candidate sign to partition the directed circle. Collinear rays use the
/// dot sign to assign the base ray to half zero and the opposite ray to half one.
fn turn_half(
    base: &BezierAlgebraicTangentVector2,
    candidate: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
    retain_scalar: bool,
) -> Classification<AlgebraicHalfTurn> {
    let cross = decided!(cross_sign(base, candidate, policy, retain_scalar));
    decided_after_work(match sign_status(&cross) {
        ScalarSignStatus::Positive => AlgebraicHalfTurn::Half(0, cross),
        ScalarSignStatus::Negative => AlgebraicHalfTurn::Half(1, cross),
        ScalarSignStatus::Zero => {
            let dot = decided!(dot_sign(base, candidate, policy, retain_scalar));
            match sign_status(&dot) {
                ScalarSignStatus::Positive => AlgebraicHalfTurn::Half(0, cross),
                ScalarSignStatus::Negative => AlgebraicHalfTurn::Half(1, cross),
                ScalarSignStatus::Zero => AlgebraicHalfTurn::ZeroTangent(cross, dot),
                ScalarSignStatus::Undecided => AlgebraicHalfTurn::Undecided(cross, Some(dot)),
                ScalarSignStatus::ArithmeticFailed => {
                    AlgebraicHalfTurn::ArithmeticFailed(cross, Some(dot))
                }
            }
        }
        ScalarSignStatus::Undecided => AlgebraicHalfTurn::Undecided(cross, None),
        ScalarSignStatus::ArithmeticFailed => AlgebraicHalfTurn::ArithmeticFailed(cross, None),
    })
}

/// Keep the two ordered products followed by their sum or difference.
/// Refuse the complete row before moving any reports into it.
fn product_history(
    reports: [AlgebraicRootArithmeticReport; 3],
) -> Classification<Vec<AlgebraicRootArithmeticReport>> {
    let mut history = decided!(crate::storage::workspace(reports.len()));
    history.extend(reports);
    Classification::Decided(history)
}

/// Sign the planar determinant. Retain its represented difference when requested, use a
/// deciding enclosure for sign-only work, or evaluate unprojected derivatives at their source.
fn cross_sign(
    left: &BezierAlgebraicTangentVector2,
    right: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
    retain_scalar: bool,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    decided!(decided_after_work(()));
    let (Some((left_x, left_y)), Some((right_x, right_y))) = (
        left.represented_coordinates(),
        right.represented_coordinates(),
    ) else {
        return source_bilinear_evidence(left, right, false, policy);
    };
    if !retain_scalar
        && let Some(sign) = interval_bilinear_sign(left_x, right_y, left_y, right_x, false, policy)
    {
        return interval_scalar_sign_evidence(
            sign,
            "cross-product sign from coordinate root enclosures",
        );
    }
    let left_x_right_y = multiply(left_x, right_y, policy);
    let left_y_right_x = multiply(left_y, right_x, policy);
    let scalar = decided!(crate::storage::coefficient_storage(combine_products(
        &left_x_right_y,
        &left_y_right_x,
        AlgebraicRootArithmeticOp::Subtract,
        policy,
    )));
    let mut evidence = decided!(scalar_sign_evidence(
        decided!(product_history([left_x_right_y, left_y_right_x, scalar])),
        policy
    ));
    if evidence.sign.is_none() {
        evidence.sign = interval_bilinear_sign(left_x, right_y, left_y, right_x, false, policy);
        if evidence.sign.is_some() {
            evidence.message = Some(Cow::Borrowed(
                "cross-product sign from coordinate root enclosures",
            ));
        }
    }
    decided_after_work(evidence)
}

/// Sign the inner product using represented products or their enclosure. A derivative without
/// Cartesian roots uses a bilinear expression over its selected source.
fn dot_sign(
    left: &BezierAlgebraicTangentVector2,
    right: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
    retain_scalar: bool,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    decided!(decided_after_work(()));
    let (Some((left_x, left_y)), Some((right_x, right_y))) = (
        left.represented_coordinates(),
        right.represented_coordinates(),
    ) else {
        return source_bilinear_evidence(left, right, true, policy);
    };
    if !retain_scalar
        && let Some(sign) = interval_bilinear_sign(left_x, right_x, left_y, right_y, true, policy)
    {
        return interval_scalar_sign_evidence(
            sign,
            "dot-product sign from coordinate root enclosures",
        );
    }
    let left_x_right_x = multiply(left_x, right_x, policy);
    let left_y_right_y = multiply(left_y, right_y, policy);
    let scalar = decided!(crate::storage::coefficient_storage(combine_products(
        &left_x_right_x,
        &left_y_right_y,
        AlgebraicRootArithmeticOp::Add,
        policy,
    )));
    let mut evidence = decided!(scalar_sign_evidence(
        decided!(product_history([left_x_right_x, left_y_right_y, scalar])),
        policy
    ));
    if evidence.sign.is_none() {
        evidence.sign = interval_bilinear_sign(left_x, right_x, left_y, right_y, true, policy);
        if evidence.sign.is_some() {
            evidence.message = Some(Cow::Borrowed(
                "dot-product sign from coordinate root enclosures",
            ));
        }
    }
    decided_after_work(evidence)
}

/// Construct dx² + dy² or retain the source dot product. If represented arithmetic fails to
/// sign it, try the input enclosures.
fn norm_squared_sign(
    vector: &BezierAlgebraicTangentVector2,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    decided!(decided_after_work(()));
    let Some((x, y)) = vector.represented_coordinates() else {
        return source_bilinear_evidence(vector, vector, true, policy);
    };
    let dx_squared = multiply(x, x, policy);
    let dy_squared = multiply(y, y, policy);
    let scalar = decided!(crate::storage::coefficient_storage(combine_products(
        &dx_squared,
        &dy_squared,
        AlgebraicRootArithmeticOp::Add,
        policy,
    )));
    let mut evidence = decided!(scalar_sign_evidence(
        decided!(product_history([dx_squared, dy_squared, scalar])),
        policy
    ));
    if evidence.sign.is_none() {
        evidence.sign = interval_bilinear_sign(x, x, y, y, true, policy);
        if evidence.sign.is_some() {
            evidence.message = Some(Cow::Borrowed(
                "squared-norm sign from coordinate root enclosures",
            ));
        }
    }
    decided_after_work(evidence)
}

/// Certifies the sign of a parallel's speed ratio
/// `1 - d cross(v, a) / |v|^3` at one selected source parameter, where `v`
/// and `a` are the source velocity and acceleration and `d` is the signed
/// left-normal distance. The ratio scales `v` into the parallel derivative;
/// it is geometric, so a rational source's own chart applies. Its sign equals
/// that of `|v|^3 - c` with `c = d cross(v, a)`: positive when `c <= 0`, and
/// otherwise the sign of `|v|^6 - c^2`, so no square root enters the field.
pub(crate) fn parallel_speed_ratio_sign(
    velocity: &BezierAlgebraicTangentVector2,
    acceleration: &BezierAlgebraicTangentVector2,
    distance: &Real,
) -> Classification<RealSign> {
    decided!(decided_after_work(()));
    let Some(image) = velocity.image() else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };
    let sign = |ordering: Ordering| match ordering {
        Ordering::Less => RealSign::Negative,
        Ordering::Equal => RealSign::Zero,
        Ordering::Greater => RealSign::Positive,
    };
    let result = (|| {
        let mut field = AlgebraicField::new(image.parameter())?;
        let [velocity_x, velocity_y] = vector_in_field(velocity, &mut field)?;
        let [acceleration_x, acceleration_y] = vector_in_field(acceleration, &mut field)?;
        let speed_squared = field.add(
            &field.multiply(&velocity_x, &velocity_x)?,
            &field.multiply(&velocity_y, &velocity_y)?,
        )?;
        if sign(field.sign(&speed_squared)?) != RealSign::Positive {
            return Ok(None);
        }
        let cross = field.subtract(
            &field.multiply(&velocity_x, &acceleration_y)?,
            &field.multiply(&velocity_y, &acceleration_x)?,
        )?;
        let offset_curvature = field.multiply(&field.constant(distance.clone())?, &cross)?;
        if sign(field.sign(&offset_curvature)?) != RealSign::Positive {
            return Ok(Some(RealSign::Positive));
        }
        let difference = field.subtract(
            &field.pow(&speed_squared, 3)?,
            &field.pow(&offset_curvature, 2)?,
        )?;
        Ok::<_, AlgebraicFieldError>(Some(sign(field.sign(&difference)?)))
    })();
    crate::policy::classification_after_work(match result {
        Ok(Some(sign)) => Classification::Decided(sign),
        // A singular source velocity has no normal: a boundary, not a cusp.
        Ok(None) => Classification::Uncertain(UncertaintyReason::Boundary),
        Err(AlgebraicFieldError::StorageUnavailable) => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        Err(AlgebraicFieldError::BudgetExhausted) => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        Err(_) => Classification::Uncertain(UncertaintyReason::RealSign),
    })
}

/// Try a common-parameter product, then a linear form against a pair of validated constant
/// coordinates. None means neither construction applies. A supported predicate can still be
/// uncertain.
fn source_bilinear_sign(
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    dot: bool,
    policy: &CurveContext,
) -> crate::CurveResult<Option<Classification<RealSign>>> {
    if let (Some(first), Some(second)) = (first.image(), second.image())
        && let Some(sign) = first.shared_parameter_bilinear_sign(second, dot, policy)?
    {
        return Ok(Some(sign));
    }
    let exact = |vector: &BezierAlgebraicTangentVector2| {
        vector.represented_coordinates().and_then(|(x, y)| {
            Some((
                strict_exact_witness(x)?.clone(),
                strict_exact_witness(y)?.clone(),
            ))
        })
    };
    if let (Some(image), Some((x, y))) = (first.image(), exact(second)) {
        return if dot {
            image.constant_linear_combination_sign(&x, &y, policy)
        } else {
            image.constant_linear_combination_sign(&y, &-x, policy)
        };
    }
    if let (Some((x, y)), Some(image)) = (exact(first), second.image()) {
        return if dot {
            image.constant_linear_combination_sign(&x, &y, policy)
        } else {
            image.constant_linear_combination_sign(&-y, &x, policy)
        };
    }
    Ok(None)
}

/// Keep the vectors with their dot or cross sign. A geometric decline permits
/// evaluation in one selected field. Preserve a refused source predicate before
/// retaining operands or attempting that transport.
fn source_bilinear_evidence(
    first: &BezierAlgebraicTangentVector2,
    second: &BezierAlgebraicTangentVector2,
    dot: bool,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    let result = source_bilinear_sign(first, second, dot, policy);
    decided!(decided_after_work(()));
    let (sign, message) = match result {
        Err(crate::CurveError::StorageUnavailable) => {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        Ok(Some(Classification::Uncertain(reason)))
        | Err(crate::CurveError::UncertainFiniteCurveProjection { reason })
            if reason.is_resource_failure() =>
        {
            return Classification::Uncertain(reason);
        }
        Ok(Some(Classification::Decided(sign))) => (
            Some(match sign {
                RealSign::Negative => Ordering::Less,
                RealSign::Zero => Ordering::Equal,
                RealSign::Positive => Ordering::Greater,
            }),
            None,
        ),
        Ok(Some(Classification::Uncertain(reason))) => (
            None,
            Some(decided!(diagnostic(format_args!(
                "selected-source sign is unresolved: {reason:?}"
            )))),
        ),
        Ok(None) => (
            None,
            Some(Cow::Borrowed(
                "no certified common selected parameter or exact constant operand",
            )),
        ),
        Err(error) => (
            None,
            Some(decided!(diagnostic(format_args!(
                "selected-source sign construction failed: {error}"
            )))),
        ),
    };
    let evidence = BezierAlgebraicScalarSignEvidence {
        arithmetic: Vec::new(),
        value: Some(TangentScalar::Bilinear(decided!(crate::storage::boxed(
            RetainedTangentBilinear {
                first: first.clone(),
                second: second.clone(),
                dot,
            }
        )))),
        sign,
        message,
    };
    if evidence.sign.is_none()
        && let Some(transported) = decided!(selected_scalar_calculation(
            &[&evidence],
            |_, values| Ok(values[0].clone())
        ))
        && transported.value.is_some()
    {
        return Classification::Decided(transported);
    }
    decided_after_work(evidence)
}

/// Evaluate the callback in a shared selected field. Prefer a nonconstant selected operand,
/// then an unprojected derivative parameter, then a selected constant. With no field return
/// a decided absence. Record field diagnostics in the evidence, except for
/// resource refusals which end both construction and sign recovery.
fn selected_scalar_calculation(
    inputs: &[&BezierAlgebraicScalarSignEvidence],
    calculate: impl FnOnce(
        &mut AlgebraicField,
        &[AlgebraicFieldValue],
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError>,
) -> Classification<Option<BezierAlgebraicScalarSignEvidence>> {
    decided!(decided_after_work(()));
    let Some(context) = inputs
        .iter()
        .find_map(|input| {
            input
                .selected_scalar()
                .filter(|value| value.exact_value().is_none())
                .map(AlgebraicField::from_value)
        })
        .or_else(|| {
            inputs.iter().find_map(|input| {
                let TangentScalar::Bilinear(witness) = input.value.as_ref()? else {
                    return None;
                };
                [&witness.first, &witness.second]
                    .into_iter()
                    .find(|vector| vector.represented_coordinates().is_none())
                    .and_then(BezierAlgebraicTangentVector2::image)
                    .map(|image| AlgebraicField::new(image.parameter()))
            })
        })
        .or_else(|| {
            inputs
                .iter()
                .find_map(|input| input.selected_scalar().map(AlgebraicField::from_value))
        })
    else {
        return decided_after_work(None);
    };
    let result = (|| {
        let mut field = context?;
        let values = field_workspace(crate::storage::collect_exact(
            inputs
                .iter()
                .map(|input| scalar_in_field(input, &mut field)),
        )?)?;
        let value = calculate(&mut field, &values)?;
        let sign = field.sign(&value);
        let value = field.finish(value)?;
        Ok::<_, AlgebraicFieldError>((value, sign))
    })();
    decided_after_work(Some(match result {
        Err(AlgebraicFieldError::StorageUnavailable)
        | Ok((_, Err(AlgebraicFieldError::StorageUnavailable))) => {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        Err(AlgebraicFieldError::BudgetExhausted)
        | Ok((_, Err(AlgebraicFieldError::BudgetExhausted))) => {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        Ok((value, sign)) => BezierAlgebraicScalarSignEvidence {
            arithmetic: Vec::new(),
            value: Some(TangentScalar::Selected(value)),
            sign: sign.as_ref().ok().copied(),
            message: match sign {
                Ok(_) => None,
                Err(error) => Some(decided!(diagnostic(format_args!(
                    "selected-field sign is unresolved: {error:?}"
                )))),
            },
        },
        Err(error) => BezierAlgebraicScalarSignEvidence {
            arithmetic: Vec::new(),
            value: None,
            sign: None,
            message: Some(decided!(diagnostic(format_args!(
                "selected-field scalar construction failed: {error:?}"
            )))),
        },
    }))
}

/// Keep unavailable tangent scratch distinct from a declined field
/// embedding so a failed reservation cannot trigger geometric fallback.
fn field_workspace<T>(row: Classification<Vec<T>>) -> Result<Vec<T>, AlgebraicFieldError> {
    match row {
        Classification::Decided(values) => Ok(values),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable) => {
            Err(AlgebraicFieldError::StorageUnavailable)
        }
        Classification::Uncertain(UncertaintyReason::BudgetExhausted) => {
            Err(AlgebraicFieldError::BudgetExhausted)
        }
        Classification::Uncertain(_) => Err(AlgebraicFieldError::Undecided),
    }
}

/// Supply a selected value, embed a represented root, or expand a deferred dot or cross
/// product. An absent scalar or a failed field operation propagates a field error.
fn scalar_in_field(
    input: &BezierAlgebraicScalarSignEvidence,
    field: &mut AlgebraicField,
) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
    match input.value.as_ref().ok_or(AlgebraicFieldError::Undecided)? {
        TangentScalar::Selected(value) => Ok(value.clone()),
        TangentScalar::Point(_) | TangentScalar::Reported => represented_scalar_in_field(
            input
                .represented_scalar()
                .ok_or(AlgebraicFieldError::Undecided)?,
            field,
        ),
        TangentScalar::Bilinear(witness) => {
            let [first_x, first_y] = vector_in_field(&witness.first, field)?;
            let [second_x, second_y] = vector_in_field(&witness.second, field)?;
            if witness.dot {
                field.add(
                    &field.multiply(&first_x, &second_x)?,
                    &field.multiply(&first_y, &second_y)?,
                )
            } else {
                field.subtract(
                    &field.multiply(&first_x, &second_y)?,
                    &field.multiply(&first_y, &second_x)?,
                )
            }
        }
    }
}

/// Return an explicit point only when the saved admission and strict validation of the current
/// root agree.
fn strict_exact_witness(root: &AlgebraicRootRepresentation) -> Option<&Real> {
    let value = root.exact_point_witness()?;
    (root.is_valid()
        && hypersolve::validate_algebraic_root_representation(
            root,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .status
            == hypersolve::AlgebraicRootValidationStatus::Valid)
        .then_some(value)
}

/// Embed a strictly verified witness as a constant. Otherwise evaluate the identity map on the
/// represented root through the field’s parameter compatibility checks.
fn represented_scalar_in_field(
    root: &AlgebraicRootRepresentation,
    field: &mut AlgebraicField,
) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
    if let Some(value) = strict_exact_witness(root) {
        return field.constant(value.clone());
    }
    // This root can be the selected parameter itself. An unrelated algebraic
    // coordinate requires an extension field, so the identity guard must hold.
    field.rational_function(
        root,
        field_workspace(crate::storage::copy(&[Real::zero(), Real::one()]))?,
        field_workspace(crate::storage::singleton(Real::one()))?,
    )
}

/// Embed two verified point witnesses, then try the original rational derivative maps.
/// Standalone roots use the scalar embedding for each component.
fn vector_in_field(
    vector: &BezierAlgebraicTangentVector2,
    field: &mut AlgebraicField,
) -> Result<[AlgebraicFieldValue; 2], AlgebraicFieldError> {
    if let Some((x, y)) = vector.represented_coordinates()
        && let (Some(x), Some(y)) = (strict_exact_witness(x), strict_exact_witness(y))
    {
        return Ok([field.constant(x.clone())?, field.constant(y.clone())?]);
    }
    if let Some(image) = vector.image() {
        let (x, y, denominator) = image.coordinate_polynomials();
        let mut coordinate = |row: &[Real]| {
            field.rational_function(
                image.parameter(),
                field_workspace(crate::storage::copy(row))?,
                field_workspace(crate::storage::copy(denominator))?,
            )
        };
        return Ok([coordinate(x)?, coordinate(y)?]);
    }
    let (x, y) = vector
        .represented_coordinates()
        .ok_or(AlgebraicFieldError::Undecided)?;
    Ok([
        represented_scalar_in_field(x, field)?,
        represented_scalar_in_field(y, field)?,
    ])
}

/// Record a sign obtained from a product enclosure. No represented scalar or arithmetic history
/// is required.
fn interval_scalar_sign_evidence(
    sign: Ordering,
    message: &'static str,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    decided_after_work(BezierAlgebraicScalarSignEvidence {
        arithmetic: Vec::new(),
        value: None,
        sign: Some(sign),
        message: Some(Cow::Borrowed(message)),
    })
}

/// Try to sign one coordinate from its locally replayed selection bounds under the active
/// policy.
fn representation_sign(
    representation: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> Option<Ordering> {
    if !representation.has_valid_local_evidence() {
        return None;
    }
    interval_sign(
        &representation.interval.lower,
        &representation.interval.upper,
        policy,
    )
}

/// Replay all four selected roots and enclose the sum or difference of two products. Endpoint
/// multiplication uses strict bounds. The final sign test uses the caller’s policy.
fn interval_bilinear_sign(
    first_left: &AlgebraicRootRepresentation,
    first_right: &AlgebraicRootRepresentation,
    second_left: &AlgebraicRootRepresentation,
    second_right: &AlgebraicRootRepresentation,
    add_products: bool,
    policy: &CurveContext,
) -> Option<Ordering> {
    if [first_left, first_right, second_left, second_right]
        .iter()
        .any(|representation| !representation.has_valid_local_evidence())
    {
        return None;
    }
    // Enclosures use certified STRICT order; the sign test below applies the
    // caller's policy to the finished enclosure.
    let first =
        representation_interval(first_left).multiply(&representation_interval(first_right))?;
    let second =
        representation_interval(second_left).multiply(&representation_interval(second_right))?;
    let interval = if add_products {
        first.add(&second)
    } else {
        first.subtract(&second)
    };
    interval_sign(&interval.lower, &interval.upper, policy)
}

/// Copy the selected bounds to a closed enclosure for interval arithmetic. An excluded lower
/// endpoint still bounds every selected value.
fn representation_interval(representation: &AlgebraicRootRepresentation) -> RealInterval {
    RealInterval {
        lower: representation.interval.lower.clone(),
        upper: representation.interval.upper.clone(),
    }
}

/// Compare both ends with zero under the caller’s policy. Decide when the interval lies on one
/// open side or both ends compare equal to zero.
fn interval_sign(lower: &Real, upper: &Real, policy: &CurveContext) -> Option<Ordering> {
    let lower_sign = compare_reals(lower, &Real::zero(), policy)?;
    let upper_sign = compare_reals(upper, &Real::zero(), policy)?;
    if lower_sign == Ordering::Greater {
        Some(Ordering::Greater)
    } else if upper_sign == Ordering::Less {
        Some(Ordering::Less)
    } else if lower_sign == Ordering::Equal && upper_sign == Ordering::Equal {
        Some(Ordering::Equal)
    } else {
        None
    }
}

/// Compare two same-side curvature magnitudes with squared-speed exponent three, preserving the
/// sign of the side when choosing the traversal order.
fn compare_algebraic_same_side_curvature_magnitude(
    first_tangent: &BezierAlgebraicTangentVector2,
    first_cross: BezierAlgebraicScalarSignEvidence,
    second_tangent: &BezierAlgebraicTangentVector2,
    second_cross: BezierAlgebraicScalarSignEvidence,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicSameTangentOrderEvidence> {
    compare_algebraic_same_side_magnitude(
        first_tangent,
        first_cross,
        second_tangent,
        second_cross,
        3,
        "curvature",
        policy,
    )
}

/// Require two positive squared speeds before clearing their powers. Use the difference of
/// squared magnitudes to order the branches, reversing that order on the negative side.
fn compare_algebraic_same_side_magnitude(
    first_tangent: &BezierAlgebraicTangentVector2,
    first_cross: BezierAlgebraicScalarSignEvidence,
    second_tangent: &BezierAlgebraicTangentVector2,
    second_cross: BezierAlgebraicScalarSignEvidence,
    speed_power: usize,
    witness_name: &str,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicSameTangentOrderEvidence> {
    let first_speed = decided!(norm_squared_sign(first_tangent, policy));
    let second_speed = decided!(norm_squared_sign(second_tangent, policy));
    if !matches!(sign_status(&first_speed), ScalarSignStatus::Positive)
        || !matches!(sign_status(&second_speed), ScalarSignStatus::Positive)
    {
        return Classification::Decided(same_tangent_evidence(
            BezierAlgebraicSameTangentOrderStatus::SignUndecided,
            None,
            Some(first_cross),
            Some(second_cross),
            None,
            Some(Cow::Borrowed("could not certify positive tangent speeds")),
        ));
    }

    // Reflection reverses the order of two branches on the negative side.
    // The squared magnitudes alone cannot retain that orientation.
    let negative_side = sign_status(&first_cross) == ScalarSignStatus::Negative;
    let magnitude = decided!(same_side_magnitude_difference(
        &first_cross,
        &second_cross,
        &first_speed,
        &second_speed,
        speed_power,
        policy,
    ));
    match sign_status(&magnitude) {
        ScalarSignStatus::Negative => Classification::Decided(same_tangent_evidence(
            BezierAlgebraicSameTangentOrderStatus::Ordered,
            Some(if negative_side {
                BezierTangentTurnOrdering2::SecondBeforeFirst
            } else {
                BezierTangentTurnOrdering2::FirstBeforeSecond
            }),
            Some(first_cross),
            Some(second_cross),
            Some(magnitude),
            None,
        )),
        ScalarSignStatus::Positive => Classification::Decided(same_tangent_evidence(
            BezierAlgebraicSameTangentOrderStatus::Ordered,
            Some(if negative_side {
                BezierTangentTurnOrdering2::FirstBeforeSecond
            } else {
                BezierTangentTurnOrdering2::SecondBeforeFirst
            }),
            Some(first_cross),
            Some(second_cross),
            Some(magnitude),
            None,
        )),
        ScalarSignStatus::Zero => Classification::Decided(same_tangent_evidence(
            BezierAlgebraicSameTangentOrderStatus::SameDirection,
            None,
            Some(first_cross),
            Some(second_cross),
            Some(magnitude),
            Some(decided!(diagnostic(format_args!(
                "same-side algebraic {witness_name} magnitudes are equal"
            )))),
        )),
        ScalarSignStatus::Undecided => Classification::Decided(same_tangent_evidence(
            BezierAlgebraicSameTangentOrderStatus::SignUndecided,
            None,
            Some(first_cross),
            Some(second_cross),
            Some(magnitude),
            Some(decided!(diagnostic(format_args!(
                "could not certify same-side algebraic {witness_name} magnitude"
            )))),
        )),
        ScalarSignStatus::ArithmeticFailed => Classification::Decided(same_tangent_evidence(
            BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed,
            None,
            Some(first_cross),
            Some(second_cross),
            Some(magnitude),
            Some(decided!(diagnostic(format_args!(
                "could not construct same-side algebraic {witness_name} magnitude"
            )))),
        )),
    }
}

/// Construct c₁² S₂ᵖ − c₂² S₁ᵖ for side witnesses c and squared speeds S. Try selected-field
/// arithmetic first, then independently represented operands.
fn same_side_magnitude_difference(
    first_cross: &BezierAlgebraicScalarSignEvidence,
    second_cross: &BezierAlgebraicScalarSignEvidence,
    first_speed: &BezierAlgebraicScalarSignEvidence,
    second_speed: &BezierAlgebraicScalarSignEvidence,
    speed_power: usize,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    if let Some(evidence) = decided!(selected_scalar_calculation(
        &[first_cross, second_cross, first_speed, second_speed],
        |field, values| {
            let first_scaled = field.multiply(
                &field.pow(&values[0], 2)?,
                &field.pow(&values[3], speed_power)?,
            )?;
            let second_scaled = field.multiply(
                &field.pow(&values[1], 2)?,
                &field.pow(&values[2], speed_power)?,
            )?;
            field.subtract(&first_scaled, &second_scaled)
        },
    )) {
        return Classification::Decided(evidence);
    }
    let Some(first_cross_scalar) = first_cross.represented_scalar() else {
        return scalar_sign_evidence(
            decided!(crate::storage::singleton(missing_operand_evidence(
                AlgebraicRootArithmeticOp::Multiply,
                "first curvature cross scalar was absent",
            ))),
            policy,
        );
    };
    let Some(second_cross_scalar) = second_cross.represented_scalar() else {
        return scalar_sign_evidence(
            decided!(crate::storage::singleton(missing_operand_evidence(
                AlgebraicRootArithmeticOp::Multiply,
                "second curvature cross scalar was absent",
            ))),
            policy,
        );
    };
    let Some(first_speed_scalar) = first_speed.represented_scalar() else {
        return scalar_sign_evidence(
            decided!(crate::storage::singleton(missing_operand_evidence(
                AlgebraicRootArithmeticOp::Multiply,
                "first speed scalar was absent",
            ))),
            policy,
        );
    };
    let Some(second_speed_scalar) = second_speed.represented_scalar() else {
        return scalar_sign_evidence(
            decided!(crate::storage::singleton(missing_operand_evidence(
                AlgebraicRootArithmeticOp::Multiply,
                "second speed scalar was absent",
            ))),
            policy,
        );
    };

    let first_cross_squared = multiply(first_cross_scalar, first_cross_scalar, policy);
    let second_cross_squared = multiply(second_cross_scalar, second_cross_scalar, policy);
    let first_speed_power = decided!(crate::storage::coefficient_storage(power_representation(
        first_speed_scalar,
        speed_power,
        policy
    )));
    let second_speed_power = decided!(crate::storage::coefficient_storage(power_representation(
        second_speed_scalar,
        speed_power,
        policy
    )));
    let first_scaled = decided!(crate::storage::coefficient_storage(
        multiply_evidence_results(&first_cross_squared, &second_speed_power, policy)
    ));
    let second_scaled = decided!(crate::storage::coefficient_storage(
        multiply_evidence_results(&second_cross_squared, &first_speed_power, policy)
    ));
    let difference = decided!(crate::storage::coefficient_storage(combine_products(
        &first_scaled,
        &second_scaled,
        AlgebraicRootArithmeticOp::Subtract,
        policy,
    )));

    let mut arithmetic = decided!(crate::storage::workspace(
        first_speed_power.arithmetic.len() + second_speed_power.arithmetic.len() + 5,
    ));
    arithmetic.push(first_cross_squared);
    arithmetic.push(second_cross_squared);
    arithmetic.extend(first_speed_power.arithmetic);
    arithmetic.extend(second_speed_power.arithmetic);
    arithmetic.push(first_scaled);
    arithmetic.push(second_scaled);
    arithmetic.push(difference);
    scalar_sign_evidence(arithmetic, policy)
}

/// Multiplication history and final scalar used to compare speed-scaled tangent invariants.
struct AlgebraicPowerEvidence<'a> {
    /// Products in ascending exponent order, starting at exponent two.
    arithmetic: Vec<AlgebraicRootArithmeticReport>,
    /// Exponent one reuses this input without copying its polynomial.
    base: &'a AlgebraicRootRepresentation,
    /// Point equation only when the last report supplied a scalar witness.
    point: Option<AlgebraicRootRepresentation>,
}

impl AlgebraicPowerEvidence<'_> {
    /// Resolve the current factor without copying the report's root.
    /// Rejected reports cannot supply an operand, even with a stale payload.
    fn representation(&self) -> Option<&AlgebraicRootRepresentation> {
        match self.arithmetic.last() {
            None => Some(self.base),
            Some(report)
                if report.status == AlgebraicRootArithmeticStatus::ComputedRepresentation =>
            {
                report.result_representation.as_ref()
            }
            Some(_) => self.point.as_ref(),
        }
    }
}

/// Multiply successively by the original root and retain each report.
/// Exponent zero panics. A refused report list or exact point equation
/// stops construction before a partial power can reach the caller.
fn power_representation<'a>(
    value: &'a AlgebraicRootRepresentation,
    power: usize,
    policy: &CurveContext,
) -> Result<AlgebraicPowerEvidence<'a>, std::collections::TryReserveError> {
    assert!(power >= 1, "algebraic power must be positive");
    let mut evidence = AlgebraicPowerEvidence {
        arithmetic: Vec::new(),
        base: value,
        point: None,
    };
    evidence.arithmetic.try_reserve_exact(power - 1)?;
    for _ in 1..power {
        let product = binary_from_roots(
            evidence.representation(),
            Some(value),
            AlgebraicRootArithmeticOp::Multiply,
            policy,
        );
        evidence.point = match computed_root(&product)? {
            Some(Cow::Owned(point)) => Some(point),
            _ => None,
        };
        evidence.arithmetic.push(product);
    }
    Ok(evidence)
}

/// Multiply a reported scalar by a speed power, retaining a diagnostic for an absent operand.
/// Propagate failure to allocate the scalar’s point equation before multiplication.
fn multiply_evidence_results(
    left: &AlgebraicRootArithmeticReport,
    right: &AlgebraicPowerEvidence<'_>,
    policy: &CurveContext,
) -> Result<AlgebraicRootArithmeticReport, std::collections::TryReserveError> {
    Ok(binary_from_roots(
        computed_root(left)?.as_deref(),
        right.representation(),
        AlgebraicRootArithmeticOp::Multiply,
        policy,
    ))
}

/// Return the selected negative root, wrapping an exact scalar as a point if needed.
/// Missing or invalid evidence yields no representation. A refused operation
/// remains a blocker even when an enclosing predicate could try another proof.
pub(crate) fn negate_algebraic_root(
    value: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> Classification<Option<AlgebraicRootRepresentation>> {
    decided!(decided_after_work(()));
    let evidence = crate::bezier_algebraic_image::arithmetic_algebraic_representations_with_policy(
        value,
        None,
        AlgebraicRootArithmeticOp::Negate,
        policy,
    );
    decided_after_work(match evidence.status {
        AlgebraicRootArithmeticStatus::StorageUnavailable => {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        AlgebraicRootArithmeticStatus::BudgetExhausted => {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        AlgebraicRootArithmeticStatus::ComputedRepresentation => evidence.result_representation,
        AlgebraicRootArithmeticStatus::ComputedExactRealWitness
        | AlgebraicRootArithmeticStatus::ComputedExactRationalWitness => {
            decided!(crate::storage::coefficient_storage(
                evidence
                    .exact_result
                    .as_ref()
                    .map(AlgebraicRootRepresentation::from_exact_value)
                    .transpose()
            ))
        }
        _ => None,
    })
}

/// Multiply two selected roots for a tangent invariant and keep the full construction report.
fn multiply(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> AlgebraicRootArithmeticReport {
    crate::bezier_algebraic_image::arithmetic_algebraic_representations_with_policy(
        left,
        Some(right),
        AlgebraicRootArithmeticOp::Multiply,
        policy,
    )
}

/// Add or subtract two constructed products. Rejected payloads remain in the
/// original reports retained with the tangent evidence. If an exact
/// operand needs a point equation, propagate a refused allocation in
/// operand order before requesting the final arithmetic report.
fn combine_products(
    left: &AlgebraicRootArithmeticReport,
    right: &AlgebraicRootArithmeticReport,
    operation: AlgebraicRootArithmeticOp,
    policy: &CurveContext,
) -> Result<AlgebraicRootArithmeticReport, std::collections::TryReserveError> {
    Ok(binary_from_roots(
        computed_root(left)?.as_deref(),
        computed_root(right)?.as_deref(),
        operation,
        policy,
    ))
}

/// Require both operands before asking Hypersolve to construct a binary image.
fn binary_from_roots(
    left: Option<&AlgebraicRootRepresentation>,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
    policy: &CurveContext,
) -> AlgebraicRootArithmeticReport {
    let Some(left) = left else {
        return missing_operand_evidence(operation, "left arithmetic operand was absent");
    };
    let Some(right) = right else {
        return missing_operand_evidence(operation, "right arithmetic operand was absent");
    };
    crate::bezier_algebraic_image::arithmetic_algebraic_representations_with_policy(
        left,
        Some(right),
        operation,
        policy,
    )
}

/// Borrow a successful represented result directly from its report.
/// Only an exact scalar witness needs a new singleton equation. A refused
/// row is distinct from a report with no usable operand.
fn computed_root(
    report: &AlgebraicRootArithmeticReport,
) -> Result<Option<Cow<'_, AlgebraicRootRepresentation>>, std::collections::TryReserveError> {
    Ok(match report.status {
        AlgebraicRootArithmeticStatus::ComputedRepresentation => {
            report.result_representation.as_ref().map(Cow::Borrowed)
        }
        AlgebraicRootArithmeticStatus::ComputedExactRealWitness
        | AlgebraicRootArithmeticStatus::ComputedExactRationalWitness => report
            .exact_result
            .as_ref()
            .map(AlgebraicRootRepresentation::from_exact_value)
            .transpose()?
            .map(Cow::Owned),
        _ => None,
    })
}

/// Record which arithmetic step lacked an operand. The solver report
/// owns its text, so a failed copy must remain a storage failure even
/// when the absent operand would otherwise permit a geometric fallback.
fn missing_operand_evidence(
    operation: AlgebraicRootArithmeticOp,
    message: &str,
) -> AlgebraicRootArithmeticReport {
    let (status, message) = match owned_message(message) {
        Ok(text) => (AlgebraicRootArithmeticStatus::InvalidEvidence, Some(text)),
        Err(_) => (AlgebraicRootArithmeticStatus::StorageUnavailable, None),
    };
    AlgebraicRootArithmeticReport {
        operation,
        status,
        exact_result: None,
        result_representation: None,
        message,
    }
}

/// Keep the construction history and sign its final scalar. A failed last step
/// carries its diagnostic forward. An unresolved sign retains the constructed scalar.
/// An earlier exhausted product takes precedence over a later missing operand.
fn scalar_sign_evidence(
    arithmetic: Vec<AlgebraicRootArithmeticReport>,
    policy: &CurveContext,
) -> Classification<BezierAlgebraicScalarSignEvidence> {
    decided!(decided_after_work(()));
    if arithmetic
        .iter()
        .any(|step| step.status == AlgebraicRootArithmeticStatus::StorageUnavailable)
    {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    }
    if arithmetic
        .iter()
        .any(|step| step.status == AlgebraicRootArithmeticStatus::BudgetExhausted)
    {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let Some(last) = arithmetic.last() else {
        return Classification::Decided(BezierAlgebraicScalarSignEvidence {
            arithmetic,
            value: None,
            sign: None,
            message: Some(Cow::Borrowed(
                "scalar construction produced no arithmetic evidence",
            )),
        });
    };
    if !crate::bezier_algebraic_image::algebraic_arithmetic_succeeded(&last.status) {
        return Classification::Decided(BezierAlgebraicScalarSignEvidence {
            message: decided!(copy_diagnostic(last.message.as_deref())),
            arithmetic,
            value: None,
            sign: None,
        });
    }
    let scalar = match decided!(crate::storage::coefficient_storage(computed_root(last))) {
        Some(scalar) => scalar,
        None => {
            return Classification::Decided(BezierAlgebraicScalarSignEvidence {
                arithmetic,
                value: None,
                sign: None,
                message: Some(Cow::Borrowed(
                    "scalar arithmetic omitted represented result",
                )),
            });
        }
    };
    let sign = decided!(represented_sign(&scalar, policy));
    let value = match scalar {
        Cow::Borrowed(_) => TangentScalar::Reported,
        Cow::Owned(point) => TangentScalar::Point(point),
    };
    let message = sign.is_none().then_some(Cow::Borrowed(
        "represented scalar isolating interval did not certify sign relative to zero",
    ));
    decided_after_work(BezierAlgebraicScalarSignEvidence {
        arithmetic,
        value: Some(value),
        sign,
        message,
    })
}

/// Sign a constructed scalar using its witness or bounds under the curve policy.
/// When neither bound excludes zero, request certified root ordering.
/// An inconclusive proof leaves the sign absent. Refused work or storage
/// stops tangent construction before another sign is tried.
fn represented_sign(
    value: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> Classification<Option<Ordering>> {
    if let Some(witness) = value.exact_point_witness() {
        return decided_after_work(compare_reals(witness, &Real::zero(), policy));
    }
    let Some(lower) = compare_reals(&value.interval.lower, &Real::zero(), policy) else {
        return decided_after_work(None);
    };
    let Some(upper) = compare_reals(&value.interval.upper, &Real::zero(), policy) else {
        return decided_after_work(None);
    };
    if matches!(lower, Ordering::Greater) {
        decided_after_work(Some(Ordering::Greater))
    } else if matches!(upper, Ordering::Less) {
        decided_after_work(Some(Ordering::Less))
    } else {
        let zero = decided!(crate::storage::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(&Real::zero())
        ));
        crate::policy::optional_predicate(hypersolve::represented_order(value, &zero))
    }
}

/// Map an absent scalar to construction failure and an available scalar with unknown sign to undecided.
fn sign_status(evidence: &BezierAlgebraicScalarSignEvidence) -> ScalarSignStatus {
    match evidence.sign {
        Some(Ordering::Greater) => ScalarSignStatus::Positive,
        Some(Ordering::Less) => ScalarSignStatus::Negative,
        Some(Ordering::Equal) => ScalarSignStatus::Zero,
        None if evidence.value.is_none() => ScalarSignStatus::ArithmeticFailed,
        None => ScalarSignStatus::Undecided,
    }
}

/// Record the first-order outcome and the scalar witnesses reached before the comparison
/// stopped.
fn order_evidence(
    status: BezierAlgebraicTangentOrderStatus,
    ordering: Option<BezierTangentTurnOrdering2>,
    base_first_cross: Option<BezierAlgebraicScalarSignEvidence>,
    base_second_cross: Option<BezierAlgebraicScalarSignEvidence>,
    first_second_cross: Option<BezierAlgebraicScalarSignEvidence>,
    message: Option<Cow<'static, str>>,
) -> BezierAlgebraicTangentOrderEvidence {
    BezierAlgebraicTangentOrderEvidence {
        status,
        ordering,
        base_first_cross,
        base_second_cross,
        first_second_cross,
        message,
    }
}

/// Collect the side and normalized difference witnesses reached while comparing higher
/// derivatives.
fn same_tangent_evidence(
    status: BezierAlgebraicSameTangentOrderStatus,
    ordering: Option<BezierTangentTurnOrdering2>,
    first_side_witness: Option<BezierAlgebraicScalarSignEvidence>,
    second_side_witness: Option<BezierAlgebraicScalarSignEvidence>,
    normalized_difference: Option<BezierAlgebraicScalarSignEvidence>,
    message: Option<Cow<'static, str>>,
) -> BezierAlgebraicSameTangentOrderEvidence {
    BezierAlgebraicSameTangentOrderEvidence {
        status,
        ordering,
        first_side_witness,
        second_side_witness,
        normalized_difference,
        message,
    }
}

#[cfg(test)]
/// Exercise source replay, selected-field normalization and failure propagation in tangent ordering.
mod exact_real_status_tests {
    use super::*;

    /// Isolate one fixture root from ascending power coefficients on the given parameter
    /// interval.
    pub(super) fn selected_parameter(
        coefficients: Vec<Real>,
        lower: Real,
        upper: Real,
        policy: &CurveContext,
    ) -> crate::BezierAlgebraicParameter2 {
        let polynomial = crate::tests::decided(
            crate::BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy)
                .unwrap(),
        );
        let interval = crate::tests::decided(
            crate::BezierParameterInterval::try_new_with_policy(lower, upper, policy).unwrap(),
        );
        crate::tests::decided(
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy)
                .unwrap(),
        )
    }

    /// Construct the Bézier form of (t,t³), optionally rotating by a quarter turn and scaling
    /// both axes.
    pub(super) fn cubic_power_curve(rotate: bool, scale: i32) -> crate::CubicBezier2 {
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        let point = |x: Real, y: Real| {
            if rotate {
                crate::Point2::new(-Real::from(scale) * y, Real::from(scale) * x)
            } else {
                crate::Point2::new(Real::from(scale) * x, Real::from(scale) * y)
            }
        };
        // (t,t^3), optionally rotated counter-clockwise and scaled.
        crate::CubicBezier2::new(
            point(Real::zero(), Real::zero()),
            point(q(1, 3), Real::zero()),
            point(q(2, 3), Real::zero()),
            point(Real::one(), Real::one()),
        )
    }

    #[test]
    /// Compare cubic graph jets at equivalent selected parameters and replay their
    /// speed-independent curvature and third-derivative signs.
    fn selected_scalar_normalization_removes_speed_and_tangential_acceleration() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parameter = selected_parameter(
                vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
                Real::zero(),
                Real::one(),
                &policy,
            );
            let other_parameter = selected_parameter(
                vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(32)],
                Real::zero(),
                r!(1 / 2),
                &policy,
            );
            let vector = |parameter: &crate::BezierAlgebraicParameter2, x, y| {
                BezierAlgebraicTangentVector2::from_image(&crate::tests::decided(
                    crate::bezier_algebraic_image::rational_tangent_image_from_power_basis(
                        parameter,
                        x,
                        y,
                        vec![Real::one()],
                        &policy,
                    )
                    .unwrap(),
                ))
            };
            let jet = |retimed: bool, s: i32, a: i32, c: i32, d: i32| {
                let parameter = if retimed {
                    &other_parameter
                } else {
                    &parameter
                };
                // y=c*x^2+d*x^3, with x'=s*alpha^2 and x''=a*pi.
                // Thus a_y=2*c*x'^2 and j_y=6*c*x'*x''+6*d*x'^3.
                // The graph derivatives are exactly 2*c and 6*d.
                let tangent = vector(
                    parameter,
                    vec![Real::zero(), Real::zero(), Real::from(s)],
                    vec![Real::zero()],
                );
                assert!(tangent.represented_coordinates().is_none());
                let acceleration = vector(
                    parameter,
                    vec![Real::from(a) * Real::pi()],
                    vec![
                        Real::zero(),
                        Real::zero(),
                        Real::zero(),
                        Real::zero(),
                        Real::from(2 * c * s * s),
                    ],
                );
                let jerk = vector(
                    parameter,
                    vec![Real::one()],
                    vec![
                        Real::zero(),
                        Real::zero(),
                        Real::from(6 * c * s * a) * Real::pi(),
                        Real::zero(),
                        Real::zero(),
                        Real::zero(),
                        Real::from(6 * d * s * s * s),
                    ],
                );
                [tangent, acceleration, jerk]
            };
            for retimed in [false, true] {
                for side in [-1, 1] {
                    for (first_speed, second_speed) in [(1, 2), (3, 1)] {
                        let first = jet(false, first_speed, -2, side, side);
                        let second = jet(retimed, second_speed, 3, 2 * side, 2 * side);
                        let comparison =
                            crate::tests::decided(compare_algebraic_same_tangent_second_order(
                                &first[0], &first[1], &second[0], &second[1], &policy,
                            ));
                        assert_eq!(
                            comparison.status,
                            BezierAlgebraicSameTangentOrderStatus::Ordered
                        );
                        // Negative rays are ordered by the angular cut at zero.
                        let expected = if side > 0 {
                            BezierTangentTurnOrdering2::FirstBeforeSecond
                        } else {
                            BezierTangentTurnOrdering2::SecondBeforeFirst
                        };
                        assert_eq!(comparison.ordering, Some(expected));
                        let difference = comparison.normalized_difference.unwrap();
                        let value = difference.selected_scalar().unwrap();
                        let mut replay = AlgebraicField::from_value(value).unwrap();
                        assert_eq!(replay.sign(value).ok(), difference.sign);
                        assert!(
                            value.coefficients().0.len()
                                < value.selected_root().polynomial_coefficients.len()
                        );

                        let second = jet(retimed, second_speed, 3, side, 2 * side);
                        let curvature =
                            crate::tests::decided(compare_algebraic_same_tangent_second_order(
                                &first[0], &first[1], &second[0], &second[1], &policy,
                            ));
                        assert_eq!(
                            curvature.status,
                            BezierAlgebraicSameTangentOrderStatus::SameDirection
                        );
                        let third =
                            crate::tests::decided(compare_algebraic_equal_curvature_third_order(
                                first.each_ref(),
                                second.each_ref(),
                                &policy,
                            ));
                        assert_eq!(third.status, BezierAlgebraicSameTangentOrderStatus::Ordered);
                        assert_eq!(third.ordering, Some(expected));
                        let value = third
                            .normalized_difference
                            .as_ref()
                            .unwrap()
                            .selected_scalar()
                            .unwrap();
                        assert!(
                            value.coefficients().0.len()
                                < value.selected_root().polynomial_coefficients.len()
                        );

                        let first = jet(false, first_speed, -2, 0, side);
                        let second = jet(retimed, second_speed, 3, 0, 2 * side);
                        let third =
                            crate::tests::decided(compare_algebraic_same_tangent_third_order(
                                &first[0], &first[2], &second[0], &second[2], &policy,
                            ));
                        assert_eq!(third.status, BezierAlgebraicSameTangentOrderStatus::Ordered);
                        assert_eq!(third.ordering, Some(expected));
                        assert!(
                            third
                                .normalized_difference
                                .as_ref()
                                .unwrap()
                                .selected_scalar()
                                .is_some()
                        );
                    }
                }
            }
        }
    }

    #[test]
    /// Multiply a selected constant by a speed in another parameter field and retain the
    /// positive selected result.
    fn selected_constant_scalars_do_not_impose_a_foreign_parameter() {
        let policy = CurveContext::STRICT;
        let field = AlgebraicField::new(
            &AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap(),
        )
        .unwrap();
        let constant = field.constant(Real::pi()).unwrap();
        let constant = BezierAlgebraicScalarSignEvidence {
            arithmetic: Vec::new(),
            value: Some(TangentScalar::Selected(field.finish(constant).unwrap())),
            sign: Some(Ordering::Greater),
            message: None,
        };
        let parameter = selected_parameter(
            vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
            Real::zero(),
            Real::one(),
            &policy,
        );
        let vector = BezierAlgebraicTangentVector2::from_image(&crate::tests::decided(
            cubic_power_curve(false, 1)
                .tangent_at_algebraic_parameter(&parameter, &policy)
                .unwrap(),
        ));
        let speed = crate::test_support::decided(norm_squared_sign(&vector, &policy));
        let product = crate::test_support::decided(selected_scalar_calculation(
            &[&constant, &speed],
            |field, values| field.multiply(&values[0], &values[1]),
        ))
        .unwrap();
        assert_eq!(product.sign, Some(Ordering::Greater));
        assert!(product.selected_scalar().is_some());
    }

    #[test]
    /// For the derivative (1,3t²) crossed with (0,y), the sign is that of y.
    /// Widening its selector to include both fourth roots must lose that decision.
    fn mixed_tangent_cross_requires_a_unique_represented_coordinate() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parameter = selected_parameter(
                vec![-Real::pi(), 0.into(), 0.into(), 0.into(), 4.into()],
                Real::zero(),
                Real::one(),
                &policy,
            );
            let source = BezierAlgebraicTangentVector2::from_image(&crate::tests::decided(
                cubic_power_curve(false, 1)
                    .tangent_at_algebraic_parameter(&parameter, &policy)
                    .unwrap(),
            ));
            let sign = |y| {
                let vertical = BezierAlgebraicTangentVector2::new(
                    AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap(),
                    y,
                )
                .unwrap();
                tangent_cross_sign(&source, &vertical, &policy)
            };
            let mut coordinate = source.image().unwrap().parameter().clone();
            assert_eq!(
                sign(coordinate.clone()),
                Classification::Decided(RealSign::Positive)
            );
            coordinate.interval.lower = (-1).into();
            coordinate.interval.upper = Real::one();
            coordinate.interval.exact_root = None;
            assert_eq!(
                sign(coordinate),
                Classification::Uncertain(UncertaintyReason::RealSign)
            );
        }
    }

    #[test]
    /// Alter a witness equation and verify that its stored scalar cannot decide a mixed-source
    /// determinant.
    fn source_scalar_constants_reject_stale_exact_point_evidence() {
        let policy = CurveContext::STRICT;
        let parameter = selected_parameter(
            vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
            Real::zero(),
            Real::one(),
            &policy,
        );
        let source = BezierAlgebraicTangentVector2::from_image(&crate::tests::decided(
            cubic_power_curve(false, 1)
                .tangent_at_algebraic_parameter(&parameter, &policy)
                .unwrap(),
        ));
        let mut invalid = AlgebraicRootRepresentation::from_exact_value(&Real::pi()).unwrap();
        invalid.polynomial_coefficients[0] = -Real::pi() - Real::one();
        let vector = BezierAlgebraicTangentVector2::new(
            invalid,
            AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap(),
        )
        .unwrap();
        let cross = crate::test_support::decided(source_bilinear_evidence(
            &source, &vector, false, &policy,
        ));
        assert!(cross.sign.is_none());
    }

    #[test]
    /// Compare retained and scaled tangent directions before and after reversal and inspect the
    /// reusable bilinear evidence.
    fn source_tangent_angles_retain_replay_and_reversal() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parameter = selected_parameter(
                vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
                Real::zero(),
                Real::one(),
                &policy,
            );
            let vector = |rotate, scale| {
                BezierAlgebraicTangentVector2::from_image(&crate::tests::decided(
                    cubic_power_curve(rotate, scale)
                        .tangent_at_algebraic_parameter(&parameter, &policy)
                        .unwrap(),
                ))
            };
            let first = vector(false, 1);
            let rotated = vector(true, 1);
            let scaled = vector(false, 2);
            let negated = crate::test_support::decided(first.negated(&policy))
                .expect("exact retained reversal");
            for v in [&first, &rotated, &scaled, &negated] {
                assert!(v.represented_coordinates().is_none());
            }
            let exact = |x: Real, y: Real| {
                BezierAlgebraicTangentVector2::new(
                    AlgebraicRootRepresentation::from_exact_value(&x).unwrap(),
                    AlgebraicRootRepresentation::from_exact_value(&y).unwrap(),
                )
                .unwrap()
            };
            let axis = exact(Real::one(), Real::zero());
            let pi_axis = exact(Real::pi(), Real::zero());
            let diagonal = exact(Real::one(), Real::one());
            let up = exact(Real::zero(), Real::one());
            // u=(1,3*alpha^2), Ru=(-3*alpha^2,1), alpha in (0,1).
            // Rotation gives cross(u,Ru)>0. Scaling preserves its ray;
            // negation changes the cross-zero dot sign and angular half.
            for (base, a, b, expected) in [
                (
                    &axis,
                    &first,
                    &rotated,
                    BezierTangentTurnOrdering2::FirstBeforeSecond,
                ),
                (
                    &pi_axis,
                    &first,
                    &rotated,
                    BezierTangentTurnOrdering2::FirstBeforeSecond,
                ),
                (
                    &first,
                    &scaled,
                    &rotated,
                    BezierTangentTurnOrdering2::FirstBeforeSecond,
                ),
                (
                    &first,
                    &negated,
                    &rotated,
                    BezierTangentTurnOrdering2::SecondBeforeFirst,
                ),
                (
                    &axis,
                    &negated,
                    &rotated,
                    BezierTangentTurnOrdering2::SecondBeforeFirst,
                ),
                (
                    &up,
                    &first,
                    &diagonal,
                    BezierTangentTurnOrdering2::SecondBeforeFirst,
                ),
                (
                    &axis,
                    &rotated,
                    &first,
                    BezierTangentTurnOrdering2::SecondBeforeFirst,
                ),
            ] {
                let evidence = crate::tests::decided(compare_algebraic_tangent_turn_from_base(
                    base, a, b, &policy,
                ));
                assert_eq!(evidence.status, BezierAlgebraicTangentOrderStatus::Ordered);
                assert_eq!(evidence.ordering, Some(expected));
                if let Some(witness) =
                    evidence
                        .first_second_cross
                        .as_ref()
                        .and_then(|e| match e.value.as_ref()? {
                            TangentScalar::Bilinear(witness) => Some(witness),
                            _ => None,
                        })
                {
                    let replay =
                        source_bilinear_sign(&witness.first, &witness.second, witness.dot, &policy)
                            .unwrap();
                    let sign = match replay {
                        Some(Classification::Decided(RealSign::Positive)) => Ordering::Greater,
                        Some(Classification::Decided(RealSign::Negative)) => Ordering::Less,
                        Some(Classification::Decided(RealSign::Zero)) => Ordering::Equal,
                        _ => panic!("source sign replay lost its selected root"),
                    };
                    assert_eq!(
                        evidence.first_second_cross.as_ref().unwrap().sign,
                        Some(sign)
                    );
                }
            }
            let restored = crate::test_support::decided(negated.negated(&policy)).unwrap();
            let cross = crate::test_support::decided(cross_sign(&first, &restored, &policy, true));
            let dot = crate::test_support::decided(dot_sign(&first, &restored, &policy, true));
            assert_eq!(cross.sign, Some(Ordering::Equal));
            assert_eq!(dot.sign, Some(Ordering::Greater));
            assert!(matches!(cross.value, Some(TangentScalar::Bilinear(_))));
            assert!(matches!(dot.value, Some(TangentScalar::Bilinear(_))));
        }
    }

    #[test]
    /// Check determinant signs under rotation, scaling, parameter refinement, stationary inputs
    /// and homogeneous weight reversal.
    fn retained_tangent_determinants_use_selected_source_signs() {
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let coefficients = vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)];
            let parameter =
                selected_parameter(coefficients.clone(), Real::zero(), Real::one(), &policy);
            let tighter = selected_parameter(coefficients, q(9, 10), q(19, 20), &policy);
            let tangent = |curve: &crate::CubicBezier2,
                           parameter: &crate::BezierAlgebraicParameter2| {
                crate::tests::decided(
                    curve
                        .tangent_at_algebraic_parameter(parameter, &policy)
                        .unwrap(),
                )
            };
            let first = tangent(&cubic_power_curve(false, 1), &parameter);
            let rotated = tangent(&cubic_power_curve(true, 1), &parameter);
            let scaled = tangent(&cubic_power_curve(false, 2), &parameter);
            let refined = tangent(&cubic_power_curve(true, 1), &tighter);
            for image in [&first, &rotated, &scaled, &refined] {
                assert_eq!(
                    image.status(),
                    crate::BezierAlgebraicImageStatus::RetainedRationalExpression
                );
            }
            // u=(1,3a^2), Ru=(-3a^2,1): cross(u,Ru)=1+9a^4>0.
            for (left, right, expected) in [
                (&first, &rotated, RealSign::Positive),
                (&rotated, &first, RealSign::Negative),
                (&first, &scaled, RealSign::Zero),
                (&first, &refined, RealSign::Positive),
            ] {
                assert_eq!(
                    algebraic_endpoint_tangent_cross_sign(left, right, &policy),
                    Classification::Decided(expected)
                );
            }
            // Mix a retained tangent with materialized coordinate roots.
            let point = |x: Real| crate::Point2::new(x, Real::zero());
            for stationary in [false, true] {
                let endpoint = if stationary {
                    Real::zero()
                } else {
                    Real::one()
                };
                let curve = crate::QuadraticBezier2::new(
                    point(Real::zero()),
                    point((&endpoint / Real::from(2)).unwrap()),
                    point(endpoint),
                );
                let axis = crate::tests::decided(
                    curve
                        .tangent_at_algebraic_parameter(&parameter, &policy)
                        .unwrap(),
                );
                assert_eq!(
                    axis.status(),
                    crate::BezierAlgebraicImageStatus::Transformed
                );
                assert_eq!(
                    algebraic_endpoint_tangent_cross_sign(&first, &axis, &policy),
                    Classification::Decided(if stationary {
                        RealSign::Zero
                    } else {
                        RealSign::Negative
                    })
                );
                assert_eq!(
                    algebraic_endpoint_tangent_cross_sign(&axis, &first, &policy),
                    Classification::Decided(if stationary {
                        RealSign::Zero
                    } else {
                        RealSign::Positive
                    })
                );
            }
            // For C=(1/(1+t),t/(1+t)), C''=(2,-2)/(1+t)^3.
            // Negating every homogeneous weight preserves C but changes the
            // sign of the retained odd denominator power. Both must give
            // cross(u,C'')=-2*(1+3a^2)/(1+a)^3<0.
            for scale in [Real::one(), -Real::one()] {
                let curve = crate::RationalQuadraticBezier2::try_new(
                    crate::Point2::from_values(1, 0),
                    crate::Point2::new(q(2, 3), q(1, 3)),
                    crate::Point2::new(q(1, 2), q(1, 2)),
                    scale.clone(),
                    &scale * q(3, 2),
                    &scale * Real::from(2),
                )
                .unwrap();
                let second = crate::tests::decided(
                    curve
                        .derivatives_at_algebraic_parameter(&parameter, 2, &policy)
                        .unwrap(),
                )
                .pop()
                .unwrap();
                assert_eq!(
                    second.status(),
                    crate::BezierAlgebraicImageStatus::RetainedRationalExpression
                );
                assert_eq!(
                    algebraic_endpoint_tangent_cross_sign(&first, &second, &policy),
                    Classification::Decided(RealSign::Negative)
                );
                assert_eq!(
                    algebraic_endpoint_tangent_cross_sign(&second, &first, &policy),
                    Classification::Decided(RealSign::Positive)
                );
            }
        }
    }

    #[test]
    /// Select separate roots of one quartic and exclude a spurious equality in either operand
    /// order.
    fn tangent_determinants_do_not_merge_distinct_selected_roots() {
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // P=16(t-1/2)^4-pi/16 has one root in each half of [0,1].
            let coefficients = vec![
                Real::one() - (Real::pi() / Real::from(16)).unwrap(),
                Real::from(-8),
                Real::from(24),
                Real::from(-32),
                Real::from(16),
            ];
            let first_parameter =
                selected_parameter(coefficients.clone(), Real::zero(), q(1, 2), &policy);
            let second_parameter = selected_parameter(coefficients, q(1, 2), Real::one(), &policy);
            let curve = cubic_power_curve(false, 1);
            let first = crate::tests::decided(
                curve
                    .tangent_at_algebraic_parameter(&first_parameter, &policy)
                    .unwrap(),
            );
            let second = crate::tests::decided(
                curve
                    .tangent_at_algebraic_parameter(&second_parameter, &policy)
                    .unwrap(),
            );
            assert_eq!(
                first.status(),
                crate::BezierAlgebraicImageStatus::RetainedRationalExpression
            );
            assert_eq!(
                second.status(),
                crate::BezierAlgebraicImageStatus::RetainedRationalExpression
            );
            // cross((1,3a^2),(1,3b^2))=3(b^2-a^2)>0. Sharing P alone
            // must never make these two derivatives appear equal. The general
            // independent-source path may certify the sign or remain blocked.
            assert!(matches!(
                algebraic_endpoint_tangent_cross_sign(&first, &second, &policy),
                Classification::Decided(RealSign::Positive) | Classification::Uncertain(_)
            ));
            assert!(matches!(
                algebraic_endpoint_tangent_cross_sign(&second, &first, &policy),
                Classification::Decided(RealSign::Negative) | Classification::Uncertain(_)
            ));
        }
    }

    /// The same singleton enclosure can remain unsigned in strict mode and
    /// compare equal to zero with a recorded terminal under the approximate policy.
    #[test]
    fn tangent_enclosure_sign_keeps_the_scalar_certainty_receipt() {
        let zero = crate::test_support::terminally_unresolved_zero();
        for (policy, expected, certainty) in [
            (CurveContext::STRICT, None, crate::CurveCertainty::Certified),
            (
                CurveContext::APPROXIMATE_512,
                Some(Ordering::Equal),
                crate::CurveCertainty::Approximate512Consumed,
            ),
        ] {
            let outcome = crate::policy::resolve_certified_value(&policy, |context| {
                interval_sign(&zero, &zero, context)
            });
            assert_eq!(outcome.value, expected);
            assert_eq!(outcome.certainty, certainty);
        }
    }

    /// A failed projection can retain a scalar for diagnosis. Even a locally
    /// valid payload cannot supply the left operand of a subsequent product.
    #[test]
    fn rejected_intermediate_image_cannot_supply_a_tangent_product() {
        let two = AlgebraicRootRepresentation::from_exact_value(&Real::from(2)).unwrap();
        let rejected = AlgebraicRootArithmeticReport {
            operation: AlgebraicRootArithmeticOp::Multiply,
            status: AlgebraicRootArithmeticStatus::Undecided,
            exact_result: None,
            result_representation: Some(two.clone()),
            message: Some("image selection was unresolved".to_owned()),
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let square = power_representation(&two, 2, &policy).unwrap();
            let product = multiply_evidence_results(&rejected, &square, &policy).unwrap();
            assert_eq!(
                product.status,
                AlgebraicRootArithmeticStatus::InvalidEvidence
            );
            assert!(product.exact_result.is_none() && product.result_representation.is_none());
        }
    }

    /// Replay a stale coordinate before either sign-only filtering or the
    /// interval fallback after a failed product can order the outgoing turns.
    #[test]
    fn retained_tangent_order_rejects_stale_coordinate_bounds() {
        let root = |n| AlgebraicRootRepresentation::from_exact_value(&Real::from(n)).unwrap();
        let base = BezierAlgebraicTangentVector2::new(root(1_i32), root(0)).unwrap();
        let first = BezierAlgebraicTangentVector2::new(root(1), root(1)).unwrap();
        let mut stale = root(2);
        stale.interval.distinct_root_count = 0;
        let second = BezierAlgebraicTangentVector2::new(stale, root(-1)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for retain_scalar in [false, true] {
                let evidence =
                    crate::tests::decided(compare_algebraic_tangent_turn_from_base_impl(
                        &base,
                        &first,
                        &second,
                        &policy,
                        retain_scalar,
                        false,
                    ));
                assert_eq!(
                    evidence.status,
                    BezierAlgebraicTangentOrderStatus::ArithmeticFailed
                );
                assert!(evidence.ordering.is_none());
            }
        }
    }

    #[test]
    /// Consume a successful nonrational witness and retain π as the scalar used for the sign.
    fn scalar_sign_accepts_an_exact_real_arithmetic_result() {
        let evidence = crate::test_support::decided(scalar_sign_evidence(
            vec![AlgebraicRootArithmeticReport {
                operation: AlgebraicRootArithmeticOp::Negate,
                status: AlgebraicRootArithmeticStatus::ComputedExactRealWitness,
                exact_result: Some(Real::pi()),
                result_representation: None,
                message: None,
            }],
            &CurveContext::STRICT,
        ));

        assert_eq!(evidence.sign, Some(Ordering::Greater));
        let scalar = evidence
            .represented_scalar()
            .expect("the exact Real result is retained");
        assert_eq!(scalar.exact_point_witness(), Some(&Real::pi()));
    }
}

#[cfg(test)]
mod work_tests;
