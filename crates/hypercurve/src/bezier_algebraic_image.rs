//! Algebraic Bezier point and tangent images.
//!
//! A selected parameter can supply exact Bézier coordinates through a polynomial or
//! rational image. When separate coordinate images are unavailable, a retained map
//! or curve and parameter can still support joint predicates. Scalar comparisons
//! use the curve context and can qualify the enclosing operation. Hypersolve's
//! represented-root ordering and arithmetic require certified predicates.

use hyperreal::{Real, RealSign};
use hypersolve::bivariate_arithmetic::polynomial_derivative;
pub(crate) mod quotient;
use hypersolve::{
    AlgebraicRootArithmeticOp, AlgebraicRootArithmeticReport, AlgebraicRootArithmeticStatus,
    AlgebraicRootRationalImageReport, AlgebraicRootRepresentation, AlgebraicRootValidationReport,
    AlgebraicRootValidationStatus, IsolatedRootInterval, SymbolId,
    arithmetic_algebraic_root_representations,
};
use hypersolve::{
    AlgebraicRootRationalImageStatus, represented_order, transform_algebraic_root_rational_image,
    transform_algebraic_root_rational_images, validate_algebraic_root_representation,
};
/// Project derivative sequences for the conic, general and selected-field evaluators.
pub(crate) use quotient::map_rational_derivatives_from_power_basis;

use crate::bezier_parameter::signed_coefficients_at_parameter;
use crate::classify::{compare_reals, real_sign};
use crate::policy::{classify_result_with_work, optional_predicate, optional_specialization};
use crate::{
    Aabb2, BezierAlgebraicParameter2, BezierParameter2, Classification, CubicBezier2, CurveContext,
    CurveError, CurveResult, Point2, QuadraticBezier2, RationalBezier2, RationalQuadraticBezier2,
    UncertaintyReason,
};
use hypersolve::exact_factor::quadratic_bernstein_to_power;
use std::cmp::Ordering;
use std::sync::OnceLock;

/// Exact representation used by a Bezier algebraic point or tangent image.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierAlgebraicImageStatus {
    /// Both coordinate images were represented exactly.
    Transformed,
    /// The exact rational-coordinate expressions and their certified
    /// Real-coefficient source root, or an equivalent exact curve/parameter
    /// source, were retained without forcing coordinate representations into
    /// the rational-coefficient algebraic-number package.
    RetainedRationalExpression,
}

/// One exact rational-function coordinate image at an algebraic parameter.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicRationalCoordinateImage {
    /// Original rational map, its domain evaluation and its selected coordinate.
    projection: triomphe::Arc<AlgebraicRootRationalImageReport>,
    /// Current numerator and root after an accepted affine map of this coordinate.
    affine: Option<Box<AffineCoordinateImage>>,
}

/// An affine image in the original parameter chart with its original denominator.
#[derive(Clone, Debug, PartialEq)]
struct AffineCoordinateImage {
    /// Numerator of the composed rational map, in ascending powers of the source parameter.
    numerator_coefficients: Vec<Real>,
    /// Selected output root from the successful affine construction.
    representation: AlgebraicRootRepresentation,
}

impl BezierAlgebraicRationalCoordinateImage {
    /// Keep a completed projection together with the exact coefficients used to build it.
    /// Refusing either coordinate owner blocks the whole image pair.
    fn from_projection(projection: AlgebraicRootRationalImageReport) -> CurveResult<Self> {
        debug_assert_eq!(
            projection.status,
            AlgebraicRootRationalImageStatus::Transformed
        );
        Ok(Self {
            projection: crate::policy::curve_result_with_work(|| {
                crate::storage::share(projection)
            })?,
            affine: None,
        })
    }

    /// Returns numerator coefficients in ascending powers of the source
    /// Bezier parameter.
    pub fn numerator_coefficients(&self) -> &[Real] {
        match &self.affine {
            Some(image) => &image.numerator_coefficients,
            None => &self.projection.numerator_coefficients,
        }
    }

    /// Returns denominator coefficients in ascending powers of the source
    /// Bezier parameter.
    pub fn denominator_coefficients(&self) -> &[Real] {
        &self.projection.denominator_coefficients
    }

    /// Take a completed affine selection. Only a geometric decline permits
    /// fallback to the original joint expression. Preserve solver refusals
    /// even if the report carries a candidate or no budget scope is active.
    fn affine_selection(
        report: hypersolve::AlgebraicRootAffineTransformReport,
    ) -> Classification<Option<AlgebraicRootRepresentation>> {
        use hypersolve::AlgebraicRootAffineTransformStatus as Status;
        match report.status {
            Status::Transformed => Classification::Decided(report.representation),
            Status::BudgetExhausted => {
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            }
            Status::StorageUnavailable => {
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            }
            Status::ZeroScale
            | Status::InvalidEvidence
            | Status::InvalidTransformedEvidence
            | Status::Undecided => Classification::Decided(None),
        }
    }

    /// Transform the selected root and replace N/D by (scale N + offset D)/D.
    /// Keep the original report and denominator. A missing selection permits
    /// the caller to keep a joint expression. A refused row or box blocks it.
    fn affine_image(&self, scale: &Real, offset: &Real) -> Classification<Option<Self>> {
        let Some(representation) = self.representation() else {
            return Classification::Decided(None);
        };
        let report = hypersolve::transform_algebraic_root_affine(
            representation,
            scale.clone(),
            offset.clone(),
            hypersolve::PredicatePolicy::STRICT,
        );
        let Some(transformed) = decided!(Self::affine_selection(report)) else {
            return Classification::Decided(None);
        };
        let n = self.numerator_coefficients();
        let d = self.denominator_coefficients();
        let mut numerator = decided!(crate::storage::workspace(n.len().max(d.len())));
        numerator.extend(n.iter().map(|value| value * scale));
        let mut shifted = decided!(crate::storage::workspace(d.len()));
        shifted.extend(d.iter().map(|value| value * offset));
        if numerator.len() < shifted.len() {
            numerator.resize(shifted.len(), Real::zero());
        }
        for (target, value) in numerator.iter_mut().zip(shifted) {
            *target = &*target + value;
        }
        let affine = decided!(crate::storage::boxed(AffineCoordinateImage {
            numerator_coefficients: numerator,
            representation: transformed,
        }));
        crate::policy::decided_after_work(Some(Self {
            projection: self.projection.clone(),
            affine: Some(affine),
        }))
    }

    /// Borrow the selected root of the current map, including any accepted affine transform.
    pub fn representation(&self) -> Option<&AlgebraicRootRepresentation> {
        match &self.affine {
            Some(image) => Some(&image.representation),
            None => self.projection.representation.as_ref(),
        }
    }

    /// Compares this exact algebraic coordinate with a represented real value.
    ///
    /// A missing image yields `Unsupported`. Replay of the selected root must
    /// succeed before a point witness or a root in (lower, upper] can decide
    /// the comparison. Those scalar predicates use the curve policy. The
    /// fallback uses certified represented-root ordering. If neither path
    /// supplies an order, the result is uncertain. Denied work and refused
    /// comparison rows retain their resource reason before any retry.
    pub fn compare_to_real(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> crate::Classification<Ordering> {
        let Some(representation) = self.representation() else {
            return crate::Classification::Uncertain(crate::UncertaintyReason::Unsupported);
        };
        compare_root_representation_to_real(representation, value, policy)
    }
}

#[cfg(test)]
#[path = "bezier_algebraic_image/budget_tests.rs"]
mod budget_tests;

/// Projecting (2t², 4t²) at 2t² = 1 takes eight rational comparisons.
/// With debug assertions, each constant image needs five more for validation.
#[cfg(test)]
const QUADRATIC_IMAGE_COMPARISONS: u64 = if cfg!(debug_assertions) { 18 } else { 8 };

#[cfg(test)]
mod projection_tests;

#[cfg(test)]
mod quotient_tests;

#[cfg(test)]
/// Check exact point and interval ownership, scalar availability and operation certainty at the image adapter.
mod policy_tests {
    use hyperreal::{Rational, Real};
    use hypersolve::{
        AlgebraicRootArithmeticOp, AlgebraicRootArithmeticStatus, AlgebraicRootRepresentation,
        AlgebraicRootValidationReport, AlgebraicRootValidationStatus, IsolatedRootInterval,
        SymbolId,
    };
    use num::{BigInt, BigUint};

    use super::arithmetic_algebraic_representations_with_policy;
    use crate::{
        Classification, CurveCertainty, CurveContext, policy::resolve_certified_operation,
    };

    /// The roots of x(x−2) are 0 and 2. A proper isolator starting at zero selects 2,
    /// while a singleton at zero owns 0. Check the coordinate comparison and its receipt.
    #[test]
    fn coordinate_comparison_respects_half_open_root_selection() {
        use std::cmp::Ordering;
        let zero = Real::zero();
        let two = Real::from(2);
        let mut root = AlgebraicRootRepresentation::from_exact_value(&zero).unwrap();
        root.polynomial_coefficients = vec![zero.clone(), -&two, Real::one()];
        root.interval.exact_root = None;
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (upper, order_at_zero, order_at_two) in [
                (3, Ordering::Greater, Ordering::Equal),
                (2, Ordering::Greater, Ordering::Equal),
                (0, Ordering::Equal, Ordering::Less),
            ] {
                root.interval.upper = Real::from(upper);
                let numerator_coefficients = vec![zero.clone(), Real::one()];
                let denominator_coefficients = vec![Real::one()];
                let evidence = hypersolve::transform_algebraic_root_rational_image(
                    &root,
                    &numerator_coefficients,
                    &denominator_coefficients,
                    policy.predicate_policy(),
                );
                assert_eq!(
                    evidence.status,
                    hypersolve::AlgebraicRootRationalImageStatus::Transformed
                );
                let identity =
                    super::BezierAlgebraicRationalCoordinateImage::from_projection(evidence)
                        .unwrap();
                for (value, expected) in [(&zero, order_at_zero), (&two, order_at_two)] {
                    let outcome = crate::policy::resolve_certified_value(&policy, |context| {
                        [
                            super::compare_root_representation_to_real(&root, value, context),
                            identity.compare_to_real(value, context),
                        ]
                    });
                    assert_eq!(outcome.value, [Classification::Decided(expected); 2]);
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                }
            }
        }
    }

    /// Two affine steps over t=2 must preserve the original projection
    /// of t(t−1)/(t−1), including its excluded parameter. Check both composed maps.
    #[test]
    fn successive_affine_images_preserve_the_source_projection_evidence() {
        let value = Real::from(2);
        let root = AlgebraicRootRepresentation::from_exact_value(&value).unwrap();
        let numerator = [0, -1, 1].map(Real::from);
        let denominator = [-1, 1].map(Real::from);
        let evidence = hypersolve::transform_algebraic_root_rational_image(
            &root,
            &numerator,
            &denominator,
            hypersolve::PredicatePolicy::STRICT,
        );
        assert_eq!(evidence.evaluation.exact_value.as_ref(), Some(&value));
        let original =
            super::BezierAlgebraicRationalCoordinateImage::from_projection(evidence).unwrap();
        let reflect = || original.affine_image(&Real::from(-2), &Real::from(3));
        for result in [
            crate::storage::refuse_workspace_for::<Real, _>(3, reflect),
            crate::storage::refuse_workspace_for::<Real, _>(2, reflect),
            crate::storage::refuse_box_for::<super::AffineCoordinateImage, _>(reflect),
        ] {
            assert_eq!(
                result,
                Classification::Uncertain(crate::UncertaintyReason::StorageUnavailable)
            );
        }
        let reflected = crate::test_support::decided(reflect()).unwrap();
        let shifted =
            crate::test_support::decided(reflected.affine_image(&Real::one(), &Real::from(4)))
                .unwrap();
        for (image, coefficients, result) in [
            (&original, [0, -1, 1], 2),
            (&reflected, [-3, 5, -2], -1),
            (&shifted, [-7, 9, -2], 3),
        ] {
            assert_eq!(image.numerator_coefficients(), coefficients.map(Real::from));
            assert_eq!(image.denominator_coefficients(), denominator);
            assert_eq!(
                image.projection, original.projection,
                "keep the report of the original map"
            );
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                assert_eq!(
                    image.compare_to_real(&Real::from(result), &policy),
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
            }
        }
    }

    /// A saved image may still say Transformed after its selected root is altered.
    /// Neither a stale witness nor a zero residual in a non-isolator proves equality.
    #[test]
    fn coordinate_comparison_replays_the_selected_root() {
        let two = Real::from(2);
        let root = AlgebraicRootRepresentation::from_exact_value(&two).unwrap();
        let numerator = vec![Real::zero(), Real::one()];
        let denominator = vec![Real::one()];
        let evidence = hypersolve::transform_algebraic_root_rational_image(
            &root,
            &numerator,
            &denominator,
            hypersolve::PredicatePolicy::STRICT,
        );
        let mut image =
            super::BezierAlgebraicRationalCoordinateImage::from_projection(evidence).unwrap();
        let mut stale_point = root.clone();
        stale_point.interval.exact_root = Some(Real::zero());
        let mut stale_interval = root;
        stale_interval.interval.lower = Real::one();
        stale_interval.interval.exact_root = None;
        stale_interval.interval.distinct_root_count = 2;
        for (selection, query) in [(stale_point, Real::zero()), (stale_interval, two)] {
            triomphe::Arc::get_mut(&mut image.projection)
                .unwrap()
                .representation = Some(selection);
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let outcome = crate::policy::resolve_certified_value(&policy, |context| {
                    image.compare_to_real(&query, context)
                });
                assert_eq!(
                    outcome.value,
                    Classification::Uncertain(crate::UncertaintyReason::Ordering)
                );
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
            }
        }
    }

    /// An admitted zero witness still uses the caller's policy when a symbolic
    /// query equals zero through an unresolved trigonometric identity.
    #[test]
    fn witnessed_coordinate_comparison_records_a_consumed_terminal() {
        let root = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
        let query = crate::test_support::terminally_unresolved_zero();
        for (policy, expected, certainty) in [
            (
                CurveContext::STRICT,
                Classification::Uncertain(crate::UncertaintyReason::Ordering),
                CurveCertainty::Certified,
            ),
            (
                CurveContext::APPROXIMATE_512,
                Classification::Decided(std::cmp::Ordering::Equal),
                CurveCertainty::Approximate512Consumed,
            ),
        ] {
            let outcome = crate::policy::resolve_certified_value(&policy, |context| {
                super::compare_root_representation_to_real(&root, &query, context)
            });
            assert_eq!(outcome.value, expected);
            assert_eq!(outcome.certainty, certainty);
        }
    }

    /// Comparing two admitted point witnesses may consume a scalar terminal even
    /// though interval-only ordering uses certified Hypersolve predicates.
    #[test]
    fn coordinate_witness_equality_tracks_the_consumed_policy() {
        let first = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
        let second = AlgebraicRootRepresentation::from_exact_value(
            &crate::test_support::terminally_unresolved_zero(),
        )
        .unwrap();
        for (policy, expected, certainty) in [
            (CurveContext::STRICT, None, CurveCertainty::Certified),
            (
                CurveContext::APPROXIMATE_512,
                Some(true),
                CurveCertainty::Approximate512Consumed,
            ),
        ] {
            let outcome = crate::policy::resolve_certified_value(&policy, |context| {
                crate::test_support::decided(super::algebraic_coordinates_equal(
                    &first, &second, context,
                ))
            });
            assert_eq!(outcome.value, expected);
            assert_eq!(outcome.certainty, certainty);
        }
    }

    /// Negate a root with tightly spaced radical bounds and reject reversed bounds or a stale witness.
    #[test]
    fn arithmetic_adapter_replays_close_nonrational_bounds_strictly() {
        let epsilon = Real::new(
            Rational::from_bigint_fraction(BigInt::from(1_u8), BigUint::from(1_u8) << 1200)
                .expect("positive dyadic epsilon"),
        );
        let half = (Real::one() / Real::from(2_i8)).expect("nonzero denominator");
        let lower = (&half - &epsilon).sqrt().expect("positive lower endpoint");
        let upper = (&half + &epsilon).sqrt().expect("positive upper endpoint");
        let root = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![-&half, Real::zero(), Real::one()],
            interval: IsolatedRootInterval {
                lower,
                upper,
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };

        // Replay the nonrational bounds and point witness strictly even when
        // their differences are smaller than the approximate budget resolves.
        // A stored Valid label cannot certify reversed bounds or a false root.
        let mut reversed = root.clone();
        reversed.interval.lower = root.interval.upper.clone();
        reversed.interval.upper = root.interval.lower.clone();
        let mut false_witness = root.clone();
        false_witness.interval.exact_root = Some(root.interval.upper.clone());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (input, valid) in [(&root, true), (&reversed, false), (&false_witness, false)] {
                let outcome = resolve_certified_operation(&policy, |attempt| {
                    Ok::<_, ()>(arithmetic_algebraic_representations_with_policy(
                        input,
                        None,
                        AlgebraicRootArithmeticOp::Negate,
                        attempt,
                    ))
                })
                .expect("infallible operation");
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                if valid {
                    assert_eq!(
                        outcome.value.status,
                        AlgebraicRootArithmeticStatus::ComputedRepresentation
                    );
                    let result = outcome
                        .value
                        .result_representation
                        .expect("negation retains the selected negative root");
                    assert!(result.polynomial_coefficients == root.polynomial_coefficients);
                    assert!(result.interval.lower == -&root.interval.upper);
                    assert!(result.interval.upper == -&root.interval.lower);
                    assert_eq!(result.interval.distinct_root_count, 1);
                    assert_eq!(
                        result.validation.status,
                        AlgebraicRootValidationStatus::Valid
                    );
                } else {
                    assert_eq!(
                        outcome.value.status,
                        AlgebraicRootArithmeticStatus::InvalidEvidence
                    );
                    assert!(outcome.value.result_representation.is_none());
                    assert!(outcome.value.exact_result.is_none());
                }
            }
        }
    }

    /// Project constant, radical and degree-64 coordinate polynomials and compare with their exact values.
    #[test]
    fn coordinate_images_preserve_native_polynomial_point_values() {
        let half = Real::new(Rational::fraction(1, 2).unwrap());
        let quarter = Real::new(Rational::fraction(1, 4).unwrap());
        let alpha = half.clone().sqrt().unwrap();
        let nested = -&half + (&alpha + &quarter).sqrt().unwrap();
        let root_two = Real::from(2_i8).sqrt().unwrap();
        let mut high_degree = vec![Real::zero(); 65];
        high_degree[0] = -Real::from(1_u64 << 32);
        high_degree[64] = Real::one();
        for (coefficients, parameter, expected) in [
            (vec![Real::zero()], Real::pi(), Real::zero()),
            (vec![Real::pi()], root_two.clone(), Real::pi()),
            (vec![Real::pi(), Real::e()], Real::zero(), Real::pi()),
            (
                vec![Real::pi(), -Real::pi(), Real::one()],
                Real::one(),
                Real::one(),
            ),
            (
                vec![Real::pi(), Real::from(-2_i8) * Real::pi(), Real::one()],
                half,
                quarter,
            ),
            (vec![-alpha, Real::one(), Real::one()], nested, Real::zero()),
            (high_degree, root_two, Real::zero()),
        ] {
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let image = hypersolve::transform_algebraic_root_rational_image(
                    &AlgebraicRootRepresentation::from_exact_value(&parameter).unwrap(),
                    &coefficients,
                    &[Real::one()],
                    policy.predicate_policy(),
                );
                assert_eq!(
                    image.status,
                    hypersolve::AlgebraicRootRationalImageStatus::Transformed
                );
                assert_eq!(image.numerator_coefficients, coefficients);
                assert_eq!(
                    super::compare_root_representation_to_real(
                        image
                            .representation
                            .as_ref()
                            .expect("an exact image retains its root"),
                        &expected,
                        &policy,
                    ),
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
            }
        }
    }

    /// Check that the canonical point carrier preserves π as an expression and 3 as a rational.
    #[test]
    fn exact_real_representation_preserves_native_point_payloads() {
        let irrational = AlgebraicRootRepresentation::from_exact_value(&Real::pi()).unwrap();
        let exact = irrational
            .exact_point_witness()
            .expect("an exact Real representation retains its point");
        assert_eq!(exact, &Real::pi());
        assert!(exact.exact_rational_ref().is_none());

        let rational = AlgebraicRootRepresentation::from_exact_value(&Real::from(3_i8)).unwrap();
        assert!(
            rational
                .exact_point_witness()
                .and_then(Real::exact_rational_ref)
                .is_some()
        );
    }

    /// Retain the positive root of `2t² = 1` as a selected parameter,
    /// with no independent scalar witness for the irrational value.
    fn selected_quadratic_root() -> (
        crate::BezierParameterPolynomial,
        crate::BezierAlgebraicParameter2,
    ) {
        use crate::{BezierParameter2, BezierParameterPolynomial};
        let strict = CurveContext::STRICT;
        let Classification::Decided(polynomial) =
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![Real::from(-1), Real::zero(), Real::from(2)],
                &strict,
            )
            .unwrap()
        else {
            panic!("exact quadratic");
        };
        let Classification::Decided(roots) = polynomial
            .isolate_unit_interval_roots_with_policy(&strict)
            .unwrap()
        else {
            panic!("certified positive quadratic root");
        };
        let [BezierParameter2::Algebraic(parameter)] = roots.as_slice() else {
            panic!("the irrational parameter stays selected");
        };
        assert_eq!(
            parameter
                .represented_exact_point_with_policy(&strict)
                .unwrap(),
            Classification::Decided(None),
        );
        (polynomial, parameter.clone())
    }

    /// Compare the derivative `(t,1)` at the selected quadratic root
    /// with itself. The cross vanishes and the dot is 3/2. Keep one
    /// expression so the local proof also covers a projected partner.
    #[test]
    fn shared_parameter_tangents() {
        use super::{
            RationalBezierAlgebraicTangentImage2, RationalTangentDefinition,
            RetainedRationalTangentExpression, parameter_representation,
            rational_tangent_image_from_power_basis,
        };
        use crate::{
            RealSign, UncertaintyReason,
            test_support::{after_denial, decided_ok},
        };
        let (_, parameter) = selected_quadratic_root();
        let tangent = RationalBezierAlgebraicTangentImage2::from_definition(
            parameter_representation(&parameter, &CurveContext::STRICT).unwrap(),
            RationalTangentDefinition::Expression(RetainedRationalTangentExpression {
                parameter: parameter.clone(),
                dx_numerator: vec![Real::zero(), Real::one()],
                dy_numerator: vec![Real::one()],
                denominator: vec![Real::one()],
            }),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let projected = decided_ok(rational_tangent_image_from_power_basis(
                &parameter,
                vec![Real::zero(), Real::one()],
                vec![Real::one()],
                vec![Real::one()],
                &policy,
            ));
            assert!(projected.retained_parameter().is_none());
            for (first, second) in [
                (&tangent, &tangent),
                (&projected, &tangent),
                (&tangent, &projected),
                (&projected, &projected),
            ] {
                for (dot, sign) in [(false, RealSign::Zero), (true, RealSign::Positive)] {
                    let prove = || {
                        first
                            .shared_parameter_bilinear_sign(second, dot, &policy)
                            .unwrap()
                    };
                    after_denial(|| {
                        assert_eq!(
                            prove(),
                            Some(Classification::Uncertain(
                                UncertaintyReason::BudgetExhausted
                            ))
                        )
                    });
                    if first.retained_parameter().is_none() && second.retained_parameter().is_none()
                    {
                        assert_eq!(prove(), None);
                    } else {
                        assert_eq!(prove(), Some(Classification::Decided(sign)));
                    }
                }
            }
        }
    }

    /// Extract proportional homogeneous coordinates while retaining pole and unresolved denominator guards.
    #[test]
    fn retained_constant_coordinates_do_not_require_scalar_parameter_images() {
        use super::{RationalBezierAlgebraicPointImage2, parameter_representation};
        use crate::{Point2, RationalBezier2};

        let strict = CurveContext::STRICT;
        let (polynomial, parameter) = &selected_quadratic_root();
        let retained = |x, y, weight| {
            RationalBezierAlgebraicPointImage2::from_retained_expression(
                parameter.clone(),
                parameter_representation(parameter, &strict).unwrap(),
                x,
                y,
                weight,
                "selected parameter with a constant coordinate",
            )
            .unwrap()
        };
        for policy in [strict, CurveContext::APPROXIMATE_512] {
            for constant in [Real::zero(), Real::pi(), Real::from(2).sqrt().unwrap()] {
                for weight in [
                    vec![Real::one()],
                    vec![Real::from(-3)],
                    vec![Real::zero(), Real::one()],
                    vec![Real::from(2), Real::one()],
                ] {
                    let numerator: Vec<_> = weight.iter().map(|c| c * &constant).collect();
                    let mut varying = vec![Real::zero()];
                    varying.extend(weight.iter().cloned());
                    for use_x in [false, true] {
                        let (x, y) = if use_x {
                            (numerator.clone(), varying.clone())
                        } else {
                            (varying.clone(), numerator.clone())
                        };
                        let image = retained(x, y, weight.clone());
                        let outcome = resolve_certified_operation(&policy, |attempt| {
                            image.exact_coordinate(use_x, attempt)
                        })
                        .unwrap();
                        assert_eq!(outcome.value, Some(constant.clone()));
                        assert_eq!(outcome.certainty, CurveCertainty::Certified);
                        assert!(image.x().is_none() && image.y().is_none());
                        assert!(image.exact_point(&policy).unwrap().is_none());
                    }
                }
            }

            // Both constant coordinates can use the same conversion without
            // constructing either a scalar parameter or Cartesian root images.
            let point = Point2::new(Real::pi(), Real::from(2).sqrt().unwrap());
            let image = retained(
                vec![point.x().clone()],
                vec![point.y().clone()],
                vec![Real::one()],
            );
            assert_eq!(image.exact_point(&policy).unwrap(), Some(point.clone()));

            // A lazy curve/parameter source must not resolve its other axis.
            let curve = RationalBezier2::try_new(
                vec![
                    Point2::new(Real::zero(), point.y().clone()),
                    Point2::new(Real::one(), point.y().clone()),
                ],
                vec![Real::one(); 2],
            )
            .unwrap();
            let image = RationalBezierAlgebraicPointImage2::from_parametric_source(
                curve,
                parameter.clone(),
                &policy,
            )
            .unwrap();
            assert_eq!(
                image.exact_coordinate(false, &policy).unwrap(),
                Some(point.y().clone())
            );
            assert!(image.parametric_source().unwrap().resolved.get().is_none());

            // Proportional homogeneous coordinates do not remove a pole.
            let pole = polynomial.coefficients().to_vec();
            let image = retained(
                vec![Real::zero(), Real::one()],
                pole.iter().map(|c| c * point.y()).collect(),
                pole,
            );
            assert!(image.exact_coordinate(false, &policy).unwrap().is_none());
            assert!(image.exact_point(&policy).unwrap().is_none());

            // Neither an unresolved denominator nor an almost-constant
            // numerator can acquire a scalar value through approximation.
            let epsilon = Real::one() - Real::from(2).powi_i64(-600).unwrap().cos();
            assert_eq!(super::real_sign(&epsilon, &strict), None);
            for (numerator, weight) in [
                (vec![epsilon.clone()], vec![epsilon.clone()]),
                (vec![point.y().clone(), epsilon], vec![Real::one()]),
            ] {
                let image = retained(vec![Real::zero(), Real::one()], numerator, weight);
                let outcome = resolve_certified_operation(&policy, |attempt| {
                    image.exact_coordinate(false, attempt)
                })
                .unwrap();
                assert!(outcome.value.is_none());
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
            }
        }
    }
}

/// Recognizes a parameter-independent rational coordinate without scalar-root
/// elimination. The caller must separately certify that the denominator does
/// not vanish at its selected parameter; proportionality does not remove poles.
fn strict_constant_rational_coordinate(numerator: &[Real], denominator: &[Real]) -> Option<Real> {
    let pivot = denominator.iter().position(|coefficient| {
        matches!(
            real_sign(coefficient, &CurveContext::STRICT),
            Some(RealSign::Negative | RealSign::Positive)
        )
    })?;
    let zero = Real::zero();
    let numerator_pivot = numerator.get(pivot).unwrap_or(&zero);
    let denominator_pivot = &denominator[pivot];
    let proportional = (0..numerator.len().max(denominator.len())).all(|index| {
        real_sign(
            &Real::diff_of_products(
                numerator.get(index).unwrap_or(&zero),
                denominator_pivot,
                numerator_pivot,
                denominator.get(index).unwrap_or(&zero),
            ),
            &CurveContext::STRICT,
        ) == Some(RealSign::Zero)
    });
    if proportional {
        (numerator_pivot / denominator_pivot).ok()
    } else {
        None
    }
}

/// Replay local selection evidence before using its point or checking the queried
/// value against the equation and owned interval. An interval-only selection
/// relies on its upstream isolation proof. Scalar decisions use the curve policy.
/// Check work before replay and publication, including on a cached witness.
fn compare_root_representation_to_real(
    representation: &AlgebraicRootRepresentation,
    value: &Real,
    policy: &CurveContext,
) -> crate::Classification<Ordering> {
    crate::policy::classify_with_work(|| {
        if !representation.has_valid_local_evidence() {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        }
        if let Some(exact) = representation.exact_point_witness() {
            return compare_reals(exact, value, policy)
                .map(crate::Classification::Decided)
                .unwrap_or(crate::Classification::Uncertain(
                    crate::UncertaintyReason::Ordering,
                ));
        }
        // A proper isolator owns (lower, upper]. At the lower bound, let the
        // root comparator distinguish a singleton from an excluded conjugate.
        let residual = Real::eval_poly(&representation.polynomial_coefficients, value);
        if real_sign(&residual, policy) == Some(RealSign::Zero)
            && compare_reals(value, &representation.interval.lower, policy)
                == Some(Ordering::Greater)
            && matches!(
                compare_reals(value, &representation.interval.upper, policy),
                Some(Ordering::Equal | Ordering::Less)
            )
        {
            return crate::Classification::Decided(Ordering::Equal);
        }
        let exact = decided!(crate::storage::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(value)
        ));
        represented_order(representation, &exact)
    })
}

/// Compare two point witnesses under the curve policy after strict local
/// replay. For an interval selector, Hypersolve compares the roots using
/// certified predicates only. An invalid selection or an unresolved order
/// yields no equality evidence. A work or storage refusal stops the caller.
pub(crate) fn algebraic_coordinates_equal(
    first: &AlgebraicRootRepresentation,
    second: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> Classification<Option<bool>> {
    if let (Some(left), Some(right)) = (first.exact_point_witness(), second.exact_point_witness()) {
        return crate::policy::classify_with_work(|| {
            if !first.has_valid_local_evidence() || !second.has_valid_local_evidence() {
                return Classification::Decided(None);
            }
            Classification::Decided(compare_reals(left, right, policy).map(Ordering::is_eq))
        });
    }
    optional_predicate(represented_order(first, second).map(Ordering::is_eq))
}

/// Construct one exact arithmetic result using the active curve policy.
/// Hypersolve restricts construction to certified predicates under either
/// policy. An undecided image can already have consumed a promotion.
pub(crate) fn arithmetic_algebraic_representations_with_policy(
    left: &AlgebraicRootRepresentation,
    right: Option<&AlgebraicRootRepresentation>,
    operation: AlgebraicRootArithmeticOp,
    policy: &CurveContext,
) -> AlgebraicRootArithmeticReport {
    arithmetic_algebraic_root_representations(left, right, operation, policy.predicate_policy())
}

/// Accept any arithmetic status carrying an exact point witness or a constructed root
/// representation.
pub(crate) fn algebraic_arithmetic_succeeded(status: &AlgebraicRootArithmeticStatus) -> bool {
    matches!(
        status,
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
            | AlgebraicRootArithmeticStatus::ComputedExactRealWitness
            | AlgebraicRootArithmeticStatus::ComputedRepresentation
    )
}

/// Exact affine point of a polynomial or rational Bezier at one selected algebraic parameter.
#[derive(Clone, Debug)]
pub(crate) struct RationalBezierAlgebraicPointImage2 {
    /// Shared source and image definition retained by clones of this point.
    data: triomphe::Arc<RationalBezierAlgebraicPointImageData>,
}

/// Bind the algebraic parameter to one exact construction of the two coordinates.
#[derive(Debug, PartialEq)]
struct RationalBezierAlgebraicPointImageData {
    /// Defining polynomial, isolator and available witness for the common source parameter.
    parameter: AlgebraicRootRepresentation,
    /// Coordinate evidence or retained construction used by subsequent predicates.
    definition: RationalPointDefinition,
}

// The enclosing Arc already allocates one immutable image. Keep its active
// definition inline instead of adding a separate allocation for coordinates.
/// Exact ways to store a finite rational curve point at the selected parameter.
#[allow(clippy::large_enum_variant)]
#[derive(Debug, PartialEq)]
enum RationalPointDefinition {
    /// Both rational maps have individually represented coordinate roots.
    Coordinates {
        /// Evidence for the first Cartesian coordinate.
        x: BezierAlgebraicRationalCoordinateImage,
        /// Evidence for the second Cartesian coordinate.
        y: BezierAlgebraicRationalCoordinateImage,
    },
    /// Keep both coordinates in a common parameter field when independent projection is
    /// unavailable.
    Expression {
        /// Numerators and shared non-pole denominator evaluated on the selected sheet.
        expression: RetainedRationalPointExpression,
        /// Diagnostic describing why this expression was retained.
        message: &'static str,
    },
    /// Keep the native curve evaluation available for deferred coordinate construction.
    Parametric(
        /// Native curve, selected parameter and success cache.
        RetainedRationalPointParametricSource,
    ),
}

/// Homogeneous power-basis description of a point with its selected parameter.
#[derive(Debug, PartialEq)]
struct RetainedRationalPointExpression {
    /// Curve-side isolator shared by the two coordinates.
    parameter: BezierAlgebraicParameter2,
    /// Numerator of the horizontal coordinate, in ascending powers.
    x_numerator: Vec<Real>,
    /// Numerator of the vertical coordinate, in ascending powers.
    y_numerator: Vec<Real>,
    /// Common weight whose value at the selected parameter must be nonzero.
    denominator: Vec<Real>,
}

/// A point evaluated on its original rational Bézier, with an optional cached image.
#[derive(Debug)]
struct RetainedRationalPointParametricSource {
    /// Curve whose homogeneous coordinate maps define the point.
    curve: RationalBezier2,
    /// Selection on the curve identifying the evaluation site.
    parameter: BezierAlgebraicParameter2,
    /// First successfully resolved image. Failed attempts leave the cache available for retry.
    resolved: OnceLock<RationalBezierAlgebraicPointImage2>,
}

/// Evaluate point predicates in a common parameter field after deciding the sign of its weight.
pub(crate) struct RationalBezierAlgebraicPointPredicate2<'a> {
    /// Image whose defining map and parameter supply the predicate inputs.
    image: &'a RationalBezierAlgebraicPointImage2,
    /// Solver representation of the common source root.
    root: &'a AlgebraicRootRepresentation,
    /// Borrowed horizontal numerator in ascending powers of the source.
    x_numerator: &'a [Real],
    /// Borrowed vertical numerator in ascending powers of the source.
    y_numerator: &'a [Real],
    /// Weight used for both coordinates and to clear denominators.
    denominator: &'a [Real],
    /// Parameter used to sign the resulting polynomial, after a strict refinement attempt.
    parameter: BezierParameter2,
    /// Nonzero weight sign needed to recover geometric signs after clearing the denominator.
    denominator_sign: RealSign,
}

impl PartialEq for RetainedRationalPointParametricSource {
    /// Compare the source curve and selected parameter independently of cached evaluation.
    fn eq(&self, other: &Self) -> bool {
        self.curve == other.curve && self.parameter == other.parameter
    }
}

impl PartialEq for RationalBezierAlgebraicPointImage2 {
    /// Compare shared storage first, then the parameter and active point definition structurally.
    fn eq(&self, other: &Self) -> bool {
        self.shares_storage(other) || self.data == other.data
    }
}

impl RationalBezierAlgebraicPointImage2 {
    /// Returns whether both values share the same immutable exact image.
    ///
    /// Sharing certifies the same construction in constant time, as when a
    /// topology carrier reuses an endpoint. Distinct allocations still
    /// require geometric comparison.
    pub(crate) fn shares_storage(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
    }
    /// Key the live image allocation for replay graph deduplication during its lifetime.
    pub(crate) fn replay_storage_key(&self) -> *const () {
        triomphe::Arc::as_ptr(&self.data).cast()
    }

    /// Share one complete point image. A refused owner drops both coordinates.
    /// Poll before and after allocation so a cancellation observed here
    /// stops the caller before it can cache this image.
    fn from_definition(
        parameter: AlgebraicRootRepresentation,
        definition: RationalPointDefinition,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            crate::storage::share(RationalBezierAlgebraicPointImageData {
                parameter,
                definition,
            })
        })
        .map(|data| Self { data })
    }

    /// Associate both completed coordinate projections with their common
    /// root. Discard both projections on storage refusal or interruption.
    fn from_coordinates(
        parameter: AlgebraicRootRepresentation,
        x: BezierAlgebraicRationalCoordinateImage,
        y: BezierAlgebraicRationalCoordinateImage,
    ) -> CurveResult<Self> {
        Self::from_definition(parameter, RationalPointDefinition::Coordinates { x, y })
    }

    /// The owning geometry supplies the non-pole certificate for this exact
    /// expression when independent coordinate projection cannot finish.
    /// Keep both numerators and their common guard together or return the
    /// work or storage failure before publishing any coordinate.
    pub(crate) fn from_retained_expression(
        parameter: BezierAlgebraicParameter2,
        parameter_root: AlgebraicRootRepresentation,
        x_numerator: Vec<Real>,
        y_numerator: Vec<Real>,
        denominator: Vec<Real>,
        message: &'static str,
    ) -> CurveResult<Self> {
        Self::from_definition(
            parameter_root,
            RationalPointDefinition::Expression {
                expression: RetainedRationalPointExpression {
                    parameter,
                    x_numerator,
                    y_numerator,
                    denominator,
                },
                message,
            },
        )
    }

    /// The caller owns the source's finite-domain proof at this parameter.
    /// Retain that source without forcing its Cartesian coordinate images.
    /// Refusing equation or image storage stops construction before
    /// sharing the empty cache. Interruption also blocks publication.
    pub(crate) fn from_parametric_source(
        curve: RationalBezier2,
        parameter: BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        Self::from_definition(
            parameter_representation(&parameter, policy)?,
            RationalPointDefinition::Parametric(RetainedRationalPointParametricSource {
                curve,
                parameter,
                resolved: OnceLock::new(),
            }),
        )
    }

    /// Borrow the joint coordinate expression when it is the stored definition.
    fn retained_expression(&self) -> Option<&RetainedRationalPointExpression> {
        match &self.data.definition {
            RationalPointDefinition::Expression { expression, .. } => Some(expression),
            _ => None,
        }
    }

    /// Borrow the original rational curve and evaluation site for a deferred image.
    fn parametric_source(&self) -> Option<&RetainedRationalPointParametricSource> {
        match &self.data.definition {
            RationalPointDefinition::Parametric(source) => Some(source),
            _ => None,
        }
    }

    /// Borrow an optional image for a coordinate proof. A failed geometric
    /// projection can decline. Refused work or storage stops the caller even
    /// on a cache hit. Only a completed image can be shared with later queries.
    #[inline(never)]
    pub(crate) fn resolved(&self, policy: &CurveContext) -> Classification<Option<&Self>> {
        crate::policy::optional_coordinate_proof(self.resolve_image(policy))
    }

    /// Resolve the deferred map for a classified consumer. Publish only a
    /// completed image, so a denied promotion leaves no negative cache entry.
    fn resolve_image(&self, policy: &CurveContext) -> CurveResult<Classification<&Self>> {
        classify_result_with_work(|| {
            let Some(source) = self.parametric_source() else {
                return Ok(Classification::Decided(self));
            };
            if let Some(image) = source.resolved.get() {
                return Ok(Classification::Decided(image));
            }
            let image = decided!(
                crate::policy::classification_after_work(
                    source
                        .curve
                        .point_at_algebraic_parameter(&source.parameter, policy)?
                ),
                Ok
            );
            Ok(Classification::Decided(
                source.resolved.get_or_init(|| image),
            ))
        })
    }

    /// Resolve a deferred source or project its retained rational expression.
    /// Return both Cartesian roots together. A joint image can be valid yet
    /// lack standalone coordinates. Preserve a pole or refusal as reported
    /// by the projection instead of treating it as missing representation.
    /// Reserve each retained row and each output equation and diagnostic
    /// separately. A refusal drops the prefix and leaves the source reusable.
    /// Scalar payloads have their own storage requirements.
    pub(crate) fn represented_coordinates(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
        classify_result_with_work(|| {
            let resolved = decided!(self.resolve_image(policy)?, Ok);
            let projected;
            let image = if let Some(expression) = resolved.retained_expression() {
                projected = decided!(
                    rational_point_image_from_power_basis(
                        &expression.parameter,
                        decided!(crate::storage::copy(&expression.x_numerator), Ok),
                        decided!(crate::storage::copy(&expression.y_numerator), Ok),
                        decided!(crate::storage::copy(&expression.denominator), Ok),
                        policy,
                    )?,
                    Ok
                );
                &projected
            } else {
                resolved
            };
            match (
                image.x().and_then(|x| x.representation()),
                image.y().and_then(|y| y.representation()),
            ) {
                (Some(x), Some(y)) => Ok(Classification::Decided([
                    decided!(
                        crate::storage::coefficient_storage(hypersolve::copy_represented_root(x)),
                        Ok
                    ),
                    decided!(
                        crate::storage::coefficient_storage(hypersolve::copy_represented_root(y)),
                        Ok
                    ),
                ])),
                _ => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
            }
        })
    }

    /// Bound a deferred point by the source subcurve on the current parameter isolator.
    pub(crate) fn parametric_source_bounds(
        &self,
        policy: &CurveContext,
    ) -> Option<Classification<Aabb2>> {
        self.parametric_source_bounds_refined(0, policy)
    }

    /// Refine the isolator up to the requested step count and bound the corresponding subcurve.
    /// A refused split retains its resource reason. Other point definitions yield no bound here.
    pub(crate) fn parametric_source_bounds_refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Option<Classification<Aabb2>> {
        if let Some(source) = self.parametric_source() {
            let parameter = decided!(
                crate::BezierParameter2::Algebraic(source.parameter.clone())
                    .refined_isolating_interval(refinement_steps, policy)
                    .unwrap_or_else(crate::policy::projection_failure),
                Some
            );
            let (start, end) = match &parameter {
                crate::BezierParameter2::Exact(parameter) => (parameter, parameter),
                crate::BezierParameter2::Algebraic(parameter) => {
                    (parameter.interval().start(), parameter.interval().end())
                }
            };
            match source
                .curve
                .subcurve_between_exact_with_policy(start, end, policy)
            {
                Ok(Classification::Decided(curve)) => curve.certified_bounds_classified(),
                Ok(Classification::Uncertain(reason)) => Classification::Uncertain(reason),
                Err(error) => crate::policy::projection_failure(error),
            }
            .into()
        } else {
            None
        }
    }

    /// Applies an exact axis-aligned affine map `(x, y) -> (sx x + tx, sy y + ty)`
    /// to a coordinate image, keeping both represented coordinates. Each
    /// coordinate stays a rational map of the unchanged source root, so later
    /// queries can use the transformed roots. If either projection declines,
    /// the caller can use the joint rational map to retain the exact point.
    /// Work or storage refusal during either projection or final point
    /// construction blocks the whole map and prevents fallback.
    pub(crate) fn axis_affine_image(
        &self,
        x_scale: &Real,
        x_offset: &Real,
        y_scale: &Real,
        y_offset: &Real,
    ) -> Classification<Option<Self>> {
        let RationalPointDefinition::Coordinates { x, y } = &self.data.definition else {
            return Classification::Decided(None);
        };
        let Some(x) = decided!(x.affine_image(x_scale, x_offset)) else {
            return Classification::Decided(None);
        };
        let Some(y) = decided!(y.affine_image(y_scale, y_offset)) else {
            return Classification::Decided(None);
        };
        Self::from_coordinates(
            decided!(crate::storage::coefficient_storage(
                hypersolve::copy_represented_root(&self.data.parameter)
            )),
            x,
            y,
        )
        .map_or_else(crate::policy::projection_failure, |image| {
            Classification::Decided(Some(image))
        })
    }

    /// Prove equality on identical curve selections or inequality on disjoint selections of a curve
    /// with a certified injective axis.
    pub(crate) fn same_injective_parametric_source_point(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Option<Classification<bool>> {
        let (Some(first), Some(second)) = (self.parametric_source(), other.parametric_source())
        else {
            return None;
        };
        if first.curve != second.curve {
            return None;
        }
        if first.parameter == second.parameter {
            return Some(Classification::Decided(true));
        }
        let first_interval = first.parameter.interval();
        let second_interval = second.parameter.interval();
        // Validated algebraic isolators reject roots at either endpoint.
        // Therefore intervals that only touch at one endpoint still contain
        // distinct roots.
        let intervals_disjoint = matches!(
            compare_reals(first_interval.end(), second_interval.start(), policy),
            Some(Ordering::Less | Ordering::Equal)
        ) || matches!(
            compare_reals(second_interval.end(), first_interval.start(), policy),
            Some(Ordering::Less | Ordering::Equal)
        );
        if intervals_disjoint && decided!(first.curve.has_certified_injective_axis(policy), Some) {
            Some(Classification::Decided(false))
        } else {
            None
        }
    }

    /// Reports whether coordinates are projected or retained by their exact source.
    pub fn status(&self) -> BezierAlgebraicImageStatus {
        match &self.data.definition {
            RationalPointDefinition::Coordinates { .. } => BezierAlgebraicImageStatus::Transformed,
            RationalPointDefinition::Expression { .. } | RationalPointDefinition::Parametric(_) => {
                BezierAlgebraicImageStatus::RetainedRationalExpression
            }
        }
    }

    /// Returns the represented Bezier parameter used as the source root.
    pub fn parameter(&self) -> &AlgebraicRootRepresentation {
        &self.data.parameter
    }

    /// Returns the x coordinate rational image when construction reached it.
    pub fn x(&self) -> Option<&BezierAlgebraicRationalCoordinateImage> {
        match &self.data.definition {
            RationalPointDefinition::Coordinates { x, .. } => Some(x),
            _ => None,
        }
    }

    /// Returns the y coordinate rational image when construction reached it.
    pub fn y(&self) -> Option<&BezierAlgebraicRationalCoordinateImage> {
        match &self.data.definition {
            RationalPointDefinition::Coordinates { y, .. } => Some(y),
            _ => None,
        }
    }

    /// Returns the exact isolated source parameter retained for a
    /// Real-coefficient rational expression.
    pub fn retained_parameter(&self) -> Option<&BezierAlgebraicParameter2> {
        match &self.data.definition {
            RationalPointDefinition::Coordinates { .. } => None,
            RationalPointDefinition::Expression { expression, .. } => Some(&expression.parameter),
            RationalPointDefinition::Parametric(source) => Some(&source.parameter),
        }
    }

    /// Recovers the shared source parameter, including the root selection
    /// retained by independently represented coordinate images.
    pub(crate) fn source_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        if let Some(parameter) = self.retained_parameter() {
            Ok(Classification::Decided(BezierParameter2::Algebraic(
                parameter.clone(),
            )))
        } else {
            BezierParameter2::from_algebraic_root_representation_unbounded(self.parameter(), policy)
        }
    }

    /// Borrow the original curve and selected parameter when the native evaluation was retained.
    pub(crate) fn native_curve_evaluation(
        &self,
    ) -> Option<(&RationalBezier2, &BezierAlgebraicParameter2)> {
        match &self.data.definition {
            RationalPointDefinition::Parametric(source) => Some((&source.curve, &source.parameter)),
            _ => None,
        }
    }

    /// Returns the exact x numerator, y numerator, and shared denominator for
    /// this selected-parameter rational expression.
    ///
    /// Borrow projected coordinates only when both use the same denominator.
    /// Different denominators give `None`. A deferred curve computes its
    /// homogeneous power basis on demand. Failure to reserve or finish any
    /// row propagates to the caller and cannot authorize another projection.
    pub(crate) fn retained_coordinate_polynomials(
        &self,
    ) -> CurveResult<Option<(&[Real], &[Real], &[Real])>> {
        Ok(match &self.data.definition {
            RationalPointDefinition::Expression { expression, .. } => Some((
                expression.x_numerator.as_slice(),
                expression.y_numerator.as_slice(),
                expression.denominator.as_slice(),
            )),
            RationalPointDefinition::Parametric(source) => {
                let power_basis = source.curve.homogeneous_power_basis()?;
                Some((
                    power_basis.x_numerator.as_slice(),
                    power_basis.y_numerator.as_slice(),
                    power_basis.weight.as_slice(),
                ))
            }
            RationalPointDefinition::Coordinates { x, y } => {
                (x.denominator_coefficients() == y.denominator_coefficients()).then_some((
                    x.numerator_coefficients(),
                    y.numerator_coefficients(),
                    x.denominator_coefficients(),
                ))
            }
        })
    }

    /// Materializes one exact linear projection while the Cartesian
    /// coordinates still share their selected parameter field.
    ///
    /// Combining `aX + bY` coefficientwise before rational-image elimination
    /// preserves cancellations that independent x/y root representations and
    /// interval boxes necessarily forget. Construction is always STRICT;
    /// callers remain responsible for applying any approximate equality
    /// terminal only while comparing the resulting exact representations.
    /// A missing projection permits another proof. A refused row or denied work stops comparison.
    pub(crate) fn strict_linear_projection_representation(
        &self,
        coefficient_x: &Real,
        coefficient_y: &Real,
    ) -> CurveResult<Classification<Option<AlgebraicRootRepresentation>>> {
        let Some(predicate) = decided!(
            crate::policy::optional_predicate(self.predicate_evaluator(&CurveContext::STRICT)?),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let x_numerator = predicate.x_numerator;
        let y_numerator = predicate.y_numerator;
        let denominator = predicate.denominator;
        let coefficient_count = x_numerator.len().max(y_numerator.len());
        let zero = Real::zero();
        let mut numerator = decided!(crate::storage::workspace(coefficient_count.max(1)), Ok);
        for index in 0..coefficient_count {
            let x = x_numerator.get(index).unwrap_or(&zero);
            let y = y_numerator.get(index).unwrap_or(&zero);
            numerator.push(Real::dot2_refs([coefficient_x, coefficient_y], [x, y]));
        }
        if numerator.is_empty() {
            numerator.push(Real::zero());
        }
        while numerator.len() > 1
            && real_sign(
                numerator.last().expect("a nonempty projection numerator"),
                &CurveContext::STRICT,
            ) == Some(RealSign::Zero)
        {
            numerator.pop();
        }

        if let Some(value) = strict_constant_rational_coordinate(&numerator, denominator) {
            return Ok(crate::storage::coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(&value),
            )
            .map(Some));
        }
        let evidence = transform_algebraic_root_rational_image(
            predicate.root,
            &numerator,
            denominator,
            hypersolve::PredicatePolicy::STRICT,
        );
        Ok(match evidence.status {
            AlgebraicRootRationalImageStatus::Transformed => {
                Classification::Decided(evidence.representation)
            }
            AlgebraicRootRationalImageStatus::BudgetExhausted => {
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            }
            AlgebraicRootRationalImageStatus::StorageUnavailable => {
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            }
            _ => Classification::Decided(None),
        })
    }

    /// Returns an exact affine-line equation retained by this rational point
    /// expression, when a coefficientwise proof is available.
    ///
    /// The homogeneous power-basis coefficients are vectors `(X, Y, W)`.
    /// If they all lie in one projective plane `aX + bY + cW = 0`, every
    /// selected affine image lies on the corresponding line.  This is a
    /// deliberately sufficient structural certificate: every residual and
    /// every nondegeneracy decision is made under [`CurveContext::STRICT`], so
    /// an approximate terminal can never create geometry.
    /// Missing common coordinates or an unproved line yield no certificate.
    /// A refused coefficient row or denied work stops support recovery.
    pub(crate) fn strict_retained_affine_line_coefficients(
        &self,
    ) -> CurveResult<Option<[Real; 3]>> {
        crate::policy::curve_result_with_work(|| {
            let Some((x, y, weight)) = self.retained_coordinate_polynomials()? else {
                return Ok(None);
            };
            let coefficient_count = x.len().max(y.len()).max(weight.len());
            if coefficient_count < 2 {
                return Ok(None);
            }
            let coefficient = |source: &[Real], index: usize| {
                source.get(index).cloned().unwrap_or_else(Real::zero)
            };
            let homogeneous = |index| {
                [
                    coefficient(x, index),
                    coefficient(y, index),
                    coefficient(weight, index),
                ]
            };
            let strict = &CurveContext::STRICT;

            for first_index in 0..coefficient_count {
                crate::policy::check_curve_work()?;
                let first = homogeneous(first_index);
                for second_index in (first_index + 1)..coefficient_count {
                    let second = homogeneous(second_index);
                    let candidate = [
                        Real::diff_of_products(&first[1], &second[2], &first[2], &second[1]),
                        Real::diff_of_products(&first[2], &second[0], &first[0], &second[2]),
                        Real::diff_of_products(&first[0], &second[1], &first[1], &second[0]),
                    ];
                    let first_affine_sign = real_sign(&candidate[0], strict);
                    let second_affine_sign = real_sign(&candidate[1], strict);
                    if matches!(
                        (first_affine_sign, second_affine_sign),
                        (Some(RealSign::Zero), Some(RealSign::Zero))
                    ) {
                        continue;
                    }
                    if first_affine_sign.is_none() || second_affine_sign.is_none() {
                        continue;
                    }
                    let all_coefficients_incident = (0..coefficient_count).all(|index| {
                        let point = homogeneous(index);
                        real_sign(
                            &Real::dot3_refs(
                                [&candidate[0], &candidate[1], &candidate[2]],
                                [&point[0], &point[1], &point[2]],
                            ),
                            strict,
                        ) == Some(RealSign::Zero)
                    });
                    if all_coefficients_incident {
                        return Ok(Some(candidate));
                    }
                }
            }
            Ok(None)
        })
    }

    /// Compares two rational point expressions in one selected parameter
    /// field without constructing independent coordinate roots.
    ///
    /// Equality of `N1/D1` and `N2/D2` is the selected-root sign of
    /// `N1*D2-N2*D1`. The method applies only after the retained parameters are
    /// certified equal; unrelated fields continue to the general represented-
    /// root or multi-field predicate graph. An unresolved ordinary sign
    /// leaves that fallback open. Work or storage refusal stops the comparison.
    pub(crate) fn same_retained_rational_point(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<bool>>> {
        let parameter = match shared_image_parameter(
            self.retained_parameter(),
            &self.data.parameter,
            other.retained_parameter(),
            &other.data.parameter,
            policy,
        )? {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Ok(None),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let (
            Some((first_x, first_y, first_denominator)),
            Some((second_x, second_y, second_denominator)),
        ) = (
            self.retained_coordinate_polynomials()?,
            other.retained_coordinate_polynomials()?,
        )
        else {
            return Ok(None);
        };
        let parameter = BezierParameter2::Algebraic(parameter.clone());
        for (first, second) in [(first_x, second_x), (first_y, second_y)] {
            let mut cross_difference = match quotient::product_buffer(&[
                (first.len(), second_denominator.len()),
                (second.len(), first_denominator.len()),
            ]) {
                Classification::Decided(buffer) => buffer,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
            crate::rational_bezier_general::accumulate_power_product(
                &mut cross_difference,
                first,
                second_denominator,
                false,
            );
            crate::rational_bezier_general::accumulate_power_product(
                &mut cross_difference,
                second,
                first_denominator,
                true,
            );
            match crate::policy::classification_after_work(signed_coefficients_at_parameter(
                &cross_difference,
                &parameter,
                policy,
            )?) {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                    return Ok(Some(Classification::Decided(false)));
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
                Classification::Uncertain(_) => return Ok(None),
            }
        }
        Ok(Some(Classification::Decided(true)))
    }

    /// Compares one affine coordinate with a represented Real without forcing
    /// a retained rational expression into an independent algebraic-number
    /// representation.
    ///
    /// Retained cusp and split images share one exact source root. Signing
    /// `N(root) - value*D(root)` and `D(root)` in that local field is both
    /// cheaper and more general than constructing a resultant image for each
    /// coordinate. A certified zero denominator is rejected as invalid affine
    /// evidence; predicate uncertainty remains explicit.
    pub(crate) fn coordinate_order_to_real(
        &self,
        use_x: bool,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        classify_result_with_work(|| {
            if let Some(coordinate) = if use_x { self.x() } else { self.y() } {
                return Ok(coordinate.compare_to_real(value, policy));
            }

            if let (Some(parameter), Some((x_numerator, y_numerator, denominator))) = (
                self.retained_parameter(),
                self.retained_coordinate_polynomials()?,
            ) {
                let parameter = BezierParameter2::Algebraic(parameter.clone());
                let denominator_sign =
                    match signed_coefficients_at_parameter(denominator, &parameter, policy)? {
                        Classification::Decided(RealSign::Zero) => {
                            return Err(CurveError::InvalidBezierAlgebraicParameter);
                        }
                        Classification::Decided(sign) => sign,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                let numerator = if use_x { x_numerator } else { y_numerator };
                let difference_length = numerator.len().max(denominator.len());
                let mut difference = decided!(crate::storage::workspace(difference_length), Ok);
                difference.extend((0..difference_length).map(|index| {
                    numerator.get(index).cloned().unwrap_or_else(Real::zero)
                        - value * denominator.get(index).cloned().unwrap_or_else(Real::zero)
                }));
                return Ok(
                    match signed_coefficients_at_parameter(&difference, &parameter, policy)? {
                        Classification::Decided(RealSign::Zero) => {
                            Classification::Decided(Ordering::Equal)
                        }
                        Classification::Decided(numerator_sign) => {
                            Classification::Decided(if numerator_sign == denominator_sign {
                                Ordering::Greater
                            } else {
                                Ordering::Less
                            })
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    },
                );
            }

            if let Some(resolved) = decided!(self.resolved(policy), Ok)
                && !self.shares_storage(resolved)
            {
                return resolved.coordinate_order_to_real(use_x, value, policy);
            }
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        })
    }

    /// Project both coordinates to standalone [`Real`] values when possible.
    /// Missing scalar evidence permits a selected representation. Refused
    /// storage or work stops the query. Use [`Real::exact_rational_ref`] to
    /// check whether a successful projection is rational.
    pub(crate) fn exact_point(&self, policy: &CurveContext) -> CurveResult<Option<Point2>> {
        crate::policy::require_projection(crate::policy::optional_coordinate_proof(
            self.scalar_point_witness(policy),
        ))
        .map(Option::flatten)
    }

    /// Try a common scalar parameter first, then two independent coordinate
    /// witnesses. A missing witness permits another representation. A refused
    /// point owner, promotion or refinement stops the query even if only one axis needs it.
    pub(crate) fn scalar_point_witness(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Point2>>> {
        classify_result_with_work(|| {
            if let (Some(parameter), Some((x_numerator, y_numerator, denominator))) = (
                self.retained_parameter(),
                self.retained_coordinate_polynomials()?,
            ) && let Some(parameter) = decided!(
                optional_specialization(parameter.represented_exact_point_with_policy(policy)?),
                Ok
            ) {
                let denominator = Real::eval_poly(denominator, &parameter);
                if let (Ok(x), Ok(y)) = (
                    Real::eval_poly(x_numerator, &parameter) / &denominator,
                    Real::eval_poly(y_numerator, &parameter) / denominator,
                ) {
                    return Ok(Classification::Decided(Some(Point2::try_new(x, y)?)));
                }
            }
            let Some(x) = decided!(self.scalar_coordinate_witness(true, policy)?, Ok) else {
                return Ok(Classification::Decided(None));
            };
            let y = decided!(self.scalar_coordinate_witness(false, policy)?, Ok);
            Ok(Classification::Decided(
                y.map(|y| Point2::try_new(x, y)).transpose()?,
            ))
        })
    }

    /// Explicit native endpoint view. Source-root and coordinate-image
    /// ownership remain unchanged, including after a successful projection.
    pub(crate) fn exact_native_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Point2>>> {
        if let Some(point) = decided!(self.scalar_point_witness(policy)?, Ok) {
            return Ok(Classification::Decided(Some(point)));
        }
        let Some((x, y, denominator)) = self.retained_coordinate_polynomials()? else {
            return Ok(Classification::Decided(None));
        };
        let root = self.parameter();
        if !root.is_valid() || root.interval.distinct_root_count != 1 {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        let witness = if let Some(value) = root.exact_point_witness() {
            Classification::Decided(Some(value.clone()))
        } else if let Some(parameter) = self.retained_parameter() {
            parameter.represented_quadratic_point_with_policy(policy)?
        } else {
            crate::bezier_parameter::selected_quadratic_scalar(
                &root.polynomial_coefficients,
                &root.interval.lower,
                &root.interval.upper,
                &policy.strict_counterpart(),
            )?
        };
        let value = match witness {
            Classification::Decided(Some(value)) => value,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let denominator = Real::eval_poly(denominator, &value);
        Ok(Classification::Decided(Some(Point2::try_new(
            (Real::eval_poly(x, &value) / &denominator)?,
            (Real::eval_poly(y, &value) / denominator)?,
        )?)))
    }

    /// Returns one represented coordinate even when the other coordinate
    /// remains selected algebraic evidence.
    ///
    /// Axis-support recovery must not require the complete point to collapse
    /// to a represented pair: a point such as `(alpha, 0)` carries an exact
    /// reusable horizontal-line certificate in its second coordinate. The
    /// returned [`Real`] can be non-rational.
    /// Missing scalar evidence permits another proof. Resource refusal
    /// on either the joint source or the axis image remains an error.
    pub(crate) fn exact_coordinate(
        &self,
        use_x: bool,
        policy: &CurveContext,
    ) -> CurveResult<Option<Real>> {
        crate::policy::require_projection(crate::policy::optional_coordinate_proof(
            self.scalar_coordinate_witness(use_x, policy),
        ))
        .map(Option::flatten)
    }

    /// Accept a constant ratio only with a nonzero selected weight.
    /// Otherwise try the source scalar and finally the resolved axis image.
    fn scalar_coordinate_witness(
        &self,
        use_x: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        classify_result_with_work(|| {
            if let (Some(parameter), Some((x_numerator, y_numerator, denominator))) = (
                self.retained_parameter(),
                self.retained_coordinate_polynomials()?,
            ) {
                let numerator = if use_x { x_numerator } else { y_numerator };
                if let Some(coordinate) =
                    strict_constant_rational_coordinate(numerator, denominator)
                    && let Some(RealSign::Positive | RealSign::Negative) = decided!(
                        optional_predicate(signed_coefficients_at_parameter(
                            denominator,
                            &BezierParameter2::Algebraic(parameter.clone()),
                            &policy.strict_counterpart(),
                        )?),
                        Ok
                    )
                {
                    return Ok(Classification::Decided(Some(coordinate)));
                }
                if let Some(parameter) = decided!(
                    optional_specialization(parameter.represented_exact_point_with_policy(policy)?),
                    Ok
                ) {
                    let denominator = Real::eval_poly(denominator, &parameter);
                    let numerator = Real::eval_poly(numerator, &parameter);
                    if let Ok(coordinate) = numerator / denominator {
                        return Ok(Classification::Decided(Some(coordinate)));
                    }
                }
            }
            let Some(point) = decided!(optional_predicate(self.resolve_image(policy)?), Ok) else {
                return Ok(Classification::Decided(None));
            };
            let coordinate = if use_x { point.x() } else { point.y() };
            Ok(Classification::Decided(coordinate.and_then(|axis| {
                axis.representation()?.exact_point_witness().cloned()
            })))
        })
    }

    /// Prepare coordinate numerators, a common root and the weight sign. A pole is an invalid
    /// parameter and an unresolved weight sign propagates its uncertainty.
    pub(crate) fn predicate_evaluator<'a>(
        &'a self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicPointPredicate2<'a>>> {
        // The authored rational chart already supplies both coordinates in
        // one selected field. Predicates do not require independently isolated
        // coordinate images; materialization remains an optional consumer.
        let image = self;
        let Some((x_numerator, y_numerator, denominator)) =
            image.retained_coordinate_polynomials()?
        else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let parameter = decided!(image.source_parameter(policy)?, Ok);
        let denominator_sign =
            match signed_coefficients_at_parameter(denominator, &parameter, policy)? {
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                Classification::Decided(sign) => sign,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        Ok(Classification::Decided(
            RationalBezierAlgebraicPointPredicate2 {
                image,
                root: image.parameter(),
                x_numerator,
                y_numerator,
                denominator,
                parameter: decided!(
                    parameter.refined_isolating_interval(1, &CurveContext::STRICT)?,
                    Ok
                ),
                denominator_sign,
            },
        ))
    }

    /// Pull a bivariate rational query back through the point's homogeneous map. The resulting form
    /// is evaluated at the selected parameter on the horizontal axis.
    /// A refused point owner or identity map stops construction before
    /// either pulled-back polynomial is returned.
    pub(crate) fn rational_query_source(
        &self,
        numerator: &hypersolve::BivariatePolynomial,
        denominator: &hypersolve::BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::bezier_offset::PointFormSource2>> {
        use crate::storage::first_variable;
        let evaluator = decided!(self.predicate_evaluator(policy)?, Ok);
        let map = crate::RationalMap2::new(
            [
                decided!(first_variable(evaluator.x_numerator), Ok),
                decided!(first_variable(evaluator.y_numerator), Ok),
            ],
            decided!(first_variable(evaluator.denominator), Ok),
        );
        let (numerator, denominator) = decided!(map.pullback(numerator, denominator), Ok);
        let source = match &evaluator.parameter {
            BezierParameter2::Exact(value) => {
                crate::Point2::try_new(value.clone(), Real::zero())?.into()
            }
            BezierParameter2::Algebraic(parameter) => match rational_point_image_from_power_basis(
                parameter,
                decided!(crate::storage::pair(Real::zero(), Real::one()), Ok),
                Vec::new(),
                decided!(crate::storage::singleton(Real::one()), Ok),
                policy,
            )? {
                Classification::Decided(point) => point.into(),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            },
        };
        Ok(Classification::Decided(
            crate::bezier_offset::PointFormSource2::new(source, numerator, denominator),
        ))
    }
}

impl RationalBezierAlgebraicPointPredicate2<'_> {
    /// Sign a polynomial numerator at the retained parameter and correct for the denominator sign.
    fn geometric_sign(
        &self,
        coefficients: Vec<Real>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let sign = signed_coefficients_at_parameter(&coefficients, &self.parameter, policy)?;
        Ok(sign.map(|sign| match sign {
            RealSign::Zero => RealSign::Zero,
            sign if sign == self.denominator_sign => RealSign::Positive,
            RealSign::Positive | RealSign::Negative => RealSign::Negative,
        }))
    }

    /// Compare one Cartesian coordinate with a scalar by selecting its corresponding linear form.
    pub(crate) fn coordinate_order_to_real(
        &self,
        use_x: bool,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        let zero = Real::zero();
        let one = Real::one();
        self.linear_order_to_real(
            if use_x { &one } else { &zero },
            if use_x { &zero } else { &one },
            value,
            policy,
        )
    }

    /// Compare a linear combination of the coordinates with a scalar by signing the difference
    /// after clearing the shared denominator. Pad missing powers with zero.
    /// A refused coefficient row leaves the order undecided.
    pub(crate) fn linear_order_to_real(
        &self,
        x_factor: &Real,
        y_factor: &Real,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        let length = self
            .x_numerator
            .len()
            .max(self.y_numerator.len())
            .max(self.denominator.len());
        let mut difference = decided!(crate::storage::workspace(length), Ok);
        difference.extend((0..length).map(|index| {
            x_factor
                * self
                    .x_numerator
                    .get(index)
                    .cloned()
                    .unwrap_or_else(Real::zero)
                + y_factor
                    * self
                        .y_numerator
                        .get(index)
                        .cloned()
                        .unwrap_or_else(Real::zero)
                - value
                    * self
                        .denominator
                        .get(index)
                        .cloned()
                        .unwrap_or_else(Real::zero)
        }));
        Ok(self
            .geometric_sign(difference, policy)?
            .map(|sign| match sign {
                RealSign::Negative => Ordering::Less,
                RealSign::Zero => Ordering::Equal,
                RealSign::Positive => Ordering::Greater,
            }))
    }

    /// Borrow the solver root defining the field in which the coordinate maps are evaluated.
    pub(crate) const fn retained_root(&self) -> &AlgebraicRootRepresentation {
        self.root
    }

    /// Borrow the source point so a predicate consumer can retain its construction identity.
    pub(crate) const fn point_image(&self) -> &RationalBezierAlgebraicPointImage2 {
        self.image
    }

    /// Borrow the parameter used for polynomial sign queries.
    pub(crate) const fn retained_parameter(&self) -> &BezierParameter2 {
        &self.parameter
    }

    /// Return the established weight sign for clearing this point's denominator.
    pub(crate) const fn denominator_sign(&self) -> RealSign {
        self.denominator_sign
    }

    /// Borrow both coordinate numerators and their shared weight in ascending powers.
    pub(crate) const fn coordinate_polynomials(&self) -> (&[Real], &[Real], &[Real]) {
        (self.x_numerator, self.y_numerator, self.denominator)
    }

    /// Sign a linear form on a supplied homogeneous point minus the same form on this image. The
    /// caller supplies the nonzero sign of the first point's weight.
    /// Reserve the full cleared numerator before evaluating the selected
    /// parameter. Refusal leaves the sign undecided.
    pub(crate) fn homogeneous_linear_difference_sign(
        &self,
        x_numerator: &Real,
        y_numerator: &Real,
        weight: &Real,
        x_factor: &Real,
        y_factor: &Real,
        curve_weight_sign: RealSign,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let curve_linear = x_factor * x_numerator + y_factor * y_numerator;
        let coefficient_count = self
            .x_numerator
            .len()
            .max(self.y_numerator.len())
            .max(self.denominator.len());
        let mut difference = decided!(crate::storage::workspace(coefficient_count), Ok);
        difference.extend((0..coefficient_count).map(|index| {
            let query_linear = x_factor
                * self
                    .x_numerator
                    .get(index)
                    .cloned()
                    .unwrap_or_else(Real::zero)
                + y_factor
                    * self
                        .y_numerator
                        .get(index)
                        .cloned()
                        .unwrap_or_else(Real::zero);
            &curve_linear
                * self
                    .denominator
                    .get(index)
                    .cloned()
                    .unwrap_or_else(Real::zero)
                - weight * query_linear
        }));
        Ok(self.geometric_sign(difference, policy)?.map(|sign| {
            if curve_weight_sign == RealSign::Negative {
                match sign {
                    RealSign::Negative => RealSign::Positive,
                    RealSign::Zero => RealSign::Zero,
                    RealSign::Positive => RealSign::Negative,
                }
            } else {
                sign
            }
        }))
    }

    /// Classify the point relative to the directed line from start to end by signing its cleared
    /// orientation determinant. The weight sign restores the oriented side
    /// even in a negative chart. A refused row cannot certify collinearity.
    pub(crate) fn oriented_line_side(
        &self,
        start: &Point2,
        end: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::classify::LineSide>> {
        let direction_x = end.x() - start.x();
        let direction_y = end.y() - start.y();
        let coefficient_count = self
            .x_numerator
            .len()
            .max(self.y_numerator.len())
            .max(self.denominator.len());
        let mut determinant = decided!(crate::storage::workspace(coefficient_count), Ok);
        determinant.extend((0..coefficient_count).map(|index| {
            let denominator = self
                .denominator
                .get(index)
                .cloned()
                .unwrap_or_else(Real::zero);
            let x = self
                .x_numerator
                .get(index)
                .cloned()
                .unwrap_or_else(Real::zero)
                - start.x() * &denominator;
            let y = self
                .y_numerator
                .get(index)
                .cloned()
                .unwrap_or_else(Real::zero)
                - start.y() * denominator;
            &direction_x * y - &direction_y * x
        }));
        Ok(self
            .geometric_sign(determinant, policy)?
            .map(crate::classify::LineSide::from_real_sign))
    }
}

/// Return an available curve-side parameter only when it can serve both images. Compare retained
/// selections or their represented roots under the requested policy.
/// An ordinary mismatch permits another proof. A resource refusal
/// must reach both point and tangent callers even when no root is returned.
fn shared_image_parameter<'a>(
    first_parameter: Option<&'a BezierAlgebraicParameter2>,
    first_root: &AlgebraicRootRepresentation,
    second_parameter: Option<&'a BezierAlgebraicParameter2>,
    second_root: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<&'a BezierAlgebraicParameter2>>> {
    classify_result_with_work(|| {
        let parameter = match (first_parameter, second_parameter) {
            (Some(first), Some(second)) => {
                if first != second {
                    let same = BezierParameter2::Algebraic(first.clone())
                        .same_value(&BezierParameter2::Algebraic(second.clone()), policy)?;
                    if decided!(optional_predicate(same), Ok) != Some(true) {
                        return Ok(Classification::Decided(None));
                    }
                }
                first
            }
            (Some(first), None) => {
                let representation = parameter_representation(first, policy)?;
                if decided!(
                    crate::bezier_arrangement::represented_roots_equal(
                        &representation,
                        second_root,
                        policy,
                    ),
                    Ok
                ) != Some(true)
                {
                    return Ok(Classification::Decided(None));
                }
                first
            }
            (None, Some(second)) => {
                let representation = parameter_representation(second, policy)?;
                if decided!(
                    crate::bezier_arrangement::represented_roots_equal(
                        first_root,
                        &representation,
                        policy,
                    ),
                    Ok
                ) != Some(true)
                {
                    return Ok(Classification::Decided(None));
                }
                second
            }
            (None, None) => return Ok(Classification::Decided(None)),
        };
        Ok(Classification::Decided(Some(parameter)))
    })
}

/// Exact finite image of a polynomial or rational Bezier derivative vector.
///
/// A value always contains either two exact coordinate images or a retained
/// source expression whose denominator is certified nonzero. Construction
/// blockers remain in [`Classification`] instead of becoming tangent values.
#[derive(Clone, Debug)]
pub(crate) struct RationalBezierAlgebraicTangentImage2 {
    /// Shared derivative definition and its source selection.
    data: triomphe::Arc<RationalBezierAlgebraicTangentImageData>,
}

/// Bind the derivative components to the root at which the chart was differentiated.
#[derive(Debug, PartialEq)]
struct RationalBezierAlgebraicTangentImageData {
    /// Solver-side root selected for evaluation of the derivative.
    parameter: AlgebraicRootRepresentation,
    /// Construction that supplies both components of the derivative vector.
    definition: RationalTangentDefinition,
}

/// Store projected derivative coordinates or their joint rational expression at the source.
#[derive(Debug, PartialEq)]
enum RationalTangentDefinition {
    /// Both derivative components have independent coordinate-image evidence.
    Coordinates {
        /// Projected horizontal derivative component.
        dx: BezierAlgebraicRationalCoordinateImage,
        /// Projected vertical derivative component.
        dy: BezierAlgebraicRationalCoordinateImage,
    },
    /// Keep the derivative as a rational map in the original parameter field.
    Expression(
        /// Shared source and the two derivative numerator functions over their common weight.
        RetainedRationalTangentExpression,
    ),
}

/// Two derivative components expressed over one nonzero denominator at a selected parameter.
#[derive(Debug, PartialEq)]
struct RetainedRationalTangentExpression {
    /// Curve-side parameter at which the derivative is evaluated.
    parameter: BezierAlgebraicParameter2,
    /// Horizontal derivative numerator in ascending powers.
    dx_numerator: Vec<Real>,
    /// Vertical derivative numerator in ascending powers.
    dy_numerator: Vec<Real>,
    /// Shared denominator, including weight powers introduced by differentiation.
    denominator: Vec<Real>,
}

impl PartialEq for RationalBezierAlgebraicTangentImage2 {
    /// Compare shared storage first, then source and derivative definitions structurally.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data) || self.data == other.data
    }
}

/// Transform a polynomial row in ascending power order without
/// trimming zeros. Reserve all slots before scalar work and poll again
/// before publishing the complete row. Scalars own their internal storage.
pub(crate) fn map_coefficients(
    coefficients: &[Real],
    transform: impl FnMut(&Real) -> Real,
) -> Classification<Vec<Real>> {
    crate::policy::classify_with_work(|| {
        let mut result = decided!(crate::storage::workspace(coefficients.len()));
        result.extend(coefficients.iter().map(transform));
        Classification::Decided(result)
    })
}

impl RationalBezierAlgebraicTangentImage2 {
    /// Return the scaled derivative as an exact point. Evaluate scalar
    /// parameters directly. Otherwise scale both numerators at the shared
    /// selection and preserve the denominator even when the scale is zero.
    /// Refused coefficient rows, coordinate owners or interrupted work
    /// stop projection. Neither component is returned on its own.
    pub(crate) fn coordinate_image(
        &self,
        scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::CurvePoint2>> {
        classify_result_with_work(|| {
            let parameter = if let Some(parameter) = self.retained_parameter() {
                BezierParameter2::Algebraic(parameter.clone())
            } else {
                decided!(
                    BezierParameter2::from_algebraic_root_representation_unbounded(
                        self.parameter(),
                        policy,
                    )?,
                    Ok
                )
            };
            let (x, y, denominator) = self.coordinate_polynomials();
            let scaled = |row: &[Real]| map_coefficients(row, |value| value * scale);
            match parameter {
                BezierParameter2::Algebraic(parameter) => rational_point_image_from_power_basis(
                    &parameter,
                    decided!(scaled(x), Ok),
                    decided!(scaled(y), Ok),
                    decided!(crate::storage::copy(denominator), Ok),
                    policy,
                )
                .map(|result| result.map(crate::CurvePoint2::from)),
                BezierParameter2::Exact(value) => {
                    let interval = hypersolve::RealInterval {
                        lower: value.clone(),
                        upper: value,
                    };
                    let evaluate = |p| {
                        hypersolve::RealInterval::evaluate_power_basis(p, &interval)
                            .map(|v| v.lower)
                    };
                    let (Some(x), Some(y), Some(w)) =
                        (evaluate(x), evaluate(y), evaluate(denominator))
                    else {
                        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                    };
                    Ok(Classification::Decided(
                        Point2::try_new(((x * scale) / &w)?, ((y * scale) / &w)?)?.into(),
                    ))
                }
            }
        })
    }

    /// Share both completed components at the original selection. Drop
    /// the definition on allocation failure or cancellation before a
    /// partially constructed jet can enter a parameter cache.
    fn from_definition(
        parameter: AlgebraicRootRepresentation,
        definition: RationalTangentDefinition,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            crate::storage::share(RationalBezierAlgebraicTangentImageData {
                parameter,
                definition,
            })
        })
        .map(|data| Self { data })
    }

    /// Returns the exact representation retained by this tangent.
    pub fn status(&self) -> BezierAlgebraicImageStatus {
        match &self.data.definition {
            RationalTangentDefinition::Coordinates { .. } => {
                BezierAlgebraicImageStatus::Transformed
            }
            RationalTangentDefinition::Expression(_) => {
                BezierAlgebraicImageStatus::RetainedRationalExpression
            }
        }
    }

    /// Returns the represented Bezier parameter used as the source root.
    pub fn parameter(&self) -> &AlgebraicRootRepresentation {
        &self.data.parameter
    }

    /// Returns the derivative x coordinate when its root image is materialized.
    pub fn dx(&self) -> Option<&BezierAlgebraicRationalCoordinateImage> {
        match &self.data.definition {
            RationalTangentDefinition::Coordinates { dx, .. } => Some(dx),
            RationalTangentDefinition::Expression(_) => None,
        }
    }

    /// Returns the derivative y coordinate when its root image is materialized.
    pub fn dy(&self) -> Option<&BezierAlgebraicRationalCoordinateImage> {
        match &self.data.definition {
            RationalTangentDefinition::Coordinates { dy, .. } => Some(dy),
            RationalTangentDefinition::Expression(_) => None,
        }
    }

    /// Borrow the joint derivative expression when coordinate projections were deferred.
    fn retained_expression(&self) -> Option<&RetainedRationalTangentExpression> {
        match &self.data.definition {
            RationalTangentDefinition::Coordinates { .. } => None,
            RationalTangentDefinition::Expression(expression) => Some(expression),
        }
    }

    /// Returns the exact isolated source parameter retained when coordinate
    /// projection is unavailable.
    pub fn retained_parameter(&self) -> Option<&BezierAlgebraicParameter2> {
        self.retained_expression()
            .map(|expression| &expression.parameter)
    }

    /// Expose the retained derivative polynomials to tests that require the expression form.
    #[cfg(test)]
    pub(crate) fn retained_coordinate_polynomials(&self) -> Option<(&[Real], &[Real], &[Real])> {
        self.retained_expression()
            .map(|_| self.coordinate_polynomials())
    }

    /// Borrow both derivative numerators and their shared denominator from the active
    /// representation.
    pub(crate) fn coordinate_polynomials(&self) -> (&[Real], &[Real], &[Real]) {
        match &self.data.definition {
            // The coordinate-pair constructor retains the same source
            // denominator for both coordinates.
            RationalTangentDefinition::Coordinates { dx, dy } => (
                dx.numerator_coefficients(),
                dy.numerator_coefficients(),
                dx.denominator_coefficients(),
            ),
            RationalTangentDefinition::Expression(expression) => (
                &expression.dx_numerator,
                &expression.dy_numerator,
                &expression.denominator,
            ),
        }
    }

    /// Signs a cross or dot product in one certified selected parameter, preserving
    /// correlations that separate coordinate-root images would discard.
    /// If neither image retains the source visit or equality is unproved,
    /// return `None` for represented-coordinate arithmetic. A resource
    /// refusal blocks that fallback. A zero weight invalidates the visit.
    pub(crate) fn shared_parameter_bilinear_sign(
        &self,
        other: &Self,
        dot: bool,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<RealSign>>> {
        let strict = policy.strict_counterpart();
        let parameter = match shared_image_parameter(
            self.retained_parameter(),
            &self.data.parameter,
            other.retained_parameter(),
            &other.data.parameter,
            &strict,
        )? {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Ok(None),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let (first_x, first_y, first_denominator) = self.coordinate_polynomials();
        let (second_x, second_y, second_denominator) = other.coordinate_polynomials();
        let selected = BezierParameter2::Algebraic(parameter.clone());
        let mut reverse_sign = false;
        for denominator in [first_denominator, second_denominator] {
            match signed_coefficients_at_parameter(denominator, &selected, &strict)? {
                Classification::Decided(RealSign::Positive) => {}
                Classification::Decided(RealSign::Negative) => reverse_sign = !reverse_sign,
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            }
        }
        let product = match quotient::bilinear(first_x, first_y, second_x, second_y, dot) {
            Classification::Decided(product) => product,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        let determinant = match reduce_algebraic_image_polynomial(parameter, product, &strict)? {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        Ok(Some(
            signed_coefficients_at_parameter(&determinant, &selected, &strict)?.map(|sign| match (
                sign,
                reverse_sign,
            ) {
                (RealSign::Positive, true) => RealSign::Negative,
                (RealSign::Negative, true) => RealSign::Positive,
                _ => sign,
            }),
        ))
    }

    /// Signs a linear combination against arbitrary exact constant coordinates.
    /// The selected root and the denominator domain remain authoritative.
    pub(crate) fn constant_linear_combination_sign(
        &self,
        x: &Real,
        y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Option<Classification<RealSign>>> {
        let Some(expression) = self.retained_expression() else {
            return Ok(None);
        };
        let strict = policy.strict_counterpart();
        let selected = BezierParameter2::Algebraic(expression.parameter.clone());
        let denominator =
            match signed_coefficients_at_parameter(&expression.denominator, &selected, &strict)? {
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                Classification::Decided(sign) => sign,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            };
        let zero = Real::zero();
        let len = expression
            .dx_numerator
            .len()
            .max(expression.dy_numerator.len());
        let mut coefficients = match crate::storage::workspace(len) {
            Classification::Decided(buffer) => buffer,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        coefficients.extend((0..len).map(|i| {
            x * expression.dx_numerator.get(i).unwrap_or(&zero)
                + y * expression.dy_numerator.get(i).unwrap_or(&zero)
        }));
        let numerator = match reduce_algebraic_image_polynomial(
            &expression.parameter,
            coefficients,
            &strict,
        )? {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
        Ok(Some(
            signed_coefficients_at_parameter(&numerator, &selected, &strict)?.map(|sign| {
                match (sign, denominator) {
                    (RealSign::Zero, _) => RealSign::Zero,
                    (first, second) if first == second => RealSign::Positive,
                    _ => RealSign::Negative,
                }
            }),
        ))
    }

    /// Reverse both retained numerators without changing the denominator
    /// or the selected parameter. Only projected components return `None`.
    /// A refused root copy, coefficient row or owner stops reversal.
    pub(crate) fn negated_retained_expression(&self) -> Classification<Option<Self>> {
        let Some(expression) = self.retained_expression() else {
            return Classification::Decided(None);
        };
        let root = decided!(crate::storage::coefficient_storage(
            hypersolve::copy_represented_root(&self.data.parameter)
        ));
        let reversed = RetainedRationalTangentExpression {
            parameter: expression.parameter.clone(),
            dx_numerator: decided!(map_coefficients(&expression.dx_numerator, |value| -value)),
            dy_numerator: decided!(map_coefficients(&expression.dy_numerator, |value| -value)),
            denominator: decided!(crate::storage::copy(&expression.denominator)),
        };
        match Self::from_definition(root, RationalTangentDefinition::Expression(reversed)) {
            Ok(image) => Classification::Decided(Some(image)),
            Err(error) => crate::policy::projection_failure(error),
        }
    }

    /// Sign one derivative component at the selected parameter or compare its projected coordinate
    /// to zero. A proved pole in a retained expression is an invalid parameter.
    pub(crate) fn coordinate_sign(
        &self,
        use_x: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        if let Some(expression) = self.retained_expression() {
            let parameter = BezierParameter2::Algebraic(expression.parameter.clone());
            let denominator = match signed_coefficients_at_parameter(
                &expression.denominator,
                &parameter,
                policy,
            )? {
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                Classification::Decided(sign) => sign,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let numerator = if use_x {
                &expression.dx_numerator
            } else {
                &expression.dy_numerator
            };
            return Ok(
                signed_coefficients_at_parameter(numerator, &parameter, policy)?.map(
                    |sign| match (sign, denominator) {
                        (RealSign::Zero, _) => RealSign::Zero,
                        (first, second) if first == second => RealSign::Positive,
                        (RealSign::Positive | RealSign::Negative, _) => RealSign::Negative,
                    },
                ),
            );
        }

        let coordinate = if use_x { self.dx() } else { self.dy() };
        Ok(coordinate.map_or(
            Classification::Uncertain(UncertaintyReason::Unsupported),
            |coordinate| {
                coordinate
                    .compare_to_real(&Real::zero(), policy)
                    .map(|order| match order {
                        Ordering::Less => RealSign::Negative,
                        Ordering::Equal => RealSign::Zero,
                        Ordering::Greater => RealSign::Positive,
                    })
            },
        ))
    }

    /// Return both scalar components together or decline the scalar chart.
    ///
    /// Evaluate retained numerators only at a represented source parameter.
    /// Otherwise use existing exact coordinate witnesses, without projecting
    /// a new root. If either witness is absent the selected-field derivative
    /// remains available. Work and storage refusals stop the attempt even
    /// when both coordinate witnesses were cached.
    pub(crate) fn scalar_vector_witness(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(Real, Real)>>> {
        classify_result_with_work(|| {
            if let Some(expression) = self.retained_expression() {
                let Some(parameter) = decided!(
                    optional_specialization(
                        expression
                            .parameter
                            .represented_exact_point_with_policy(policy)?
                    ),
                    Ok
                ) else {
                    return Ok(Classification::Decided(None));
                };
                let denominator = Real::eval_poly(&expression.denominator, &parameter);
                let dx = Real::eval_poly(&expression.dx_numerator, &parameter) / &denominator;
                let dy = Real::eval_poly(&expression.dy_numerator, &parameter) / denominator;
                return Ok(Classification::Decided(dx.ok().zip(dy.ok())));
            }
            let witness = |axis: &BezierAlgebraicRationalCoordinateImage| {
                axis.representation()?.exact_point_witness().cloned()
            };
            Ok(Classification::Decided(
                self.dx()
                    .and_then(witness)
                    .and_then(|dx| self.dy().and_then(witness).map(|dy| (dx, dy))),
            ))
        })
    }
}

impl QuadraticBezier2 {
    /// Evaluate both coordinates of a quadratic at the same selected root.
    ///
    /// Each axis uses `P0 + 2(P1−P0)t + (P0−2P1+P2)t²`. Strict projection
    /// returns two root images or keeps both polynomials over the unit
    /// weight. A refused row or denied promotion blocks the whole point.
    pub(crate) fn point_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
        point_image(parameter, quadratic_point_coefficients(self)?, policy)
    }

    /// Evaluate the velocity `2(P1−P0) + 2(P0−2P1+P2)t` at the selection.
    /// Reduce both components at the source root and keep the joint map
    /// if separate projection declines. A refused row stops both axes.
    pub(crate) fn tangent_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
        tangent_image(parameter, quadratic_tangent_coefficients(self)?, policy)
    }

    /// Return the constant acceleration `2(P0−2P1+P2)` with its selected
    /// source so arrangement predicates can combine it with the velocity.
    /// A refused derivative or image row withholds the complete vector.
    pub(crate) fn second_derivative_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
        tangent_image(
            parameter,
            derivative_polynomials(quadratic_tangent_coefficients(self)?)?,
            policy,
        )
    }
}

impl CubicBezier2 {
    /// Evaluate both cubic axes at a common selected parameter.
    ///
    /// The power basis is `P0 + 3(P1−P0)t + 3(P0−2P1+P2)t²` plus
    /// `(−P0+3P1−3P2+P3)t³`. Strict projection can retain both polynomials
    /// over one when independent coordinate roots are unavailable. Refusing
    /// either power row stops construction before projection.
    pub(crate) fn point_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
        point_image(parameter, cubic_point_coefficients(self)?, policy)
    }

    /// Differentiate the two cubic power rows before reducing their
    /// values at the selection. Keep the joint velocity if the coordinates
    /// cannot be projected separately. Refused storage blocks the pair.
    pub(crate) fn tangent_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
        tangent_image(parameter, cubic_tangent_coefficients(self)?, policy)
    }

    /// Evaluate the linear acceleration at the selected parameter for
    /// local branch ordering. Each differentiation uses the unreduced
    /// power rows. Failure on either axis withholds the vector.
    pub(crate) fn second_derivative_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
        tangent_image(
            parameter,
            derivative_polynomials(cubic_tangent_coefficients(self)?)?,
            policy,
        )
    }

    /// Retain the constant third derivative `6(−P0+3P1−3P2+P3)` at the
    /// same parameter as the lower orders. Refusal during differentiation
    /// or projection leaves no partial vector for branch ordering.
    pub(crate) fn third_derivative_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
        tangent_image(
            parameter,
            derivative_polynomials(derivative_polynomials(cubic_tangent_coefficients(self)?)?)?,
            policy,
        )
    }
}

impl RationalQuadraticBezier2 {
    /// Evaluate the two homogeneous numerators over the common weight.
    ///
    /// If Hypersolve cannot project both coordinate roots, a strict nonzero
    /// weight proof permits retaining the joint expression. A zero weight
    /// gives a boundary blocker. An unresolved sign keeps its uncertainty,
    /// and a storage or work refusal stops the projection.
    ///
    /// Only fully transformed images computed outside edge preview are
    /// stored on the parameter. Preview may read an existing exact entry.
    pub(crate) fn point_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(image) = parameter.cached_rational_quadratic_point_image(self) {
            return Ok(crate::policy::decided_after_work(image));
        }
        let point = decided!(rational_point_coefficients(self), Ok);
        let image = rational_point_image(parameter, point, policy)?;
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Classification::Decided(image) = &image
            && !policy.is_edge_preview()
            && image.status() == crate::BezierAlgebraicImageStatus::Transformed
        {
            // Retained expressions own this parameter, so storing them here
            // would create a strong ownership cycle.
            decided!(
                parameter.retain_rational_quadratic_point_image(self, image.clone()),
                Ok
            );
        }
        Ok(crate::policy::classification_after_work(image))
    }

    /// Construct all derivatives from order one through `max_order`.
    /// The quotient recurrence uses the original chart derivatives and
    /// reduces field values at the selected root. Order k has denominator
    /// `D^(k+1)` at that root. Order zero requests an empty sequence.
    /// Refusal at any order withholds the whole prefix.
    ///
    /// Only fully transformed images computed outside edge preview are
    /// stored on the parameter. Preview may read an existing exact entry.
    pub(crate) fn derivatives_at_algebraic_parameter(
        &self,
        parameter: &BezierAlgebraicParameter2,
        max_order: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<RationalBezierAlgebraicTangentImage2>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(images) = decided!(
            parameter.cached_rational_quadratic_derivative_images(self, max_order),
            Ok
        ) {
            return Ok(crate::policy::decided_after_work(images));
        }
        let point = decided!(rational_point_coefficients(self), Ok);
        let images = rational_derivative_images_from_power_basis(
            parameter,
            point.x_numerator,
            point.y_numerator,
            point.denominator,
            policy,
            max_order,
        )?;
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Classification::Decided(images) = &images
            && !policy.is_edge_preview()
            && images
                .iter()
                .all(|image| image.status() == BezierAlgebraicImageStatus::Transformed)
        {
            let retained = decided!(crate::storage::copy(images), Ok);
            decided!(
                parameter.retain_rational_quadratic_derivative_images(self, retained),
                Ok
            );
        }
        Ok(crate::policy::classification_after_work(images))
    }
}
/// Project polynomial coordinates together over one. A refused unit row
/// stops the projection before parameter validation or elimination.
fn point_image(
    parameter: &BezierAlgebraicParameter2,
    coefficients: CoordinatePolynomials,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
    rational_point_image(
        parameter,
        RationalCoordinatePolynomials {
            x_numerator: coefficients.x,
            y_numerator: coefficients.y,
            denominator: decided!(crate::storage::singleton(Real::one()), Ok),
        },
        policy,
    )
}

/// Validate the source root and construct a rational point using the certified stages of the
/// context.
fn rational_point_image(
    parameter: &BezierAlgebraicParameter2,
    coefficients: RationalCoordinatePolynomials,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
    let strict = policy.strict_counterpart();
    let parameter_root = parameter_representation(parameter, &strict)?;
    rational_point_image_with_parameter_representation(
        parameter,
        parameter_root,
        coefficients,
        &strict,
    )
}

/// Build the point from two projected roots or a jointly retained non-pole expression, propagating
/// a failed pair's uncertainty.
fn rational_point_image_with_parameter_representation(
    parameter: &BezierAlgebraicParameter2,
    parameter_root: AlgebraicRootRepresentation,
    coefficients: RationalCoordinatePolynomials,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
    match rational_coordinate_image_pair(
        parameter,
        &parameter_root,
        coefficients.x_numerator,
        coefficients.y_numerator,
        coefficients.denominator,
        policy,
    )? {
        RationalCoordinateImagePair::Transformed {
            first: x,
            second: y,
        } => Ok(Classification::Decided(
            RationalBezierAlgebraicPointImage2::from_coordinates(parameter_root, x, y)?,
        )),
        RationalCoordinateImagePair::Retained {
            first_numerator: x_numerator,
            second_numerator: y_numerator,
            denominator,
        } => Ok(Classification::Decided(
            RationalBezierAlgebraicPointImage2::from_retained_expression(
                parameter.clone(),
                parameter_root,
                x_numerator,
                y_numerator,
                denominator,
                "retained an exact non-pole Real-coefficient rational point expression",
            )?,
        )),
        RationalCoordinateImagePair::Failed(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Reduce the homogeneous coordinate polynomials at the selected parameter. Install and validate an
/// exact point witness when available before constructing the image.
pub(crate) fn rational_point_image_from_power_basis(
    parameter: &BezierAlgebraicParameter2,
    x_numerator: Vec<Real>,
    y_numerator: Vec<Real>,
    denominator: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
    let strict = policy.strict_counterpart();
    let mut parameter_root = parameter_representation(parameter, &strict)?;
    let x_numerator = decided!(
        reduce_algebraic_image_polynomial(parameter, x_numerator, &strict)?,
        Ok
    );
    let y_numerator = decided!(
        reduce_algebraic_image_polynomial(parameter, y_numerator, &strict)?,
        Ok
    );
    let denominator = decided!(
        reduce_algebraic_image_polynomial(parameter, denominator, &strict)?,
        Ok
    );
    if let Some(exact_root) = decided!(
        optional_specialization(parameter.represented_exact_point_with_policy(&strict)?),
        Ok
    ) {
        parameter_root.interval = IsolatedRootInterval {
            lower: exact_root.clone(),
            upper: exact_root.clone(),
            exact_root: Some(exact_root),
            distinct_root_count: 1,
        };
        validate_parameter_representation(&mut parameter_root, &strict);
    }
    rational_point_image_with_parameter_representation(
        parameter,
        parameter_root,
        RationalCoordinatePolynomials {
            x_numerator,
            y_numerator,
            denominator,
        },
        &strict,
    )
}

/// Build derivative images in increasing order through the requested maximum. Differentiate the
/// original chart and reduce only the resulting field values.
pub(crate) fn rational_derivative_images_from_power_basis(
    parameter: &BezierAlgebraicParameter2,
    x_numerator: Vec<Real>,
    y_numerator: Vec<Real>,
    denominator: Vec<Real>,
    policy: &CurveContext,
    max_order: usize,
) -> CurveResult<Classification<Vec<RationalBezierAlgebraicTangentImage2>>> {
    let strict = policy.strict_counterpart();
    map_rational_derivatives_from_power_basis(
        x_numerator,
        y_numerator,
        denominator,
        max_order,
        |coefficients| reduce_algebraic_image_polynomial(parameter, coefficients, &strict),
        |coefficients| rational_tangent_image(parameter, coefficients, &strict),
    )
}

/// Reduce only a value at the selected root. If the geometric division
/// is undecided, the original coefficients still define the value. Refused
/// work or storage cannot be recovered by falling back to that expression.
fn reduce_algebraic_image_polynomial(
    parameter: &BezierAlgebraicParameter2,
    coefficients: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<Real>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let input = decided!(crate::storage::copy(&coefficients), Ok);
    Ok(
        optional_predicate(parameter.polynomial().reduce_power_basis(input, policy)?)
            .map(|remainder| remainder.unwrap_or(coefficients)),
    )
}

/// Project a polynomial tangent vector with a unit denominator for both components.
fn tangent_image(
    parameter: &BezierAlgebraicParameter2,
    coefficients: CoordinatePolynomials,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
    rational_tangent_image_from_power_basis(
        parameter,
        coefficients.x,
        coefficients.y,
        decided!(crate::storage::singleton(Real::one()), Ok),
        policy,
    )
}

/// Build the derivative from a coordinate pair under strict predicates or retain the joint
/// expression when its nonzero denominator can be established.
fn rational_tangent_image(
    parameter: &BezierAlgebraicParameter2,
    coefficients: RationalTangentPolynomials,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
    let strict = policy.strict_counterpart();
    let parameter_root = parameter_representation(parameter, &strict)?;
    let definition = match rational_coordinate_image_pair(
        parameter,
        &parameter_root,
        coefficients.dx_numerator,
        coefficients.dy_numerator,
        coefficients.denominator,
        &strict,
    )? {
        RationalCoordinateImagePair::Transformed {
            first: dx,
            second: dy,
        } => RationalTangentDefinition::Coordinates { dx, dy },
        RationalCoordinateImagePair::Retained {
            first_numerator: dx_numerator,
            second_numerator: dy_numerator,
            denominator,
        } => RationalTangentDefinition::Expression(RetainedRationalTangentExpression {
            parameter: parameter.clone(),
            dx_numerator,
            dy_numerator,
            denominator,
        }),
        RationalCoordinateImagePair::Failed(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    Ok(Classification::Decided(
        RationalBezierAlgebraicTangentImage2::from_definition(parameter_root, definition)?,
    ))
}

/// Reduce the two derivative numerators and denominator at the selected source before constructing
/// their finite tangent image.
pub(crate) fn rational_tangent_image_from_power_basis(
    parameter: &BezierAlgebraicParameter2,
    dx_numerator: Vec<Real>,
    dy_numerator: Vec<Real>,
    denominator: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
    let strict = policy.strict_counterpart();
    let dx_numerator = decided!(
        reduce_algebraic_image_polynomial(parameter, dx_numerator, &strict)?,
        Ok
    );
    let dy_numerator = decided!(
        reduce_algebraic_image_polynomial(parameter, dy_numerator, &strict)?,
        Ok
    );
    let denominator = decided!(
        reduce_algebraic_image_polynomial(parameter, denominator, &strict)?,
        Ok
    );
    rational_tangent_image(
        parameter,
        RationalTangentPolynomials {
            dx_numerator,
            dy_numerator,
            denominator,
        },
        &strict,
    )
}

/// Outcome of constructing two coordinate maps over the same source and denominator.
enum RationalCoordinateImagePair {
    /// Both component projections produced a represented root.
    Transformed {
        /// First coordinate with its rational map and projection report.
        first: BezierAlgebraicRationalCoordinateImage,
        /// Second coordinate with its rational map and projection report.
        second: BezierAlgebraicRationalCoordinateImage,
    },
    /// Keep the original coordinate maps after establishing that the common denominator is nonzero.
    Retained {
        /// First retained numerator over the selected parameter.
        first_numerator: Vec<Real>,
        /// Second retained numerator over the selected parameter.
        second_numerator: Vec<Real>,
        /// Common denominator signed at the source before retention.
        denominator: Vec<Real>,
    },
    /// Uncertainty preventing construction of the finite coordinate pair.
    Failed(
        /// Reason the coordinate pair could not be constructed or retained.
        UncertaintyReason,
    ),
}

/// Project two maps together under certified predicates. Propagate work exhaustion and require a
/// nonzero weight before retaining an unprojected pair.
fn rational_coordinate_image_pair(
    parameter: &BezierAlgebraicParameter2,
    parameter_root: &AlgebraicRootRepresentation,
    first_numerator_coefficients: Vec<Real>,
    second_numerator_coefficients: Vec<Real>,
    denominator_coefficients: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<RationalCoordinateImagePair> {
    let strict = policy.strict_counterpart();
    if parameter_root.is_valid() {
        let [first_evidence, second_evidence] = transform_algebraic_root_rational_images(
            parameter_root,
            [
                first_numerator_coefficients.as_slice(),
                second_numerator_coefficients.as_slice(),
            ],
            &denominator_coefficients,
            strict.predicate_policy(),
        );
        if first_evidence.status == AlgebraicRootRationalImageStatus::BudgetExhausted
            || second_evidence.status == AlgebraicRootRationalImageStatus::BudgetExhausted
        {
            return Ok(RationalCoordinateImagePair::Failed(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if first_evidence.status == AlgebraicRootRationalImageStatus::StorageUnavailable
            || second_evidence.status == AlgebraicRootRationalImageStatus::StorageUnavailable
        {
            return Ok(RationalCoordinateImagePair::Failed(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        if first_evidence.status == AlgebraicRootRationalImageStatus::Transformed
            && second_evidence.status == AlgebraicRootRationalImageStatus::Transformed
        {
            return Ok(RationalCoordinateImagePair::Transformed {
                first: BezierAlgebraicRationalCoordinateImage::from_projection(first_evidence)?,
                second: BezierAlgebraicRationalCoordinateImage::from_projection(second_evidence)?,
            });
        }
    }

    let selected_parameter = BezierParameter2::Algebraic(parameter.clone());
    match signed_coefficients_at_parameter(&denominator_coefficients, &selected_parameter, &strict)?
    {
        Classification::Decided(RealSign::Positive | RealSign::Negative) => {
            Ok(RationalCoordinateImagePair::Retained {
                first_numerator: first_numerator_coefficients,
                second_numerator: second_numerator_coefficients,
                denominator: denominator_coefficients,
            })
        }
        Classification::Decided(RealSign::Zero) => Ok(RationalCoordinateImagePair::Failed(
            UncertaintyReason::Boundary,
        )),
        Classification::Uncertain(reason) => Ok(RationalCoordinateImagePair::Failed(reason)),
    }
}

/// Copy a certified selection and replay its local validation under the
/// supplied policy. A blocked copy or interrupted validation returns no
/// evidence. The report still distinguishes invalid or undecided inputs.
pub(crate) fn parameter_representation(
    parameter: &BezierAlgebraicParameter2,
    policy: &CurveContext,
) -> CurveResult<AlgebraicRootRepresentation> {
    let mut representation = certified_parameter_representation(parameter, policy)?;
    validate_parameter_representation(&mut representation, policy);
    crate::policy::check_curve_work()?;
    Ok(representation)
}

/// Transfer an internally certified singleton without recounting its Sturm
/// roots. Keep the complete equation and isolator, including when an optional
/// strict linear proof supplies no scalar. Higher degrees reuse only a
/// cached scalar. A denied work scope or refused row stops the transfer.
/// The reservation covers coefficient slots, excluding scalar internals.
pub(crate) fn certified_parameter_representation(
    parameter: &BezierAlgebraicParameter2,
    policy: &CurveContext,
) -> CurveResult<AlgebraicRootRepresentation> {
    use crate::storage::{copy, require_slots};

    crate::policy::check_curve_work()?;
    let interval = parameter.interval();
    let exact_root = match parameter.scalar() {
        Some(point) => Some(point.clone()),
        None if parameter.polynomial().degree() == 1 => require_slots(optional_specialization(
            parameter.represented_exact_point_with_policy(&policy.strict_counterpart())?,
        ))?,
        None => None,
    };
    let polynomial_coefficients = require_slots(copy(parameter.polynomial().coefficients()))?;
    crate::policy::check_curve_work()?;
    Ok(AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: SymbolId(0),
        interval_index: 0,
        polynomial_coefficients,
        interval: IsolatedRootInterval {
            lower: interval.start().clone(),
            upper: interval.end().clone(),
            exact_root,
            distinct_root_count: parameter.root_count(),
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    })
}

/// Replace the stored validation status by replaying the current polynomial, bounds and optional
/// witness.
fn validate_parameter_representation(
    representation: &mut AlgebraicRootRepresentation,
    policy: &CurveContext,
) {
    representation.validation =
        validate_algebraic_root_representation(representation, policy.predicate_policy());
}

/// Reserve a complete quadratic row before expanding its Bernstein
/// controls. Polynomial coordinates and weighted conic rows use the
/// same power order and report the same allocation failure.
fn quadratic_power_row(controls: [&Real; 3]) -> Classification<Vec<Real>> {
    let mut row = decided!(crate::storage::workspace(controls.len()));
    row.extend(quadratic_bernstein_to_power(controls));
    Classification::Decided(row)
}

/// Expand both quadratic coordinates in ascending powers. If either
/// reservation fails, neither axis reaches the image constructor.
fn quadratic_point_coefficients(curve: &QuadraticBezier2) -> CurveResult<CoordinatePolynomials> {
    use crate::storage::require_slots;
    Ok(CoordinatePolynomials {
        x: require_slots(quadratic_power_row([
            curve.start().x(),
            curve.control().x(),
            curve.end().x(),
        ]))?,
        y: require_slots(quadratic_power_row([
            curve.start().y(),
            curve.control().y(),
            curve.end().y(),
        ]))?,
    })
}

/// Form both linear derivatives from quadratic control differences.
/// A refused pair stops the tangent and higher derivative paths.
fn quadratic_tangent_coefficients(curve: &QuadraticBezier2) -> CurveResult<CoordinatePolynomials> {
    let two = Real::from(2_i8);
    Ok(CoordinatePolynomials {
        x: quadratic_derivative_coefficients(
            curve.start().x(),
            curve.control().x(),
            curve.end().x(),
            &two,
        )?,
        y: quadratic_derivative_coefficients(
            curve.start().y(),
            curve.control().y(),
            curve.end().y(),
            &two,
        )?,
    })
}

/// Convert both cubic Bernstein coordinates to power rows. A failed
/// reservation for either axis leaves the source controls unchanged.
fn cubic_point_coefficients(curve: &CubicBezier2) -> CurveResult<CoordinatePolynomials> {
    let three = Real::from(3_i8);
    Ok(CoordinatePolynomials {
        x: cubic_power_coefficients(
            curve.start().x(),
            curve.control1().x(),
            curve.control2().x(),
            curve.end().x(),
            &three,
        )?,
        y: cubic_power_coefficients(
            curve.start().y(),
            curve.control1().y(),
            curve.control2().y(),
            curve.end().y(),
            &three,
        )?,
    })
}

/// Differentiate both cubic coordinates, declining the tangent if either row is refused.
fn cubic_tangent_coefficients(curve: &CubicBezier2) -> CurveResult<CoordinatePolynomials> {
    derivative_polynomials(cubic_point_coefficients(curve)?)
}

/// Expand the two weighted coordinate numerators and weight of a rational quadratic Bézier.
/// Move each power row into checked storage. Refusing one row withholds
/// the entire triple so neither a point nor its jet sees a partial basis.
fn rational_point_coefficients(
    curve: &RationalQuadraticBezier2,
) -> Classification<RationalCoordinatePolynomials> {
    let weighted_x = [
        curve.start().x() * curve.start_weight(),
        curve.control().x() * curve.control_weight(),
        curve.end().x() * curve.end_weight(),
    ];
    let weighted_y = [
        curve.start().y() * curve.start_weight(),
        curve.control().y() * curve.control_weight(),
        curve.end().y() * curve.end_weight(),
    ];
    let weights = [
        curve.start_weight().clone(),
        curve.control_weight().clone(),
        curve.end_weight().clone(),
    ];
    Classification::Decided(RationalCoordinatePolynomials {
        x_numerator: decided!(quadratic_power_row(weighted_x.each_ref())),
        y_numerator: decided!(quadratic_power_row(weighted_y.each_ref())),
        denominator: decided!(quadratic_power_row(weights.each_ref())),
    })
}

/// Return the constant and linear coefficients of a quadratic Bézier derivative on one axis, with
/// two supplied as an exact scalar. Reserve the pair as one fallible row.
fn quadratic_derivative_coefficients(
    p0: &Real,
    p1: &Real,
    p2: &Real,
    two: &Real,
) -> CurveResult<Vec<Real>> {
    crate::storage::require_slots(crate::storage::pair(
        two * &(p1 - p0),
        two * &(p0 - &(two * p1) + p2),
    ))
}

/// Return the coefficients of a cubic Bernstein coordinate in ascending powers using its endpoint
/// and interior controls. Reserve all four slots before computing differences.
fn cubic_power_coefficients(
    p0: &Real,
    p1: &Real,
    p2: &Real,
    p3: &Real,
    three: &Real,
) -> CurveResult<Vec<Real>> {
    let mut row = crate::storage::require_slots(crate::storage::workspace(4))?;
    row.extend([
        p0.clone(),
        three * &(p1 - p0),
        three * &(p0 - &(Real::from(2_i8) * p1) + p2),
        Real::zero() - p0 + &(three * p1) - &(three * p2) + p3,
    ]);
    Ok(row)
}

/// Differentiate the two polynomial components with respect to their common parameter.
/// A refused second row drops the first before either coordinate is projected.
fn derivative_polynomials(
    polynomials: CoordinatePolynomials,
) -> CurveResult<CoordinatePolynomials> {
    Ok(CoordinatePolynomials {
        x: polynomial_derivative(&polynomials.x)?,
        y: polynomial_derivative(&polynomials.y)?,
    })
}

/// Power-basis coordinates of a polynomial point or derivative vector.
#[derive(Clone, Debug)]
struct CoordinatePolynomials {
    /// Horizontal power coefficients in ascending parameter degree.
    x: Vec<Real>,
    /// Vertical power coefficients in ascending parameter degree.
    y: Vec<Real>,
}

/// Homogeneous power-basis coordinates of a rational point before selection on the source.
#[derive(Clone, Debug)]
struct RationalCoordinatePolynomials {
    /// Weighted horizontal numerator in ascending powers.
    x_numerator: Vec<Real>,
    /// Weighted vertical numerator in ascending powers.
    y_numerator: Vec<Real>,
    /// Weight shared by both coordinate functions.
    denominator: Vec<Real>,
}

/// Homogeneous coefficients of a derivative vector at any requested derivative order.
#[derive(Clone, Debug)]
pub(crate) struct RationalTangentPolynomials {
    /// Numerator of the horizontal derivative component.
    pub(crate) dx_numerator: Vec<Real>,
    /// Numerator of the vertical derivative component.
    pub(crate) dy_numerator: Vec<Real>,
    /// Shared weight power required by the derivative quotient.
    pub(crate) denominator: Vec<Real>,
}
