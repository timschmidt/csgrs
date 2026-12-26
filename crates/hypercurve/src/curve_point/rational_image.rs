//! Shared rational point images keep construction and pole evidence together.

use crate::{
    Aabb2, Classification, CurveContext, CurveOperation2, CurvePoint2, CurvePointData2,
    CurveResult, ExactCurveError, ExactCurveResult, RationalMap2, UncertaintyReason,
};

/// An admitted image of one correlated point under a rational plane map.
#[derive(Debug, PartialEq)]
pub(crate) struct RationalPointImage2 {
    /// Point supplying both coordinates and their shared selection.
    pub(crate) source: CurvePoint2,
    /// Both numerators and the common denominator at the original source.
    pub(crate) map: RationalMap2,
    /// Construction requirement checked before using this image in a predicate.
    policy: CurveContext,
}

impl RationalPointImage2 {
    /// Check the original denominator under the active policy, then reserve
    /// each map grid and row before publishing the shared point. Refusal
    /// leaves the source and the borrowed map intact for retry.
    pub(crate) fn construct(
        source: &CurvePoint2,
        map: &RationalMap2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        crate::policy::resolve_certified_operation(policy, |policy| {
            if let Classification::Uncertain(reason) = Self::validate_map(source, map, policy)? {
                return Ok(Classification::Uncertain(reason));
            }
            Ok(map.copy_definition().map(|map| {
                CurvePoint2(CurvePointData2::RationalImage(std::sync::Arc::new(Self {
                    source: source.clone(),
                    map,
                    policy: policy.retained_object_policy(),
                })))
            }))
        })
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
        })
        .and_then(|outcome| {
            ExactCurveError::decided(CurveOperation2::Construction, outcome.into_value())
        })
    }

    /// Require a nonzero denominator at the selected source and propagate any reached solver work limit.
    pub(crate) fn validate_map(
        source: &CurvePoint2,
        map: &RationalMap2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        let sign = crate::bezier_offset::point_rational_denominator_sign(
            source,
            map.denominator(),
            policy,
        )?;
        // The shared scope also reports exhaustion, but a constructor must
        // not publish a point between the reached limit and that boundary.
        Ok(if hypersolve::work_budget::exhaustion().is_some() {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        } else {
            sign.map(|_| ())
        })
    }

    /// Every consuming query checks the original guard before cancellation or
    /// field reduction. A failed attempt never becomes retained evidence.
    pub(crate) fn validate(&self, policy: &CurveContext) -> CurveResult<Classification<()>> {
        if let Classification::Uncertain(reason) = self.validate_policy(policy) {
            return Ok(Classification::Uncertain(reason));
        }
        Self::validate_map(&self.source, &self.map, policy)
    }

    /// The sign traversal checks the original guard in its own shared scope.
    pub(crate) fn validate_policy(&self, policy: &CurveContext) -> Classification<()> {
        policy.consume_retained_policy(self.policy)
    }

    /// Recheck the guard and enclose both quotients using the requested source refinement.
    pub(crate) fn bounds(&self, steps: usize, policy: &CurveContext) -> Classification<Aabb2> {
        // This guard's sign is proved in one scope that also proves, once
        // each, the guard of every image ancestor it is evaluated through.
        match self.validate(policy) {
            Ok(Classification::Decided(())) => {}
            Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
            Err(_) => return Classification::Uncertain(UncertaintyReason::Predicate),
        }
        self.validated_bounds(steps, policy)
    }

    /// Encloses an image whose guard, and every direct image ancestor's guard,
    /// was proved by the caller's validation scope. Ancestor policies are
    /// still checked; revalidating each ancestor in a fresh scope would
    /// re-prove every remaining guard and is quadratic in the image depth.
    fn validated_bounds(&self, steps: usize, policy: &CurveContext) -> Classification<Aabb2> {
        let source = match &self.source.0 {
            CurvePointData2::RationalImage(source) => match source.validate_policy(policy) {
                Classification::Decided(()) => source.validated_bounds(steps, policy),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
            _ => crate::bezier_offset::algebraic_chord_endpoint_local_bounds_refined(
                &self.source,
                steps,
                policy,
            ),
        };
        let source = decided!(source);
        self.map.bounds(&source).map_or(
            Classification::Uncertain(UncertaintyReason::Predicate),
            Classification::Decided,
        )
    }
}

#[cfg(test)]
/// Check source admission on identity queries and checked replay.
mod tests {
    use super::*;
    use crate::{
        Axis2, BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial, CurveCertainty, Real,
    };
    use hypersolve::BivariatePolynomial;
    use std::cmp::Ordering;

    /// Select the point (α, 0) with 2α⁷ = 1 and 3/4 < α < 1.
    fn source() -> CurvePoint2 {
        let alpha = BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                (-1).into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                2.into(),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(r!(3 / 4), 1.into()).unwrap(),
        )
        .unwrap();
        crate::CurveParameter2::from(BezierParameter2::Algebraic(alpha))
            .affine_point(1.into(), 0.into(), 0.into(), 0.into())
            .unwrap()
    }
    /// Retain both coordinates with common denominator one.
    fn identity() -> RationalMap2 {
        RationalMap2::new(
            [
                BivariatePolynomial::new(vec![vec![0.into()], vec![1.into()]]),
                BivariatePolynomial::new(vec![vec![0.into(), 1.into()]]),
            ],
            BivariatePolynomial::new(vec![vec![1.into()]]),
        )
    }
    /// The algebraic point and a previously mapped point must both keep
    /// their original guard when storage for a new identity map is denied.
    #[test]
    fn refused_image_construction_retries() {
        let map = identity();
        let point = source();
        let mapped = point.rational_image(&map).unwrap();
        for source in [point, mapped] {
            // Three grids and four nonempty rows, in constructor order.
            for (count, skip) in [(2, 0), (1, 0), (1, 1), (1, 2), (2, 1), (1, 3), (1, 4)] {
                let attempt = crate::storage::with_refused_workspace(count, skip, || {
                    source.rational_image(&map)
                });
                assert!(matches!(attempt, Err(ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::StorageUnavailable));
            }
            let image = source.rational_image(&map).unwrap();
            assert!(image.coincides_with(&source).unwrap());
            let crate::CurvePointDefinition2::RationalImage {
                source: original,
                map: retained,
            } = image.definition().unwrap()
            else {
                panic!("expected the retained identity map")
            };
            assert_eq!(retained, map);
            assert_eq!(original, source);
        }
    }

    #[test]
    /// Compare a seeded qualified image to itself under each policy and check an independently certified control.
    fn rational_point_images_retain_qualification_through_identity_queries() {
        let source = source();
        // A synthetic already-qualified dependency exercises provenance even
        // when the local map and consumed equality are exact identities.
        let qualified = CurvePoint2(CurvePointData2::RationalImage(std::sync::Arc::new(
            RationalPointImage2 {
                source: source.clone(),
                map: identity(),
                policy: CurveContext::APPROXIMATE_512,
            },
        )));
        assert!(qualified.definition().is_err());
        for query in [
            qualified
                .coincides_with_with_policy(&qualified, &CurveContext::STRICT)
                .map(|v| v.map(|_| ())),
            qualified
                .compare_coordinate_with_policy(&qualified, Axis2::X, &CurveContext::STRICT)
                .unwrap()
                .map(|v| v.map(|_| ())),
        ] {
            assert!(matches!(
                query.into_value(),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            ));
        }
        let policy = CurveContext::APPROXIMATE_512;
        policy.strict_predicate_pass(|| {
            let probe = qualified.coincides_with_with_policy(&qualified, &policy);
            assert_eq!(
                probe.value,
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
            assert_eq!(probe.certainty, CurveCertainty::Certified);
        });
        let exact = crate::provisional(|| source.rational_image(&identity()).unwrap())
            .certified()
            .unwrap();
        assert!(exact.definition().is_ok());
        let approved = qualified
            .compare_coordinate_with_policy(&qualified, Axis2::X, &CurveContext::APPROXIMATE_512)
            .unwrap();
        assert_eq!(approved.value, Classification::Decided(Ordering::Equal));
        assert_eq!(approved.certainty, CurveCertainty::Approximate512Consumed);
        let fresh = exact
            .compare_coordinate_with_policy(&exact, Axis2::X, &CurveContext::APPROXIMATE_512)
            .unwrap();
        assert_eq!(fresh.certainty, CurveCertainty::Certified);
    }
    #[test]
    /// Reject a qualified source during strict replay even inside an approximate caller.
    fn rational_point_native_replay_stays_strict_inside_provisional() {
        let qualified = CurvePoint2(CurvePointData2::RationalImage(std::sync::Arc::new(
            RationalPointImage2 {
                source: source(),
                map: identity(),
                policy: CurveContext::APPROXIMATE_512,
            },
        )));
        let replay = crate::provisional(|| {
            crate::CurvePointDefinition2::RationalImage {
                source: qualified,
                map: identity(),
            }
            .into_point()
        });
        assert!(replay.as_unverified().is_err());
    }
    #[test]
    /// Require the source guard before evaluating a constant affine form.
    fn rational_point_constant_affine_queries_keep_qualification() {
        let qualified = CurvePoint2(CurvePointData2::RationalImage(std::sync::Arc::new(
            RationalPointImage2 {
                source: source(),
                map: identity(),
                policy: CurveContext::APPROXIMATE_512,
            },
        )));
        let zero = Real::zero();
        let order = crate::bezier_offset::point_affine_form_order_to_real(
            &qualified,
            &zero,
            &zero,
            &zero,
            &CurveContext::STRICT,
        )
        .unwrap();
        assert!(matches!(
            order,
            Classification::Uncertain(UncertaintyReason::Unsupported)
        ));
    }
}
