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
    /// each map grid, row and shared image owner. Refusal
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
            let map = decided!(map.copy_definition(), Ok);
            let image = crate::storage::share(Self {
                source: source.clone(),
                map,
                policy: policy.retained_object_policy(),
            })?;
            Ok(crate::policy::decided_after_work(CurvePoint2(
                CurvePointData2::RationalImage(image),
            )))
        })
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
        })
        .and_then(|outcome| {
            ExactCurveError::decided(CurveOperation2::Construction, outcome.into_value())
        })
    }

    /// Require a nonzero denominator at the selected source. Classify
    /// resource failures before a consumer can retry the guard or
    /// report ordinary predicate uncertainty. A proved pole stays invalid.
    pub(crate) fn validate_map(
        source: &CurvePoint2,
        map: &RationalMap2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<()>> {
        let sign = crate::policy::classify_resource_errors(
            crate::bezier_offset::point_rational_denominator_sign(
                source,
                map.denominator(),
                policy,
            ),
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

    /// Recheck the guard and enclose both quotients at the requested
    /// refinement. Failure to reserve a corner stops the full map chain.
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
        self.map.point_bounds(&source)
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
        let qualified = CurvePoint2(CurvePointData2::RationalImage(triomphe::Arc::new(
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
        let qualified = CurvePoint2(CurvePointData2::RationalImage(triomphe::Arc::new(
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
        let qualified = CurvePoint2(CurvePointData2::RationalImage(triomphe::Arc::new(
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

    /// Keep a selected coordinate and its shared map available after
    /// either a first image owner or its successor was refused.
    /// Cancellation during allocation also prevents publication.
    #[test]
    fn refused_image_owner_retries() {
        use crate::{storage::interrupt_owner, test_support::assert_storage_blocker};
        let map = identity();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let base = source();
            for point in [&base, &base.rational_image(&map).unwrap()] {
                let query = || {
                    crate::evaluate_under(policy.predicate_policy(), || point.rational_image(&map))
                        .certified()
                        .unwrap()
                };
                assert_storage_blocker(
                    interrupt_owner::<RationalPointImage2, _>(0, None, query),
                    CurveOperation2::Construction,
                );
                let token = crate::CancellationToken::new();
                let attempt = crate::evaluate_with_cancellable_budget(
                    policy.predicate_policy(),
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        let result = interrupt_owner::<RationalPointImage2, _>(
                            0,
                            Some(token.clone()),
                            || point.rational_image(&map),
                        );
                        assert!(matches!(result, Err(ExactCurveError::Blocked(b))
                            if b.operation() == CurveOperation2::Construction
                            && b.reason() == UncertaintyReason::BudgetExhausted));
                    },
                );
                assert_eq!(
                    attempt.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
                let image = query().unwrap();
                assert!(image.coincides_with(&base).unwrap());
                assert!(image.shares_storage(&image.clone()));
                let key = image.replay_storage_key().unwrap();
                assert_eq!(image.clone().replay_storage_key(), Some(key));
                let restored = image.definition().unwrap().into_point().unwrap();
                assert_ne!(restored.replay_storage_key().unwrap(), key);
                assert!(restored.coincides_with(&base).unwrap());
            }
        }
    }

    /// The positive root of 2x⁷=1 lies in [3/4,1]. Both identity
    /// maps retain its original abscissa and zero ordinate. Failure
    /// at either map must reach the outer bounds consumer.
    #[test]
    fn refused_image_corners_retry() {
        let map = identity();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let base = source();
            let image = base
                .rational_image(&map)
                .unwrap()
                .rational_image(&map)
                .unwrap();
            let query = || {
                crate::evaluate_under(policy.predicate_policy(), || image.bounds())
                    .certified()
                    .unwrap()
            };
            let expected = query().unwrap();
            let rebuild = || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    base.rational_image(&map)
                        .unwrap()
                        .rational_image(&map)
                        .unwrap()
                        .bounds()
                        .unwrap()
                })
                .certified()
                .unwrap()
            };
            assert_eq!(
                crate::test_support::check_rational_dispatch((0, 446), rebuild),
                expected
            );
            assert_eq!(expected.min(), &crate::Point2::new(r!(3 / 4), Real::zero()));
            assert_eq!(expected.max(), &crate::Point2::from_values(1, 0));
            // Twelve reservations for guard and source enclosures,
            // followed by the two corners of each successive image.
            for skip in 0..16 {
                let refused = crate::Point2::refuse_storage(skip, query);
                assert!(
                    matches!(&refused, Err(ExactCurveError::Blocked(b))
                    if b.operation() == CurveOperation2::Evaluation
                    && b.reason() == UncertaintyReason::StorageUnavailable),
                    "request {skip}: {refused:?}"
                );
                assert_eq!(query().unwrap(), expected);
            }
        }
    }
}
