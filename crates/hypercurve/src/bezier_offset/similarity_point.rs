//! Source-preserving similarities of exact planar points.

use super::*;

/// One exact retained point transported by a certified planar similarity.
///
/// The source evidence remains authoritative and clone-shared.  In particular,
/// two adjacent selected-fiber fragments that shared one algebraic contact
/// before transformation still share that contact afterward; no independent
/// coordinate reconstruction or primitive-element field is introduced.
/// Compatible transforms compose at construction, so repeated transport keeps
/// one view of the original field rather than a history of similarity layers.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierSimilarityPoint2 {
    /// Shared immutable source, transform and construction policy.
    pub(super) data: triomphe::Arc<BezierSimilarityPointData2>,
}

/// Definition shared by clones of one similarity image.
#[derive(Debug, PartialEq)]
pub(super) struct BezierSimilarityPointData2 {
    /// Original selected point, or a nested image with a different replay policy.
    pub(super) source: CurvePoint2,
    /// Composite map from the retained source into world coordinates.
    pub(super) transform: Similarity2,
    /// Policy required to consume this layer of the image definition.
    pub(super) policy: CurveContext,
}

impl BezierSimilarityPoint2 {
    /// Check this layer before using its transform in a query. An admissible
    /// qualified layer contributes its receipt even if the arithmetic is exact.
    /// Denied work blocks replay even when the policies match.
    pub(crate) fn consume_policy(&self, policy: &CurveContext) -> Classification<()> {
        decided!(crate::policy::poll_work());
        policy.consume_retained_policy(self.data.policy)
    }

    /// Borrow the point on which the transformed coordinates depend.
    pub(crate) fn source(&self) -> &CurvePoint2 {
        &self.data.source
    }

    /// Borrow this layer for strict export when its policy allows it. Replay checks the source separately.
    pub(crate) fn strict_definition(&self) -> Option<(&CurvePoint2, &Similarity2)> {
        CurveContext::STRICT
            .accepts_retained_policy(self.data.policy)
            .then_some((&self.data.source, &self.data.transform))
    }

    /// Identify this shared definition while the replay caller holds a clone alive.
    pub(crate) fn replay_storage_key(&self) -> *const () {
        triomphe::Arc::as_ptr(&self.data).cast()
    }

    /// Capture the policy actually consumed by the current construction.
    /// An exact local transform may retain a qualified ancestor as its source.
    /// A refused image owner blocks construction before publication.
    pub(crate) fn new(
        source: CurvePoint2,
        transform: Similarity2,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        Self::from_retained_policy(source, transform, &policy.retained_object_policy())
    }

    /// Transport a policy already established by the caller. Compose compatible
    /// matrices in application order and keep an incompatible ancestor intact.
    /// Refusal or cancellation while composing or sharing the image
    /// leaves the original definitions available for retry.
    pub(crate) fn from_retained_policy(
        mut source: CurvePoint2,
        mut transform: Similarity2,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            while let CurvePoint2(CurvePointData2::Similarity(image)) = &source {
                // Keep incompatible construction evidence visible to predicates;
                // composing its matrix must not erase a retained policy barrier.
                if !policy.accepts_retained_policy(image.data.policy) {
                    break;
                }
                crate::policy::check_curve_work()?;
                transform = image.data.transform.then(&transform);
                source = image.data.source.clone();
            }
            Ok(Self {
                data: crate::storage::share(BezierSimilarityPointData2 {
                    source,
                    transform,
                    policy: *policy,
                })?,
            })
        })
    }

    /// Recognize shared definitions or identical maps of a shared source under the same policy.
    pub(crate) fn shares_storage(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
            || (self.data.policy == other.data.policy
                && self.data.transform == other.data.transform
                && self.data.source.shares_storage(&other.data.source))
    }

    /// Add a world translation and carry both the local policy and the original image requirement.
    /// An incompatible policy or a refused image owner leaves the source unchanged.
    pub(super) fn translated(
        &self,
        delta_x: &Real,
        delta_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        policy.validate_retained_policy(self.data.policy)?;
        Self::from_retained_policy(
            self.data.source.clone(),
            self.data.transform.translated(delta_x, delta_y),
            &policy.retained_object_policy_with_dependencies([self.data.policy]),
        )
    }

    /// Materializes only the one-field point forms understood by existing
    /// point-incidence kernels.  The stored similarity carrier remains the
    /// published construction evidence; this exact affine image is temporary
    /// predicate input and never becomes APPROXIMATE_512 construction data.
    pub(super) fn predicate_point_evidence(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurvePoint2>>> {
        policy.validate_retained_policy(self.data.policy)?;
        decided!(self.consume_policy(policy), Ok);
        let source = match &self.data.source {
            CurvePoint2(CurvePointData2::Polynomial(_) | CurvePointData2::RationalImage(_)) => {
                return Ok(Classification::Decided(None));
            }
            CurvePoint2(CurvePointData2::Endpoint(endpoint)) => match endpoint.resolve(policy)? {
                Classification::Decided(Some(point)) => point,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            },
            source @ (CurvePoint2(CurvePointData2::Exact(_))
            | CurvePoint2(CurvePointData2::Algebraic(_))) => source.clone(),
            CurvePoint2(CurvePointData2::AnalyticParallel(point)) => {
                match point.predicate_point_evidence(policy)? {
                    Classification::Decided(Some(point)) => point,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            CurvePoint2(CurvePointData2::Similarity(point)) => {
                match point.predicate_point_evidence(policy)? {
                    Classification::Decided(Some(point)) => point,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
            | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)) => {
                return Ok(Classification::Decided(None));
            }
        };
        let (m00, m01, m10, m11, tx, ty) = self.data.transform.affine_components();
        Ok(
            match BezierAlgebraicChord2::affine_transformed_endpoint(
                &source, m00, m01, m10, m11, tx, ty, None, None, policy,
            )? {
                Classification::Decided(
                    point @ (CurvePoint2(CurvePointData2::Exact(_))
                    | CurvePoint2(CurvePointData2::Algebraic(_))),
                ) => Classification::Decided(Some(point)),
                Classification::Decided(_) => Classification::Decided(None),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Enclose the image of the source box after the requested refinement, allowing source-field promotion.
    pub(crate) fn conservative_bounds_refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        self.conservative_bounds_refined_impl(refinement_steps, policy, false)
    }

    /// Enclose the same image using only locally available source bounds.
    pub(super) fn conservative_local_bounds_refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        self.conservative_bounds_refined_impl(refinement_steps, policy, true)
    }

    /// Map all four corners of the source enclosure and take their axis-aligned hull.
    /// A refused image corner stops the query before any box can be returned.
    fn conservative_bounds_refined_impl(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
        local_only: bool,
    ) -> Classification<Aabb2> {
        if let Classification::Uncertain(reason) = self.consume_policy(policy) {
            return Classification::Uncertain(reason);
        }
        let source = match if local_only {
            algebraic_chord_endpoint_local_bounds_refined(
                &self.data.source,
                refinement_steps,
                policy,
            )
        } else {
            algebraic_chord_endpoint_bounds_refined(&self.data.source, refinement_steps, policy)
        } {
            Classification::Decided(bounds) => bounds,
            Classification::Uncertain(reason) => {
                return Classification::Uncertain(reason);
            }
        };
        let corner = |x, y| {
            let [x, y] = self.data.transform.transform_point_coordinates(x, y);
            Aabb2::bound_point(x, y)
        };
        let corners = [
            decided!(corner(source.min_x(), source.min_y())),
            decided!(corner(source.min_x(), source.max_y())),
            decided!(corner(source.max_x(), source.min_y())),
            decided!(corner(source.max_x(), source.max_y())),
        ];
        Aabb2::from_points(corners.iter())
    }

    /// Equal similarities are injective. Compare their sources only
    /// after consuming both image policies, even on a storage hit.
    /// For a mapped polynomial try the coordinate proof before bounded
    /// refinement. Only a geometric decline permits that fallback.
    pub(crate) fn same_point_evidence(
        &self,
        other: &CurvePoint2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        if let Classification::Uncertain(reason) = self.consume_policy(policy) {
            return Classification::Uncertain(reason);
        }
        if let CurvePoint2(CurvePointData2::Similarity(other)) = other
            && self.data.transform == other.data.transform
        {
            decided!(other.consume_policy(policy));
            if self.shares_storage(other) {
                return Classification::Decided(true);
            }
            return self.data.source.same_point(&other.data.source, policy);
        }
        if matches!(self.data.source.0, CurvePointData2::Polynomial(_)) {
            let equality =
                CurvePoint2::from(self.clone()).same_point_by_coordinate_evidence(other, policy);
            if let Some(equal) = decided!(crate::policy::optional_predicate(equality)) {
                return Classification::Decided(equal);
            }
        }
        retained_point_evidence_equality_by_refinement(
            &CurvePoint2::from(self.clone()),
            other,
            policy,
        )
    }
}

#[cfg(test)]
/// Check the lower-level field importers used by circle and chord incidence.
mod tests {
    use super::*;

    /// Import the image of (2, 3) translated by (1, −1) into each exact
    /// predicate representation and check its inherited receipt independently.
    #[test]
    fn similarity_field_imports_consume_the_image_policy() {
        let policy = CurveContext::APPROXIMATE_512;
        let transform = Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            1.into(),
            (-1).into(),
        )
        .unwrap();
        let point = crate::provisional(|| {
            policy.observe_approximate_512();
            CurvePoint2::from(
                BezierSimilarityPoint2::new(pt!(2, 3).into(), transform, &policy).unwrap(),
            )
        })
        .into_unverified();
        let represented =
            crate::provisional(|| represented_point_evidence_coordinates(&point, &policy).unwrap());
        assert_eq!(
            represented.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        let Classification::Decided(coordinates) = represented.into_unverified() else {
            panic!("the translated rational point has represented coordinates");
        };
        assert_eq!(
            coordinates,
            [3, 2].map(|n| AlgebraicRootRepresentation::from_exact_value(&Real::from(n)).unwrap())
        );
        let projected =
            crate::provisional(|| recursive_projective_point_source(&point, &policy).unwrap());
        assert_eq!(
            projected.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert!(
            matches!(projected.into_unverified(), Classification::Decided(Some(BezierRecursiveProjectivePointSource2::Exact(p))) if p == pt!(3, 2))
        );
        let weight = crate::provisional(|| {
            recursive_projective_evidence_denominator_sign(&point, &policy).unwrap()
        });
        assert_eq!(
            weight.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(
            weight.into_unverified(),
            Classification::Decided(RealSign::Positive)
        );
    }

    /// Reflect the selected graph y=x across the y axis. A refused
    /// second endpoint must discard the first image without disturbing
    /// either source endpoint or the traversal used on retry.
    #[test]
    fn polynomial_endpoint_image_retry() {
        use crate::test_support::{assert_same_point, assert_storage_blocker, polynomial_diagonal};
        let curve = polynomial_diagonal();
        let reflect = Similarity2::try_from_real_affine(
            (-1).into(),
            0.into(),
            0.into(),
            1.into(),
            0.into(),
            0.into(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let transform = || curve.transform_similarity_with_policy(&reflect, &policy);
            for skip in 0..2 {
                assert_storage_blocker(
                    crate::storage::interrupt_owner::<BezierSimilarityPointData2, _>(
                        skip, None, transform,
                    ),
                    crate::CurveOperation2::Transformation,
                );
                let image = transform().unwrap().into_value();
                assert_same_point(&image.start(), &pt!(1, -1).into(), &policy);
                assert_same_point(&image.end(), &pt!(-1, 1).into(), &policy);
                let original = image
                    .transform_similarity_with_policy(&reflect, &policy)
                    .unwrap()
                    .into_value();
                assert_same_point(&original.start(), &curve.start(), &policy);
                assert_same_point(&original.end(), &curve.end(), &policy);
            }
        }
    }
    /// Translate the source by (1,−1), retaining the supplied replay requirement.
    fn moved(source: CurvePoint2, policy: &CurveContext) -> BezierSimilarityPoint2 {
        BezierSimilarityPoint2::from_retained_policy(source, translation(), policy).unwrap()
    }

    /// Send the start of the selected diagonal (−1,−1) to (0,−2).
    fn translation() -> Similarity2 {
        Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            1.into(),
            (-1).into(),
        )
        .unwrap()
    }

    /// The same matrix allows comparison on the original points.
    /// Both image qualifications still contribute, even if the first
    /// point was built under strict policy and the second is qualified.
    #[test]
    fn equal_maps_consume_both_policies() {
        use crate::test_support::qualified_replay;
        let policy = CurveContext::APPROXIMATE_512;
        let a = moved(pt!(2, 3).into(), &CurveContext::STRICT);
        let b = moved(pt!(2, 3).into(), &policy);
        let first = CurvePoint2::from(a.clone());
        let second = CurvePoint2::from(b.clone());
        for (p, q) in [(&first, &second), (&second, &first)] {
            assert!(qualified_replay(|| Ok(p.same_point(q, &policy))));
        }
        assert!(qualified_replay(|| Ok(
            a.same_point_evidence(&second, &policy)
        )));
        assert!(qualified_replay(|| Ok(
            b.same_point_evidence(&first, &policy)
        )));
    }

    /// The coordinate pullback needs the rows for ax+by+c. A storage
    /// refusal is final even when enclosures would prove equality.
    #[test]
    fn polynomial_comparison_refusal() {
        use crate::test_support::polynomial_diagonal;
        let src = polynomial_diagonal().start();
        assert!(matches!(src.0, CurvePointData2::Polynomial(_)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let image = moved(src.clone(), &policy.strict_counterpart());
            let point = CurvePoint2::from(pt!(0, -2));
            let query = || image.same_point_evidence(&point, &policy);
            assert_eq!(
                crate::storage::refuse_workspace_for::<Vec<Real>, _>(2, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(
                crate::test_support::check_rational_dispatch((0, 24), query),
                Classification::Decided(true)
            );
        }
    }

    /// A cancelled composite image must leave its input available on retry.
    #[test]
    fn cancel_composite_image() {
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        let policy = CurveContext::STRICT;
        let first = moved(pt!(2, 3).into(), &policy);
        let make = || BezierSimilarityPoint2::new(first.clone().into(), translation(), &policy);
        let token = CancellationToken::new();
        let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert!(matches!(
                crate::storage::interrupt_owner::<BezierSimilarityPointData2, _>(
                    0,
                    Some(token.clone()),
                    make
                ),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ));
        });
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = make().unwrap();
        assert_eq!(retry.source().coordinates(), Some(&pt!(2, 3)));
        assert_eq!(
            pt!(2, 3)
                .transform_similarity(&retry.data.transform)
                .unwrap(),
            pt!(4, 1)
        );
    }
}
