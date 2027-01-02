//! Point and derivative evidence at a selected algebraic Bézier parameter.
//!
//! Splitting retains the source and parameter when de Casteljau subdivision cannot
//! express the restriction as a native subcurve. An endpoint image can store the
//! evaluated point and derivatives, or share a source from which traversal requests
//! the point and tangent independently. A rational source must establish that its
//! affine image exists at the selected parameter. Coordinate projections can remain
//! unavailable even when an exact source expression is retained.
//!
//! Work denial applies to cached images as well as fresh projections. Failed
//! attempts leave the selected source available for subsequent live requests.

use crate::policy::{classification_after_work, decided_after_work, poll_work};
use std::sync::OnceLock;
use triomphe::Arc;

use crate::{
    BezierAlgebraicParameter2, BezierSubcurve2, Classification, CubicBezier2, CurveContext,
    CurveResult, QuadraticBezier2, RationalBezierAlgebraicPointImage2,
    RationalBezierAlgebraicTangentImage2, RationalQuadraticBezier2,
};

/// Exact point and tangent images for one algebraic split endpoint.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicEndpointImage2 {
    /// Shared construction record and successful lazy projections.
    data: Arc<BezierAlgebraicEndpointImageData>,
}

/// Storage for one endpoint in its original parameter chart.
#[derive(Clone, Debug)]
enum BezierAlgebraicEndpointImageData {
    /// Evaluated images from one source, including its available higher derivatives.
    Materialized {
        /// Root selecting the evaluation site.
        parameter: BezierAlgebraicParameter2,
        /// Affine image of the selected parameter.
        point: RationalBezierAlgebraicPointImage2,
        /// Velocity in the source chart.
        tangent: RationalBezierAlgebraicTangentImage2,
        /// Source acceleration, when constructed.
        second_derivative: Option<RationalBezierAlgebraicTangentImage2>,
        /// Third parameter derivative, when constructed.
        third_derivative: Option<RationalBezierAlgebraicTangentImage2>,
    },
    /// Owned source and independent caches for position and velocity.
    LazyFirstOrder {
        /// Root used for both first-order requests.
        parameter: BezierAlgebraicParameter2,
        /// Curve evaluated in its retained chart, including its denominator guards.
        curve: Box<BezierSubcurve2>,
        /// Policy captured when the source was retained.
        policy: CurveContext,
        /// Published finite point image. A failed request leaves the cell empty.
        point: OnceLock<RationalBezierAlgebraicPointImage2>,
        /// Published derivative image, requested independently of the point.
        tangent: OnceLock<RationalBezierAlgebraicTangentImage2>,
    },
}

impl PartialEq for BezierAlgebraicEndpointImage2 {
    /// Recognize a shared record immediately. Independent records require matching
    /// first-order images and the same optional higher derivatives.
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
            || (matches!(
                self.same_first_order_images(other),
                Ok(Classification::Decided(true))
            ) && self.second_derivative() == other.second_derivative()
                && self.third_derivative() == other.third_derivative())
    }
}

impl BezierAlgebraicEndpointImage2 {
    /// Give the completed record one shared owner. A storage refusal or
    /// cancellation drops the record, including any source box and images.
    fn share(data: BezierAlgebraicEndpointImageData) -> Classification<Self> {
        Classification::from(crate::storage::proof_owner(data)).map(|data| Self { data })
    }

    /// Construct the point and available derivatives eagerly on the selected source.
    /// Propagate its construction errors and undecided evaluations.
    pub fn from_source_curve(
        source_curve: &BezierSubcurve2,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match source_curve {
            BezierSubcurve2::Quadratic(curve) => Self::quadratic(curve, parameter, policy),
            BezierSubcurve2::Cubic(curve) => Self::cubic(curve, parameter, policy),
            BezierSubcurve2::RationalQuadratic(curve) => {
                Self::rational_quadratic(curve, parameter, policy)
            }
            BezierSubcurve2::Rational(curve) => Self::rational(curve, parameter, policy),
        }
    }

    /// Retain the source, selected parameter and policy for independent point and
    /// tangent requests. Splitting and region transforms can carry this record
    /// before proving that either affine image exists. Higher derivative accessors
    /// remain empty on this form. Neither the source box nor its shared
    /// owner can be omitted on refusal.
    pub(crate) fn from_source_curve_first_order(
        source_curve: &BezierSubcurve2,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> Classification<Self> {
        decided!(poll_work());
        let curve = decided!(classification_after_work(crate::storage::boxed(
            source_curve.clone()
        )));
        Self::share(BezierAlgebraicEndpointImageData::LazyFirstOrder {
            parameter: parameter.clone(),
            curve,
            policy: *policy,
            point: OnceLock::new(),
            tangent: OnceLock::new(),
        })
    }

    /// Build a restriction or transformed endpoint in the source chart.
    /// Only a scalar parameter needs no record. A refused selection must
    /// stop construction even if the opposite endpoint is already complete.
    pub(crate) fn for_boundary(
        source: &BezierSubcurve2,
        boundary: &crate::BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Option<Self>> {
        match boundary {
            crate::BezierParameter2::Exact(_) => crate::policy::check_curve_work().map(|()| None),
            crate::BezierParameter2::Algebraic(root) => crate::storage::require_slots(
                Self::from_source_curve_first_order(source, root, policy),
            )
            .map(Some),
        }
    }

    /// Evaluate the point, velocity and acceleration of the quadratic at the selected root.
    pub fn quadratic(
        curve: &QuadraticBezier2,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(poll_work(), Ok);
        let point = decided!(curve.point_at_algebraic_parameter(parameter, policy)?, Ok);
        let tangent = decided!(curve.tangent_at_algebraic_parameter(parameter, policy)?, Ok);
        let second_derivative = decided!(
            curve.second_derivative_at_algebraic_parameter(parameter, policy)?,
            Ok
        );
        Ok(Self::share(
            BezierAlgebraicEndpointImageData::Materialized {
                parameter: parameter.clone(),
                point,
                tangent,
                second_derivative: Some(second_derivative),
                third_derivative: None,
            },
        ))
    }

    /// Evaluate the cubic through its third parameter derivative at the selected root.
    pub fn cubic(
        curve: &CubicBezier2,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(poll_work(), Ok);
        let point = decided!(curve.point_at_algebraic_parameter(parameter, policy)?, Ok);
        let tangent = decided!(curve.tangent_at_algebraic_parameter(parameter, policy)?, Ok);
        let second_derivative = decided!(
            curve.second_derivative_at_algebraic_parameter(parameter, policy)?,
            Ok
        );
        let third_derivative = decided!(
            curve.third_derivative_at_algebraic_parameter(parameter, policy)?,
            Ok
        );
        Ok(Self::share(
            BezierAlgebraicEndpointImageData::Materialized {
                parameter: parameter.clone(),
                point,
                tangent,
                second_derivative: Some(second_derivative),
                third_derivative: Some(third_derivative),
            },
        ))
    }

    /// Evaluate the finite conic point and its first three parameter derivatives.
    /// A blocked affine evaluation or derivative prevents construction.
    pub fn rational_quadratic(
        curve: &RationalQuadraticBezier2,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(poll_work(), Ok);
        let point = decided!(curve.point_at_algebraic_parameter(parameter, policy)?, Ok);
        let mut derivatives =
            match curve.derivatives_at_algebraic_parameter(parameter, 3, policy)? {
                Classification::Decided(images) => images.into_iter(),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
        let tangent = derivatives
            .next()
            .expect("three requested rational derivative images");
        let second_derivative = derivatives.next();
        let third_derivative = derivatives.next();
        Ok(Self::share(
            BezierAlgebraicEndpointImageData::Materialized {
                parameter: parameter.clone(),
                point,
                tangent,
                second_derivative,
                third_derivative,
            },
        ))
    }

    /// Evaluate the rational span at the selected root and request three derivatives
    /// in one batch. Propagate affine-domain and derivative blockers.
    pub fn rational(
        curve: &crate::RationalBezier2,
        parameter: &BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(poll_work(), Ok);
        let point = decided!(curve.point_at_algebraic_parameter(parameter, policy)?, Ok);
        let mut derivatives =
            match curve.derivatives_at_algebraic_parameter(parameter, 3, policy)? {
                Classification::Decided(images) => images.into_iter(),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
        let tangent = derivatives
            .next()
            .expect("three requested rational derivative images");
        let second_derivative = derivatives.next();
        let third_derivative = derivatives.next();
        Ok(Self::share(
            BezierAlgebraicEndpointImageData::Materialized {
                parameter: parameter.clone(),
                point,
                tangent,
                second_derivative,
                third_derivative,
            },
        ))
    }

    /// Returns the algebraic Bezier parameter at this endpoint.
    pub fn parameter(&self) -> &BezierAlgebraicParameter2 {
        match self.data.as_ref() {
            BezierAlgebraicEndpointImageData::Materialized { parameter, .. }
            | BezierAlgebraicEndpointImageData::LazyFirstOrder { parameter, .. } => parameter,
        }
    }

    /// Returns retained exact second-derivative evidence, including a source
    /// expression whose coordinate roots have not been materialized.
    pub fn second_derivative(&self) -> Option<&RationalBezierAlgebraicTangentImage2> {
        match self.data.as_ref() {
            BezierAlgebraicEndpointImageData::Materialized {
                second_derivative, ..
            } => second_derivative.as_ref(),
            BezierAlgebraicEndpointImageData::LazyFirstOrder { .. } => None,
        }
    }

    /// Returns retained exact third-derivative evidence, including a source
    /// expression whose coordinate roots have not been materialized.
    pub fn third_derivative(&self) -> Option<&RationalBezierAlgebraicTangentImage2> {
        match self.data.as_ref() {
            BezierAlgebraicEndpointImageData::Materialized {
                third_derivative, ..
            } => third_derivative.as_ref(),
            BezierAlgebraicEndpointImageData::LazyFirstOrder { .. } => None,
        }
    }

    /// Require the affine point before requesting the velocity. A projection
    /// refusal stops admission before a fresh source evaluation can retry it.
    pub(crate) fn check_first_order(&self) -> CurveResult<Classification<()>> {
        decided!(self.point()?, Ok);
        decided!(self.tangent()?, Ok);
        Ok(decided_after_work(()))
    }

    /// Test only whether both first-order images decided. Their coordinates
    /// may remain exact source expressions. Admission needs the typed result.
    #[cfg(test)]
    pub(crate) fn is_exact(&self) -> bool {
        matches!(self.check_first_order(), Ok(Classification::Decided(())))
    }

    /// Compare selected parameters, points and velocities in that order.
    /// Stop at the first missing proof, even for two copies of the same pole.
    fn same_first_order_images(&self, other: &Self) -> CurveResult<Classification<bool>> {
        let same = self.parameter() == other.parameter()
            && decided!(self.point()?, Ok) == decided!(other.point()?, Ok)
            && decided!(self.tangent()?, Ok) == decided!(other.tangent()?, Ok);
        Ok(decided_after_work(same))
    }

    /// Compare the retained images against the reconstructed source. Every
    /// higher derivative supplied by this endpoint must also match. Keep
    /// unavailable first-order evidence distinct from a proved mismatch.
    pub(crate) fn matches_required_source_evidence(
        &self,
        expected: &Self,
    ) -> CurveResult<Classification<bool>> {
        let matches = decided!(self.same_first_order_images(expected)?, Ok)
            && self
                .second_derivative()
                .is_none_or(|derivative| Some(derivative) == expected.second_derivative())
            && self
                .third_derivative()
                .is_none_or(|derivative| Some(derivative) == expected.third_derivative());
        Ok(decided_after_work(matches))
    }

    /// Identify the retained-source form even after either cache has been populated.
    pub(crate) fn is_lazy_first_order(&self) -> bool {
        matches!(
            self.data.as_ref(),
            BezierAlgebraicEndpointImageData::LazyFirstOrder { .. }
        )
    }

    /// Return the affine point, replaying a lazy source under its stored policy.
    /// Publish only a decided image. Uncertainty and construction errors remain
    /// available to the caller and permit a later retry.
    pub fn point(&self) -> CurveResult<Classification<&RationalBezierAlgebraicPointImage2>> {
        match self.data.as_ref() {
            BezierAlgebraicEndpointImageData::Materialized { point, .. } => {
                Ok(decided_after_work(point))
            }
            BezierAlgebraicEndpointImageData::LazyFirstOrder {
                parameter,
                curve,
                policy,
                point,
                ..
            } => {
                decided!(poll_work(), Ok);
                if let Some(image) = point.get() {
                    return Ok(decided_after_work(image));
                }
                let image = match curve.as_ref() {
                    BezierSubcurve2::Quadratic(curve) => {
                        curve.point_at_algebraic_parameter(parameter, policy)
                    }
                    BezierSubcurve2::Cubic(curve) => {
                        curve.point_at_algebraic_parameter(parameter, policy)
                    }
                    BezierSubcurve2::RationalQuadratic(curve) => {
                        curve.point_at_algebraic_parameter(parameter, policy)
                    }
                    BezierSubcurve2::Rational(curve) => {
                        curve.point_at_algebraic_parameter(parameter, policy)
                    }
                }?;
                Ok(classification_after_work(image).map(|image| {
                    // Selected-root refinement can make a later request
                    // decidable. Publish only a successful finite image.
                    let _ = point.set(image);
                    point
                        .get()
                        .expect("a successful endpoint image was published")
                }))
            }
        }
    }

    /// Return the velocity, replaying a lazy source under its stored policy.
    /// Rational spans request derivative order one. Successful lazy images are
    /// shared and a later request may retry unresolved evidence.
    pub fn tangent(&self) -> CurveResult<Classification<&RationalBezierAlgebraicTangentImage2>> {
        match self.data.as_ref() {
            BezierAlgebraicEndpointImageData::Materialized { tangent, .. } => {
                Ok(decided_after_work(tangent))
            }
            BezierAlgebraicEndpointImageData::LazyFirstOrder {
                parameter,
                curve,
                policy,
                tangent,
                ..
            } => {
                decided!(poll_work(), Ok);
                if let Some(image) = tangent.get() {
                    return Ok(decided_after_work(image));
                }
                let image = match curve.as_ref() {
                    BezierSubcurve2::Quadratic(curve) => {
                        curve.tangent_at_algebraic_parameter(parameter, policy)
                    }
                    BezierSubcurve2::Cubic(curve) => {
                        curve.tangent_at_algebraic_parameter(parameter, policy)
                    }
                    BezierSubcurve2::RationalQuadratic(curve) => curve
                        .derivatives_at_algebraic_parameter(parameter, 1, policy)
                        .map(|images| {
                            images.map(|mut images| {
                                images
                                    .pop()
                                    .expect("one requested rational derivative image")
                            })
                        }),
                    BezierSubcurve2::Rational(curve) => curve
                        .derivatives_at_algebraic_parameter(parameter, 1, policy)
                        .map(|images| {
                            images.map(|mut images| {
                                images
                                    .pop()
                                    .expect("one requested rational derivative image")
                            })
                        }),
                }?;
                Ok(classification_after_work(image).map(|image| {
                    let _ = tangent.set(image);
                    tangent
                        .get()
                        .expect("a successful endpoint tangent was published")
                }))
            }
        }
    }
}

#[cfg(test)]
/// Exercise selected derivative signs, finite affine domains and repeatable lazy failures.
mod tests {
    use super::*;
    use crate::{
        BezierAlgebraicImageStatus, BezierParameterInterval, BezierParameterPolynomial, Point2,
        RationalBezier2, Real, UncertaintyReason,
    };

    /// Check the first three derivatives of (πt³, 3t) at the selected positive root.
    #[test]
    fn retained_derivatives_replay_nonrational_source_signs() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = crate::tests::decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
                    &policy,
                )
                .unwrap(),
            );
            let interval = crate::tests::decided(
                BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                    .unwrap(),
            );
            let parameter = crate::tests::decided(
                BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                    .unwrap(),
            );
            let curve = CubicBezier2::new(
                Point2::from_values(0, 0),
                Point2::from_values(0, 1),
                Point2::from_values(0, 2),
                Point2::new(Real::pi(), Real::from(3)),
            );
            let endpoint = crate::tests::decided(
                BezierAlgebraicEndpointImage2::cubic(&curve, &parameter, &policy).unwrap(),
            );
            for (order, image) in [
                crate::tests::decided(endpoint.tangent().unwrap()),
                endpoint.second_derivative().unwrap(),
                endpoint.third_derivative().unwrap(),
            ]
            .into_iter()
            .enumerate()
            {
                // C(t) = (pi*t^3, 3t) at the positive root of 4t^3 - pi.
                if order == 0 {
                    assert_eq!(
                        image.status(),
                        BezierAlgebraicImageStatus::RetainedRationalExpression
                    );
                }
                assert_eq!(
                    image.coordinate_sign(true, &policy).unwrap(),
                    Classification::Decided(crate::RealSign::Positive)
                );
                assert_eq!(
                    image.coordinate_sign(false, &policy).unwrap(),
                    Classification::Decided(if order == 0 {
                        crate::RealSign::Positive
                    } else {
                        crate::RealSign::Zero
                    })
                );
            }
            assert!(endpoint.is_exact());
        }
    }

    /// Verify alternating derivative signs and shared parameter selection for a conic
    /// and its general rational representation.
    #[test]
    fn rational_endpoints_retain_nonrational_higher_derivatives() {
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = crate::tests::decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
                    &policy,
                )
                .unwrap(),
            );
            let interval = crate::tests::decided(
                BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                    .unwrap(),
            );
            let parameter = crate::tests::decided(
                BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                    .unwrap(),
            );
            // C=(1/(1+t),t/(1+t)). At the positive root of 4t^3-pi,
            // the kth x derivative is (-1)^k*k!/(1+t)^(k+1), and y=1-x.
            let conic = RationalQuadraticBezier2::try_new(
                Point2::from_values(1, 0),
                Point2::new(q(2, 3), q(1, 3)),
                Point2::new(q(1, 2), q(1, 2)),
                Real::one(),
                q(3, 2),
                Real::from(2),
            )
            .unwrap();
            let general = RationalBezier2::try_from(&conic).unwrap();
            for endpoint in [
                BezierAlgebraicEndpointImage2::rational_quadratic(&conic, &parameter, &policy),
                BezierAlgebraicEndpointImage2::rational(&general, &parameter, &policy),
            ] {
                let endpoint = crate::tests::decided(endpoint.unwrap());
                for (index, derivative) in [
                    crate::tests::decided(endpoint.tangent().unwrap()),
                    endpoint
                        .second_derivative()
                        .expect("exact second derivative"),
                    endpoint.third_derivative().expect("exact third derivative"),
                ]
                .into_iter()
                .enumerate()
                {
                    assert_eq!(
                        derivative.status(),
                        BezierAlgebraicImageStatus::RetainedRationalExpression
                    );
                    assert!(derivative.retained_parameter() == Some(&parameter));
                    for use_x in [true, false] {
                        let positive = (index % 2 == 1) == use_x;
                        assert_eq!(
                            derivative.coordinate_sign(use_x, &policy).unwrap(),
                            Classification::Decided(if positive {
                                crate::RealSign::Positive
                            } else {
                                crate::RealSign::Negative
                            })
                        );
                    }
                }
                assert!(endpoint.is_exact());
            }
        }
    }

    /// At the pole t=1/2, repeated requests and matching failures cannot certify
    /// either the affine position or its derivative.
    #[test]
    fn lazy_endpoint_images_preserve_affine_domain_blockers() {
        let conic = |height| {
            RationalQuadraticBezier2::try_new(
                Point2::from_values(0, 0),
                Point2::from_values(1, height),
                Point2::from_values(2, 0),
                Real::one(),
                -Real::one(),
                Real::one(),
            )
            .unwrap()
        };
        let sources = [
            BezierSubcurve2::RationalQuadratic(conic(1)),
            BezierSubcurve2::Rational(RationalBezier2::try_from(&conic(1)).unwrap()),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = crate::tests::decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![Real::from(-1), Real::from(2)],
                    &policy,
                )
                .unwrap(),
            );
            let interval = crate::tests::decided(
                BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                    .unwrap(),
            );
            let parameter = crate::tests::decided(
                BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, &policy)
                    .unwrap(),
            );
            for source in &sources {
                let endpoint = crate::test_support::decided(
                    BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                        source, &parameter, &policy,
                    ),
                );
                for _ in 0..2 {
                    assert!(matches!(
                        endpoint.point(),
                        Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                    ));
                    assert!(matches!(
                        endpoint.tangent(),
                        Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                    ));
                    assert!(!endpoint.is_exact());
                    let independent = crate::test_support::decided(
                        BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                            &BezierSubcurve2::RationalQuadratic(conic(2)),
                            &parameter,
                            &policy,
                        ),
                    );
                    assert_eq!(endpoint, endpoint.clone());
                    assert_ne!(endpoint, independent);
                    for other in [&endpoint, &independent] {
                        assert_eq!(
                            endpoint.matches_required_source_evidence(other),
                            Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                        );
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod work_tests;
