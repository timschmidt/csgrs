//! Exact incidence using an already retained circular support and chart.
use super::*;
use crate::policy::{classify_result_with_work, optional_predicate};

impl RationalBezier2 {
    /// Checks a claimed positive-radius circle on a freshly decoded homogeneous
    /// chart. Substitution clears the denominator symbolically, so an interior
    /// control at infinity requires no affine projection. Only a zero polynomial
    /// proves support. The identity supplies no tangent or parameter-frame proof.
    #[cfg(feature = "svg")]
    pub(crate) fn checked_circle_support(
        &self,
        center: Point2,
        radius_squared: Real,
    ) -> CurveResult<Classification<Option<crate::rational_bezier::CircularConic>>> {
        let policy = &CurveContext::STRICT;
        match real_sign(&radius_squared, policy) {
            Some(RealSign::Positive) => {}
            Some(_) => return Ok(Classification::Decided(None)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let (implicit, circle) =
            crate::rational_bezier::RationalQuadraticCircle2::support(center, radius_squared)?;
        let residual = decided!(
            substitute_implicit_conic(&implicit, self.homogeneous_power_basis()?,),
            Ok
        );
        for coefficient in residual {
            match is_zero(&coefficient, policy) {
                Some(true) => {}
                Some(false) => return Ok(Classification::Decided(None)),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        Ok(Classification::Decided(Some((implicit, circle))))
    }

    /// A local quadratic or the original quadratic of an elevated chart
    /// supplies a candidate frame. A circle equation alone allows retracing.
    fn has_circle_parameter_frame(&self) -> bool {
        self.degree() == 2
            || self
                .data
                .lineage
                .root
                .quadratic_conic_parameter_frame
                .get()
                .is_some()
    }

    /// A nonconstant quadratic on a positive-radius circle has a nondegenerate
    /// projective frame. Otherwise its image lies on a line and meets the
    /// circle only finitely often. Distinct endpoints also exclude a collapsed
    /// restriction of an elevated quadratic.
    fn circle_endpoints_are_distinct(&self, strict: &CurveContext) -> bool {
        is_zero(&self.start().distance_squared(self.end()), strict) == Some(false)
    }

    /// Different coordinate signs or unequal exact rationals prove the
    /// chart nonconstant without forming a squared distance. Lack of an
    /// immediate comparison leaves the strict proof available.
    fn circle_endpoints_immediately_distinct(&self) -> bool {
        let (a, b) = (self.start(), self.end());
        [(a.x(), b.x()), (a.y(), b.y())].into_iter().any(|(x, y)| {
            matches!((x.immediate_sign(), y.immediate_sign()), (Some(s), Some(t)) if s != t)
                || x.immediate_equality(y) == Some(false)
        })
    }

    /// Invert a known support point on a proved nonconstant quadratic chart.
    /// Endpoint equality suffices only after that injectivity proof. The
    /// projective inverse excludes parameters outside the local unit interval.
    fn unique_circle_parameter(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<Option<Real>> {
        if point == self.start() {
            return Classification::Decided(Some(Real::zero()));
        }
        if point == self.end() {
            return Classification::Decided(Some(Real::one()));
        }
        quadratic_conic_point_parameter(point, self, policy)
    }

    /// Recover every unit-chart visit to a point certified on the circular
    /// support. A higher-degree chart without an inverse frame can revisit
    /// even its endpoints. Solve both point equations in that case and for
    /// possible collapses. An entire fiber cannot supply a finite contact list.
    pub(crate) fn retained_circle_point_parameters(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        classify_result_with_work(|| {
            if self.has_circle_parameter_frame()
                && (self.circle_endpoints_immediately_distinct()
                    || self.circle_endpoints_are_distinct(&policy.strict_counterpart()))
            {
                return Ok(
                    match decided!(self.unique_circle_parameter(point, policy), Ok) {
                        Some(parameter) => {
                            crate::storage::singleton(BezierParameter2::Exact(parameter))
                        }
                        None => Classification::Decided(Vec::new()),
                    },
                );
            }
            if let Some(bounds) =
                decided!(optional_predicate(self.certified_bounds_classified()), Ok)
                && decided!(
                    optional_predicate(bounds.contains_point_with_policy(point, policy)),
                    Ok
                ) == Some(false)
            {
                return Ok(Classification::Decided(Vec::new()));
            }
            Ok(
                match self.point_incidence_on_range(
                    point,
                    &crate::CurveParameterRange2::unit(),
                    policy,
                )? {
                    Classification::Decided(RationalBezierPointIncidence2::Parameters(
                        parameters,
                    )) => Classification::Decided(parameters),
                    Classification::Decided(RationalBezierPointIncidence2::EntireCurve) => {
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            )
        })
    }

    /// Try the strict inverse inside a proved finite unit subrange. A geometric
    /// decline permits general incidence. A work or storage refusal terminates
    /// the query. Allocate a result slot only after the range admits the visit.
    pub(super) fn retained_circle_incidence_on_unit_subrange(
        &self,
        point: &Point2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RationalBezierPointIncidence2>>> {
        let Some(circle) = self.retained_circular_conic() else {
            return Ok(Classification::Decided(None));
        };
        if !self.has_circle_parameter_frame() {
            return Ok(Classification::Decided(None));
        }
        let strict = policy.strict_counterpart();
        let empty =
            || Classification::Decided(Some(RationalBezierPointIncidence2::Parameters(Vec::new())));
        match is_zero(
            &(point.distance_squared(&circle.center) - &circle.radius_squared),
            &strict,
        ) {
            Some(false) => return Ok(empty()),
            Some(true) => {}
            None => return Ok(Classification::Decided(None)),
        }
        if !self.circle_endpoints_are_distinct(&strict) {
            return Ok(Classification::Decided(None));
        }
        let Some(inverse) = decided!(
            optional_predicate(self.unique_circle_parameter(point, &strict)),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let Some(parameter) = inverse else {
            return Ok(empty());
        };
        let parameter = BezierParameter2::Exact(parameter);
        let domain = CurveParameterDomain2::new(range, None);
        let inside = domain.contains_finite_parameter(&parameter.clone().into(), &strict)?;
        Ok(match decided!(optional_predicate(inside), Ok) {
            Some(true) => crate::storage::singleton(parameter)
                .map(|visits| Some(RationalBezierPointIncidence2::Parameters(visits))),
            Some(false) => empty(),
            None => Classification::Decided(None),
        })
    }
}
