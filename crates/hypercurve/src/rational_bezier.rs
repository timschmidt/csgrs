//! Rational quadratic Bezier and conic primitives.
//!
//! Rational quadratics are the lowest-degree Bezier representation that can
//! carry non-parabolic conics exactly. The homogeneous evaluation below keeps
//! the polynomial numerator and weight denominator visible instead of
//! flattening to sampled chords, matching the exactness model's exact geometric computation
//! advice to preserve object structure until a certified predicate boundary;
//! The conic weight classifier follows the rational quadratic
//! treatment in the Bernstein and de Casteljau curve model.

use std::sync::Arc;

use hyperreal::{Real, RealSign, ZeroKnowledge};

use crate::bezier_topology::exact_line_contact_relation_from_bernstein_distances;
use crate::bezier_topology::polynomial_roots_in_unit_interval_with_endpoints;
use crate::classify::{classify_oriented_line, is_zero, orient2_real_expr, real_sign};
use crate::{
    Aabb2, Axis2, BezierLineContactRelation, Classification, CubicBezier2, CurveContext,
    CurveError, LineSeg2, LineSide, Point2, QuadraticBezier2, RationalBezier2, UncertaintyReason,
};
use hypersolve::exact_factor::quadratic_bernstein_to_power;

/// Weight-discriminant class of a rational quadratic Bézier segment.
/// For noncollinear controls with nonzero weights this identifies the family of the supporting conic.
/// Collinear or coincident controls can give a line or point image in any class.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RationalQuadraticConicKind {
    /// Negative discriminant. A nondegenerate support is an ellipse, possibly a circle.
    EllipseLike,
    /// Zero discriminant. A nondegenerate support is a parabola.
    Parabola,
    /// Positive discriminant. A nondegenerate support is a hyperbola.
    HyperbolaLike,
}

/// A rational quadratic Bezier segment with exact control points and weights.
#[derive(Clone, Debug)]
pub struct RationalQuadraticBezier2 {
    start: Point2,
    control: Point2,
    end: Point2,
    start_weight: Real,
    control_weight: Real,
    end_weight: Real,
    common_weight_sign: Option<RealSign>,
    implicit_quadratic_conic: Option<Arc<[Real; 6]>>,
    circular_conic: Option<Arc<RationalQuadraticCircle2>>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalQuadraticCircle2 {
    pub(crate) center: Point2,
    pub(crate) radius_squared: Real,
    pub(crate) tangent_contacts: Option<Arc<[RationalQuadraticCircleTangentContact2]>>,
}

/// Construction evidence for a tangent contact between a circular join and
/// an analytic parallel, initially at one endpoint of that join. The
/// corresponding circle-incidence eliminant has the represented parameter
/// as a root of multiplicity at least two. The certificate belongs to the
/// supporting circle and survives restriction and extension. Each current
/// conic chart must independently decide whether it contains the contact.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalQuadraticParallelCircleContact2 {
    pub(crate) parallel: crate::BezierParallel2,
    pub(crate) parameter: Real,
    pub(crate) point: Point2,
    pub(crate) eliminant_root_multiplicity: u8,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RationalQuadraticCircleTangentContact2 {
    Parallel(RationalQuadraticParallelCircleContact2),
    Line {
        line: LineSeg2,
        point: Point2,
    },
    /// A noncollapsed concentric image preserves tangent parallelism at the
    /// image of each original contact. It does not assert incidence with the
    /// original line or parallel, which generally remains at another distance.
    Concentric {
        source: Arc<RationalQuadraticCircle2>,
        scale: Real,
    },
}

impl RationalQuadraticCircle2 {
    pub(crate) fn parallel_tangent_contacts_for(
        &self,
        parallel: &crate::BezierParallel2,
        policy: &CurveContext,
    ) -> Vec<RationalQuadraticParallelCircleContact2> {
        let strict = policy.strict_counterpart();
        let policy = &strict;
        let Some(contacts) = self.tangent_contacts.as_deref() else {
            return Vec::new();
        };
        contacts
            .iter()
            .flat_map(|contact| match contact {
                RationalQuadraticCircleTangentContact2::Parallel(contact) => (contact.parallel
                    == *parallel)
                    .then(|| contact.clone())
                    .into_iter()
                    .collect(),
                RationalQuadraticCircleTangentContact2::Line { .. } => Vec::new(),
                RationalQuadraticCircleTangentContact2::Concentric { source, scale } => {
                    source
                        .tangent_contacts
                        .as_deref()
                        .into_iter()
                        .flatten()
                        .filter_map(|contact| {
                            let RationalQuadraticCircleTangentContact2::Parallel(contact) = contact
                            else {
                                return None;
                            };
                            if !parallel
                                .with_distance(Real::zero())
                                .shares_parameterized_curve_evidence(
                                    &contact.parallel.with_distance(Real::zero()),
                                )
                            {
                                return None;
                            }
                            let Classification::Decided((tx, ty)) = parallel
                                .source_tangent_at(&contact.parameter, policy)
                                .ok()?
                            else {
                                return None;
                            };
                            let (rx, ry) = source.center.delta_from(&contact.point);
                            let radius = source.radius_squared.clone().sqrt().ok()?;
                            let center_normal_distance =
                                match real_sign(&(&tx * ry - &ty * rx), policy)? {
                                    RealSign::Positive => radius,
                                    RealSign::Negative => -radius,
                                    RealSign::Zero => return None,
                                };
                            // C = P_q + delta N, so C+s(P_q-C) lies on
                            // P_(q+(1-s)delta). The unsquared normal-side sign above
                            // selects the same sheet; squaring alone is insufficient.
                            let distance = contact.parallel.distance()
                                + (Real::one() - scale) * center_normal_distance;
                            if crate::classify::compare_reals(
                                &distance,
                                parallel.distance(),
                                policy,
                            ) != Some(std::cmp::Ordering::Equal)
                            {
                                return None;
                            }
                            let (x, y) = contact.point.delta_from(&source.center);
                            Some(RationalQuadraticParallelCircleContact2 {
                                parallel: parallel.clone(),
                                parameter: contact.parameter.clone(),
                                point: source.center.translated(x * scale, y * scale),
                                eliminant_root_multiplicity: 2,
                            })
                        })
                        .collect()
                }
            })
            .collect()
    }

    /// The caller has certified that `scale` is nonzero. Keep one shared
    /// construction edge; repeated concentric maps compose their scales.
    pub(crate) fn concentric_image(self: &Arc<Self>, scale: &Real) -> Arc<Self> {
        if scale == &Real::one() {
            return Arc::clone(self);
        }
        let tangent_contacts = self.tangent_contacts.as_ref().map(|contacts| {
            let (source, scale) = match contacts.as_ref() {
                [
                    RationalQuadraticCircleTangentContact2::Concentric {
                        source,
                        scale: previous,
                    },
                ] => (Arc::clone(source), previous * scale),
                _ => (Arc::clone(self), scale.clone()),
            };
            Arc::from([RationalQuadraticCircleTangentContact2::Concentric { source, scale }])
        });
        Arc::new(Self {
            center: self.center.clone(),
            radius_squared: &self.radius_squared * scale * scale,
            tangent_contacts,
        })
    }

    pub(crate) fn has_parallel_tangent_direction_contact(
        &self,
        point: &crate::CurvePoint2,
        parallel: &crate::BezierParallel2,
        parameter: &crate::BezierParameter2,
        policy: &CurveContext,
    ) -> bool {
        let strict = policy.strict_counterpart();
        let policy = &strict;
        let Some(parameter) = parameter.scalar() else {
            return false;
        };
        let (source, scale) = match self.tangent_contacts.as_deref() {
            Some([RationalQuadraticCircleTangentContact2::Concentric { source, scale }]) => {
                (source.as_ref(), Some(scale))
            }
            _ => (self, None),
        };
        source.tangent_contacts.as_deref().is_some_and(|contacts| {
            contacts.iter().any(|contact| {
                let RationalQuadraticCircleTangentContact2::Parallel(contact) = contact else {
                    return false;
                };
                if !parallel
                    .with_distance(Real::zero())
                    .shares_parameterized_curve_evidence(
                        &contact.parallel.with_distance(Real::zero()),
                    )
                    || crate::classify::compare_reals(parameter, &contact.parameter, policy)
                        != Some(std::cmp::Ordering::Equal)
                {
                    return false;
                }
                let image = match scale {
                    Some(scale) => {
                        let (x, y) = contact.point.delta_from(&self.center);
                        self.center.translated(x * scale, y * scale)
                    }
                    None => contact.point.clone(),
                };
                point.same_point(&image.into(), policy) == Classification::Decided(true)
            })
        })
    }

    pub(crate) fn implicit_coefficients(&self) -> Arc<[Real; 6]> {
        let two = Real::from(2);
        Arc::new([
            Real::one(),
            Real::zero(),
            Real::one(),
            -(&two * self.center.x()),
            -(&two * self.center.y()),
            self.center.x() * self.center.x() + self.center.y() * self.center.y()
                - &self.radius_squared,
        ])
    }

    pub(crate) fn transform_similarity(
        &self,
        transform: &crate::Similarity2,
    ) -> crate::CurveResult<Self> {
        let tangent_contacts = self
            .tangent_contacts
            .as_ref()
            .map(|contacts| {
                contacts
                    .iter()
                    .map(|contact| {
                        Ok(match contact {
                            RationalQuadraticCircleTangentContact2::Line { line, point } => {
                                RationalQuadraticCircleTangentContact2::Line {
                                    line: line.transform_similarity(transform)?,
                                    point: transform.transform_point(point),
                                }
                            }
                            RationalQuadraticCircleTangentContact2::Parallel(contact) => {
                                RationalQuadraticCircleTangentContact2::Parallel(
                                    RationalQuadraticParallelCircleContact2 {
                                        parallel: contact
                                            .parallel
                                            .transform_similarity(transform)?,
                                        parameter: contact.parameter.clone(),
                                        point: transform.transform_point(&contact.point),
                                        eliminant_root_multiplicity: contact
                                            .eliminant_root_multiplicity,
                                    },
                                )
                            }
                            RationalQuadraticCircleTangentContact2::Concentric {
                                source,
                                scale,
                            } => RationalQuadraticCircleTangentContact2::Concentric {
                                source: Arc::new(source.transform_similarity(transform)?),
                                scale: scale.clone(),
                            },
                        })
                    })
                    .collect::<crate::CurveResult<Vec<_>>>()
                    .map(Arc::from)
            })
            .transpose()?;
        Ok(Self {
            center: transform.transform_point(&self.center),
            radius_squared: &self.radius_squared * transform.scale() * transform.scale(),
            tangent_contacts,
        })
    }
}

impl PartialEq for RationalQuadraticBezier2 {
    fn eq(&self, other: &Self) -> bool {
        self.start == other.start
            && self.control == other.control
            && self.end == other.end
            && self.start_weight == other.start_weight
            && self.control_weight == other.control_weight
            && self.end_weight == other.end_weight
    }
}

impl RationalQuadraticBezier2 {
    pub(crate) fn transform_similarity_with_retained_provenance(
        &self,
        transform: &crate::Similarity2,
    ) -> crate::CurveResult<Self> {
        let circle = self
            .circular_conic
            .as_ref()
            .map(|circle| circle.transform_similarity(transform).map(Arc::new))
            .transpose()?;
        Self::try_new_with_common_weight_sign_and_implicit_conic(
            transform.transform_point(&self.start),
            transform.transform_point(&self.control),
            transform.transform_point(&self.end),
            self.start_weight.clone(),
            self.control_weight.clone(),
            self.end_weight.clone(),
            self.common_weight_sign,
            circle.as_ref().map(|circle| circle.implicit_coefficients()),
            circle,
        )
    }

    /// Retains the three Cartesian controls and their homogeneous weights in Bernstein order.
    /// Returns [`CurveError::ZeroRationalBezierWeight`] if a weight is structurally known
    /// to be zero. Coincident controls and mixed weight signs are admitted. With mixed
    /// signs the denominator can vanish inside the chart.
    /// [`Self::point_at`] checks projection at the requested parameter.
    ///
    /// For weights (1, −1, 1) the denominator is (1 − 2t)². The weight discriminant
    /// is parabolic even though the midpoint has no finite Cartesian image.
    ///
    /// ```
    /// use hypercurve::{
    ///     ExactCurveError, Point2, RationalQuadraticBezier2, RationalQuadraticConicKind,
    ///     Real, UncertaintyReason,
    /// };
    ///
    /// let curve = RationalQuadraticBezier2::try_new(
    ///     Point2::from_values(0, 0), Point2::from_values(1, 1), Point2::from_values(2, 0),
    ///     1.into(), (-1).into(), 1.into(),
    /// ).unwrap();
    /// assert_eq!(curve.conic_kind().unwrap(), RationalQuadraticConicKind::Parabola);
    /// let half = (Real::one() / Real::from(2)).unwrap();
    /// assert!(matches!(curve.point_at(half), Err(ExactCurveError::Blocked(blocker))
    ///     if blocker.reason() == UncertaintyReason::Boundary));
    /// ```
    pub fn try_new(
        start: Point2,
        control: Point2,
        end: Point2,
        start_weight: Real,
        control_weight: Real,
        end_weight: Real,
    ) -> Result<Self, CurveError> {
        Self::try_new_with_common_weight_sign_and_implicit_conic(
            start,
            control,
            end,
            start_weight,
            control_weight,
            end_weight,
            None,
            None,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn try_new_with_common_weight_sign_and_implicit_conic(
        start: Point2,
        control: Point2,
        end: Point2,
        start_weight: Real,
        control_weight: Real,
        end_weight: Real,
        retained_common_weight_sign: Option<RealSign>,
        implicit_quadratic_conic: Option<Arc<[Real; 6]>>,
        circular_conic: Option<Arc<RationalQuadraticCircle2>>,
    ) -> Result<Self, CurveError> {
        if [
            start_weight.zero_status(),
            control_weight.zero_status(),
            end_weight.zero_status(),
        ]
        .contains(&ZeroKnowledge::Zero)
        {
            return Err(CurveError::ZeroRationalBezierWeight);
        }
        let classified_common_weight_sign = common_weight_sign_for_values(
            [&start_weight, &control_weight, &end_weight],
            &CurveContext::STRICT,
        );
        debug_assert!(
            classified_common_weight_sign.is_none()
                || retained_common_weight_sign.is_none()
                || classified_common_weight_sign == retained_common_weight_sign,
            "retained rational weight sign contradicts classified weights"
        );
        Ok(Self {
            start,
            control,
            end,
            start_weight,
            control_weight,
            end_weight,
            common_weight_sign: classified_common_weight_sign.or(retained_common_weight_sign),
            implicit_quadratic_conic,
            circular_conic,
        })
    }

    /// Replaces the endpoint controls with equal-valued representations,
    /// keeping the weights, interior control and retained conic evidence.
    /// The caller certifies that each new point equals the old one.
    pub(crate) fn with_equal_endpoints(&self, start: Point2, end: Point2) -> Self {
        Self {
            start,
            end,
            ..self.clone()
        }
    }

    pub(crate) fn retained_implicit_quadratic_conic(&self) -> Option<&Arc<[Real; 6]>> {
        self.implicit_quadratic_conic.as_ref()
    }

    pub(crate) fn retained_circular_conic(&self) -> Option<&Arc<RationalQuadraticCircle2>> {
        self.circular_conic.as_ref()
    }

    /// Re-establishes a replayed circle certificate from the curve itself.
    ///
    /// The homogeneous parameterization lies on the circle iff
    /// `|X - c W|^2 - r^2 W^2` vanishes identically. With
    /// `G_ij = w_i w_j ((P_i - c) . (P_j - c) - r^2)`, its degree-four
    /// Bernstein coefficients are proportional to `G_00`, `G_01`,
    /// `G_02 + 2 G_11`, `G_12` and `G_22`. `Decided(None)` refutes the
    /// certificate. Tangent contacts are construction evidence that this
    /// identity does not re-establish, so none are attached.
    #[cfg(feature = "svg")]
    pub(crate) fn with_checked_circle_certificate(
        &self,
        center: Point2,
        radius_squared: Real,
        policy: &CurveContext,
    ) -> Classification<Option<Self>> {
        match real_sign(&radius_squared, policy) {
            Some(RealSign::Positive) => {}
            Some(_) => return Classification::Decided(None),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
        let controls = [
            (&self.start, &self.start_weight),
            (&self.control, &self.control_weight),
            (&self.end, &self.end_weight),
        ];
        let g = |i: usize, j: usize| {
            let ((first, first_weight), (second, second_weight)) = (controls[i], controls[j]);
            let dot = (first.x() - center.x()) * (second.x() - center.x())
                + (first.y() - center.y()) * (second.y() - center.y());
            first_weight * second_weight * (dot - &radius_squared)
        };
        let coefficients = [
            g(0, 0),
            g(0, 1),
            g(0, 2) + Real::from(2) * g(1, 1),
            g(1, 2),
            g(2, 2),
        ];
        for coefficient in &coefficients {
            match is_zero(coefficient, policy) {
                Some(true) => {}
                Some(false) => return Classification::Decided(None),
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            }
        }
        let circle = Arc::new(RationalQuadraticCircle2 {
            center,
            radius_squared,
            tangent_contacts: None,
        });
        Classification::Decided(Some(self.clone().with_retained_conic_provenance(
            Some(circle.implicit_coefficients()),
            Some(circle),
        )))
    }

    pub(crate) fn with_retained_conic_provenance(
        mut self,
        implicit_quadratic_conic: Option<Arc<[Real; 6]>>,
        circular_conic: Option<Arc<RationalQuadraticCircle2>>,
    ) -> Self {
        self.implicit_quadratic_conic = implicit_quadratic_conic;
        self.circular_conic = circular_conic;
        self
    }

    /// Constructs the common conic form with endpoint weights equal to one.
    pub fn try_unit_end_weights(
        start: Point2,
        control: Point2,
        end: Point2,
        control_weight: Real,
    ) -> Result<Self, CurveError> {
        Self::try_new(
            start,
            control,
            end,
            Real::one(),
            control_weight,
            Real::one(),
        )
    }

    /// Returns the start point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Returns the interior control point.
    pub const fn control(&self) -> &Point2 {
        &self.control
    }

    /// Returns the end point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Returns the start weight.
    pub const fn start_weight(&self) -> &Real {
        &self.start_weight
    }

    /// Returns the interior control weight.
    pub const fn control_weight(&self) -> &Real {
        &self.control_weight
    }

    /// Returns the end weight.
    pub const fn end_weight(&self) -> &Real {
        &self.end_weight
    }

    /// Returns the control points in polynomial order.
    pub fn control_points(&self) -> [&Point2; 3] {
        [&self.start, &self.control, &self.end]
    }

    /// Returns the weights in polynomial order.
    pub fn weights(&self) -> [&Real; 3] {
        [&self.start_weight, &self.control_weight, &self.end_weight]
    }

    pub(crate) fn common_nonzero_weight_sign(&self, policy: &CurveContext) -> Option<RealSign> {
        self.common_weight_sign
            .or_else(|| common_weight_sign_for_values(self.weights(), policy))
    }

    /// Evaluates the rational segment at affine parameter `t`.
    ///
    /// The homogeneous numerator and denominator use the same power basis for
    /// rational and arbitrary exact parameters. A zero denominator is a
    /// projective boundary, so this API returns explicit uncertainty instead
    /// of inventing an affine point.
    pub fn point_at(&self, t: Real) -> crate::ExactCurveResult<Point2> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Evaluation,
            crate::CurveFamily2::RationalQuadraticBezier,
            self.point_at_with_policy(t, &crate::policy::principal_context()),
        )
    }

    /// [`Self::point_at`] under an explicit predicate policy.
    pub(crate) fn point_at_with_policy(
        &self,
        t: Real,
        policy: &CurveContext,
    ) -> Classification<Point2> {
        let endpoint = match t.exact_rational_ref() {
            Some(t) if t.is_zero() => Some((&self.start, &self.start_weight)),
            Some(t) if t.is_one() => Some((&self.end, &self.end_weight)),
            _ => None,
        };
        if let Some((point, weight)) = endpoint {
            return match is_zero(weight, policy) {
                Some(false) => Classification::Decided(point.clone()),
                Some(true) => Classification::Uncertain(UncertaintyReason::Boundary),
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            };
        }
        // In Q(w), with w^2 rational, conjugation keeps a rational parameter's
        // coordinates linear in w. Outside this field use the shared power
        // basis: unrestricted conjugation expands equivalent exact expressions
        // that their retained coordinate images cannot necessarily identify.
        if t.exact_rational_ref().is_some()
            && self.start_weight == Real::one()
            && self.end_weight == Real::one()
            && self.control_weight.exact_rational_ref().is_none()
            && self.control_points().iter().all(|point| {
                point.x().exact_rational_ref().is_some() && point.y().exact_rational_ref().is_some()
            })
        {
            let weight_squared = &self.control_weight * &self.control_weight;
            if weight_squared.exact_rational_ref().is_some()
                && let Some(point) = self.point_at_quadratic_weight(&t, &weight_squared)
            {
                return Classification::Decided(point);
            }
        }
        let denominator = self.denominator_at(&t);
        crate::rational_bezier_general::project_homogeneous(
            &denominator,
            || {
                [
                    evaluate_quadratic_power_basis(
                        self.weighted_coordinate_power_basis(Axis2::X),
                        &t,
                    ),
                    evaluate_quadratic_power_basis(
                        self.weighted_coordinate_power_basis(Axis2::Y),
                        &t,
                    ),
                ]
            },
            policy,
        )
    }

    fn point_at_quadratic_weight(&self, t: &Real, weight_squared: &Real) -> Option<Point2> {
        let one_minus_t = Real::one() - t;
        let u_squared = &one_minus_t * &one_minus_t;
        let t_squared = t * t;
        let unweighted = &u_squared + &t_squared;
        let middle_basis = Real::from(2_i8) * &one_minus_t * t;
        let conjugate_denominator =
            (&unweighted * &unweighted) - (&middle_basis * &middle_basis * weight_squared);
        if conjugate_denominator.zero_status() != ZeroKnowledge::NonZero {
            return None;
        }

        let coordinate = |start: &Real, control: &Real, end: &Real| {
            let unweighted_numerator = (&u_squared * start) + (&t_squared * end);
            let weighted_control = &middle_basis * control;
            let rational_part = (&unweighted_numerator * &unweighted)
                - (&weighted_control * &middle_basis * weight_squared);
            let radical_part = ((&weighted_control * &unweighted)
                - (&unweighted_numerator * &middle_basis))
                * &self.control_weight;
            ((rational_part + radical_part) / &conjugate_denominator).ok()
        };
        Some(Point2::new(
            coordinate(self.start.x(), self.control.x(), self.end.x())?,
            coordinate(self.start.y(), self.control.y(), self.end.y())?,
        ))
    }

    /// Classifies whether `point` equals this conic at parameter `t`.
    ///
    /// This is a parameterized predicate rather than an existential conic
    /// solve. It first evaluates the homogeneous rational point, then certifies
    /// affine equality through the active curve policy. Returning uncertainty
    /// at denominator boundaries keeps projective singularities explicit in
    /// the style advocated by the exactness model's exact geometric computation model.
    pub fn contains_point_at_parameter(
        &self,
        point: &Point2,
        t: Real,
    ) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::RationalQuadraticBezier,
            self.contains_point_at_parameter_with_policy(
                point,
                t,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::contains_point_at_parameter`] under an explicit predicate policy.
    pub(crate) fn contains_point_at_parameter_with_policy(
        &self,
        point: &Point2,
        t: Real,
        policy: &CurveContext,
    ) -> Classification<bool> {
        let curve_point = decided!(self.point_at_with_policy(t, policy));
        is_zero(&curve_point.distance_squared(point), policy)
            .map(Classification::Decided)
            .unwrap_or(Classification::Uncertain(UncertaintyReason::RealSign))
    }

    /// Returns all certified affine parameters where `point` lies on this conic.
    ///
    /// This is the existential point-on-conic solver for rational quadratics.
    /// Each coordinate equation is kept in homogeneous form as
    /// `N_axis(t) - point_axis * D(t) = 0`, so the rational structure is
    /// preserved until exact candidate parameters are certified by
    /// re-evaluating the conic. That follows the exactness model's requirement to keep exact
    /// geometric objects explicit until a predicate boundary. The weighted Bernstein numerator/denominator identities follow
    /// the rational Bezier treatment in the Bernstein and de Casteljau curve model.
    pub fn parameters_for_point(&self, point: &Point2) -> crate::ExactCurveResult<Vec<Real>> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::RationalQuadraticBezier,
            self.parameters_for_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::parameters_for_point`] under an explicit predicate policy.
    pub(crate) fn parameters_for_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        rational_parameters_for_point(self, point, policy)
    }

    /// Classifies whether `point` lies anywhere on this finite conic segment.
    ///
    /// Denominator boundaries are reported as uncertainty instead of being
    /// projected into affine space. Use [`Self::parameters_for_point`] when the
    /// certified parameters themselves are needed by downstream topology.
    pub fn contains_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::RationalQuadraticBezier,
            self.contains_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::contains_point`] under an explicit predicate policy.
    pub(crate) fn contains_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        self.parameters_for_point_with_policy(point, policy)
            .map(|parameters| !parameters.is_empty())
    }

    /// Classifies exact conic/supporting-line contacts as crossings or tangencies.
    ///
    /// The signed affine line predicate for a rational quadratic is the
    /// weighted Bernstein numerator `sum B_i(t) w_i orient(line, P_i)`. A root
    /// becomes a finite conic contact only when the homogeneous denominator is
    /// certified nonzero at the same parameter; denominator zeros remain
    /// explicit projective-boundary uncertainty. Contacts retain represented or
    /// algebraically isolated parameters and are labelled from exact root
    /// multiplicity parity. This follows
    /// the exactness model's exact geometric computation boundary. The
    /// rational Bezier numerator/denominator identities are from the Bernstein and de Casteljau curve model.
    pub(crate) fn relation_to_line_with_contacts(
        &self,
        line: &LineSeg2,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        if let (Some(implicit_conic), Some(circular_conic)) = (
            self.retained_implicit_quadratic_conic(),
            self.retained_circular_conic(),
        ) {
            let promoted = RationalBezier2::try_new(
                self.control_points().into_iter().cloned().collect(),
                self.weights().into_iter().cloned().collect(),
            )
            .map(|curve| {
                curve.with_implicit_quadratic_conic(
                    implicit_conic.clone(),
                    Some(circular_conic.clone()),
                )
            });
            return match promoted {
                Ok(promoted) => promoted.relation_to_line_with_contacts(line, policy),
                Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
            };
        }
        match self.weights_known_same_nonzero_sign(policy) {
            Some(true) => {}
            Some(false) => return Classification::Uncertain(UncertaintyReason::Boundary),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
        let weighted_distances = self.weighted_line_distances(line);
        if weighted_distances
            .iter()
            .all(|value| is_zero(value, policy) == Some(true))
        {
            return Classification::Decided(BezierLineContactRelation::OnSupportingLine);
        }
        for side in [LineSide::Left, LineSide::Right] {
            if self.control_points().iter().all(|point| {
                matches!(
                    classify_oriented_line(line.start(), line.end(), point, policy),
                    Classification::Decided(candidate) if candidate == side
                )
            }) {
                return Classification::Decided(BezierLineContactRelation::ControlHullDisjoint {
                    side,
                });
            }
        }
        exact_line_contact_relation_from_bernstein_distances(weighted_distances.to_vec(), policy)
    }

    /// Returns quotient-derivative roots that split this conic into monotone spans.
    ///
    /// For a rational coordinate `N(t) / D(t)`, extrema occur where
    /// `N'(t)D(t) - N(t)D'(t) = 0` and `D(t) != 0`. The cubic terms cancel for
    /// rational quadratics, leaving an exact quadratic root problem. This keeps
    /// the homogeneous numerator/denominator visible as recommended by the exactness model
    ///, and follows the rational Bezier derivative identity in the Bernstein curve model
    ///.
    pub fn axis_monotone_parameters(&self, axis: Axis2) -> crate::ExactCurveResult<Vec<Real>> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::RationalQuadraticBezier,
            self.axis_monotone_parameters_with_policy(axis, &crate::policy::principal_context()),
        )
    }

    /// [`Self::axis_monotone_parameters`] under an explicit predicate policy.
    pub(crate) fn axis_monotone_parameters_with_policy(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        let weight_products = self.derivative_weight_products();
        let denominator = self.weight_power_basis();
        self.axis_monotone_parameters_with_basis(axis, &weight_products, &denominator, policy)
    }

    fn axis_monotone_parameters_with_basis(
        &self,
        axis: Axis2,
        weight_products: &(Real, Real, Real),
        denominator: &[Real; 3],
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        // After removing the irrelevant common factor two, the quotient
        // derivative has these quadratic Bernstein controls:
        //
        //   w0 w1 (p1 - p0), w0 w2 (p2 - p0), w1 w2 (p2 - p1).
        //
        // Forming them directly avoids separately expanding N, D, N', and D'
        // and then cancelling their cubic terms.
        let a = &weight_products.0
            * &(coordinate(self.control(), axis) - coordinate(self.start(), axis));
        let b =
            &weight_products.1 * &(coordinate(self.end(), axis) - coordinate(self.start(), axis));
        let c =
            &weight_products.2 * &(coordinate(self.end(), axis) - coordinate(self.control(), axis));
        let c0 = a.clone();
        let c1 = &b - &(Real::from(2_i8) * &a);
        let c2 = &a - &b + &c;
        let roots = decided!(polynomial_roots_in_unit_interval_with_endpoints(
            c0, c1, c2, &a, &c, policy
        ));

        let mut retained_roots = Vec::new();
        for root in roots {
            let denominator_at_root =
                ((&denominator[2] * &root) + &denominator[1]) * &root + &denominator[0];
            match is_zero(&denominator_at_root, policy) {
                Some(true) => return Classification::Uncertain(UncertaintyReason::Boundary),
                Some(false) => retained_roots.push(root),
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            }
        }
        Classification::Decided(retained_roots)
    }

    /// Returns a conservative exact bound for this rational conic.
    ///
    /// Equal nonzero weights use polynomial extrema. Other common-sign weights
    /// use the affine control hull; mixed weights share the general homogeneous
    /// subdivision bound after certifying that the denominator never vanishes.
    pub fn certified_bounds(&self) -> Classification<Aabb2> {
        if self.weights_known_same_nonzero_sign(&CurveContext::STRICT) == Some(true) {
            if self.weights_equal(&CurveContext::STRICT) == Some(true) {
                return QuadraticBezier2::new(
                    self.start.clone(),
                    self.control.clone(),
                    self.end.clone(),
                )
                .certified_bounds();
            }
            return Aabb2::from_points(self.control_points());
        }
        RationalBezier2::from(self.clone()).certified_bounds_classified()
    }

    /// Classifies the sign of `w₁² − w₀w₂` under the active predicate policy.
    /// Negative, zero and positive select the elliptic, parabolic and hyperbolic
    /// classes respectively. An unresolved sign yields a typed evaluation blocker.
    /// This comparison uses only the weights. Noncollinearity of the controls
    /// is a separate precondition for a nondegenerate conic. A finite chart
    /// also requires a nonvanishing denominator on the relevant parameter interval.
    ///
    /// A collinear segment can have hyperbolic weights and an exact line image.
    ///
    /// ```
    /// use hypercurve::{
    ///     BezierLineImageFitRelation, Point2, RationalQuadraticBezier2, RationalQuadraticConicKind,
    /// };
    ///
    /// let curve = RationalQuadraticBezier2::try_new(
    ///     Point2::from_values(0, 0), Point2::from_values(1, 0), Point2::from_values(2, 0),
    ///     1.into(), 2.into(), 1.into(),
    /// ).unwrap();
    /// assert_eq!(curve.conic_kind().unwrap(), RationalQuadraticConicKind::HyperbolaLike);
    /// let BezierLineImageFitRelation::Fit(fit) = curve.fit_exact_line_image().unwrap() else {
    ///     panic!("expected the full endpoint segment");
    /// };
    /// assert_eq!(fit.line().start(), curve.start());
    /// assert_eq!(fit.line().end(), curve.end());
    /// ```
    pub fn conic_kind(&self) -> crate::ExactCurveResult<RationalQuadraticConicKind> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Evaluation,
            crate::CurveFamily2::RationalQuadraticBezier,
            self.conic_kind_with_policy(&crate::policy::principal_context()),
        )
    }

    /// [`Self::conic_kind`] under an explicit predicate policy.
    pub(crate) fn conic_kind_with_policy(
        &self,
        policy: &CurveContext,
    ) -> Classification<RationalQuadraticConicKind> {
        let discriminant =
            (&self.control_weight * &self.control_weight) - (&self.start_weight * &self.end_weight);
        match real_sign(&discriminant, policy) {
            Some(RealSign::Negative) => {
                Classification::Decided(RationalQuadraticConicKind::EllipseLike)
            }
            Some(RealSign::Zero) => Classification::Decided(RationalQuadraticConicKind::Parabola),
            Some(RealSign::Positive) => {
                Classification::Decided(RationalQuadraticConicKind::HyperbolaLike)
            }
            None => Classification::Uncertain(UncertaintyReason::RealSign),
        }
    }

    /// Returns conservative structural facts for exact predicate scheduling.
    pub fn structural_facts(&self) -> crate::RationalQuadraticBezier2Facts {
        crate::facts::rational_quadratic_bezier_facts(self)
    }

    pub(crate) fn denominator_at(&self, t: &Real) -> Real {
        evaluate_quadratic_power_basis(self.weight_power_basis(), t)
    }

    fn weighted_line_distances(&self, line: &LineSeg2) -> [Real; 3] {
        let controls = self.control_points();
        let weights = self.weights();
        [
            orient2_real_expr(line.start(), line.end(), controls[0]) * weights[0],
            orient2_real_expr(line.start(), line.end(), controls[1]) * weights[1],
            orient2_real_expr(line.start(), line.end(), controls[2]) * weights[2],
        ]
    }

    fn weighted_coordinate_power_basis(&self, axis: Axis2) -> [Real; 3] {
        quadratic_bernstein_to_power(
            [
                coordinate(self.start(), axis) * &self.start_weight,
                coordinate(self.control(), axis) * &self.control_weight,
                coordinate(self.end(), axis) * &self.end_weight,
            ]
            .each_ref(),
        )
    }

    fn derivative_weight_products(&self) -> (Real, Real, Real) {
        (
            &self.start_weight * &self.control_weight,
            &self.start_weight * &self.end_weight,
            &self.control_weight * &self.end_weight,
        )
    }

    fn weight_power_basis(&self) -> [Real; 3] {
        quadratic_bernstein_to_power(self.weights())
    }

    fn weights_known_same_nonzero_sign(&self, policy: &CurveContext) -> Option<bool> {
        if self.common_weight_sign.is_some() {
            return Some(true);
        }
        let mut expected = None;
        for weight in self.weights() {
            let sign = real_sign(weight, policy)?;
            match sign {
                RealSign::Positive | RealSign::Negative => {
                    if let Some(expected) = expected {
                        if sign != expected {
                            return Some(false);
                        }
                    } else {
                        expected = Some(sign);
                    }
                }
                RealSign::Zero => return Some(false),
            }
        }
        Some(expected.is_some())
    }

    fn weights_equal(&self, policy: &CurveContext) -> Option<bool> {
        [
            &self.start_weight - &self.control_weight,
            &self.control_weight - &self.end_weight,
        ]
        .into_iter()
        .map(|difference| is_zero(&difference, policy))
        .try_fold(true, |same, item| item.map(|item| same && item))
    }
}

fn coordinate(point: &Point2, axis: Axis2) -> &Real {
    match axis {
        Axis2::X => point.x(),
        Axis2::Y => point.y(),
    }
}

fn evaluate_quadratic_power_basis(
    [constant, linear, quadratic]: [Real; 3],
    parameter: &Real,
) -> Real {
    if constant.exact_rational_ref().is_some()
        && linear.exact_rational_ref().is_some()
        && quadratic.exact_rational_ref().is_some()
        && parameter.exact_rational_ref().is_some()
    {
        let one = Real::one();
        return Real::exact_rational_signed_product_sum_known_exact(
            [true; 3],
            [
                [&quadratic, parameter, parameter],
                [&linear, parameter, &one],
                [&constant, &one, &one],
            ],
        );
    }
    ((&quadratic * parameter) + linear) * parameter + constant
}

#[derive(Clone, Debug, PartialEq)]
enum RationalPointRootSet {
    All,
    Roots(Vec<Real>),
}

fn rational_parameters_for_point(
    curve: &RationalQuadraticBezier2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let x_roots = decided!(rational_axis_point_root_set(curve, point, Axis2::X, policy));
    let y_roots = decided!(rational_axis_point_root_set(curve, point, Axis2::Y, policy));
    rational_point_parameters_from_root_sets(curve, point, x_roots, y_roots, policy)
}

fn rational_axis_point_root_set(
    curve: &RationalQuadraticBezier2,
    point: &Point2,
    axis: Axis2,
    policy: &CurveContext,
) -> Classification<RationalPointRootSet> {
    let target = coordinate(point, axis);
    let controls = curve.control_points();
    let weights = curve.weights();
    let values = [
        weights[0] * &(coordinate(controls[0], axis) - target),
        weights[1] * &(coordinate(controls[1], axis) - target),
        weights[2] * &(coordinate(controls[2], axis) - target),
    ];
    if values
        .iter()
        .all(|value| is_zero(value, policy) == Some(true))
    {
        return Classification::Decided(RationalPointRootSet::All);
    }
    let [c0, c1, c2] = quadratic_bernstein_to_power(values.each_ref());
    polynomial_roots_in_unit_interval_with_endpoints(c0, c1, c2, &values[0], &values[2], policy)
        .map(RationalPointRootSet::Roots)
}

fn rational_point_parameters_from_root_sets(
    curve: &RationalQuadraticBezier2,
    point: &Point2,
    x_roots: RationalPointRootSet,
    y_roots: RationalPointRootSet,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let candidates = match (&x_roots, &y_roots) {
        (RationalPointRootSet::All, RationalPointRootSet::All) => vec![Real::zero()],
        (RationalPointRootSet::All, RationalPointRootSet::Roots(roots))
        | (RationalPointRootSet::Roots(roots), RationalPointRootSet::All) => roots.clone(),
        (RationalPointRootSet::Roots(left), RationalPointRootSet::Roots(right)) => {
            let mut candidates = left.clone();
            candidates.extend(right.iter().cloned());
            candidates
        }
    };

    let mut parameters = Vec::new();
    for candidate in candidates {
        match curve.point_at_with_policy(candidate.clone(), policy) {
            Classification::Decided(curve_point) => {
                match point_equal(&curve_point, point, policy) {
                    Some(true) => parameters.push(candidate),
                    Some(false) => {}
                    None => return Classification::Uncertain(UncertaintyReason::RealSign),
                }
            }
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        }
    }
    Classification::Decided(parameters)
}

impl QuadraticBezier2 {}

impl CubicBezier2 {}

/// Bernstein independence proves a finite rational image is constant exactly
/// when every coefficient of X-p.x*W and Y-p.y*W vanishes. Zero homogeneous
/// weights require no affine reconstruction. One nonzero residual disproves
/// constancy even when a different coefficient remains unresolved.
pub(crate) fn point_image_from_residuals(
    point: &Point2,
    residuals: impl IntoIterator<Item = [Real; 2]>,
    policy: &CurveContext,
) -> Classification<Option<Point2>> {
    let mut uncertain = false;
    for residual in residuals.into_iter().flatten() {
        match is_zero(&residual, policy) {
            Some(true) => {}
            Some(false) => return Classification::Decided(None),
            None => uncertain = true,
        }
    }
    if uncertain {
        Classification::Uncertain(UncertaintyReason::RealSign)
    } else {
        Classification::Decided(Some(point.clone()))
    }
}

fn common_weight_sign_for_values(weights: [&Real; 3], policy: &CurveContext) -> Option<RealSign> {
    let mut common = None;
    for weight in weights {
        let sign = real_sign(weight, policy)?;
        match (common, sign) {
            (_, RealSign::Zero) => return None,
            (None, RealSign::Positive | RealSign::Negative) => common = Some(sign),
            (Some(previous), RealSign::Positive | RealSign::Negative) if previous == sign => {}
            (Some(_), RealSign::Positive | RealSign::Negative) => return None,
        }
    }
    common
}

/// Returns endpoint/control signs when a quadratic Bernstein denominator is
/// certified nonzero throughout `[0, 1]`.
///
/// Equal-sign endpoints and an opposite-sign middle coefficient are regular
/// exactly when `w0*w2-w1^2 > 0`. Keeping this certificate here gives circle
/// recognition and general rational predicates one projective-pole authority.
/// A zero middle coefficient is also pole-free; only its control is infinite.
pub(crate) fn pole_free_quadratic_weight_signs(
    weights: [&Real; 3],
    policy: &CurveContext,
) -> Classification<Option<(RealSign, RealSign)>> {
    let endpoint_sign = match real_sign(weights[0], policy) {
        Some(sign @ (RealSign::Negative | RealSign::Positive)) => sign,
        Some(RealSign::Zero) => return Classification::Decided(None),
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    match real_sign(weights[2], policy) {
        Some(sign) if sign == endpoint_sign => {}
        Some(_) => return Classification::Decided(None),
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    }
    let control_sign = match real_sign(weights[1], policy) {
        Some(sign) => sign,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    if control_sign == endpoint_sign || control_sign == RealSign::Zero {
        return Classification::Decided(Some((endpoint_sign, control_sign)));
    }
    match real_sign(&(weights[0] * weights[2] - weights[1] * weights[1]), policy) {
        Some(RealSign::Positive) => Classification::Decided(Some((endpoint_sign, control_sign))),
        Some(RealSign::Zero | RealSign::Negative) => Classification::Decided(None),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

fn point_equal(a: &Point2, b: &Point2, policy: &CurveContext) -> Option<bool> {
    is_zero(&a.distance_squared(b), policy)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(x: i32, y: i32) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    #[test]
    fn conic_bounds_certify_mixed_weight_charts_and_reject_poles() {
        let ratio = |numerator: i8, denominator: i8| {
            (Real::from(numerator) / Real::from(denominator)).unwrap()
        };
        // W(t)=1-3t+3t^2 >= 1/4. These independent points also lie outside
        // the original affine control hull, so a mixed-weight hull is invalid.
        let witnesses = [
            point(0, 0),
            Point2::new(ratio(-1, 7), ratio(-3, 7)),
            point(1, -1),
            Point2::new(ratio(15, 7), ratio(-3, 7)),
            point(2, 0),
        ];
        for scale in [Real::one(), -Real::one()] {
            let finite = RationalQuadraticBezier2::try_new(
                point(0, 0),
                point(1, 1),
                point(2, 0),
                scale.clone(),
                &scale * ratio(-1, 2),
                scale.clone(),
            )
            .unwrap();
            // Replacing the middle weight with -1 gives W(t)=(1-2t)^2,
            // with a genuine pole at 1/2 for this numerator.
            let singular = RationalQuadraticBezier2::try_new(
                point(0, 0),
                point(1, 1),
                point(2, 0),
                scale.clone(),
                -&scale,
                scale,
            )
            .unwrap();
            for policy in [CurveContext::APPROXIMATE_512, CurveContext::STRICT] {
                let outcome = crate::policy::resolve_certified_value(&policy, |_| {
                    (finite.certified_bounds(), singular.certified_bounds())
                });
                assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
                let (
                    Classification::Decided(bounds),
                    Classification::Uncertain(UncertaintyReason::Boundary),
                ) = outcome.value
                else {
                    panic!("only the pole-free chart has a finite bound");
                };
                for witness in &witnesses {
                    assert_eq!(
                        bounds.contains_point_with_policy(witness, &CurveContext::STRICT),
                        Classification::Decided(true)
                    );
                }
            }
        }
    }

    #[test]
    fn retained_mixed_weight_circle_decides_disjoint_line_relations() {
        let half_sqrt_two = r!(1 / 2).sqrt().unwrap();
        let conic = RationalQuadraticBezier2::try_new(
            point(-1, 0),
            point(0, 0),
            point(0, 1),
            Real::one(),
            -half_sqrt_two,
            Real::one(),
        )
        .unwrap();
        let Classification::Decided(Some(support)) =
            crate::arc_bezier::rational_quadratic_circular_arc(&conic, &CurveContext::STRICT)
                .unwrap()
        else {
            panic!("the pole-free mixed-weight conic must be recognized as a major circle");
        };
        assert_eq!(support.center(), &point(-1, 1));
        assert_eq!(support.radius_squared_ref(), &Real::one());
        let (implicit, circular) = crate::arc_bezier::circular_conic_provenance(&support);
        let conic = conic.with_retained_conic_provenance(Some(implicit), Some(circular));
        let promoted = RationalBezier2::from(conic.clone());
        let disjoint = LineSeg2::try_new(point(-2, 3), point(2, 3)).unwrap();

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                conic.relation_to_line_with_contacts(&disjoint, &policy),
                Classification::Decided(BezierLineContactRelation::NoContact),
            );
            assert_eq!(
                promoted.relation_to_line_with_contacts(&disjoint, &policy),
                Classification::Decided(BezierLineContactRelation::NoContact),
            );
        }
    }

    #[test]
    fn quadratic_power_evaluation_fuses_exact_terms_and_preserves_symbolic_horner_form() {
        let parameter = r!(1 / 3);
        let coefficients = [Real::from(5_i8), Real::from(-7_i8), Real::from(11_i8)];
        let expected = ((&coefficients[2] * &parameter) + coefficients[1].clone()) * &parameter
            + coefficients[0].clone();
        assert_eq!(
            evaluate_quadratic_power_basis(coefficients, &parameter),
            expected
        );

        let coefficients = [
            Real::from(2_i8).sqrt().unwrap(),
            Real::from(3_i8).sqrt().unwrap(),
            Real::from(5_i8).sqrt().unwrap(),
        ];
        let expected = ((&coefficients[2] * &parameter) + coefficients[1].clone()) * &parameter
            + coefficients[0].clone();
        assert_eq!(
            evaluate_quadratic_power_basis(coefficients, &parameter),
            expected
        );
    }
}
