//! Rational quadratic Bezier and conic primitives.
//!
//! Three Cartesian controls and three weights define a homogeneous quadratic.
//! Projection tests the denominator at the requested parameter. Weights classify
//! the supporting family for noncollinear controls. A construction or replay
//! may also supply a circle equation used by later intersection and offset queries.

use crate::storage::{require_slots, share_slice};
use triomphe::Arc as Shared;

use hyperreal::{Real, RealSign, ZeroKnowledge};

use crate::bezier_topology::exact_line_contact_relation_from_bernstein_distances;
use crate::bezier_topology::{
    QuadraticCoordinateRoots, polynomial_roots_in_unit_interval_with_endpoints,
    quadratic_point_parameters_from_root_sets,
};
use crate::classify::{classify_oriented_line, is_zero, orient2_real_expr, real_sign};
use crate::{
    Aabb2, Axis2, BezierLineContactRelation, Classification, CurveContext, CurveError, CurveResult,
    LineSeg2, LineSide, Point2, QuadraticBezier2, RationalBezier2, UncertaintyReason,
};
use hypersolve::exact_factor::quadratic_bernstein_to_power;

/// Weight-discriminant class of a rational quadratic Bézier segment.
/// For noncollinear controls with nonzero weights this identifies the family of the supporting conic.
/// Collinear or coincident controls can give a line or point image in any class.
/// Copying, equality and debug formatting use the discriminant class alone.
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
/// Cloning retains shared conic evidence. Debug formatting includes that evidence,
/// while equality compares only the three controls and their individual weights.
#[derive(Clone, Debug)]
pub struct RationalQuadraticBezier2 {
    /// Cartesian image at parameter zero.
    start: Point2,
    /// Interior Cartesian control weighted by the middle Bernstein basis function.
    control: Point2,
    /// Cartesian image at parameter one.
    end: Point2,
    /// Homogeneous coefficient of (1 − t)² in the denominator.
    start_weight: Real,
    /// Homogeneous coefficient of 2t(1 − t) in the denominator.
    control_weight: Real,
    /// Homogeneous coefficient of t² in the denominator.
    end_weight: Real,
    /// Proved common sign of all three weights, sufficient to exclude poles on `[0, 1]`.
    common_weight_sign: Option<RealSign>,
    /// Retained equation of the supporting conic in x², xy, y², x, y, 1 order.
    implicit_quadratic_conic: Option<Shared<[Real; 6]>>,
    /// Circle construction shared across charts and restrictions on the same support.
    circular_conic: Option<Shared<RationalQuadraticCircle2>>,
}

/// Exact supporting circle, optionally retaining tangencies established at construction.
/// Clones share the contact list. Equality and debug formatting include the retained contacts.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalQuadraticCircle2 {
    /// Cartesian center of the supporting circle.
    pub(crate) center: Point2,
    /// Squared distance from the center to every point on the circle.
    pub(crate) radius_squared: Real,
    /// Construction witnesses shared across the support's charts. A missing
    /// list makes no claim about the absence of geometric tangencies.
    pub(crate) tangent_contacts: Option<Shared<[RationalQuadraticCircleTangentContact2]>>,
}

/// Construction evidence for a tangent contact between a circular join and
/// an analytic parallel, initially at one endpoint of that join. The
/// corresponding circle-incidence eliminant has the represented parameter
/// as a root of multiplicity at least two. The certificate belongs to the
/// supporting circle and survives restriction and extension. Each current
/// conic chart must independently decide whether it contains the contact.
/// Cloning, equality and debug formatting preserve all four witness fields.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RationalQuadraticParallelCircleContact2 {
    /// Signed parallel incident to the circle at the selected source parameter.
    pub(crate) parallel: crate::BezierParallel2,
    /// Parameter on the parallel's source chart at the contact.
    pub(crate) parameter: Real,
    /// Common Cartesian image on the parallel and the circle.
    pub(crate) point: Point2,
    /// Multiplicity supplied by the construction for the circle-incidence eliminant.
    pub(crate) eliminant_root_multiplicity: u8,
}

impl RationalQuadraticParallelCircleContact2 {
    /// Transfer a tangent witness about the source center only when the
    /// signed normal distance matches the requested parallel. A geometric
    /// decline leaves incidence unproved. Keep resource failures distinct.
    fn concentric_image_on(
        &self,
        source: &RationalQuadraticCircle2,
        scale: &Real,
        parallel: &crate::BezierParallel2,
        policy: &CurveContext,
    ) -> Classification<Option<Self>> {
        use crate::policy::{decided_after_work, optional_coordinate_proof};
        if !decided!(parallel.shares_parameterized_source_evidence(&self.parallel)) {
            return decided_after_work(None);
        }
        let Some((tx, ty)) = decided!(optional_coordinate_proof(
            parallel.source_tangent_at(&self.parameter, policy)
        )) else {
            return decided_after_work(None);
        };
        let (rx, ry) = source.center.delta_from(&self.point);
        let Ok(radius) = source.radius_squared.clone().sqrt() else {
            return decided_after_work(None);
        };
        let side = decided!(decided_after_work(real_sign(
            &(&tx * ry - &ty * rx),
            policy
        )));
        let center_normal_distance = match side {
            Some(RealSign::Positive) => radius,
            Some(RealSign::Negative) => -radius,
            Some(RealSign::Zero) | None => return decided_after_work(None),
        };
        // C = P_q + delta N, so C+s(P_q-C) lies on
        // P_(q+(1-s)delta). The unsquared sign selects the normal side.
        let distance = self.parallel.distance() + (Real::one() - scale) * center_normal_distance;
        let order = crate::classify::compare_reals(&distance, parallel.distance(), policy);
        if decided!(decided_after_work(order)) != Some(std::cmp::Ordering::Equal) {
            return decided_after_work(None);
        }
        let (x, y) = self.point.delta_from(&source.center);
        decided_after_work(Some(Self {
            parallel: parallel.clone(),
            parameter: self.parameter.clone(),
            point: source.center.translated(x * scale, y * scale),
            eliminant_root_multiplicity: 2,
        }))
    }

    /// Copy the source roots and their certified multiplicities for deflation.
    /// Preserve witness order and fail before publishing a partial table.
    pub(crate) fn deflation_roots(contacts: &[Self]) -> Classification<Vec<(Real, u8)>> {
        let mut roots = decided!(crate::storage::workspace(contacts.len()));
        roots.extend(contacts.iter().map(|contact| {
            (
                contact.parameter.clone(),
                contact.eliminant_root_multiplicity,
            )
        }));
        crate::policy::decided_after_work(roots)
    }
}

/// A contact established directly by construction or transported by concentric scaling.
/// Derived equality and debug formatting include the construction variant and
/// its data. Cloning a concentric contact shares the original circle.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RationalQuadraticCircleTangentContact2 {
    /// Selected tangency with a signed normal parallel.
    Parallel(
        /// Parameter, common point and multiplicity on the selected parallel.
        RationalQuadraticParallelCircleContact2,
    ),
    /// Tangency at a known point of a line support.
    Line {
        /// Segment carrying the tangent line.
        line: LineSeg2,
        /// Common point on the line support and circle.
        point: Point2,
    },
    /// A noncollapsed concentric image preserves tangent parallelism at the
    /// image of each original contact. It does not assert incidence with the
    /// original line or parallel, which generally remains at another distance.
    Concentric {
        /// Circle carrying the original tangent witnesses.
        source: Shared<RationalQuadraticCircle2>,
        /// Signed nonzero radial scale about the common center.
        scale: Real,
    },
}

impl RationalQuadraticCircleTangentContact2 {
    /// Share the available endpoint witnesses in the supplied order.
    /// No evidence needs no allocation. A refusal discards both records.
    pub(crate) fn share_pair(
        first: Option<Self>,
        second: Option<Self>,
    ) -> CurveResult<Option<Shared<[Self]>>> {
        let contacts = match (first, second) {
            (None, None) => return Ok(None),
            (Some(contact), None) | (None, Some(contact)) => share_slice([contact]),
            (Some(a), Some(b)) => share_slice([a, b]),
        };
        require_slots(contacts).map(Some)
    }

    /// Transport a contact and its support together. Similarities preserve
    /// the source parameter, multiplicity and signed concentric scale.
    /// A failed source image or allocation invalidates the whole transfer.
    fn transform_similarity(&self, transform: &crate::Similarity2) -> CurveResult<Self> {
        Ok(match self {
            Self::Line { line, point } => Self::Line {
                line: line.transform_similarity(transform)?,
                point: point.transform_similarity(transform)?,
            },
            Self::Parallel(contact) => Self::Parallel(RationalQuadraticParallelCircleContact2 {
                parallel: contact.parallel.transform_similarity(transform)?,
                parameter: contact.parameter.clone(),
                point: contact.point.transform_similarity(transform)?,
                eliminant_root_multiplicity: contact.eliminant_root_multiplicity,
            }),
            Self::Concentric { source, scale } => Self::Concentric {
                source: crate::storage::share(source.transform_similarity(transform)?)?,
                scale: scale.clone(),
            },
        })
    }
}

/// Shared implicit equation and the corresponding metric circle, in that order.
/// Cloned spans can reuse both without copying the six coefficients.
pub(crate) type CircularConic = (Shared<[Real; 6]>, Shared<RationalQuadraticCircle2>);

impl RationalQuadraticCircle2 {
    /// Share an already established center and squared radius without
    /// asserting contact with another curve. This allocates only the
    /// support. A caller that needs an equation can request it separately.
    pub(crate) fn without_contacts(
        center: Point2,
        radius_squared: Real,
    ) -> CurveResult<Shared<Self>> {
        crate::storage::share(Self {
            center,
            radius_squared,
            tangent_contacts: None,
        })
    }

    /// Package a circle and its equation together. The caller is responsible
    /// for verifying incidence before publishing them as curve evidence.
    pub(crate) fn support(center: Point2, radius_squared: Real) -> CurveResult<CircularConic> {
        let circle = Self::without_contacts(center, radius_squared)?;
        Ok((circle.implicit_coefficients()?, circle))
    }

    /// Return only proven contacts of this parallel with the supporting circle.
    /// A concentric image must also match the signed normal distance under
    /// strict comparisons. A missing proof omits that witness. Denied work
    /// or storage blocks the whole list, even after an earlier match.
    pub(crate) fn parallel_tangent_contacts_for(
        &self,
        parallel: &crate::BezierParallel2,
        policy: &CurveContext,
    ) -> Classification<Vec<RationalQuadraticParallelCircleContact2>> {
        use crate::policy::decided_after_work;

        let strict = policy.strict_counterpart();
        let policy = &strict;
        let mut retained = Vec::new();
        for witness in self.tangent_contacts.as_deref().unwrap_or_default() {
            decided!(decided_after_work(()));
            match witness {
                RationalQuadraticCircleTangentContact2::Parallel(contact) => {
                    if contact.parallel == *parallel {
                        decided!(crate::storage::push(&mut retained, contact.clone()));
                    }
                }
                RationalQuadraticCircleTangentContact2::Line { .. } => {}
                RationalQuadraticCircleTangentContact2::Concentric { source, scale } => {
                    for original in source.tangent_contacts.as_deref().unwrap_or_default() {
                        decided!(decided_after_work(()));
                        let RationalQuadraticCircleTangentContact2::Parallel(contact) = original
                        else {
                            continue;
                        };
                        if let Some(image) =
                            decided!(contact.concentric_image_on(source, scale, parallel, policy))
                        {
                            decided!(crate::storage::push(&mut retained, image));
                        }
                    }
                }
            }
        }
        decided_after_work(retained)
    }

    /// The caller has certified that `scale` is nonzero. Keep one shared
    /// construction edge and multiply signed scales on repeated maps.
    /// Identity reuses the original owner. Failure to store the link
    /// or image blocks publication without changing the source.
    pub(crate) fn concentric_image(
        circle: &Shared<Self>,
        scale: &Real,
    ) -> CurveResult<Shared<Self>> {
        if scale == &Real::one() {
            return Ok(Shared::clone(circle));
        }
        let tangent_contacts = if let Some(contacts) = circle.tangent_contacts.as_deref() {
            let (source, scale) = match contacts {
                [
                    RationalQuadraticCircleTangentContact2::Concentric {
                        source,
                        scale: previous,
                    },
                ] => (Shared::clone(source), previous * scale),
                _ => (Shared::clone(circle), scale.clone()),
            };
            Some(require_slots(share_slice([
                RationalQuadraticCircleTangentContact2::Concentric { source, scale },
            ]))?)
        } else {
            None
        };
        crate::storage::share(Self {
            center: circle.center.clone(),
            radius_squared: &circle.radius_squared * scale * scale,
            tangent_contacts,
        })
    }

    /// Recover the circle point that proves parallel tangent directions.
    /// Match the parameterized source and scalar parameter under the strict
    /// counterpart policy, then prove equality with the transported point.
    /// This proves no incidence with a parallel at a different distance.
    /// A missing proof leaves other methods available. Work or storage
    /// refusal stops the search, including during selected-point comparison.
    pub(crate) fn parallel_tangent_direction_witness(
        &self,
        point: &crate::CurvePoint2,
        parallel: &crate::BezierParallel2,
        parameter: &crate::BezierParameter2,
        policy: &CurveContext,
    ) -> Classification<Option<Point2>> {
        use crate::policy::{decided_after_work, optional_predicate};

        let policy = &policy.strict_counterpart();
        let Some(parameter) = parameter.scalar() else {
            return decided_after_work(None);
        };
        let (source, scale) = match self.tangent_contacts.as_deref() {
            Some([RationalQuadraticCircleTangentContact2::Concentric { source, scale }]) => {
                (source.as_ref(), Some(scale))
            }
            _ => (self, None),
        };
        for witness in source.tangent_contacts.as_deref().unwrap_or_default() {
            decided!(decided_after_work(()));
            let RationalQuadraticCircleTangentContact2::Parallel(contact) = witness else {
                continue;
            };
            if !decided!(parallel.shares_parameterized_source_evidence(&contact.parallel)) {
                continue;
            }
            let order = crate::classify::compare_reals(parameter, &contact.parameter, policy);
            if decided!(decided_after_work(order)) != Some(std::cmp::Ordering::Equal) {
                continue;
            }
            let image = match scale {
                Some(scale) => {
                    let (x, y) = contact.point.delta_from(&self.center);
                    self.center.translated(x * scale, y * scale)
                }
                None => contact.point.clone(),
            };
            if decided!(optional_predicate(
                point.same_point(&image.clone().into(), policy)
            )) == Some(true)
            {
                return Classification::Decided(Some(image));
            }
        }
        decided_after_work(None)
    }

    /// Expand the supporting circle equation in the order x², xy, y², x, y, 1.
    pub(crate) fn implicit_coefficients(&self) -> CurveResult<Shared<[Real; 6]>> {
        let two = Real::from(2);
        crate::storage::share([
            Real::one(),
            Real::zero(),
            Real::one(),
            -(&two * self.center.x()),
            -(&two * self.center.y()),
            self.center.x() * self.center.x() + self.center.y() * self.center.y()
                - &self.radius_squared,
        ])
    }

    /// Map the center and retained contact geometry and multiply the squared
    /// radius by the squared similarity scale. Preserve contact order.
    /// A refused temporary row, failed contact or refused shared table
    /// leaves the source intact and returns no partial image.
    pub(crate) fn transform_similarity(&self, transform: &crate::Similarity2) -> CurveResult<Self> {
        let tangent_contacts = if let Some(contacts) = self.tangent_contacts.as_deref() {
            let mapped = crate::storage::collect_exact(
                contacts
                    .iter()
                    .map(|contact| contact.transform_similarity(transform)),
            )?;
            Some(require_slots(share_slice(require_slots(mapped)?))?)
        } else {
            None
        };
        Ok(Self {
            center: self.center.transform_similarity(transform)?,
            radius_squared: &self.radius_squared * transform.scale() * transform.scale(),
            tangent_contacts,
        })
    }
}

impl PartialEq for RationalQuadraticBezier2 {
    /// Compare the three Cartesian controls and their individual weights.
    /// Conic certificates and retained weight-sign proofs do not enter equality.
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
    /// Transform the Cartesian controls while retaining their homogeneous
    /// weights. A retained circle supplies the transformed implicit equation
    /// and tangent contacts. A standalone implicit equation is discarded.
    pub(crate) fn transform_similarity_with_retained_provenance(
        &self,
        transform: &crate::Similarity2,
    ) -> crate::CurveResult<Self> {
        let circle = self
            .circular_conic
            .as_ref()
            .map(|circle| {
                circle
                    .transform_similarity(transform)
                    .and_then(crate::storage::share)
            })
            .transpose()?;
        Self::try_new_with_common_weight_sign_and_implicit_conic(
            self.start.transform_similarity(transform)?,
            self.control.transform_similarity(transform)?,
            self.end.transform_similarity(transform)?,
            self.start_weight.clone(),
            self.control_weight.clone(),
            self.end_weight.clone(),
            self.common_weight_sign,
            circle
                .as_ref()
                .map(|circle| circle.implicit_coefficients())
                .transpose()?,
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

    /// Construct a span with caller-certified conic and weight-sign evidence.
    /// Reject structurally zero weights and prefer a freshly proved common
    /// sign when available. The caller establishes incidence on each supplied
    /// conic before attaching it here.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn try_new_with_common_weight_sign_and_implicit_conic(
        start: Point2,
        control: Point2,
        end: Point2,
        start_weight: Real,
        control_weight: Real,
        end_weight: Real,
        retained_common_weight_sign: Option<RealSign>,
        implicit_quadratic_conic: Option<Shared<[Real; 6]>>,
        circular_conic: Option<Shared<RationalQuadraticCircle2>>,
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

    /// Borrow the retained supporting equation in x², xy, y², x, y, 1 order.
    pub(crate) fn retained_implicit_quadratic_conic(&self) -> Option<&Shared<[Real; 6]>> {
        self.implicit_quadratic_conic.as_ref()
    }

    /// Borrow the certified circle and its available construction contacts.
    pub(crate) fn retained_circular_conic(&self) -> Option<&Shared<RationalQuadraticCircle2>> {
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
    /// identity does not re-establish, so none are attached. Denied
    /// work blocks even a radius rejection. Refusal or cancellation
    /// while storing the checked support leaves the source unchanged.
    #[cfg(feature = "svg")]
    pub(crate) fn with_checked_circle_certificate(
        &self,
        center: Point2,
        radius_squared: Real,
        policy: &CurveContext,
    ) -> Classification<Option<Self>> {
        crate::policy::classify_with_work(|| {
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
            let (implicit, circle) = match RationalQuadraticCircle2::support(center, radius_squared)
            {
                Ok(pair) => pair,
                Err(error) => return crate::policy::projection_failure(error),
            };
            Classification::Decided(Some(
                self.clone()
                    .with_retained_conic_provenance(Some(implicit), Some(circle)),
            ))
        })
    }

    /// Attach or clear the supporting equation and circle on an existing span.
    /// The caller supplies the incidence proof for these exact controls and weights.
    pub(crate) fn with_retained_conic_provenance(
        mut self,
        implicit_quadratic_conic: Option<Shared<[Real; 6]>>,
        circular_conic: Option<Shared<RationalQuadraticCircle2>>,
    ) -> Self {
        self.implicit_quadratic_conic = implicit_quadratic_conic;
        self.circular_conic = circular_conic;
        self
    }

    /// Use unit endpoint weights and the supplied middle weight.
    /// As in [`Self::try_new`], a known zero weight is invalid. Negative
    /// middle weights can admit a pole on the unit interval.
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

    /// Borrows the Cartesian control at `t = 0`. Use [`Self::point_at`]
    /// to check finite projection when the endpoint weight is unresolved.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Borrows the Cartesian control for the middle Bernstein term.
    /// The curve need not pass through this point at any parameter.
    pub const fn control(&self) -> &Point2 {
        &self.control
    }

    /// Borrows the Cartesian control at `t = 1`. As at the start, this
    /// access alone does not certify the endpoint weight is nonzero.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Borrows the denominator coefficient of `(1 − t)²`, also its value at zero.
    pub const fn start_weight(&self) -> &Real {
        &self.start_weight
    }

    /// Borrows the coefficient of `2t(1 − t)`. Opposite signs here and
    /// at both endpoints require a separate check for denominator zeros.
    pub const fn control_weight(&self) -> &Real {
        &self.control_weight
    }

    /// Borrows the denominator coefficient of `t²`, also its value at one.
    pub const fn end_weight(&self) -> &Real {
        &self.end_weight
    }

    /// Borrow the start, interior control and end in quadratic Bernstein order.
    pub fn control_points(&self) -> [&Point2; 3] {
        [&self.start, &self.control, &self.end]
    }

    /// Borrow the three homogeneous weights in the same order as [`Self::control_points`].
    pub fn weights(&self) -> [&Real; 3] {
        [&self.start_weight, &self.control_weight, &self.end_weight]
    }

    /// Reuse a retained common weight sign or classify all three weights under the policy.
    pub(crate) fn common_nonzero_weight_sign(&self, policy: &CurveContext) -> Option<RealSign> {
        self.common_weight_sign
            .or_else(|| common_weight_sign_for_values(self.weights(), policy))
    }

    /// Evaluates the rational segment at affine parameter `t`.
    ///
    /// Evaluation also accepts parameters outside the unit interval. A proved
    /// zero denominator yields a boundary blocker. An undecided denominator
    /// sign can prevent projection even when the parameter is in the segment.
    /// A denied work scope blocks even a direct endpoint lookup.
    pub fn point_at(&self, t: Real) -> crate::ExactCurveResult<Point2> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Evaluation,
            crate::CurveFamily2::RationalQuadraticBezier,
            crate::policy::classify_with_work(|| {
                self.point_at_with_policy(t, &crate::policy::principal_context())
            }),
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

    /// For rational controls and parameter, conjugate the unit-end-weight denominator
    /// when the middle weight has rational square. An unproved nonzero norm or an
    /// unavailable division defers evaluation to ordinary homogeneous projection.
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
    /// Evaluate at the supplied parameter and test the squared distance to
    /// the query point. As with [`Self::point_at`], parameters may extrapolate.
    /// Projection, sign and work blockers retain classification context.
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
        crate::policy::classify_with_work(|| {
            let curve_point = decided!(self.point_at_with_policy(t, policy));
            crate::bezier::point_equals_at_parameter(curve_point, point, policy)
        })
    }

    /// Returns the distinct parameters in `[0, 1]` mapping to `point` in ascending order.
    ///
    /// Solve both homogeneous coordinate residuals and check each candidate
    /// by affine projection. A pole or undecided comparison can block the
    /// query. When both residuals vanish identically, parameter zero is the
    /// representative witness for the constant image. An unresolved
    /// constant residual cannot establish absence. The other coordinate
    /// may still exclude the point. Refused storage blocks the entire list.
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
        crate::policy::classify_with_work(|| rational_parameters_for_point(self, point, policy))
    }

    /// Classifies whether `point` lies anywhere on this finite conic segment.
    ///
    /// A denominator zero at a candidate or an unresolved constant
    /// residual without a separate exclusion can block this query.
    /// See [`Self::parameters_for_point`] for isolated visits and the
    /// representative returned for a constant image.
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
    /// The affine line determinant has Bernstein numerator
    /// `sum B_i(t) w_i orient(line, P_i)` and denominator `sum B_i(t) w_i`. A root
    /// becomes a finite conic contact only when the homogeneous denominator is
    /// certified nonzero at the same parameter; denominator zeros remain
    /// explicit projective-boundary uncertainty. Contacts retain represented or
    /// algebraically isolated parameters and are labelled from exact root
    /// multiplicity parity. A retained circle delegates to the general span's
    /// circle-aware predicate. For a finite mixed-weight chart, the denominator
    /// sign orients the crossing and the Cartesian control hull is inapplicable.
    /// Denied work blocks even a collinearity or control hull shortcut.
    /// Failed circle promotion or distance storage blocks the whole query
    /// before any contact or no-contact result can be published.
    pub(crate) fn relation_to_line_with_contacts(
        &self,
        line: &LineSeg2,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        crate::policy::classify_with_work(|| {
            if self.retained_implicit_quadratic_conic().is_some()
                && self.retained_circular_conic().is_some()
            {
                return match RationalBezier2::try_from(self) {
                    Ok(promoted) => promoted.relation_to_line_with_contacts(line, policy),
                    Err(error) => crate::policy::projection_failure(error),
                };
            }
            let (denominator_sign, control_sign) = if let Some(sign) = self.common_weight_sign {
                (sign, sign)
            } else {
                let Some(signs) =
                    decided!(pole_free_quadratic_weight_signs(self.weights(), policy))
                else {
                    return Classification::Uncertain(UncertaintyReason::Boundary);
                };
                signs
            };
            let weighted_distances = self.weighted_line_distances(line);
            if weighted_distances
                .iter()
                .all(|value| is_zero(value, policy) == Some(true))
            {
                return Classification::Decided(BezierLineContactRelation::OnSupportingLine);
            }
            if denominator_sign == control_sign {
                for side in [LineSide::Left, LineSide::Right] {
                    if self.control_points().iter().all(|point| {
                        matches!(
                            classify_oriented_line(line.start(), line.end(), point, policy),
                            Classification::Decided(candidate) if candidate == side
                        )
                    }) {
                        return Classification::Decided(
                            BezierLineContactRelation::ControlHullDisjoint { side },
                        );
                    }
                }
            }
            let weighted_distances = if denominator_sign == RealSign::Negative {
                weighted_distances.map(|distance| -distance)
            } else {
                weighted_distances
            };
            let mut distances = decided!(crate::storage::workspace(weighted_distances.len()));
            distances.extend(weighted_distances);
            exact_line_contact_relation_from_bernstein_distances(distances, policy)
        })
    }

    /// Returns quotient-derivative roots that split this conic into monotone spans.
    ///
    /// For a rational coordinate `N(t) / D(t)`, extrema occur where
    /// `N'(t)D(t) - N(t)D'(t) = 0` and `D(t) != 0`. The cubic terms cancel for
    /// rational quadratics, leaving a quadratic root problem on the unit
    /// interval. The result includes stationary endpoints. A constant
    /// coordinate contributes no isolated roots. A denominator zero at
    /// a candidate yields a boundary blocker. Other poles must be checked
    /// separately before using the cuts to split a finite chart.
    /// A work or storage refusal blocks the whole list.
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

    /// Reuse the weight products and denominator across axes. Keep each stationary
    /// parameter only after proving its affine projection exists.
    fn axis_monotone_parameters_with_basis(
        &self,
        axis: Axis2,
        weight_products: &(Real, Real, Real),
        denominator: &[Real; 3],
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        // With u = 1 − t, (N'D − ND') / 2 = a u² + b u t + c t².
        // The middle Bernstein control is b/2 because its basis is 2ut.
        // Expanding these three terms directly avoids forming cubic terms.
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

        for root in &roots {
            let denominator_at_root =
                ((&denominator[2] * root) + &denominator[1]) * root + &denominator[0];
            match is_zero(&denominator_at_root, policy) {
                Some(true) => return Classification::Uncertain(UncertaintyReason::Boundary),
                Some(false) => {}
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            }
        }
        crate::policy::decided_after_work(roots)
    }

    /// Returns a conservative exact bound for this rational conic.
    ///
    /// Equal nonzero weights use polynomial extrema. Other common-sign weights
    /// use the affine control hull; mixed weights share the general homogeneous
    /// subdivision bound after certifying that the denominator never vanishes.
    /// A pole, an undecided proof or a resource refusal can leave the box
    /// uncertain. The bound covers the unit interval only.
    pub fn certified_bounds(&self) -> Classification<Aabb2> {
        crate::policy::classify_with_work(|| {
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
            match RationalBezier2::try_from(self) {
                Ok(curve) => curve.certified_bounds_classified(),
                Err(error) => crate::policy::projection_failure(error),
            }
        })
    }

    /// Classifies the sign of `w₁² − w₀w₂` under the active predicate policy.
    /// Negative, zero and positive select the elliptic, parabolic and hyperbolic
    /// classes respectively. An unresolved sign or exhausted work scope
    /// yields a typed evaluation blocker, even for constant controls.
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
        crate::policy::classify_with_work(|| {
            let discriminant = (&self.control_weight * &self.control_weight)
                - (&self.start_weight * &self.end_weight);
            match real_sign(&discriminant, policy) {
                Some(RealSign::Negative) => {
                    Classification::Decided(RationalQuadraticConicKind::EllipseLike)
                }
                Some(RealSign::Zero) => {
                    Classification::Decided(RationalQuadraticConicKind::Parabola)
                }
                Some(RealSign::Positive) => {
                    Classification::Decided(RationalQuadraticConicKind::HyperbolaLike)
                }
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            }
        })
    }

    /// Returns conservative structural facts for exact predicate scheduling.
    pub fn structural_facts(&self) -> crate::RationalQuadraticBezier2Facts {
        crate::facts::rational_quadratic_bezier_facts(self)
    }

    /// Evaluate the homogeneous weight polynomial at the supplied affine parameter.
    pub(crate) fn denominator_at(&self, t: &Real) -> Real {
        evaluate_quadratic_power_basis(self.weight_power_basis(), t)
    }

    /// Bernstein controls of the signed line determinant multiplied by the denominator.
    fn weighted_line_distances(&self, line: &LineSeg2) -> [Real; 3] {
        let controls = self.control_points();
        let weights = self.weights();
        [
            orient2_real_expr(line.start(), line.end(), controls[0]) * weights[0],
            orient2_real_expr(line.start(), line.end(), controls[1]) * weights[1],
            orient2_real_expr(line.start(), line.end(), controls[2]) * weights[2],
        ]
    }

    /// Ascending power coefficients of one homogeneous numerator coordinate.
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

    /// Weight pairs (01, 02, 12) used to assemble either coordinate derivative.
    fn derivative_weight_products(&self) -> (Real, Real, Real) {
        (
            &self.start_weight * &self.control_weight,
            &self.start_weight * &self.end_weight,
            &self.control_weight * &self.end_weight,
        )
    }

    /// Ascending power coefficients of the homogeneous denominator.
    fn weight_power_basis(&self) -> [Real; 3] {
        quadratic_bernstein_to_power(self.weights())
    }

    /// Use retained evidence or classify each weight. A zero or opposite sign
    /// refutes the condition. An unresolved sign returns no decision.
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

    /// Check both successive weight differences under the selected policy.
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

/// Borrow the Cartesian component used by the selected coordinate equation.
fn coordinate(point: &Point2, axis: Axis2) -> &Real {
    match axis {
        Axis2::X => point.x(),
        Axis2::Y => point.y(),
    }
}

/// Fuse three rational monomials when coefficients and parameter are rational.
/// Symbolic inputs keep the quadratic Horner evaluation order.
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

/// Solve both coordinate equations before replaying the finite candidates.
fn rational_parameters_for_point(
    curve: &RationalQuadraticBezier2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let x_roots = decided!(rational_axis_point_root_set(curve, point, Axis2::X, policy));
    let y_roots = decided!(rational_axis_point_root_set(curve, point, Axis2::Y, policy));
    quadratic_point_parameters_from_root_sets(point, x_roots, y_roots, policy, |t| {
        curve.point_at_with_policy(t, policy)
    })
}

/// Use weighted control residuals to identify an identity or solve a quadratic
/// with the original Bernstein endpoint values. Keep the initial zero
/// decision for use if both nonconstant power terms vanish.
fn rational_axis_point_root_set(
    curve: &RationalQuadraticBezier2,
    point: &Point2,
    axis: Axis2,
    policy: &CurveContext,
) -> Classification<QuadraticCoordinateRoots> {
    let target = coordinate(point, axis);
    let controls = curve.control_points();
    let weights = curve.weights();
    let values = [
        weights[0] * &(coordinate(controls[0], axis) - target),
        weights[1] * &(coordinate(controls[1], axis) - target),
        weights[2] * &(coordinate(controls[2], axis) - target),
    ];
    QuadraticCoordinateRoots::homogeneous(&values, policy)
}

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

/// Return a single proved nonzero sign shared by all three weights.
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

/// Regression witnesses for rational quadratic evaluation, inversion, bounds and contacts.
#[cfg(test)]
mod tests {
    use super::*;

    /// Build a Cartesian fixture point from exact signed integers.
    fn point(x: i32, y: i32) -> Point2 {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Weight classification still needs live work even when the
    /// discriminant is a structural zero or has an immediate rational sign.
    #[test]
    fn conic_kind_refuses_denied_work_and_retries() {
        use RationalQuadraticConicKind::{EllipseLike, HyperbolaLike, Parabola};
        for (middle, expected) in [
            (r!(1 / 2), EllipseLike),
            (r!(-1), Parabola),
            (r!(2), HyperbolaLike),
        ] {
            let curve = RationalQuadraticBezier2::try_unit_end_weights(
                pt!(0, 0),
                pt!(1, 1),
                pt!(2, 0),
                middle,
            )
            .unwrap();
            let query = || curve.conic_kind();
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Err(crate::ExactCurveError::blocked(
                        crate::CurveOperation2::Evaluation,
                        crate::CurveFamily2::RationalQuadraticBezier,
                        UncertaintyReason::BudgetExhausted,
                    ))
                );
            });
            assert_eq!(query().unwrap(), expected);
            assert_eq!(
                crate::provisional(query).certified().unwrap().unwrap(),
                expected
            );
        }
    }

    /// A collinear span and a strict control hull exclusion can finish
    /// without solving a root. Neither shortcut can publish after refusal.
    #[test]
    fn conic_line_shortcuts_require_live_work() {
        use BezierLineContactRelation::{ControlHullDisjoint, OnSupportingLine};
        let axis = LineSeg2::try_new(pt!(-1, 0), pt!(3, 0)).unwrap();
        let below = LineSeg2::try_new(pt!(-1, -1), pt!(3, -1)).unwrap();
        let curve =
            RationalQuadraticBezier2::try_unit_end_weights(pt!(0, 0), pt!(1, 0), pt!(2, 0), r!(2))
                .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (line, expected) in [
                (&axis, OnSupportingLine),
                (
                    &below,
                    ControlHullDisjoint {
                        side: LineSide::Left,
                    },
                ),
            ] {
                let query = || curve.relation_to_line_with_contacts(line, &policy);
                crate::test_support::after_denial(|| {
                    assert_eq!(
                        query(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(
                    crate::evaluate_under(policy.predicate_policy(), query)
                        .certified()
                        .unwrap(),
                    Classification::Decided(expected)
                );
            }
        }
    }

    /// For x=(12t−11t²)/(3−2t²), the derivative numerator is
    /// 6(3−4t)(2−t). Only 3/4 is in the unit chart and x(3/4)=3/2.
    #[test]
    fn conic_derivative_uses_the_single_mixed_term() {
        for gauge in [Real::one(), -Real::one()] {
            let curve = RationalQuadraticBezier2::try_new(
                pt!(0, 0),
                pt!(2, 1),
                pt!(1, 2),
                gauge.clone(),
                gauge.clone(),
                &gauge * r!(1 / 3),
            )
            .unwrap();
            let check = || {
                assert_eq!(
                    curve.axis_monotone_parameters(Axis2::X).unwrap(),
                    [r!(3 / 4)]
                );
                assert_eq!(curve.point_at(r!(3 / 4)).unwrap().x(), &r!(3 / 2));
            };
            check();
            crate::provisional(check).certified().unwrap();
        }
    }

    /// Both coordinates trace 4t(1−t)/(1+2t(1−t)). Each inverse image is
    /// distinct even though the two coordinate equations supply the same roots.
    #[test]
    fn point_inversion_keeps_each_parameter_once_on_a_retraced_diagonal() {
        let zero = point(0, 0);
        let span = RationalQuadraticBezier2::try_unit_end_weights(
            zero.clone(),
            point(1, 1),
            zero.clone(),
            Real::from(2),
        )
        .unwrap();
        let check = || {
            let query = Point2::new(r!(6 / 11), r!(6 / 11));
            assert_eq!(
                span.parameters_for_point(&query).unwrap(),
                [r!(1 / 4), r!(3 / 4)]
            );
            assert_eq!(
                span.parameters_for_point(&zero).unwrap(),
                [Real::zero(), Real::one()]
            );
            let apex = Point2::new(r!(2 / 3), r!(2 / 3));
            assert_eq!(span.parameters_for_point(&apex).unwrap(), [r!(1 / 2)]);
            assert!(span.parameters_for_point(&point(1, 0)).unwrap().is_empty());
        };
        check();
        crate::provisional(check).certified().unwrap();
    }

    /// The ordinate (2t−1)/W crosses y=0 upwards when W is positive.
    /// Multiplying all weights by −1 preserves the affine direction. A mixed
    /// chart can also touch a line strictly outside its Cartesian control hull.
    #[test]
    fn line_contacts_preserve_direction_and_mixed_weight_domain() {
        use crate::{BezierLineContactKind, BezierLineCrossingDirection};
        let axis = LineSeg2::try_new(point(-2, 0), point(3, 0)).unwrap();
        let lower = LineSeg2::try_new(point(-2, -1), point(3, -1)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for gauge in [-Real::one(), Real::one()] {
                let chart = |middle: Real, ys: [i32; 3]| {
                    RationalQuadraticBezier2::try_new(
                        point(0, ys[0]),
                        point(1, ys[1]),
                        point(2, ys[2]),
                        gauge.clone(),
                        &gauge * middle,
                        gauge.clone(),
                    )
                    .unwrap()
                };
                for middle in [Real::one(), r!(-1 / 2)] {
                    let crossing = chart(middle, [-1, 0, 1]);
                    let Classification::Decided(BezierLineContactRelation::Contacts { contacts }) =
                        crossing.relation_to_line_with_contacts(&axis, &policy)
                    else {
                        panic!("a pole-free chart crosses the axis");
                    };
                    assert_eq!(contacts.len(), 1);
                    assert_eq!(
                        contacts[0]
                            .parameter()
                            .cmp_by_interval_with_policy(
                                &crate::BezierParameter2::Exact(r!(1 / 2)),
                                &policy
                            )
                            .unwrap(),
                        Classification::Decided(std::cmp::Ordering::Equal)
                    );
                    assert_eq!(contacts[0].kind(), BezierLineContactKind::Crossing);
                    assert_eq!(
                        contacts[0].crossing_direction(),
                        Some(BezierLineCrossingDirection::NegativeToPositive)
                    );
                }
                let tangent = chart(r!(-1 / 2), [0, 1, 0]);
                let Classification::Decided(BezierLineContactRelation::Contacts { contacts }) =
                    tangent.relation_to_line_with_contacts(&lower, &policy)
                else {
                    panic!("the lower line touches the mixed chart at its minimum");
                };
                assert_eq!(contacts.len(), 1);
                assert_eq!(
                    contacts[0]
                        .parameter()
                        .cmp_by_interval_with_policy(
                            &crate::BezierParameter2::Exact(r!(1 / 2)),
                            &policy
                        )
                        .unwrap(),
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
                assert_eq!(contacts[0].kind(), BezierLineContactKind::Tangent);
                assert_eq!(contacts[0].crossing_direction(), None);
                assert_eq!(
                    chart(-Real::one(), [-1, 0, 1]).relation_to_line_with_contacts(&axis, &policy),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
            }
        }
    }

    /// Check both projective gauges against five exact points outside or on the control
    /// hull and a chart with a double denominator root.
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

    /// A signed radical gauge cancels from the affine image y=2t−1.
    /// Refuse the three Bernstein distances before the low-degree solve.
    #[test]
    fn quadratic_line_storage() {
        let axis = LineSeg2::try_new(pt!(-2, 0), pt!(3, 0)).unwrap();
        let scale = r!(2).sqrt().unwrap();
        for gauge in [&scale, &-&scale] {
            let curve = RationalQuadraticBezier2::try_new(
                pt!(0, -1),
                pt!(1, 0),
                pt!(2, 1),
                gauge.clone(),
                gauge.clone(),
                gauge.clone(),
            )
            .unwrap();
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let query = || curve.relation_to_line_with_contacts(&axis, &policy);
                assert_eq!(
                    crate::storage::refuse_workspace_for::<Real, _>(3, query),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                let BezierLineContactRelation::Contacts { contacts } =
                    crate::test_support::decided(query())
                else {
                    panic!("one crossing")
                };
                assert_eq!(contacts.len(), 1);
                assert_eq!(contacts[0].parameter(), &r!(1 / 2));
                assert_eq!(contacts[0].kind(), crate::BezierLineContactKind::Crossing);
                assert_eq!(
                    contacts[0].crossing_direction(),
                    Some(crate::BezierLineCrossingDirection::NegativeToPositive)
                );
            }
        }
    }

    /// Check the disjoint line y=3 against a unit major arc centered at (−1, 1)
    /// through both the native circle certificate and its promoted span.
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
        let (implicit, circular) = crate::arc_bezier::circular_conic_provenance(&support).unwrap();
        let conic = conic.with_retained_conic_provenance(Some(implicit), Some(circular));
        let promoted = RationalBezier2::try_from(&conic).unwrap();
        let disjoint = LineSeg2::try_new(point(-2, 3), point(2, 3)).unwrap();

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let native = || conic.relation_to_line_with_contacts(&disjoint, &policy);
            for blocked in [
                crate::storage::refuse_workspace_for::<Point2, _>(3, native),
                crate::storage::refuse_workspace_for::<Real, _>(3, native),
                crate::storage::refuse_workspace_for::<crate::HomogeneousControl2, _>(3, native),
            ] {
                assert_eq!(
                    blocked,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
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

    /// Compare rational and radical evaluations with their independent Horner expressions.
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
