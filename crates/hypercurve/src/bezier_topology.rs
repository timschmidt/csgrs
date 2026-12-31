//! Coordinate extrema, point witnesses and oriented supporting-line contacts.
//!
//! A constant equation has no isolated roots. For incidence its residual
//! still matters, since a vanishing residual selects the whole domain.
//! Policy-aware callers must retain their surrounding certainty receipt.

use std::cmp::Ordering;

use hyperreal::{Real, RealSign};

use crate::bezier_parameter::bernstein_to_power_coefficients;
use crate::classify::{
    classify_oriented_line, compare_reals, in_closed_unit_interval, is_zero, orient2_real_expr,
    real_sign,
};
use crate::policy::{classify_with_work, optional_predicate, projection_failure};
use crate::storage::workspace;
use crate::{
    Aabb2, BezierParameter2, BezierParameterPolynomial, Classification, CubicBezier2, CurveContext,
    CurveError, CurveResult, LineSeg2, LineSide, Point2, QuadraticBezier2, UncertaintyReason,
};
use hypersolve::exact_factor::{quadratic_bernstein_to_power, write_linear_quotient};

/// Nine bisections give the cubic probe 511 distinct interior candidates.
const DYADIC_CANDIDATE_DENOMINATOR: i32 = 512;

/// Coordinate axis used by Bezier monotonicity and bounds predicates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Axis2 {
    /// The x coordinate.
    X,
    /// The y coordinate.
    Y,
}

/// Certified contact kind for an exact Bezier/supporting-line root.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierLineContactKind {
    /// The signed line distance changes sign in increasing parameter order.
    /// An odd root can have a vanishing first derivative.
    Crossing,
    /// The neighboring curve stays on one side (an even isolated polynomial
    /// root), or a retained end has a parallel tangent and one incident side.
    Tangent,
}

/// Exact signed-distance transition at a supporting-line crossing.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierLineCrossingDirection {
    /// The oriented-line predicate changes from negative to positive as the
    /// curve parameter increases.
    NegativeToPositive,
    /// The oriented-line predicate changes from positive to negative as the
    /// curve parameter increases.
    PositiveToNegative,
}

/// One selected root of the oriented line equation, represented directly or
/// by an algebraic isolator. The caller owns the source domain, orientation
/// and certainty of any attached evidence.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierLineContact {
    /// Location in the source curve chart, which can extend outside the unit interval.
    parameter: BezierParameter2,
    /// Crossing or same-side contact in the queried domain.
    kind: BezierLineContactKind,
    /// Sign transition in increasing parameter order when established.
    crossing_direction: Option<BezierLineCrossingDirection>,
    /// Sign of line direction × increasing-parameter tangent, if independently proved.
    tangent_cross_sign: Option<RealSign>,
    /// Common neighboring side for a tangency when the solver proves it.
    tangent_side: Option<LineSide>,
    /// Optional affine position on the infinite query line, before segment clipping.
    supporting_line_parameter: Option<Real>,
}

/// Complete supporting-line relation with exact root contact classification.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierLineContactRelation {
    /// The Bezier control hull is certified to lie strictly on one side.
    ControlHullDisjoint {
        /// The side containing the control hull.
        side: LineSide,
    },
    /// The signed equation vanishes on the whole curve domain.
    OnSupportingLine,
    /// The finite curve does not meet the supporting line.
    NoContact,
    /// Certified exact line roots with crossing/tangent classification.
    Contacts {
        /// Sorted unique exact contacts in the queried parameter domain.
        contacts: Vec<BezierLineContact>,
    },
}

impl BezierLineContact {
    /// Constructs contact evidence at an exact affine parameter.
    /// The incidence solver owns admission to its queried parameter domain.
    pub fn new(parameter: BezierParameter2, kind: BezierLineContactKind) -> Self {
        Self {
            parameter,
            kind,
            crossing_direction: None,
            tangent_cross_sign: None,
            tangent_side: None,
            supporting_line_parameter: None,
        }
    }

    /// Returns the exact Bezier parameter of the contact.
    pub const fn parameter(&self) -> &BezierParameter2 {
        &self.parameter
    }

    /// Returns the certified contact kind.
    pub const fn kind(&self) -> BezierLineContactKind {
        self.kind
    }

    /// Returns the certified signed-distance transition for crossing contacts.
    ///
    /// Contacts constructed directly with [`Self::new`] do not claim this
    /// additional evidence. Contacts emitted by the exact supporting-line
    /// solver carry it for every crossing.
    pub const fn crossing_direction(&self) -> Option<BezierLineCrossingDirection> {
        self.crossing_direction
    }

    /// Return the oriented tangent determinant when the producer established it.
    /// A zero determinant can accompany a crossing. Missing proof certifies
    /// neither a parallel nor a transverse tangent.
    pub(crate) const fn tangent_cross_sign(&self) -> Option<RealSign> {
        self.tangent_cross_sign
    }

    /// Retain the line direction crossed with the regular tangent in increasing
    /// parameter order. A side transition alone leaves this evidence absent.
    pub(crate) fn with_tangent_cross_sign(mut self, sign: Option<RealSign>) -> Self {
        self.tangent_cross_sign = sign;
        self
    }

    /// Return the common neighboring side if retained for this tangency.
    pub const fn tangent_side(&self) -> Option<LineSide> {
        self.tangent_side
    }

    /// Return the retained line coordinate, if available. Values outside
    /// `[0, 1]` describe the continuation of the query segment.
    pub(crate) const fn supporting_line_parameter(&self) -> Option<&Real> {
        self.supporting_line_parameter.as_ref()
    }

    /// Require a transition exactly for crossings. An inconsistent pair is
    /// a topology error. The producer proves the supplied orientation.
    pub(crate) fn with_crossing_direction(
        parameter: BezierParameter2,
        kind: BezierLineContactKind,
        crossing_direction: Option<BezierLineCrossingDirection>,
    ) -> CurveResult<Self> {
        if (kind == BezierLineContactKind::Crossing) != crossing_direction.is_some() {
            return Err(CurveError::Topology(
                "Bezier line crossing direction must match crossing contact kind".into(),
            ));
        }
        let mut contact = Self::new(parameter, kind);
        contact.crossing_direction = crossing_direction;
        Ok(contact)
    }

    /// Attach a proved neighboring side to a tangency. `On` cannot describe
    /// a strict side and produces a topology error.
    pub(crate) fn with_tangent_side(
        parameter: BezierParameter2,
        side: LineSide,
    ) -> CurveResult<Self> {
        if side == LineSide::On {
            return Err(CurveError::Topology(
                "Bezier line tangency requires a strict neighboring side".into(),
            ));
        }
        let mut contact = Self::new(parameter, BezierLineContactKind::Tangent);
        contact.tangent_side = Some(side);
        Ok(contact)
    }

    /// Check direction against kind and retain the independently computed
    /// line coordinate without clipping either chart.
    pub(crate) fn with_crossing_direction_and_line_parameter(
        parameter: BezierParameter2,
        kind: BezierLineContactKind,
        crossing_direction: Option<BezierLineCrossingDirection>,
        supporting_line_parameter: Real,
    ) -> CurveResult<Self> {
        let mut contact = Self::with_crossing_direction(parameter, kind, crossing_direction)?;
        contact.supporting_line_parameter = Some(supporting_line_parameter);
        Ok(contact)
    }
}

impl QuadraticBezier2 {
    /// Return isolated zeros of the chosen coordinate derivative on `[0, 1]`.
    /// The linear derivative can contribute one root, including an endpoint.
    /// A constant coordinate needs no cuts and returns an empty list.
    /// Unresolved degree or order, denied work and unavailable root storage block the query.
    pub fn axis_monotone_parameters(&self, axis: Axis2) -> crate::ExactCurveResult<Vec<Real>> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::QuadraticBezier,
            self.axis_monotone_parameters_with_policy(axis, &crate::policy::principal_context()),
        )
    }

    /// [`Self::axis_monotone_parameters`] under an explicit predicate policy.
    pub(crate) fn axis_monotone_parameters_with_policy(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        classify_with_work(|| {
            derivative_roots_quadratic(axis_values3(self.control_points(), axis), policy)
        })
    }

    /// Bound the whole segment using both endpoints and every isolated
    /// stationary parameter on either axis. Strict predicates apply even in
    /// a provisional query. An unresolved extremum, comparison or exhausted
    /// work scope returns uncertainty without publishing a partial box.
    /// The same applies if root or extremum storage is unavailable.
    pub fn certified_bounds(&self) -> Classification<Aabb2> {
        bounds_from_axis_extrema(
            [self.start(), self.end()],
            [
                self.axis_monotone_parameters_with_policy(Axis2::X, &CurveContext::STRICT),
                self.axis_monotone_parameters_with_policy(Axis2::Y, &CurveContext::STRICT),
            ],
            |parameter| self.point_at(parameter),
        )
    }

    /// Intersect the finite quadratic with the infinite oriented line.
    /// A retained affine image also supplies the line coordinate of a crossing.
    /// Otherwise use hull separation or solve the signed Bernstein equation.
    /// Keep coincidence, tangency, crossing and unresolved predicates distinct.
    pub(crate) fn relation_to_line_with_contacts(
        &self,
        line: &LineSeg2,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        classify_with_work(|| {
            if let Some(image) = self.retained_exact_line_image() {
                let (image_dx, image_dy) = image.delta();
                let (line_dx, line_dy) = line.delta();
                let denominator = Real::signed_product_sum(
                    [true, false],
                    [[&image_dx, &line_dy], [&image_dy, &line_dx]],
                );
                match real_sign(&denominator, policy) {
                    Some(RealSign::Zero) => {
                        return match classify_oriented_line(
                            line.start(),
                            line.end(),
                            image.start(),
                            policy,
                        ) {
                            Classification::Decided(LineSide::On) => {
                                Classification::Decided(BezierLineContactRelation::OnSupportingLine)
                            }
                            Classification::Decided(side) => Classification::Decided(
                                BezierLineContactRelation::ControlHullDisjoint { side },
                            ),
                            Classification::Uncertain(reason) => Classification::Uncertain(reason),
                        };
                    }
                    Some(RealSign::Positive | RealSign::Negative) => {}
                    None => return Classification::Uncertain(UncertaintyReason::RealSign),
                }
                let Ok(denominator_reciprocal) = denominator.inverse_ref_assuming_nonzero() else {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                };
                let (from_image_x, from_image_y) = line.start().delta_from(image.start());
                let source_numerator = Real::signed_product_sum(
                    [true, false],
                    [[&from_image_x, &line_dy], [&from_image_y, &line_dx]],
                );
                let source_parameter = source_numerator * &denominator_reciprocal;
                match in_closed_unit_interval(&source_parameter, policy) {
                    Some(false) => {
                        return Classification::Decided(BezierLineContactRelation::NoContact);
                    }
                    Some(true) => {}
                    None => return Classification::Uncertain(UncertaintyReason::Ordering),
                }
                let line_numerator = Real::signed_product_sum(
                    [true, false],
                    [[&from_image_x, &image_dy], [&from_image_y, &image_dx]],
                );
                let line_parameter = line_numerator * denominator_reciprocal;
                let crossing_direction = match real_sign(
                    &Real::signed_product_sum(
                        [true, false],
                        [[&line_dx, &image_dy], [&line_dy, &image_dx]],
                    ),
                    policy,
                ) {
                    Some(RealSign::Positive) => {
                        Some(BezierLineCrossingDirection::NegativeToPositive)
                    }
                    Some(RealSign::Negative) => {
                        Some(BezierLineCrossingDirection::PositiveToNegative)
                    }
                    Some(RealSign::Zero) | None => {
                        return Classification::Uncertain(UncertaintyReason::RealSign);
                    }
                };
                let contact = match BezierLineContact::with_crossing_direction_and_line_parameter(
                    BezierParameter2::Exact(source_parameter),
                    BezierLineContactKind::Crossing,
                    crossing_direction,
                    line_parameter,
                ) {
                    Ok(contact) => contact,
                    Err(_) => return Classification::Uncertain(UncertaintyReason::Ordering),
                };
                return ordered_line_contacts([contact]);
            }
            relation_to_line_with_contacts(self.control_points().as_slice(), line, policy)
        })
    }

    /// Return the distinct parameters in `[0, 1]` that map to `point`, in
    /// increasing order. When the entire curve equals `point`, every parameter
    /// works and the list contains just the representative `0`.
    ///
    /// Solve both coordinate equations and check candidate points on the
    /// curve. An empty list establishes absence under the active policy.
    /// Unresolved incidence or ordering, denied work and unavailable storage
    /// block the whole list.
    pub fn parameters_for_point(&self, point: &Point2) -> crate::ExactCurveResult<Vec<Real>> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::QuadraticBezier,
            self.parameters_for_point_with_policy(point, &crate::policy::principal_context()),
        )
    }

    /// [`Self::parameters_for_point`] under an explicit predicate policy.
    pub(crate) fn parameters_for_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        classify_with_work(|| quadratic_parameters_for_point(self.control_points(), point, policy))
    }

    /// Classifies whether `point` lies anywhere on this quadratic segment.
    ///
    /// The result is decided only when the exact parameter solver can certify
    /// the complete finite-curve query. Use [`Self::parameters_for_point`] when
    /// the caller needs the retained exact parameters for downstream topology.
    pub fn contains_point(&self, point: &Point2) -> crate::ExactCurveResult<bool> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::QuadraticBezier,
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
}

impl CubicBezier2 {
    /// Return the distinct, ordered zeros of the quadratic coordinate
    /// derivative in `[0, 1]`. Include stationary endpoints and double roots
    /// even when the coordinate keeps increasing or decreasing through them.
    /// A constant coordinate contributes no cuts. Unresolved signs, root
    /// construction, ordering, denied work or unavailable storage block the query.
    pub fn axis_monotone_parameters(&self, axis: Axis2) -> crate::ExactCurveResult<Vec<Real>> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::CubicBezier,
            self.axis_monotone_parameters_with_policy(axis, &crate::policy::principal_context()),
        )
    }

    /// [`Self::axis_monotone_parameters`] under an explicit predicate policy.
    pub(crate) fn axis_monotone_parameters_with_policy(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        classify_with_work(|| {
            derivative_roots_cubic(axis_values4(self.control_points(), axis), policy)
        })
    }

    /// Bound the whole segment using both endpoints and every isolated
    /// stationary parameter on either axis. Strict predicates apply even in
    /// a provisional query. An unresolved extremum, comparison or exhausted
    /// work scope returns uncertainty without publishing a partial box.
    /// The same applies if root or extremum storage is unavailable.
    pub fn certified_bounds(&self) -> Classification<Aabb2> {
        bounds_from_axis_extrema(
            [self.start(), self.end()],
            [
                self.axis_monotone_parameters_with_policy(Axis2::X, &CurveContext::STRICT),
                self.axis_monotone_parameters_with_policy(Axis2::Y, &CurveContext::STRICT),
            ],
            |parameter| self.point_at(parameter),
        )
    }

    /// Classify the cubic against the infinite oriented line. The general
    /// solver can retain an isolated algebraic root and uses multiplicity
    /// parity to distinguish a flat crossing from an even contact.
    pub(crate) fn relation_to_line_with_contacts(
        &self,
        line: &LineSeg2,
        policy: &CurveContext,
    ) -> Classification<BezierLineContactRelation> {
        classify_with_work(|| {
            relation_to_line_with_contacts(self.control_points().as_slice(), line, policy)
        })
    }

    /// Test `point` at exactly the 511 interior parameters `k / 512` for
    /// `1 <= k < 512`. Return all matching grid parameters in increasing order.
    ///
    /// An empty list leaves endpoints and off-grid hits such as `1/3` open.
    /// A constant cubic equal to the query returns the entire interior grid.
    /// An unresolved match, denied work or unavailable result storage
    /// blocks the whole probe.
    pub fn dyadic_parameters_for_point(
        &self,
        point: &Point2,
    ) -> crate::ExactCurveResult<Vec<Real>> {
        crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Classification,
            crate::CurveFamily2::CubicBezier,
            self.dyadic_parameters_for_point_with_policy(
                point,
                &crate::policy::principal_context(),
            ),
        )
    }

    /// [`Self::dyadic_parameters_for_point`] under an explicit predicate policy.
    pub(crate) fn dyadic_parameters_for_point_with_policy(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> Classification<Vec<Real>> {
        classify_with_work(|| cubic_dyadic_parameters_for_point(self, point, policy))
    }
}

/// Evaluate both independent root lists without comparing roots across
/// axes. Propagate a failed list before constructing the strict box.
fn bounds_from_axis_extrema(
    endpoints: [&Point2; 2],
    axis_roots: [Classification<Vec<Real>>; 2],
    point_at: impl Fn(Real) -> CurveResult<Point2>,
) -> Classification<Aabb2> {
    let [x, y] = axis_roots;
    let x = decided!(x);
    let y = decided!(y);
    // These derivative lists contain at most two parameters each.
    // Keep both axes independent, including distinct near-endpoint roots.
    let mut extrema = decided!(workspace(x.len() + y.len()));
    for parameter in x.into_iter().chain(y) {
        extrema.push(decided!(
            point_at(parameter).map_or_else(projection_failure, Classification::Decided)
        ));
    }
    Aabb2::from_points(endpoints.into_iter().chain(&extrema))
}

/// Generate each interior dyadic on demand in ascending order. Stop on a
/// refused scope or an undecidable match without exposing earlier hits.
fn cubic_dyadic_parameters_for_point(
    curve: &CubicBezier2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let mut parameters = Vec::new();
    for numerator in 1..DYADIC_CANDIDATE_DENOMINATOR {
        decided!(crate::policy::decided_after_work(()));
        let Ok(step) = Real::one() / Real::from(DYADIC_CANDIDATE_DENOMINATOR) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let parameter = &step * &Real::from(numerator);
        let candidate = decided!(
            curve
                .point_at(parameter.clone())
                .map_or_else(projection_failure, Classification::Decided)
        );
        match point_coordinates_equal(&candidate, point, policy) {
            Some(true) => {
                if let Err(reason) = push_unique_sorted(&mut parameters, parameter, policy) {
                    return Classification::Uncertain(reason);
                }
            }
            Some(false) => {}
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
    }
    Classification::Decided(parameters)
}

/// Classify up to four controls in order. Only the returned prefix is
/// initialized with evidence. A longer polygon is unsupported here.
fn control_sides_against_line(
    controls: &[&Point2],
    line: &LineSeg2,
    policy: &CurveContext,
) -> Classification<([LineSide; 4], usize)> {
    if controls.len() > 4 {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    let mut sides = [LineSide::On; 4];
    for (index, point) in controls.iter().enumerate() {
        match classify_oriented_line(line.start(), line.end(), point, policy) {
            Classification::Decided(side) => sides[index] = side,
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        }
    }
    Classification::Decided((sides, controls.len()))
}

/// For a quadratic or cubic, use convex-hull separation and coincidence
/// before solving for contacts. A single undecided control side blocks
/// this route, leaving the direction-based route to the region caller.
fn relation_to_line_with_contacts(
    controls: &[&Point2],
    line: &LineSeg2,
    policy: &CurveContext,
) -> Classification<BezierLineContactRelation> {
    let (decided_sides, side_count) = decided!(control_sides_against_line(controls, line, policy));
    let decided_sides = &decided_sides[..side_count];

    if decided_sides.iter().all(|side| *side == LineSide::On) {
        return Classification::Decided(BezierLineContactRelation::OnSupportingLine);
    }
    if decided_sides
        .iter()
        .all(|side| matches!(side, LineSide::Left))
    {
        return Classification::Decided(BezierLineContactRelation::ControlHullDisjoint {
            side: LineSide::Left,
        });
    }
    if decided_sides
        .iter()
        .all(|side| matches!(side, LineSide::Right))
    {
        return Classification::Decided(BezierLineContactRelation::ControlHullDisjoint {
            side: LineSide::Right,
        });
    }

    let mut distances = decided!(workspace(controls.len()));
    distances.extend(
        controls
            .iter()
            .map(|point| orient2_real_expr(line.start(), line.end(), point)),
    );
    exact_line_contact_relation_from_bernstein_distances(distances, policy)
}

/// Solve the signed Bernstein equation on the unit interval. Rational
/// callers supply numerator controls adjusted for denominator sign.
/// A nonrational quadratic may use direct roots before general isolation.
/// Only an ordinary predicate decline permits fallback. Failed coefficient,
/// root or contact reservations block the entire relation.
pub(crate) fn exact_line_contact_relation_from_bernstein_distances(
    distances: Vec<Real>,
    policy: &CurveContext,
) -> Classification<BezierLineContactRelation> {
    classify_with_work(|| {
        if distances
            .iter()
            .any(|distance| distance.exact_rational_ref().is_none())
            && let [d0, d1, d2] = distances.as_slice()
            && let Some(relation) = decided!(optional_predicate(low_degree_line_contacts(
                quadratic_bernstein_to_power([d0, d1, d2]),
                policy,
            )))
        {
            return Classification::Decided(relation);
        }
        let coefficients = match bernstein_to_power_coefficients(distances) {
            Ok(coefficients) => coefficients,
            Err(error) => return projection_failure(error),
        };
        let Some(polynomial) = decided!(line_polynomial(coefficients, policy)) else {
            return Classification::Decided(BezierLineContactRelation::OnSupportingLine);
        };
        exact_line_contact_relation_from_polynomial(
            polynomial,
            &crate::CurveParameterRange2::unit(),
            policy,
        )
    })
}

/// Publish the complete ordered list for a known one- or two-contact
/// configuration. Refuse the entire result if its storage is unavailable.
fn ordered_line_contacts<const N: usize>(
    contacts: [BezierLineContact; N],
) -> Classification<BezierLineContactRelation> {
    let mut ordered = decided!(workspace(N));
    ordered.extend(contacts);
    Classification::Decided(BezierLineContactRelation::Contacts { contacts: ordered })
}

/// Solves a quadratic line-incidence polynomial after removing one
/// construction-certified simple crossing.
///
/// A quadratic has at most one remaining root. Its crossing direction is the
/// opposite of the certified root because the derivatives at two distinct
/// simple roots of the same quadratic have opposite signs. The caller
/// guarantees the root, direction and unit-domain membership. Order any
/// second in-domain root against it and block on equality or unresolved order.
pub(crate) fn exact_quadratic_line_contact_relation_with_certified_crossing(
    distances: [Real; 3],
    parameter: &Real,
    crossing_direction: BezierLineCrossingDirection,
    policy: &CurveContext,
) -> Classification<BezierLineContactRelation> {
    classify_with_work(|| {
        // The fixed three-term basis retains a zero leading coefficient,
        // so synthetic division also covers a linear incidence equation.
        let coefficients = quadratic_bernstein_to_power(distances.each_ref());
        let zero = Real::zero();
        let mut quotient = [zero.clone(), zero];
        write_linear_quotient(&coefficients, parameter, &mut quotient)
            .expect("a quadratic has exactly two quotient coefficients");
        let [constant, linear] = &quotient;
        let known = match BezierLineContact::with_crossing_direction(
            BezierParameter2::Exact(parameter.clone()),
            BezierLineContactKind::Crossing,
            Some(crossing_direction),
        ) {
            Ok(contact) => contact,
            Err(_) => return Classification::Uncertain(UncertaintyReason::Ordering),
        };
        let Some(linear_sign) = real_sign(linear, policy) else {
            return Classification::Uncertain(UncertaintyReason::RealSign);
        };
        if linear_sign == RealSign::Zero {
            return match real_sign(constant, policy) {
                Some(RealSign::Positive | RealSign::Negative) => ordered_line_contacts([known]),
                Some(RealSign::Zero) => Classification::Uncertain(UncertaintyReason::Boundary),
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            };
        }
        let Ok(other_parameter) = (-constant.clone()) / linear else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        match in_closed_unit_interval(&other_parameter, policy) {
            Some(false) => ordered_line_contacts([known]),
            None => Classification::Uncertain(UncertaintyReason::Ordering),
            Some(true) => {
                let other_direction = match crossing_direction {
                    BezierLineCrossingDirection::NegativeToPositive => {
                        BezierLineCrossingDirection::PositiveToNegative
                    }
                    BezierLineCrossingDirection::PositiveToNegative => {
                        BezierLineCrossingDirection::NegativeToPositive
                    }
                };
                let other = match BezierLineContact::with_crossing_direction(
                    BezierParameter2::Exact(other_parameter),
                    BezierLineContactKind::Crossing,
                    Some(other_direction),
                ) {
                    Ok(contact) => contact,
                    Err(_) => return Classification::Uncertain(UncertaintyReason::Ordering),
                };
                match other
                    .parameter()
                    .cmp_by_interval_with_policy(known.parameter(), policy)
                    .unwrap_or_else(projection_failure)
                {
                    Classification::Decided(Ordering::Less) => {
                        ordered_line_contacts([other, known])
                    }
                    Classification::Decided(Ordering::Greater) => {
                        ordered_line_contacts([known, other])
                    }
                    Classification::Decided(Ordering::Equal) => {
                        Classification::Uncertain(UncertaintyReason::Boundary)
                    }
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        Classification::Uncertain(reason)
                    }
                    Classification::Uncertain(_) => {
                        Classification::Uncertain(UncertaintyReason::Ordering)
                    }
                }
            }
        }
    })
}

/// Retry a polynomial span with a separately supplied nonzero line
/// direction. Subtract the origin projection only from the power constant
/// after trying direct quadratic distances. Preserve a zero equation as
/// coincidence and an empty control sequence as unsupported.
pub(crate) fn exact_polynomial_line_contact_relation_from_direction(
    controls: &[&Point2],
    origin: &Point2,
    direction_x: &Real,
    direction_y: &Real,
    policy: &CurveContext,
) -> Classification<BezierLineContactRelation> {
    classify_with_work(|| {
        let origin_projection = oriented_projection(direction_x, direction_y, origin);
        let mut projections = decided!(workspace(controls.len()));
        projections.extend(
            controls
                .iter()
                .map(|point| oriented_projection(direction_x, direction_y, point)),
        );
        if let [p0, p1, p2] = projections.as_slice() {
            let distances = [
                p0 - &origin_projection,
                p1 - &origin_projection,
                p2 - &origin_projection,
            ];
            if let Some(relation) = decided!(optional_predicate(low_degree_line_contacts(
                quadratic_bernstein_to_power(distances.each_ref()),
                policy,
            ))) {
                return Classification::Decided(relation);
            }
        }
        let mut coefficients = match bernstein_to_power_coefficients(projections) {
            Ok(coefficients) => coefficients,
            Err(error) => return projection_failure(error),
        };
        coefficients[0] = &coefficients[0] - &origin_projection;
        exact_line_contact_relation_from_power_coefficients(coefficients, policy)
    })
}

/// Compute the oriented area `dx * y - dy * x` relative to the coordinate origin.
fn oriented_projection(direction_x: &Real, direction_y: &Real, point: &Point2) -> Real {
    let negative_x = -point.x().clone();
    Real::dot2_refs([direction_x, direction_y], [point.y(), &negative_x])
}

/// Preserve the distinction between an identically zero incidence equation
/// and a malformed coefficient list during degree normalization.
fn line_polynomial(
    coefficients: Vec<Real>,
    policy: &CurveContext,
) -> Classification<Option<BezierParameterPolynomial>> {
    BezierParameterPolynomial::power_basis_or_zero(coefficients, policy)
        .unwrap_or_else(projection_failure)
}

/// Classify a direction-based equation by its normalized degree, using
/// direct scalar roots through degree two and isolation above it.
fn exact_line_contact_relation_from_power_coefficients(
    coefficients: Vec<Real>,
    policy: &CurveContext,
) -> Classification<BezierLineContactRelation> {
    let Some(polynomial) = decided!(line_polynomial(coefficients, policy)) else {
        return Classification::Decided(BezierLineContactRelation::OnSupportingLine);
    };
    let coefficients = polynomial.coefficients();
    match coefficients {
        [_] => return Classification::Decided(BezierLineContactRelation::NoContact),
        [a, b] => return low_degree_line_contacts([a.clone(), b.clone(), Real::zero()], policy),
        [a, b, c] => return low_degree_line_contacts([a.clone(), b.clone(), c.clone()], policy),
        _ => {}
    }
    exact_line_contact_relation_from_polynomial(
        polynomial,
        &crate::CurveParameterRange2::unit(),
        policy,
    )
}

/// Restrict a nonzero signed polynomial to the supplied range and retain
/// its ordered roots. An odd root gets its direction from the sign just
/// after the crossing. Failed isolation or sign proofs block the list.
pub(crate) fn exact_line_contact_relation_from_polynomial(
    polynomial: BezierParameterPolynomial,
    range: &crate::CurveParameterRange2,
    policy: &CurveContext,
) -> Classification<BezierLineContactRelation> {
    classify_with_work(|| {
        let parameters = decided!(
            crate::bezier_split::CurveParameterDomain2::new(range, None)
                .finite_roots(&polynomial, policy)
                .unwrap_or_else(projection_failure)
        );
        if parameters.is_empty() {
            return Classification::Decided(BezierLineContactRelation::NoContact);
        }
        let mut contacts = decided!(workspace(parameters.len()));
        for parameter in parameters {
            let sign_after = decided!(
                polynomial
                    .sign_after_crossing_root(&parameter, policy)
                    .unwrap_or_else(projection_failure)
            );
            let kind = if sign_after.is_some() {
                BezierLineContactKind::Crossing
            } else {
                BezierLineContactKind::Tangent
            };
            let crossing_direction = sign_after.map(|sign| match sign {
                RealSign::Positive => BezierLineCrossingDirection::NegativeToPositive,
                RealSign::Negative => BezierLineCrossingDirection::PositiveToNegative,
                RealSign::Zero => unreachable!("crossing residual sign is nonzero"),
            });
            let contact = match BezierLineContact::with_crossing_direction(
                parameter,
                kind,
                crossing_direction,
            ) {
                Ok(contact) => contact,
                Err(_) => return Classification::Uncertain(UncertaintyReason::Ordering),
            };
            contacts.push(contact);
        }
        Classification::Decided(BezierLineContactRelation::Contacts { contacts })
    })
}

/// Classify the entire quadratic incidence set before labeling isolated
/// contacts by the sign of the derivative in increasing parameter order.
fn low_degree_line_contacts(
    [c0, c1, c2]: [Real; 3],
    policy: &CurveContext,
) -> Classification<BezierLineContactRelation> {
    let parameters = match decided!(unit_roots(&c0, &c1, &c2, policy)) {
        None => {
            return match is_zero(&c0, policy) {
                Some(true) => Classification::Decided(BezierLineContactRelation::OnSupportingLine),
                Some(false) => Classification::Decided(BezierLineContactRelation::NoContact),
                None => Classification::Uncertain(UncertaintyReason::RealSign),
            };
        }
        Some(parameters) if parameters.is_empty() => {
            return Classification::Decided(BezierLineContactRelation::NoContact);
        }
        Some(parameters) => parameters,
    };
    let two = Real::from(2_i8);
    let mut contacts = decided!(workspace(parameters.len()));
    for parameter in parameters {
        let derivative = &c1 + &two * &c2 * &parameter;
        let (kind, crossing_direction) = match real_sign(&derivative, policy) {
            Some(RealSign::Negative) => (
                BezierLineContactKind::Crossing,
                Some(BezierLineCrossingDirection::PositiveToNegative),
            ),
            Some(RealSign::Positive) => (
                BezierLineContactKind::Crossing,
                Some(BezierLineCrossingDirection::NegativeToPositive),
            ),
            Some(RealSign::Zero) => (BezierLineContactKind::Tangent, None),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        };
        let contact = match BezierLineContact::with_crossing_direction(
            BezierParameter2::Exact(parameter),
            kind,
            crossing_direction,
        ) {
            Ok(contact) => contact,
            Err(_) => return Classification::Uncertain(UncertaintyReason::Ordering),
        };
        contacts.push(contact);
    }
    Classification::Decided(BezierLineContactRelation::Contacts { contacts })
}

/// Translate both Bernstein coordinates by the query point and solve in
/// the same unit chart before checking candidates on the original curve.
fn quadratic_parameters_for_point(
    controls: [&Point2; 3],
    point: &Point2,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let x_roots = decided!(quadratic_axis_point_root_set(
        [
            controls[0].x() - point.x(),
            controls[1].x() - point.x(),
            controls[2].x() - point.x(),
        ],
        policy,
    ));
    let y_roots = decided!(quadratic_axis_point_root_set(
        [
            controls[0].y() - point.y(),
            controls[1].y() - point.y(),
            controls[2].y() - point.y(),
        ],
        policy,
    ));
    quadratic_point_parameters_from_root_sets(point, x_roots, y_roots, policy, |t| {
        quadratic_point_at_controls(controls, t)
            .map_or_else(projection_failure, Classification::Decided)
    })
}

/// Recognize a vanishing Bernstein polygon first. If power conversion
/// leaves only a constant, preserve the original residual decision.
fn quadratic_axis_point_root_set(
    values: [Real; 3],
    policy: &CurveContext,
) -> Classification<QuadraticCoordinateRoots> {
    QuadraticCoordinateRoots::from_bernstein(&values, policy, |[c0, c1, c2]| {
        unit_roots(&c0, &c1, &c2, policy)
    })
}

/// Recheck both finite lists in axis order, without allocating their union.
/// A finite list suffices even if the other constant is unresolved. Two
/// identities need only the start witness. A failed projection, comparison
/// or insertion blocks the whole result.
pub(crate) fn quadratic_point_parameters_from_root_sets(
    point: &Point2,
    x_roots: QuadraticCoordinateRoots,
    y_roots: QuadraticCoordinateRoots,
    policy: &CurveContext,
    point_at: impl Fn(Real) -> Classification<Point2>,
) -> Classification<Vec<Real>> {
    use QuadraticCoordinateRoots::{All, Roots, UnresolvedConstant};
    let (first, second, representative) = match (x_roots, y_roots) {
        (Roots(left), Roots(right)) => (left, right, None),
        (Roots(roots), _) | (_, Roots(roots)) => (roots, Vec::new(), None),
        (All, All) => (Vec::new(), Vec::new(), Some(Real::zero())),
        (UnresolvedConstant, _) | (_, UnresolvedConstant) => {
            return Classification::Uncertain(UncertaintyReason::RealSign);
        }
    };
    let mut parameters = Vec::new();
    for candidate in first.into_iter().chain(second).chain(representative) {
        let curve_point = decided!(point_at(candidate.clone()));
        if decided!(crate::bezier::point_equals_at_parameter(
            curve_point,
            point,
            policy
        )) && let Err(reason) = push_unique_sorted(&mut parameters, candidate, policy)
        {
            return Classification::Uncertain(reason);
        }
    }
    Classification::Decided(parameters)
}

/// Evaluate a candidate by two de Casteljau levels in the original chart.
fn quadratic_point_at_controls(controls: [&Point2; 3], t: Real) -> CurveResult<Point2> {
    let left = controls[0].affine_coordinates(controls[1], &(Real::one() - &t), &t);
    let right = controls[1].affine_coordinates(controls[2], &(Real::one() - &t), &t);
    Point2::try_from(Point2::blend_coordinates(
        left.each_ref(),
        right.each_ref(),
        &(Real::one() - &t),
        &t,
    ))
}

/// Solve the linear coordinate derivative after dropping its positive
/// factor of two. A constant derivative needs no isolated cuts.
fn derivative_roots_quadratic(
    values: [Real; 3],
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let [p0, p1, p2] = values;
    let a = &p1 - &p0;
    let b = &p2 - &(Real::from(2_i8) * &p1) + &p0;
    linear_roots_in_unit_interval(&a, &b, policy).map(Option::unwrap_or_default)
}

/// Use successive control differences as the quadratic Bernstein controls
/// of one third of the coordinate derivative.
fn derivative_roots_cubic(values: [Real; 4], policy: &CurveContext) -> Classification<Vec<Real>> {
    let [p0, p1, p2, p3] = values;
    let a = &p1 - &p0;
    let b = &p2 - &p1;
    let c = &p3 - &p2;
    let two = Real::from(2_i8);
    let c0 = a.clone();
    let c1 = &two * &(&b - &a);
    let c2 = &a - &(&two * &b) + &c;
    polynomial_roots_in_unit_interval(c0, c1, c2, policy)
}

/// Constraints one coordinate equation supplies for quadratic membership.
pub(crate) enum QuadraticCoordinateRoots {
    /// The coordinate agrees throughout the domain.
    All,
    /// Both nonconstant coefficients vanish but the residual has unknown sign.
    UnresolvedConstant,
    /// Finite candidates, empty when this coordinate excludes the point.
    Roots(
        /// Distinct roots in increasing traversal parameter.
        Vec<Real>,
    ),
}

impl QuadraticCoordinateRoots {
    /// Preserve the original weighted endpoints as structural zero
    /// witnesses, even when evaluation in powers would obscure a zero.
    pub(crate) fn homogeneous(values: &[Real; 3], policy: &CurveContext) -> Classification<Self> {
        Self::from_bernstein(values, policy, |[c0, c1, c2]| {
            polynomial_roots_in_unit_interval_with_endpoint_flags(
                &c0,
                &c1,
                &c2,
                values[0].definitely_zero(),
                values[2].definitely_zero(),
                policy,
            )
        })
    }

    /// Test the residuals in control order. Only a constant equation lacks
    /// an isolated-root list. Its original residual at zero distinguishes
    /// identity, exclusion and missing proof without a second predicate.
    fn from_bernstein(
        values: &[Real; 3],
        policy: &CurveContext,
        isolate: impl FnOnce([Real; 3]) -> Classification<Option<Vec<Real>>>,
    ) -> Classification<Self> {
        let start_zero = is_zero(&values[0], policy);
        if start_zero == Some(true)
            && is_zero(&values[1], policy) == Some(true)
            && is_zero(&values[2], policy) == Some(true)
        {
            return Classification::Decided(Self::All);
        }
        isolate(quadratic_bernstein_to_power(values.each_ref())).map(|roots| match roots {
            Some(roots) => Self::Roots(roots),
            None => match start_zero {
                Some(true) => Self::All,
                Some(false) => Self::Roots(Vec::new()),
                None => Self::UnresolvedConstant,
            },
        })
    }
}

/// Return only isolated roots of `c0 + c1*t + c2*t²` on `[0, 1]`.
/// Every constant gives an empty list. Incidence must distinguish a
/// zero equation first or use [`unit_roots`] to retain that distinction.
pub(crate) fn polynomial_roots_in_unit_interval(
    c0: Real,
    c1: Real,
    c2: Real,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    classify_with_work(|| unit_roots(&c0, &c1, &c2, policy).map(Option::unwrap_or_default))
}

/// Return isolated roots in ascending order, reserving `None` for a constant
/// equation. Incidence callers must then decide the residual separately.
/// Derivative callers need only isolated roots and can skip that decision.
fn unit_roots(
    c0: &Real,
    c1: &Real,
    c2: &Real,
    policy: &CurveContext,
) -> Classification<Option<Vec<Real>>> {
    let start_is_root = c0.definitely_zero();
    let end_value = &(c0 + c1) + c2;
    polynomial_roots_in_unit_interval_with_endpoint_flags(
        c0,
        c1,
        c2,
        start_is_root,
        end_value.definitely_zero(),
        policy,
    )
}

/// Use equivalent endpoint expressions supplied by the caller as
/// structural zero witnesses. Preserve the isolated-root convention of
/// [`polynomial_roots_in_unit_interval`] even for a vanishing polynomial.
pub(crate) fn polynomial_roots_in_unit_interval_with_endpoints(
    c0: Real,
    c1: Real,
    c2: Real,
    start_value: &Real,
    end_value: &Real,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    classify_with_work(|| {
        polynomial_roots_in_unit_interval_with_endpoint_flags(
            &c0,
            &c1,
            &c2,
            start_value.definitely_zero(),
            end_value.definitely_zero(),
            policy,
        )
        .map(Option::unwrap_or_default)
    })
}

/// Decide degree before using endpoint evidence. A zero slope and zero
/// quadratic term leave a constant even when both endpoints vanish.
/// Each true flag must certify a zero of the original equation at that
/// endpoint. Preserve a constant as `None` for incidence callers.
fn polynomial_roots_in_unit_interval_with_endpoint_flags(
    c0: &Real,
    c1: &Real,
    c2: &Real,
    start_is_root: bool,
    end_is_root: bool,
    policy: &CurveContext,
) -> Classification<Option<Vec<Real>>> {
    match is_zero(c2, policy) {
        Some(true) => linear_roots_in_unit_interval(c0, c1, policy),
        Some(false) => {
            quadratic_roots_in_unit_interval(c0, c1, c2, start_is_root, end_is_root, policy)
                .map(Some)
        }
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Solve with nonzero leading coefficient. Use known endpoint factors
/// before the discriminant to keep exact endpoint expressions small.
fn quadratic_roots_in_unit_interval(
    c0: &Real,
    c1: &Real,
    c2: &Real,
    start_is_root: bool,
    end_is_root: bool,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    // Extract exact endpoint roots before the quadratic formula. A root at
    // either boundary is represented directly by zero or one; constructing it
    // as `(-c1 +/- sqrt(discriminant)) / (2*c2)` can instead create a deeply
    // cancellative computable expression even when the power-basis endpoint
    // evaluation already reduces structurally to zero.
    match (start_is_root, end_is_root) {
        (true, true) => {
            return crate::storage::copy(&[Real::zero(), Real::one()]);
        }
        (true, false) => {
            let Ok(other_root) = (Real::zero() - c1) / c2 else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            return retain_unit_roots([Real::zero(), other_root], policy);
        }
        (false, true) => {
            let Ok(other_root) = c0 / c2 else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            return retain_unit_roots([Real::one(), other_root], policy);
        }
        (false, false) => {}
    }

    let four = Real::from(4_i8);
    let two = Real::from(2_i8);
    let discriminant = (c1 * c1) - (&four * c2 * c0);
    match real_sign(&discriminant, policy) {
        Some(RealSign::Negative) => Classification::Decided(Vec::new()),
        Some(RealSign::Zero) => {
            let denominator = &two * c2;
            match (Real::zero() - c1) / denominator {
                Ok(root) => retain_unit_roots([root], policy),
                Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
            }
        }
        Some(RealSign::Positive) => {
            let Ok(sqrt_discriminant) = discriminant.sqrt() else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            let denominator = &two * c2;
            let Ok(root0) = (Real::zero() - c1 - &sqrt_discriminant) / &denominator else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            let Ok(root1) = (Real::zero() - c1 + sqrt_discriminant) / denominator else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            retain_unit_roots([root0, root1], policy)
        }
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Return `None` for a constant and otherwise filter `-c0/c1` to the unit
/// interval. Unknown slope or unavailable division blocks the solve.
fn linear_roots_in_unit_interval(
    c0: &Real,
    c1: &Real,
    policy: &CurveContext,
) -> Classification<Option<Vec<Real>>> {
    match is_zero(c1, policy) {
        Some(true) => Classification::Decided(None),
        Some(false) => match (Real::zero() - c0) / c1 {
            Ok(root) => retain_unit_roots([root], policy).map(Some),
            Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
        },
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Discard only proven exterior roots. An undecided domain or ordering
/// comparison blocks the sorted, duplicate-free result.
fn retain_unit_roots<const N: usize>(
    roots: [Real; N],
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let mut retained = Vec::new();
    for root in roots {
        match in_closed_unit_interval(&root, policy) {
            Some(true) => {
                if let Err(reason) = push_unique_sorted(&mut retained, root, policy) {
                    return Classification::Uncertain(reason);
                }
            }
            Some(false) => {}
            None => return Classification::Uncertain(UncertaintyReason::Ordering),
        }
    }
    Classification::Decided(retained)
}

/// Insert one parameter into ascending order using policy-qualified comparisons.
/// Equal parameters share one entry without reserving space. An unresolved
/// comparison or failed reservation leaves the list intact.
fn push_unique_sorted(
    values: &mut Vec<Real>,
    value: Real,
    policy: &CurveContext,
) -> Result<(), UncertaintyReason> {
    let mut insert_at = values.len();
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(UncertaintyReason::BudgetExhausted);
    }
    for (index, existing) in values.iter().enumerate() {
        let order = compare_reals(existing, &value, policy);
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        match order {
            Some(Ordering::Equal) => return Ok(()),
            Some(Ordering::Greater) => {
                insert_at = index;
                break;
            }
            Some(Ordering::Less) => {}
            None => return Err(UncertaintyReason::Ordering),
        }
    }
    if values.len() == values.capacity()
        && let Classification::Uncertain(reason) =
            crate::storage::reserve(1, |n| values.try_reserve(n))
    {
        return Err(reason);
    }
    values.insert(insert_at, value);
    Ok(())
}

/// Read the chosen quadratic coordinate in Bernstein control order.
fn axis_values3(points: [&Point2; 3], axis: Axis2) -> [Real; 3] {
    [
        coordinate(points[0], axis).clone(),
        coordinate(points[1], axis).clone(),
        coordinate(points[2], axis).clone(),
    ]
}

/// Read the chosen cubic coordinate in Bernstein control order.
fn axis_values4(points: [&Point2; 4], axis: Axis2) -> [Real; 4] {
    [
        coordinate(points[0], axis).clone(),
        coordinate(points[1], axis).clone(),
        coordinate(points[2], axis).clone(),
        coordinate(points[3], axis).clone(),
    ]
}

/// Borrow the selected component without evaluating its scalar expression.
fn coordinate(point: &Point2, axis: Axis2) -> &Real {
    match axis {
        Axis2::X => point.x(),
        Axis2::Y => point.y(),
    }
}

/// Decide grid membership coordinate by coordinate. A single unequal
/// coordinate rules out the hit even when the other remains unresolved.
fn point_coordinates_equal(a: &Point2, b: &Point2, policy: &CurveContext) -> Option<bool> {
    match (
        is_zero(&(a.x() - b.x()), policy),
        is_zero(&(a.y() - b.y()), policy),
    ) {
        (Some(true), Some(true)) => Some(true),
        (Some(false), _) | (_, Some(false)) => Some(false),
        _ => None,
    }
}

/// Exercise contact multiplicity, parameter evidence, work limits and strict bounds.
#[cfg(test)]
mod tests {
    use super::*;

    /// A translated line with nonzero projection contains the whole retraced
    /// quadratic and cubic. Moving it one unit leaves no isolated contact.
    #[test]
    fn projected_line_distinguishes_coincidence_from_constant_separation() {
        let points = [pt!(1, 3), pt!(3, 7), pt!(0, 1), pt!(2, 5)];
        let controls = points.each_ref();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for count in [3, 4] {
                let relation = |origin| {
                    exact_polynomial_line_contact_relation_from_direction(
                        &controls[..count],
                        &origin,
                        &r!(1),
                        &r!(2),
                        &policy,
                    )
                };
                assert_eq!(
                    relation(pt!(0, 0)),
                    Classification::Decided(BezierLineContactRelation::NoContact)
                );
                assert_eq!(
                    relation(pt!(0, 1)),
                    Classification::Decided(BezierLineContactRelation::OnSupportingLine)
                );
            }
        }
    }

    /// Zero weighted distances describe coincidence at every parameter. An
    /// empty control list supplies no polynomial and proves nothing.
    #[test]
    fn bernstein_line_distinguishes_zero_from_absent_polynomial() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for count in [3, 4] {
                assert_eq!(
                    exact_line_contact_relation_from_bernstein_distances(
                        vec![r!(0); count],
                        &policy
                    ),
                    Classification::Decided(BezierLineContactRelation::OnSupportingLine)
                );
            }
            assert_eq!(
                exact_line_contact_relation_from_bernstein_distances(vec![], &policy),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
        }
    }

    /// A constant curve has no isolated roots. The exact public query must
    /// retain an unresolved identity across a provisional hit and strict retry.
    #[test]
    fn constant_quadratic_does_not_discard_unresolved_incidence() {
        use crate::{CurveCertainty, ExactCurveError, PredicatePolicy, evaluate_under};
        let curve = QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(0, 0));
        assert_eq!(curve.parameters_for_point(&pt!(0, 0)).unwrap(), vec![r!(0)]);
        assert!(!curve.contains_point(&pt!(1, 0)).unwrap());
        let zero = crate::test_support::terminally_unresolved_zero();
        for point in [
            Point2::new(zero.clone(), r!(0)),
            Point2::new(r!(0), zero.clone()),
            Point2::new(zero.clone(), zero.clone()),
        ] {
            let strict = || {
                assert!(
                    matches!(curve.contains_point(&point),Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::RealSign)
                );
            };
            strict();
            let hit = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                curve.parameters_for_point(&point)
            });
            assert_eq!(hit.certainty(), CurveCertainty::Approximate512Consumed);
            assert_eq!(hit.into_unverified().unwrap(), vec![r!(0)]);
            strict();
        }
        // A disjoint coordinate suffices even when the other is unresolved.
        assert!(!curve.contains_point(&Point2::new(zero, r!(1))).unwrap());
    }

    /// A constant coordinate has no isolated derivative roots. Stationary
    /// endpoints and a double root without a change of monotonicity still count.
    #[test]
    fn isolated_stationary_parameters_include_endpoints_and_flat_inflections() {
        let q = QuadraticBezier2::new(pt!(0, 0), pt!(0, 0), pt!(1, 0));
        let c = CubicBezier2::new(pt!(-1, 0), pt!(1, 0), pt!(-1, 0), pt!(1, 0));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for axis in [Axis2::X, Axis2::Y] {
                let varying = axis == Axis2::X;
                assert_eq!(
                    q.axis_monotone_parameters_with_policy(axis, &policy),
                    Classification::Decided(if varying { vec![r!(0)] } else { vec![] })
                );
                assert_eq!(
                    c.axis_monotone_parameters_with_policy(axis, &policy),
                    Classification::Decided(if varying { vec![r!(1 / 2)] } else { vec![] })
                );
            }
        }
    }

    /// The affine cubic hits x = 1 only at 1/3. A complete grid miss
    /// preserves the original scalar division path at every candidate.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn dyadic_miss_preserves_grid_dispatch() {
        use hyperreal::dispatch_trace;
        let c = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 0));
        let point = pt!(1, 0);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            dispatch_trace::reset();
            let hits = dispatch_trace::with_recording(|| {
                c.dyadic_parameters_for_point_with_policy(&point, &policy)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(hits, Classification::Decided(Vec::new()));
            assert_eq!(trace.path_count("real", "div", "same-class"), 511);
        }
    }

    /// Warm exact results cannot escape a previously refused work scope.
    /// Explicit policy queries and the public error must recover on retry.
    #[test]
    fn topology_preserves_work_refusal_and_retries() {
        use UncertaintyReason::BudgetExhausted;
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let q = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(0, 0));
        let c = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 0));
        let point = pt!(0, 0);
        let check = || {
            assert_eq!(
                q.axis_monotone_parameters(Axis2::X).unwrap(),
                vec![r!(1 / 2)]
            );
            assert_eq!(q.parameters_for_point(&point).unwrap(), vec![r!(0), r!(1)]);
            assert!(q.contains_point(&point).unwrap());
            assert!(c.axis_monotone_parameters(Axis2::X).unwrap().is_empty());
            for miss in [point.clone(), pt!(1, 0), pt!(3, 0)] {
                assert!(c.dyadic_parameters_for_point(&miss).unwrap().is_empty());
            }
            assert_eq!(
                c.dyadic_parameters_for_point(&Point2::new(r!(3 / 512), r!(0)))
                    .unwrap(),
                vec![r!(1 / 512)]
            );
        };
        check();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            for result in [
                q.axis_monotone_parameters(Axis2::X),
                q.parameters_for_point(&point),
                c.axis_monotone_parameters(Axis2::X),
                c.dyadic_parameters_for_point(&point),
            ] {
                assert!(
                    matches!(result, Err(crate::ExactCurveError::Blocked(b)) if b.reason() == BudgetExhausted),
                    "{result:?}"
                );
            }
            assert!(
                matches!(q.contains_point(&point), Err(crate::ExactCurveError::Blocked(b)) if b.reason() == BudgetExhausted)
            );
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                assert_eq!(
                    q.contains_point_with_policy(&point, &policy),
                    Classification::Uncertain(BudgetExhausted)
                );
                assert_eq!(
                    c.dyadic_parameters_for_point_with_policy(&point, &policy),
                    Classification::Uncertain(BudgetExhausted)
                );
                assert_eq!(
                    exact_polynomial_line_contact_relation_from_direction(
                        &q.control_points(),
                        &point,
                        &r!(1),
                        &r!(0),
                        &policy
                    ),
                    Classification::Uncertain(BudgetExhausted)
                );
                assert_eq!(
                    exact_line_contact_relation_from_bernstein_distances(vec![r!(0); 3], &policy),
                    Classification::Uncertain(BudgetExhausted)
                );
                assert_eq!(
                    polynomial_roots_in_unit_interval(r!(0), r!(1), r!(0), &policy),
                    Classification::Uncertain(BudgetExhausted)
                );
                assert_eq!(
                    q.certified_bounds(),
                    Classification::Uncertain(BudgetExhausted)
                );
                assert_eq!(
                    c.certified_bounds(),
                    Classification::Uncertain(BudgetExhausted)
                );
                let mut ordered = vec![];
                assert_eq!(
                    push_unique_sorted(&mut ordered, r!(0), &policy),
                    Err(BudgetExhausted)
                );
                assert!(ordered.is_empty());
            }
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        check();
    }

    /// Check extrema near both endpoints across axes, traversal and sign.
    /// Require rational completion and check every decided symbolic box
    /// against the original endpoints and the independently known extremum.
    fn bounds_keep_close_extrema(family: usize) {
        use crate::{CurveCertainty, RationalBezier2, RationalQuadraticBezier2};

        let mut case = family as i64 * 64;
        for policy in [CurveContext::APPROXIMATE_512, CurveContext::STRICT] {
            for rational_gap in [false, true] {
                for axis in [Axis2::X, Axis2::Y] {
                    for near_end in [false, true] {
                        for reverse in [false, true] {
                            for maximum in [false, true] {
                                case += 1;
                                let gap = if rational_gap {
                                    Real::from(2_i8).powi_i64(-600).unwrap()
                                } else {
                                    Real::one()
                                        - Real::from(2_i8).powi_i64(-301 - case).unwrap().cos()
                                };
                                let parameter = if near_end { Real::one() - gap } else { gap };
                                let square = &parameter * &parameter;
                                let point = |x: Real, y: Real| {
                                    let y = if maximum { -y } else { y };
                                    match axis {
                                        Axis2::X => Point2::new(y, x),
                                        Axis2::Y => Point2::new(x, y),
                                    }
                                };
                                // Q(t)=(t,+/-(t-a)^2), with the axes optionally
                                // exchanged. Its exact extremum is (a,0).
                                let mut controls = [
                                    point(Real::zero(), square.clone()),
                                    point(r!(1 / 2), &square - &parameter),
                                    point(
                                        Real::one(),
                                        Real::one() - Real::from(2_i8) * &parameter + &square,
                                    ),
                                ];
                                let witnesses = [
                                    controls[0].clone(),
                                    point(parameter, Real::zero()),
                                    controls[2].clone(),
                                ];
                                if reverse {
                                    controls.reverse();
                                }
                                let outcome = crate::policy::resolve_certified_value(
                                    &policy,
                                    |_| match family {
                                        0 => QuadraticBezier2::new(
                                            controls[0].clone(),
                                            controls[1].clone(),
                                            controls[2].clone(),
                                        )
                                        .certified_bounds(),
                                        1 => {
                                            let blend = |a: &Point2, b: &Point2| {
                                                Point2::new(
                                                    ((a.x() + Real::from(2_i8) * b.x())
                                                        / Real::from(3_i8))
                                                    .unwrap(),
                                                    ((a.y() + Real::from(2_i8) * b.y())
                                                        / Real::from(3_i8))
                                                    .unwrap(),
                                                )
                                            };
                                            CubicBezier2::new(
                                                controls[0].clone(),
                                                blend(&controls[0], &controls[1]),
                                                blend(&controls[2], &controls[1]),
                                                controls[2].clone(),
                                            )
                                            .certified_bounds()
                                        }
                                        2 | 3 => {
                                            let weight =
                                                if reverse { -Real::pi() } else { Real::pi() };
                                            let conic = RationalQuadraticBezier2::try_new(
                                                controls[0].clone(),
                                                controls[1].clone(),
                                                controls[2].clone(),
                                                weight.clone(),
                                                weight.clone(),
                                                weight,
                                            )
                                            .unwrap();
                                            if family == 2 {
                                                conic.certified_bounds()
                                            } else {
                                                RationalBezier2::try_from(&conic)
                                                    .unwrap()
                                                    .certified_bounds_classified()
                                            }
                                        }
                                        _ => unreachable!(),
                                    },
                                );
                                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                                let bounds = match outcome.value {
                                    Classification::Decided(bounds) => bounds,
                                    Classification::Uncertain(_) if !rational_gap => continue,
                                    Classification::Uncertain(reason) => {
                                        panic!("rational extrema must be bounded: {reason:?}");
                                    }
                                };
                                for witness in witnesses {
                                    for (lower, upper, value) in [
                                        (bounds.min_x(), bounds.max_x(), witness.x()),
                                        (bounds.min_y(), bounds.max_y(), witness.y()),
                                    ] {
                                        assert!(matches!(
                                            lower.certified_cmp_until(value, -3600).ordering(),
                                            Some(Ordering::Less | Ordering::Equal),
                                        ));
                                        assert!(matches!(
                                            upper.certified_cmp_until(value, -3600).ordering(),
                                            Some(Ordering::Greater | Ordering::Equal),
                                        ));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Check close extrema with quadratic controls.
    #[test]
    fn quadratic_bounds_keep_close_extrema() {
        bounds_keep_close_extrema(0);
    }

    /// Check close extrema with the degree-elevated cubic.
    #[test]
    fn cubic_bounds_keep_close_extrema() {
        bounds_keep_close_extrema(1);
    }

    /// Check close extrema with equal signed conic weights.
    #[test]
    fn conic_bounds_keep_close_extrema() {
        bounds_keep_close_extrema(2);
    }

    /// Check close extrema with the promoted rational span.
    #[test]
    fn homogeneous_bounds_keep_close_extrema() {
        bounds_keep_close_extrema(3);
    }

    /// Deflating the known root at 3/4 must recover 1/4 first with the opposite direction.
    #[test]
    fn certified_quadratic_crossing_deflation_retains_sorted_opposite_crossings() {
        let sixteenth = r!(1 / 16);
        let distances = [
            Real::from(3_u8) * &sixteenth,
            -Real::from(5_u8) * &sixteenth,
            Real::from(3_u8) * sixteenth,
        ];
        let known = r!(3 / 4);
        let relation = exact_quadratic_line_contact_relation_with_certified_crossing(
            distances,
            &known,
            BezierLineCrossingDirection::NegativeToPositive,
            &CurveContext::STRICT,
        );
        let Classification::Decided(BezierLineContactRelation::Contacts { contacts }) = relation
        else {
            panic!("the certified quadratic crossings must be decided");
        };
        assert_eq!(contacts.len(), 2);
        let other = r!(1 / 4);
        assert_eq!(contacts[0].parameter().scalar(), Some(&other));
        assert_eq!(
            contacts[0].crossing_direction(),
            Some(BezierLineCrossingDirection::PositiveToNegative)
        );
        assert_eq!(contacts[1].parameter().scalar(), Some(&known));
        assert_eq!(
            contacts[1].crossing_direction(),
            Some(BezierLineCrossingDirection::NegativeToPositive)
        );
    }

    /// An angle-addition zero outside the strict proof frontier does not
    /// disprove membership of a constant image. A separate unequal coordinate
    /// still suffices to exclude the point under strict predicates.
    #[test]
    fn rational_constant_incidence_keeps_an_unresolved_residual() {
        use crate::{CurveCertainty, CurveFamily2, CurveOperation2, ExactCurveError};
        let zero = crate::test_support::terminally_unresolved_zero();
        for weight in [r!(1), -r!(1)] {
            let c = crate::RationalQuadraticBezier2::try_new(
                pt!(0, 0),
                pt!(0, 0),
                pt!(0, 0),
                weight.clone(),
                weight.clone(),
                weight,
            )
            .unwrap();
            for point in [
                Point2::new(zero.clone(), r!(0)),
                Point2::new(r!(0), zero.clone()),
                Point2::new(zero.clone(), zero.clone()),
            ] {
                let strict = || {
                    let blocked = ExactCurveError::blocked(
                        CurveOperation2::Classification,
                        CurveFamily2::RationalQuadraticBezier,
                        UncertaintyReason::RealSign,
                    );
                    assert_eq!(c.parameters_for_point(&point), Err(blocked.clone()));
                    assert_eq!(c.contains_point(&point), Err(blocked));
                };
                strict();
                let outcome = crate::provisional(|| c.parameters_for_point(&point));
                assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
                assert_eq!(outcome.into_unverified().unwrap(), [r!(0)]);
                strict();
            }
            assert!(!c.contains_point(&Point2::new(zero.clone(), r!(1))).unwrap());
            assert!(!c.contains_point(&Point2::new(r!(1), zero.clone())).unwrap());
        }
    }

    /// Denied work blocks the constant-image shortcut even for an exact
    /// endpoint. Retry keeps a single representative for the whole chart.
    #[test]
    fn rational_constant_incidence_requires_live_work() {
        let point = pt!(1, 2);
        let curve = crate::RationalQuadraticBezier2::try_unit_end_weights(
            point.clone(),
            point.clone(),
            point.clone(),
            r!(2),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || curve.parameters_for_point_with_policy(&point, &policy);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            });
            assert_eq!(query(), Classification::Decided(vec![r!(0)]));
        }
    }

    /// Failed growth during a sorted insertion must leave all previous
    /// parameters in place. Equality needs no growth.
    #[test]
    fn sorted_parameter_growth_is_transactional() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut values = vec![r!(0), r!(1)];
            assert_eq!(
                crate::storage::with_refused_workspace(1, 0, || {
                    push_unique_sorted(&mut values, r!(1), &policy).unwrap();
                    push_unique_sorted(&mut values, r!(1 / 2), &policy)
                }),
                Err(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(values, [r!(0), r!(1)]);
            push_unique_sorted(&mut values, r!(1 / 2), &policy).unwrap();
            assert_eq!(values, [r!(0), r!(1 / 2), r!(1)]);
        }
    }

    /// The derivative of 3t²−2t³ vanishes at both endpoints. Refusing
    /// the ordered pair must block the public split list and the box.
    #[test]
    fn endpoint_extrema_need_storage_for_the_pair() {
        use crate::{CurveFamily2, CurveOperation2, ExactCurveError};
        let c = CubicBezier2::new(pt!(0, 0), pt!(0, 1), pt!(1, 2), pt!(1, 3));
        let check = || {
            let query = || c.axis_monotone_parameters(Axis2::X);
            assert_eq!(
                crate::storage::with_refused_workspace(2, 0, query),
                Err(ExactCurveError::blocked(
                    CurveOperation2::Classification,
                    CurveFamily2::CubicBezier,
                    UncertaintyReason::StorageUnavailable
                ))
            );
            assert_eq!(
                crate::storage::with_refused_workspace(2, 0, || c.certified_bounds()),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert_eq!(query().unwrap(), [r!(0), r!(1)]);
            let bounds = crate::test_support::decided(c.certified_bounds());
            assert_eq!(
                (
                    bounds.min_x(),
                    bounds.max_x(),
                    bounds.min_y(),
                    bounds.max_y()
                ),
                (&r!(0), &r!(1), &r!(0), &r!(3))
            );
        };
        check();
        crate::provisional(check).certified().unwrap();
    }

    /// Both roots of (t−1/4)(t−3/4) are on the chart. The known second
    /// crossing alone cannot be published if the pair does not fit.
    #[test]
    fn certified_crossing_pair_requires_storage() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || {
                exact_quadratic_line_contact_relation_with_certified_crossing(
                    [r!(3 / 16), -r!(5 / 16), r!(3 / 16)],
                    &r!(3 / 4),
                    BezierLineCrossingDirection::NegativeToPositive,
                    &policy,
                )
            };
            assert_eq!(
                crate::storage::with_refused_workspace(2, 0, query),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(query);
                let trace = dispatch_trace::take_trace();
                assert_eq!(trace.path_count("real", "constructor", "zero"), 2);
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = query();
            let BezierLineContactRelation::Contacts { contacts } =
                crate::test_support::decided(result)
            else {
                panic!("expected two crossings")
            };
            assert_eq!(contacts.len(), 2);
            assert_eq!(contacts[0].parameter().scalar(), Some(&r!(1 / 4)));
            assert_eq!(contacts[1].parameter().scalar(), Some(&r!(3 / 4)));
        }
    }

    /// Both coordinates visit the same point at 1/4 and 3/4. Refuse
    /// either coordinate list or the distinct output and check attribution.
    /// The rational image has denominator 1 + 2t(1−t).
    #[test]
    fn retraced_quadratics_preserve_storage_refusal_and_both_visits() {
        use crate::{CurveFamily2, CurveOperation2, ExactCurveError, RationalQuadraticBezier2};
        let polynomial = QuadraticBezier2::new(pt!(0, 0), pt!(1, 1), pt!(0, 0));
        let rational =
            RationalQuadraticBezier2::try_unit_end_weights(pt!(0, 0), pt!(1, 1), pt!(0, 0), r!(2))
                .unwrap();
        let plain = || polynomial.parameters_for_point(&Point2::new(r!(3 / 8), r!(3 / 8)));
        let weighted = || rational.parameters_for_point(&Point2::new(r!(6 / 11), r!(6 / 11)));
        let check = || {
            for (family, query) in [
                (CurveFamily2::QuadraticBezier, &plain as &dyn Fn() -> _),
                (CurveFamily2::RationalQuadraticBezier, &weighted),
            ] {
                for skip in 0..3 {
                    assert_eq!(
                        crate::storage::with_refused_workspace(1, skip, query),
                        Err(ExactCurveError::blocked(
                            CurveOperation2::Classification,
                            family,
                            UncertaintyReason::StorageUnavailable
                        ))
                    );
                }
                assert_eq!(query().unwrap(), [r!(1 / 4), r!(3 / 4)]);
            }
        };
        check();
        crate::provisional(check).certified().unwrap();
    }

    /// A constant cubic visits the complete interior grid. Refusing the
    /// second growth must never publish a prefix of the 511 witnesses.
    #[test]
    fn dyadic_grid_growth_blocks_partial_hits() {
        let curve = CubicBezier2::new(pt!(1, 2), pt!(1, 2), pt!(1, 2), pt!(1, 2));
        let query = || curve.dyadic_parameters_for_point(&pt!(1, 2));
        let check = || {
            assert_eq!(
                crate::storage::with_refused_workspace(1, 1, query),
                Err(crate::ExactCurveError::blocked(
                    crate::CurveOperation2::Classification,
                    crate::CurveFamily2::CubicBezier,
                    UncertaintyReason::StorageUnavailable
                ))
            );
            let hits = query().unwrap();
            assert_eq!(hits.len(), 511);
            for (n, t) in (1..512).zip(hits) {
                assert_eq!(t, crate::test_support::ratio(n, 512));
            }
        };
        check();
        crate::provisional(check).certified().unwrap();
    }
}
