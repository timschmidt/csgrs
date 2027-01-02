//! Incidence of selected polynomial branches in a shared exact source chart.
//!
//! Resultants discover candidate abscissas, never selected points. Each point
//! is replayed on both original fibers. Common factors retain selected branch
//! overlaps and the finite residual and mixed-component contacts.

use std::cmp::Ordering;

use hyperreal::RealSign;
use hypersolve::{
    BivariatePolynomial, CurveIntersectionResultantConfig, CurveIntersectionResultantStatus,
    CurveResultantParameter,
};

use super::*;
use crate::CurveFamily2;
use crate::curve::polynomial_is_zero;
use crate::{PolynomialCurveBranch2, Similarity2};

#[path = "polynomial_curve_pair_charts.rs"]
mod charts;
pub(super) use charts::PolynomialPairCorrespondence2;

/// Attribute invalid parameter or point data to implicit branch intersection.
fn invalid(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(
        CurveOperation2::Intersection,
        CurveFamily2::ImplicitPolynomial,
        cause,
    )
}

/// Preserve the reason an implicit branch intersection could not be certified.
fn blocked(reason: UncertaintyReason) -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Intersection,
        CurveFamily2::ImplicitPolynomial,
        reason,
    )
}

/// Unwrap a decided predicate or return the corresponding intersection blocker.
fn decided<T>(value: Classification<T>) -> ExactCurveResult<T> {
    match value {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(blocked(reason)),
    }
}

/// Compare source parameters by refinement and propagate an unresolved ordering.
fn order(
    a: &CurveParameter2,
    b: &CurveParameter2,
    policy: &CurveContext,
) -> ExactCurveResult<Ordering> {
    decided(a.cmp_by_refinement(b, policy).map_err(invalid)?)
}

/// Attribute temporary grid and list failures to the two selected
/// polynomial branches. Poll after allocation, including on a shortcut.
fn pair_storage<T>(result: Classification<T>) -> ExactCurveResult<T> {
    decided(crate::policy::classification_after_work(result))
        .map_err(|error| attribute_pair_refusal(error, [CurveFamily2::ImplicitPolynomial; 2]))
}

/// Insert a source abscissa in exact order. Only a proved duplicate
/// can skip insertion. Reserve before shifting any previously sorted cuts.
fn insert(
    values: &mut Vec<CurveParameter2>,
    value: CurveParameter2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    let mut i = 0;
    while i < values.len() && order(&values[i], &value, policy)?.is_lt() {
        i += 1;
    }
    if i == values.len() || !order(&values[i], &value, policy)?.is_eq() {
        pair_storage(crate::storage::reserve_for_append(values, 1))?;
        values.insert(i, value);
    }
    Ok(())
}

/// Keep the factor carrying each selected branch for derivative queries.
/// Move the residual equations or the common factor into place. Only two
/// selections of the common factor require a second copy of its rows.
fn selected_supports(
    support: BivariatePolynomial,
    [first, second]: [BivariatePolynomial; 2],
    a_shared: bool,
    b_shared: bool,
) -> ExactCurveResult<[BivariatePolynomial; 2]> {
    Ok(match (a_shared, b_shared) {
        (true, true) => [
            pair_storage(crate::storage::copy_bivariate(&support))?,
            support,
        ],
        (true, false) => [support, second],
        (false, true) => [first, support],
        (false, false) => [first, second],
    })
}

/// Eliminate the ordinate to obtain candidate source abscissas, preserving the solver's failure status.
fn resultant(equations: &[BivariatePolynomial; 2]) -> ExactCurveResult<Vec<Real>> {
    let report = hypersolve::curve_resultant::resultant_bivariate_polynomial_system_complete(
        &equations[0],
        &equations[1],
        CurveResultantParameter::First,
        CurveIntersectionResultantConfig::default(),
    );
    match report.status {
        CurveIntersectionResultantStatus::Constructed => Ok(report.resultant_coefficients),
        CurveIntersectionResultantStatus::StorageUnavailable => {
            Err(blocked(UncertaintyReason::StorageUnavailable))
        }
        CurveIntersectionResultantStatus::BudgetExhausted => {
            Err(blocked(UncertaintyReason::BudgetExhausted))
        }
        CurveIntersectionResultantStatus::UndecidedCoefficient => {
            Err(blocked(UncertaintyReason::Predicate))
        }
        _ => Err(blocked(UncertaintyReason::Unsupported)),
    }
}

/// Keep a retained boundary parameter when the candidate is proved equal.
fn local_parameter(
    curve: &Curve2,
    value: &CurveParameter2,
    policy: &CurveContext,
) -> ExactCurveResult<CurveParameter2> {
    for boundary in [
        curve.parameter_domain().start(),
        curve.parameter_domain().end(),
    ] {
        if order(value, boundary, policy)? == Ordering::Equal {
            return Ok(boundary.clone());
        }
    }
    Ok(value.clone())
}

/// Gradient polynomials for classifying the oriented contact of two selected graph branches.
struct TangentForms {
    /// First support's abscissa derivative, needed to recognize a smooth vertical tangent.
    first_x: BivariatePolynomial,
    /// First support's ordinate derivative for its increasing-abscissa tangent.
    first_y: BivariatePolynomial,
    /// Second support's ordinate derivative for its increasing-abscissa tangent.
    second_y: BivariatePolynomial,
    /// Gradient determinant `F_x G_y − G_x F_y` in the source chart.
    determinant: BivariatePolynomial,
    /// Whether both selected arcs lie on the same certified component.
    same_support: bool,
}

impl TangentForms {
    /// Build the partials and determinant on the first confirmed contact.
    /// A refused grid or denied work leaves the pair without a cached value.
    fn new(
        first: &BivariatePolynomial,
        second: &BivariatePolynomial,
        same_support: bool,
    ) -> ExactCurveResult<Self> {
        use CurveResultantParameter::{First, Second};
        pair_storage(Classification::Decided(()))?;
        let build = || {
            let first_x = first.partial_derivative(First)?;
            let first_y = first.partial_derivative(Second)?;
            let second_x = second.partial_derivative(First)?;
            let second_y = second.partial_derivative(Second)?;
            let determinant = first_x
                .product(&second_y)?
                .difference(&second_x.product(&first_y)?)?;
            Ok(Self {
                first_x,
                first_y,
                second_y,
                determinant,
                same_support,
            })
        };
        pair_storage(crate::storage::coefficient_storage(build()))
    }

    /// Classify the source-chart crossing. A singular or undecided slope
    /// can leave the sign unknown. Work or storage refusal in any sign
    /// proof blocks the intersection, including on a common support.
    fn cross(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<RealSign>> {
        let one = decided(crate::storage::first_variable(&[Real::one()]))?;
        let sign = |polynomial| {
            let proof =
                crate::bezier_offset::point_rational_form_sign(point, polynomial, &one, policy)
                    .map_err(invalid)?;
            decided(crate::policy::optional_predicate(proof))
        };
        let (Some(fy), Some(gy)) = (sign(&self.first_y)?, sign(&self.second_y)?) else {
            return Ok(None);
        };
        if self.same_support {
            // A smooth common support has one tangent line, including at a
            // vertical event. A singular gradient does not prove tangency.
            return Ok(
                if fy != RealSign::Zero || sign(&self.first_x)?.is_some_and(|s| s != RealSign::Zero)
                {
                    Some(RealSign::Zero)
                } else {
                    None
                },
            );
        }
        if fy == RealSign::Zero || gy == RealSign::Zero {
            return Ok(None);
        }
        Ok(sign(&self.determinant)?.map(|sign| {
            if (fy == RealSign::Negative) ^ (gy == RealSign::Negative) {
                negate(sign)
            } else {
                sign
            }
        }))
    }
}

/// Reverse an oriented crossing sign while preserving a zero determinant.
fn negate(sign: RealSign) -> RealSign {
    match sign {
        RealSign::Positive => RealSign::Negative,
        RealSign::Negative => RealSign::Positive,
        RealSign::Zero => RealSign::Zero,
    }
}

/// A common invertible image preserves source incidence and parameter order.
/// Compare affine coefficients by certified value, including an explicit
/// identity versus an unmapped source and retained rational maps certified as
/// exact similarities. This is a sufficient chart certificate; other images
/// retain their existing dispatch and capability blockers.
enum SharedChart {
    /// Both images have the same certified similarity.
    Similarity(
        /// Common source-to-world map, absent for the identity source chart.
        Option<Similarity2>,
    ),
    /// An exact nonsingular affine view that is not a similarity: its
    /// inverse map and whether it reverses orientation.
    Affine(
        /// Map a world contact back to the shared chart for derivative queries.
        crate::RationalMap2,
        /// Whether the forward affine map reverses crossing signs.
        bool,
    ),
    /// Equal retained maps certified injective on one rectangle containing
    /// both source domains, and whether their composition reverses
    /// orientation. Image contacts are exactly images of source contacts.
    Injective(
        /// Whether the certified common map reverses orientation on the shared rectangle.
        bool,
    ),
}

/// Identify a common similarity, equal nonsingular affine view, or shared map certified injective over both domains.
fn shared_chart(
    first: &PolynomialCurveBranch2,
    second: &PolynomialCurveBranch2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<SharedChart>> {
    if let Some(view) = shared_similarity(first, second, policy)? {
        return Ok(Some(SharedChart::Similarity(view)));
    }
    // Equal exact nonsingular affine views also share one source chart.
    let (Some(a), Some(b)) = (
        decided(crate::policy::optional_predicate(
            first.certify_affine_view(),
        ))?,
        decided(crate::policy::optional_predicate(
            second.certify_affine_view(),
        ))?,
    ) else {
        // A shared nonlinear map must be injective on one convex rectangle
        // containing BOTH domains. Separate certificates do not exclude two
        // disjoint source pieces having intersecting images.
        if !first.same_image_maps(second) {
            return Ok(None);
        }
        let [[a, b], [c, d]] = [first, second].map(|branch| {
            let domain = branch.topology().domain();
            [
                crate::Point2::new(domain.first[0].clone(), domain.second[0].clone()),
                crate::Point2::new(domain.first[1].clone(), domain.second[1].clone()),
            ]
        });
        let corners = [a, b, c, d];
        let Some(rectangle) = decided(crate::policy::optional_predicate(
            crate::Aabb2::from_points(&corners),
        ))?
        else {
            return Ok(None);
        };
        return Ok(
            decided(first.injective_image_orientation_on(&rectangle))?.map(SharedChart::Injective)
        );
    };
    let same = policy.strict_predicate_pass(|| -> ExactCurveResult<bool> {
        for (a, b) in a.iter().zip(&b) {
            if order(&a.clone().into(), &b.clone().into(), policy)? != Ordering::Equal {
                return Ok(false);
            }
        }
        Ok(true)
    })?;
    if !same {
        return Ok(None);
    }
    let Some((inverse, reverses)) = decided(first.inverse_affine_view())? else {
        return Ok(None);
    };
    Ok(Some(SharedChart::Affine(
        decided(crate::RationalMap2::from_affine(&inverse))?,
        reverses,
    )))
}

/// Compare the six coefficients under strict predicates, treating an untransformed source as the identity.
fn shared_similarity(
    first: &PolynomialCurveBranch2,
    second: &PolynomialCurveBranch2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<Option<Similarity2>>> {
    // Retained rational maps certified as exact similarities contribute their
    // composed affine view; returned points still evaluate each branch's
    // authoritative definition.
    let (Some(first_view), Some(second_view)) = (
        decided(crate::policy::optional_predicate(
            first.certify_similarity_view(),
        ))?,
        decided(crate::policy::optional_predicate(
            second.certify_similarity_view(),
        ))?,
    ) else {
        return Ok(None);
    };
    let coefficients = |view: &Option<Similarity2>| {
        view.as_ref().map_or_else(
            || {
                [
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                ]
            },
            |image| {
                let (a, b, d, e, x, y) = image.affine_components();
                [
                    a.clone(),
                    b.clone(),
                    d.clone(),
                    e.clone(),
                    x.clone(),
                    y.clone(),
                ]
            },
        )
    };
    let a = coefficients(&first_view);
    let b = coefficients(&second_view);
    let same = policy.strict_predicate_pass(|| -> ExactCurveResult<bool> {
        for (a, b) in a.into_iter().zip(b) {
            if order(&a.into(), &b.into(), policy)? != Ordering::Equal {
                return Ok(false);
            }
        }
        Ok(true)
    })?;
    if !same {
        return Ok(None);
    }
    Ok(Some(first_view.or(second_view)))
}

/// Two branches with different exact nonsingular affine views of one image
/// plane. Each branch's equation is composed exactly into the other's source
/// chart through `T_other^-1 T_self`; resultant roots there are complete
/// abscissa candidates on each branch, evaluated through its own selected
/// fibers. A contact is a pair of candidate points proved equal. Tangent
/// signs are left unclassified. A common component (zero resultant) keeps
/// the existing dispatch.
fn cross_chart_intersect(
    first: &Curve2,
    second: &Curve2,
    a: &PolynomialCurveBranch2,
    b: &PolynomialCurveBranch2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    let policy = &policy.strict_counterpart();
    let Some(first_points) = cross_chart_candidates(first, a, b, policy)? else {
        return Ok(None);
    };
    let Some(second_points) = cross_chart_candidates(second, b, a, policy)? else {
        return Ok(None);
    };
    let location = |parameter| CurveLocation2 {
        span_index: 0,
        span_range: CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
        local_parameter: parameter,
    };
    let mut contacts = Vec::new();
    for (first_parameter, point) in first_points {
        for (second_parameter, other) in &second_points {
            if decided(point.same_point(other, policy))? {
                append_intersection_entries(
                    [first.family(), second.family()],
                    &mut contacts,
                    [CurveIntersectionContact2 {
                        first: location(first_parameter),
                        second: location(second_parameter.clone()),
                        point,
                        certified_transverse: false,
                        tangent_cross_sign: None,
                    }],
                )?;
                break;
            }
        }
    }
    Ok(Some(publish_complete_intersection(
        [first.family(), second.family()],
        1,
        contacts,
        Vec::new(),
    )?))
}

/// Candidate parameters and points of `curve` (carried by `own`) that can
/// lie on `other`'s image: roots of the resultant of `own`'s equation and
/// `other`'s equation composed into `own`'s source chart, on `curve`'s domain.
/// Store only admitted roots. A refused entry discards the partial list.
fn cross_chart_candidates(
    curve: &Curve2,
    own: &PolynomialCurveBranch2,
    other: &PolynomialCurveBranch2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<Vec<(CurveParameter2, CurvePoint2)>>> {
    let (Some(view), Some(other_view)) = (
        decided(own.rational_determinant_affine_view())?,
        decided(other.rational_determinant_affine_view())?,
    ) else {
        return Ok(None);
    };
    let Some(inverse) = crate::transform::inverse_affine(other_view) else {
        return Ok(None);
    };
    // T_other^-1 after T_own, in the `[a, b, d, e, x, y]` affine convention.
    let composed = crate::transform::compose_affine(view, inverse);
    let one = decided(crate::storage::first_variable(&[Real::one()]))?;
    let map = decided(crate::RationalMap2::from_affine(&composed))?;
    let Some((transported, _)) = decided(crate::policy::optional_predicate(
        map.pullback(other.topology().geometric_equation(), &one),
    ))?
    else {
        return Ok(None);
    };
    let own_equation = decided(crate::storage::copy_bivariate(
        own.topology().geometric_equation(),
    ))?;
    let candidates = resultant(&[own_equation, transported])?;
    if polynomial_is_zero(&candidates, policy)? {
        // A common component keeps the existing dispatch.
        return Ok(None);
    }
    let [low, high] = decided(
        curve
            .parameter_domain()
            .ordered_endpoints(policy)
            .map_err(invalid)?,
    )?;
    let mut points = Vec::new();
    for value in own.section_abscissas(candidates)? {
        if order(&value, low, policy)? == Ordering::Less
            || order(&value, high, policy)? == Ordering::Greater
        {
            continue;
        }
        let parameter = local_parameter(curve, &value, policy)?;
        let point = curve.point_at_with_policy(&parameter, policy)?.into_value();
        pair_storage(crate::storage::push(&mut points, (parameter, point)))?;
    }
    Ok(Some(points))
}

/// Intersect two selected graphs. Check source candidates by point equality, clip component overlaps to both domains, and transport crossing signs through each traversal.
pub(super) fn intersect(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    let (Some(a), Some(b)) = (first.polynomial_branch(), second.polynomial_branch()) else {
        return Ok(None);
    };
    let Some(chart) = shared_chart(a, b, policy)? else {
        if let Some(result) = charts::intersect(first, second, &policy.strict_counterpart())? {
            return Ok(Some(result));
        }
        return cross_chart_intersect(first, second, a, b, policy);
    };
    let (inverse, affine_inverse, reflected) = match &chart {
        SharedChart::Similarity(image) => (
            image
                .as_ref()
                .map(Similarity2::inverse)
                .transpose()
                .map_err(invalid)?,
            None,
            image
                .as_ref()
                .is_some_and(Similarity2::reverses_orientation),
        ),
        SharedChart::Affine(map, reverses) => (None, Some(map), *reverses),
        SharedChart::Injective(reverses) => (None, None, *reverses),
    };
    // A nonlinear chart has no inverse map: tangent forms read the first
    // branch's own source point at the contact abscissa.
    let source_curve = if matches!(chart, SharedChart::Injective(_)) {
        Some(Curve2::from_polynomial_branch(
            a.source_branch(policy)?,
            CurveOperation2::Intersection,
        )?)
    } else {
        None
    };
    let policy = &policy.strict_counterpart();
    let [a_low, a_high] = decided(
        first
            .parameter_domain()
            .ordered_endpoints(policy)
            .map_err(invalid)?,
    )?;
    let [b_low, b_high] = decided(
        second
            .parameter_domain()
            .ordered_endpoints(policy)
            .map_err(invalid)?,
    )?;
    let low = if order(a_low, b_low, policy)? == Ordering::Less {
        b_low
    } else {
        a_low
    };
    let high = if order(a_high, b_high, policy)? == Ordering::Greater {
        b_high
    } else {
        a_high
    };
    let interval_order = order(low, high, policy)?;
    if interval_order == Ordering::Greater {
        return Ok(Some(publish_complete_intersection(
            [first.family(), second.family()],
            1,
            Vec::new(),
            Vec::new(),
        )?));
    }

    let mut tangent_supports = [
        pair_storage(crate::storage::copy_bivariate(
            a.topology().graph_equation(),
        ))?,
        pair_storage(crate::storage::copy_bivariate(
            b.topology().graph_equation(),
        ))?,
    ];
    // Distinct roots of one checked slab can meet only at its retained event
    // incidences. Do not rebuild the opposite branch at an algebraic trim that
    // the source topology already proves cannot be an interior contact.
    let topology_boundaries = a.distinct_slab_branch_contacts(b)?;
    let mut candidates = if topology_boundaries.is_some() {
        None
    } else {
        Some(resultant(&tangent_supports)?)
    };
    let mut shared_selected_support = topology_boundaries.is_some();
    let mut endpoints = false;
    if let Some(coefficients) = &candidates
        && polynomial_is_zero(coefficients, policy)?
    {
        let components = decided(
            hypersolve::bivariate_components::extract_bivariate_system_components(
                tangent_supports,
                CurveIntersectionResultantConfig::default(),
            ),
        )?;
        let Some(support) = components.support else {
            return Err(blocked(UncertaintyReason::Unsupported));
        };
        let a_shared = a.selects_component(&support, policy)?;
        let b_shared = b.selects_component(&support, policy)?;
        if a_shared && b_shared && interval_order == Ordering::Less {
            let sample = CurveParameter2::from(decided(
                low.strict_scalar_between_ordered(high, policy)
                    .map_err(invalid)?,
            )?);
            let p = first.point_at_with_policy(&sample, policy)?.into_value();
            let q = second.point_at_with_policy(&sample, policy)?.into_value();
            if decided(p.same_point(&q, policy))? {
                // Each checked geometric support has simple open-fiber roots. The
                // same selected common root cannot separate before an event.
                let (start, end) = if first.source_traversal_is_reversed() {
                    (high, low)
                } else {
                    (low, high)
                };
                let range = CurveParameterRange2::new_validated(start.clone(), end.clone());
                // The identity chart must cover the original source domain,
                // including negative and nonunit abscissas. The retained
                // overlap supplies its selected branch and active trim.
                let [source_low, source_high] = &a.topology().domain().first;
                let source_range = ParamRange::new(source_low.clone(), source_high.clone());
                return Ok(Some(publish_complete_intersection(
                    [first.family(), second.family()],
                    1,
                    Vec::new(),
                    singleton_intersection_entry(
                        [first.family(), second.family()],
                        CurveIntersectionOverlap2 {
                            first_span_index: 0,
                            second_span_index: 0,
                            first_range: range.clone(),
                            second_range: range,
                            orientation: if first.source_traversal_is_reversed()
                                ^ second.source_traversal_is_reversed()
                            {
                                CurveOverlapOrientation2::Reversed
                            } else {
                                CurveOverlapOrientation2::Same
                            },
                            endpoint_inclusion: [true, true],
                            parameter_correspondence: CurveOverlapCorrespondence2::affine(
                                &source_range,
                                &source_range,
                            ),
                        },
                    )?,
                )?));
            }
        }
        shared_selected_support = a_shared && b_shared;
        // A mixed contact with the common factor is a projection event of
        // the source containing both factors. Its selected slab ends there.
        // Keep those boundaries as well as isolated residual-system roots.
        endpoints = true;
        candidates = Some(resultant(&components.residual_equations)?);
        tangent_supports =
            selected_supports(support, components.residual_equations, a_shared, b_shared)?;
    }
    let abscissas = match candidates {
        Some(coefficients) => a.section_abscissas(coefficients)?,
        None => topology_boundaries.expect("complete checked slab incidence"),
    };
    let bounds = endpoints.then(|| [low.clone(), high.clone()]);
    let mut retained = Vec::new();
    for value in abscissas.into_iter().chain(bounds.into_iter().flatten()) {
        if order(&value, low, policy)? == Ordering::Less
            || order(&value, high, policy)? == Ordering::Greater
        {
            continue;
        }
        insert(&mut retained, value, policy)?;
    }
    let forms = once_cell::unsync::OnceCell::new();
    let mut contacts = Vec::new();
    for value in retained {
        let first_parameter = local_parameter(first, &value, policy)?;
        let second_parameter = local_parameter(second, &value, policy)?;
        let point = first
            .point_at_with_policy(&first_parameter, policy)?
            .into_value();
        let other = second
            .point_at_with_policy(&second_parameter, policy)?
            .into_value();
        if !decided(point.same_point(&other, policy))? {
            continue;
        }
        let forms = forms.get_or_try_init(|| {
            TangentForms::new(
                &tangent_supports[0],
                &tangent_supports[1],
                shared_selected_support,
            )
        })?;
        let source_point = match (affine_inverse, &source_curve) {
            (_, Some(source)) => source
                .point_at_with_policy(&local_parameter(source, &value, policy)?, policy)?
                .into_value(),
            (Some(map), None) => point.rational_image(map)?,
            (None, None) => match &inverse {
                Some(inverse) => CurvePoint2::from(
                    crate::bezier_offset::BezierSimilarityPoint2::new(
                        point.clone(),
                        inverse.clone(),
                        policy,
                    )
                    .map_err(invalid)?,
                ),
                None => point.clone(),
            },
        };
        let tangent_cross_sign = forms.cross(&source_point, policy)?.map(|sign| {
            if reflected
                ^ first.source_traversal_is_reversed()
                ^ second.source_traversal_is_reversed()
            {
                negate(sign)
            } else {
                sign
            }
        });
        let location = |parameter| CurveLocation2 {
            span_index: 0,
            span_range: CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
            local_parameter: parameter,
        };
        append_intersection_entries(
            [first.family(), second.family()],
            &mut contacts,
            [CurveIntersectionContact2 {
                first: location(first_parameter),
                second: location(second_parameter),
                point,
                certified_transverse: tangent_cross_sign.is_some_and(|sign| sign != RealSign::Zero),
                tangent_cross_sign,
            }],
        )?;
    }
    Ok(Some(publish_complete_intersection(
        [first.family(), second.family()],
        1,
        contacts,
        Vec::new(),
    )?))
}

/// Eliminate u from u² − t and u² − 1. A refused Bézout table
/// blocks the intersection. A retry recovers (t − 1)².
#[test]
fn refused_bezout_table_blocks_projection() {
    let equations = [
        BivariatePolynomial::new(vec![vec![0.into(), 0.into(), 1.into()], vec![(-1).into()]]),
        BivariatePolynomial::new(vec![vec![(-1).into(), 0.into(), 1.into()]]),
    ];
    let run = || resultant(&equations);
    assert_eq!(
        crate::bezier_offset::refuse_matching_row::<Vec<Real>, _>(4, 0, run),
        Err(blocked(UncertaintyReason::StorageUnavailable))
    );
    assert_eq!(run().unwrap(), [Real::one(), Real::from(-2), Real::one()]);
}

/// At (1/2, ∛(1/2)), the increasing graph of y³ = x crosses the
/// horizontal graph 2y³ = 1 with negative sign. A refused pullback
/// must not turn the determinant into a missing optional sign.
#[test]
fn polynomial_tangent_storage_retry() {
    use crate::test_support::{bivariate, cube_root_half_point};
    let identity = crate::RationalMap2::new(
        [bivariate(&[&[], &[1]]), bivariate(&[&[0, 1]])],
        bivariate(&[&[1]]),
    );
    let point = cube_root_half_point().rational_image(&identity).unwrap();
    let forms = TangentForms::new(
        &bivariate(&[&[0, 0, 0, 1], &[-1]]),
        &bivariate(&[&[-1, 0, 0, 2]]),
        false,
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || forms.cross(&point, &policy);
        for skip in 0..4 {
            assert_eq!(
                crate::storage::with_refused_workspace(1, skip, query),
                Err(blocked(UncertaintyReason::StorageUnavailable))
            );
        }
        assert_eq!(query().unwrap(), Some(RealSign::Negative));
    }
}

/// For F=y+x⁵ and G=2y+x⁵ the determinant is 5x⁴. Refuse all four
/// partial tables, both ten-row products and their difference. A retry
/// must recover the coefficient and preserve the padded high rows.
#[test]
fn polynomial_tangent_grid_retry() {
    use crate::bezier_offset::refuse_matching_row;
    use crate::test_support::{after_denial, bivariate, check_rational_dispatch};
    let f = bivariate(&[&[0, 1], &[], &[], &[], &[], &[1]]);
    let g = bivariate(&[&[0, 2], &[], &[], &[], &[], &[1]]);
    let query = || TangentForms::new(&f, &g, false).map(|v| v.determinant);
    let families = [CurveFamily2::ImplicitPolynomial; 2];
    after_denial(|| {
        assert_eq!(
            query(),
            Err(ExactCurveError::blocked_pair(
                CurveOperation2::Intersection,
                families[0],
                families[1],
                UncertaintyReason::BudgetExhausted
            ))
        );
    });
    for (rows, count) in [(5, 2), (6, 2), (10, 3)] {
        for skip in 0..count {
            assert_eq!(
                refuse_matching_row::<Vec<Real>, _>(rows, skip, query),
                Err(span_pair_storage_error(families))
            );
        }
    }
    let mut expected = vec![vec![Real::zero()]; 10];
    expected[4][0] = Real::from(5);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let value = crate::evaluate_under(policy.predicate_policy(), || {
            check_rational_dispatch((0, 6), query)
        })
        .certified()
        .unwrap()
        .unwrap();
        assert_eq!(value.coefficients, expected);
    }
}
