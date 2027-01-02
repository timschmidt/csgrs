//! Rational substitution proposes sections; original fibers select contacts.

use std::cmp::Ordering;

use hyperreal::RealSign;
use hypersolve::bivariate_arithmetic::{
    bivariate_active_total_degree, polynomial_quotient_derivative_numerator,
    polynomial_rational_tangent_dot,
};
use hypersolve::{BivariatePolynomial, CurveResultantParameter};

use super::*;
use crate::bezier_split::CurveParameterDomain2;
use crate::curve::polynomial_is_zero;
use crate::curve_support::CurveSupport2;
use crate::{BezierParameterPolynomial, BezierSplitFragment2, CurveFamily2, Similarity2};

#[path = "polynomial_curve_rational_overlap.rs"]
mod overlap;
pub(super) use overlap::PolynomialRationalCorrespondence2;

/// Pullback from the geometric image to the coordinates of the defining graph.
struct SourceChart {
    /// Image-to-source similarity used to express rational spans in the graph coordinates.
    inverse: Option<Similarity2>,
    /// First inverse coordinate as an affine form on points in the original image.
    x: [Real; 3],
    /// Whether the similarity reverses orientation.
    reflected: bool,
}

/// Use the native graph or invert its rational-coefficient image similarity.
/// A chain of rational maps or nonrational similarity coefficients declines this specialization.
fn source_chart(branch: &crate::PolynomialCurveBranch2) -> ExactCurveResult<Option<SourceChart>> {
    if !branch.rational_maps().is_empty() {
        return Ok(None);
    }
    let Some(image) = branch.image_transform() else {
        return Ok(Some(SourceChart {
            inverse: None,
            x: [Real::one(), Real::zero(), Real::zero()],
            reflected: false,
        }));
    };
    let (a, b, c, d, x, y) = image.affine_components();
    if [a, b, c, d, x, y]
        .iter()
        .any(|value| value.exact_rational_ref().is_none())
    {
        return Ok(None);
    }
    let inverse = image.inverse().map_err(invalid)?;
    let (a, b, _, _, x, _) = inverse.affine_components();
    Ok(Some(SourceChart {
        x: [a.clone(), b.clone(), x.clone()],
        inverse: Some(inverse),
        reflected: image.reverses_orientation(),
    }))
}

/// Attach the implicit-polynomial intersection context to an invalid construction.
fn invalid(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(
        CurveOperation2::Intersection,
        CurveFamily2::ImplicitPolynomial,
        cause,
    )
}

/// Retain the reason an implicit-polynomial intersection could not be decided.
fn blocked(reason: UncertaintyReason) -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Intersection,
        CurveFamily2::ImplicitPolynomial,
        reason,
    )
}

/// Require a decided value before consuming a predicate or isolation result.
fn decided<T>(result: CurveResult<Classification<T>>) -> ExactCurveResult<T> {
    match result.map_err(invalid)? {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(blocked(reason)),
    }
}

/// Substitute the homogeneous rational parameterization into a bivariate polynomial
/// at the requested homogenizing degree and return its univariate power coefficients.
fn compose(
    polynomial: &BivariatePolynomial,
    x: &[Real],
    y: &[Real],
    w: &[Real],
    degree: usize,
) -> ExactCurveResult<Vec<Real>> {
    let lift = |coefficients| decided(Ok(crate::storage::first_variable(coefficients)));
    decided(Ok(crate::storage::compose_column(
        polynomial,
        [&lift(x)?, &lift(y)?, &lift(w)?],
        degree,
    )))
}

/// Pullback of a graph equation and its regular tangent tests to a rational parameter.
struct Section {
    /// Homogenized defining equation along the rational span. Its roots are candidates.
    equation: Vec<Real>,
    /// Ordinate partial derivative along the span at the common gradient degree.
    fy: Vec<Real>,
    /// Dot product of the substituted gradient and the rational derivative numerators.
    cross: Vec<Real>,
}

impl Section {
    /// Substitute the curve into the equation and both partials. Use a common weight
    /// power for the partials so the tangent sign is valid for either sign of the weight.
    /// Refused partials, substitution rows or tangent products block the
    /// whole section. The caller still checks the original parameter domain.
    fn new(equation: &BivariatePolynomial, curve: &RationalBezier2) -> ExactCurveResult<Self> {
        decided(Ok(crate::policy::poll_work()))?;
        let basis = curve.homogeneous_power_basis().map_err(invalid)?;
        let (x, y, w) = (&basis.x_numerator, &basis.y_numerator, &basis.weight);
        let degree = |polynomial: &BivariatePolynomial| {
            bivariate_active_total_degree(polynomial)
                .ok_or_else(|| blocked(UncertaintyReason::Unsupported))
        };
        let partial = |axis| {
            decided(Ok(crate::storage::coefficient_storage(
                equation.partial_derivative(axis),
            )))
        };
        let fx = partial(CurveResultantParameter::First)?;
        let fy = partial(CurveResultantParameter::Second)?;
        let gradient_degree = degree(&fx)?.max(degree(&fy)?);
        let fx = compose(&fx, x, y, w, gradient_degree)?;
        let fy = compose(&fy, x, y, w, gradient_degree)?;
        let cross = polynomial_rational_tangent_dot([&fx, &fy], [x, y, w])
            .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))?;
        decided(Ok(crate::policy::decided_after_work(Self {
            equation: compose(equation, x, y, w, degree(equation)?)?,
            fy,
            cross,
        })))
    }

    /// Recover the cross sign for increasing graph abscissa against increasing rational
    /// parameter. A zero ordinate partial gives no regular graph tangent certificate.
    fn cross(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<RealSign>> {
        let sign = |coefficients: &[Real]| {
            let proof = parameter
                .polynomial_sign(coefficients, policy)
                .map_err(invalid)?;
            decided(Ok(crate::policy::optional_specialization(proof.map(Some))))
        };
        let Some(fy) = sign(&self.fy)? else {
            return Ok(None);
        };
        if fy == RealSign::Zero {
            return Ok(None);
        }
        Ok(sign(&self.cross)?.map(|value| {
            if fy == RealSign::Negative {
                negate(value)
            } else {
                value
            }
        }))
    }
}

/// Reverse the sign of a tangent cross product when traversal or chart orientation flips.
fn negate(value: RealSign) -> RealSign {
    match value {
        RealSign::Positive => RealSign::Negative,
        RealSign::Negative => RealSign::Positive,
        RealSign::Zero => RealSign::Zero,
    }
}

/// Recover the graph abscissa from an original point, retaining the branch’s selected
/// endpoint on equality and declining a point outside the branch domain.
fn branch_parameter(
    curve: &Curve2,
    point: &CurvePoint2,
    x_form: &[Real; 3],
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveParameter2>> {
    let value = decided(crate::bezier_offset::point_affine_form_parameter(
        point, x_form, policy,
    ))?;
    for (boundary, outside) in [
        (curve.parameter_domain().start(), Ordering::Less),
        (curve.parameter_domain().end(), Ordering::Greater),
    ] {
        match decided(value.cmp_by_refinement(boundary, policy))? {
            Ordering::Equal => return Ok(Some(boundary.clone())),
            order if order == outside => return Ok(None),
            _ => {}
        }
    }
    Ok(Some(value))
}

/// Append a contact unless both source locations already occur as a pair.
/// Distinct parameter visits to the same geometric point can therefore survive.
fn append_contact(
    families: [CurveFamily2; 2],
    contacts: &mut Vec<CurveIntersectionContact2>,
    contact: CurveIntersectionContact2,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    for previous in contacts.iter() {
        let same = |a: &CurveLocation2, b: &CurveLocation2| -> ExactCurveResult<bool> {
            let a = decided(a.parameter_with_policy(policy))?;
            let b = decided(b.parameter_with_policy(policy))?;
            Ok(decided(a.cmp_by_refinement(&b, policy))? == Ordering::Equal)
        };
        if same(&previous.first, &contact.first)? && same(&previous.second, &contact.second)? {
            return Ok(());
        }
    }
    append_intersection_entries(families, contacts, [contact])?;
    Ok(())
}

/// Intersect a selected graph with the rational spans of the other operand under strict
/// predicates. Check each isolated candidate against the selected graph point, and send
/// identically vanishing substitutions to the common-support solver. A constant
/// span contributes a parameter product only on its selected graph. A missing rational
/// span or source chart declines this specialization for the whole pair.
pub(super) fn intersect(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    let families = [first.family(), second.family()];
    let (branch_curve, curve, branch_first) =
        match (first.polynomial_branch(), second.polynomial_branch()) {
            (Some(_), None) => (first, second, true),
            (None, Some(_)) => (second, first, false),
            _ => return Ok(None),
        };
    let branch = branch_curve
        .polynomial_branch()
        .expect("selected polynomial dispatch");
    let Some(chart) = source_chart(branch)? else {
        return Ok(None);
    };
    let strict = policy.strict_counterpart();
    let policy = &strict;
    let spans = pair_decision(
        first,
        second,
        curve.source_span_table(policy, CurveOperation2::Intersection)?,
    )?;
    let mut contacts = Vec::new();
    let mut overlaps = Vec::new();
    let mut components = Vec::new();
    for (span_index, span) in spans.iter().enumerate() {
        let Some(rational) =
            decided(CurveSupport2::from_fragment(&span.fragment).exact_rational_component(policy))?
        else {
            return Ok(None);
        };
        let rational = match &chart.inverse {
            Some(inverse) => rational.transform_similarity(inverse).map_err(invalid)?,
            None => rational,
        };
        let mut section = Section::new(branch.topology().graph_equation(), &rational)
            .map_err(|error| attribute_pair_refusal(error, families))?;
        let range = if matches!(span.fragment, BezierSplitFragment2::Materialized { .. }) {
            CurveParameterRange2::unit()
        } else {
            span.fragment.curve_region_parameter_range()
        };
        let envelope = decided(rational.finite_discovery_envelope(&range, policy))?;
        if polynomial_is_zero(&section.equation, policy)? {
            let Some((new_contacts, new_overlaps)) = overlap::intersect(
                families,
                branch_curve,
                overlap::Span {
                    span,
                    index: span_index,
                    rational: &rational,
                    range: &range,
                    envelope: &envelope,
                    section: &section,
                    source_x: &chart.x,
                    reflected: chart.reflected,
                },
                branch_first,
                policy,
                &mut components,
            )?
            else {
                return Ok(None);
            };
            for contact in new_contacts {
                append_contact(families, &mut contacts, contact, policy)?;
            }
            append_intersection_entries(families, &mut overlaps, new_overlaps)?;
            continue;
        }
        if polynomial_is_zero(section.equation.get(1..).unwrap_or(&[]), policy)? {
            continue;
        }
        let (lower, upper) = envelope
            .scalar_endpoints()
            .expect("finite discovery envelope is represented");
        let polynomial = decided(BezierParameterPolynomial::try_new_power_basis_with_policy(
            std::mem::take(&mut section.equation),
            policy,
        ))?;
        let candidates = decided(polynomial.isolate_interval_roots(lower, upper, policy))?;
        let fragment = span.curve(CurveOperation2::Intersection)?;
        for candidate in candidates {
            let parameter = CurveParameter2::from(candidate.clone());
            if !decided(
                CurveParameterDomain2::new(&range, None)
                    .contains_finite_parameter(&parameter, policy),
            )? {
                continue;
            }
            let point = fragment
                .point_at_with_policy(&parameter, policy)?
                .into_value();
            let Some(source_parameter) = branch_parameter(branch_curve, &point, &chart.x, policy)?
            else {
                continue;
            };
            let source_point = branch_curve
                .point_at_with_policy(&source_parameter, policy)?
                .into_value();
            match point.same_point(&source_point, policy) {
                Classification::Decided(false) => continue,
                Classification::Decided(true) => {}
                Classification::Uncertain(reason) => return Err(blocked(reason)),
            }
            let branch_location = CurveLocation2::new(
                0,
                CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
                source_parameter,
            );
            let flip = branch.is_reversed()
                ^ span.fragment.source_is_reversed()
                ^ !branch_first
                ^ chart.reflected;
            let cross = section
                .cross(&parameter, policy)?
                .map(|value| if flip { negate(value) } else { value });
            let location = CurveLocation2::new(span_index, span.chart(), parameter);
            let (first, second) = if branch_first {
                (branch_location, location)
            } else {
                (location, branch_location)
            };
            append_contact(
                families,
                &mut contacts,
                CurveIntersectionContact2 {
                    first,
                    second,
                    point: source_point,
                    tangent_cross_sign: cross,
                    certified_transverse: cross.is_some_and(|sign| sign != RealSign::Zero),
                },
                policy,
            )?;
        }
    }
    // An endpoint shared by a rejected neighboring chart and an admitted
    // overlap is already represented by that closed overlap. Both locations
    // must belong to the same monotone correspondence; point proximity alone
    // never removes a contact, and a separate source visit remains distinct.
    let mut isolated = Vec::new();
    'contact: for contact in contacts {
        for overlap in &overlaps {
            if contact.first.span_index == overlap.first_span_index
                && contact.second.span_index == overlap.second_span_index
                && decided(
                    CurveParameterDomain2::new(&overlap.first_range, None)
                        .contains_finite_parameter(&contact.first.local_parameter, policy),
                )?
                && decided(
                    CurveParameterDomain2::new(&overlap.second_range, None)
                        .contains_finite_parameter(&contact.second.local_parameter, policy),
                )?
            {
                continue 'contact;
            }
        }
        append_intersection_entries(families, &mut isolated, [contact])?;
    }
    publish_intersection(
        families,
        spans.len(),
        isolated,
        overlaps,
        Vec::new(),
        components,
    )
    .map(Some)
}

/// Check tangent evidence at a regular point when the surrounding work scope stops.
#[cfg(test)]
mod tests {
    use super::*;
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    /// Pull y+x⁵ back to the weighted cubic. Both gradient terms
    /// and their sum have 18 slots. The numerator is W⁶ times the
    /// directional derivative. Check both endpoint jets after refusal.
    #[test]
    fn rational_tangent_rows_retry() {
        use crate::bezier_offset::refuse_matching_row;
        use crate::test_support::{
            after_denial, bivariate, check_rational_dispatch, weighted_cubic,
        };
        let equation = bivariate(&[&[0, 1], &[], &[], &[], &[], &[1]]);
        let curve = weighted_cubic();
        curve.homogeneous_power_basis().unwrap();
        let query = || Section::new(&equation, &curve).map(|v| v.cross);
        after_denial(|| assert_eq!(query(), Err(blocked(UncertaintyReason::BudgetExhausted))));
        for rows in [5, 6] {
            assert_eq!(
                refuse_matching_row::<Vec<Real>, _>(rows, 0, query),
                Err(blocked(UncertaintyReason::StorageUnavailable))
            );
        }
        for skip in 0..3 {
            assert_eq!(
                refuse_matching_row::<Real, _>(18, skip, query),
                Err(blocked(UncertaintyReason::StorageUnavailable))
            );
        }
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let cross = crate::evaluate_under(policy.predicate_policy(), || {
                check_rational_dispatch((0, 1291), query)
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(cross.len(), 18);
            assert_eq!(cross[0], Real::from(18));
            // At (4,0) the rational derivative is (9/4,−27/4) and W=4.
            assert_eq!(
                Real::eval_poly(&cross, &Real::one()),
                Real::from(4_i32.pow(5) * (5 * 4_i32.pow(4) * 9 - 27))
            );
            assert_eq!(cross[16..], [Real::zero(), Real::zero()]);
        }
    }

    /// For F=y and C(t)=(t,t), the source tangent cross is positive.
    /// Reusing that exact sign inside an exhausted scope must retain the refusal.
    #[test]
    fn tangent_sign_respects_exhaustion_and_retry() {
        let section = Section {
            equation: vec![Real::zero(), Real::one()],
            fy: vec![Real::one()],
            cross: vec![Real::one()],
        };
        let t = Real::zero().into();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let stopped = with_budget(WorkBudget::ZERO, || {
                consume(WorkKind::RootRefinement, 1).unwrap_err();
                assert!(matches!(
                    section.cross(&t, &policy),
                    Err(ExactCurveError::Blocked(blocker))
                        if blocker.reason() == UncertaintyReason::BudgetExhausted
                ));
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(
                section.cross(&t, &policy).unwrap(),
                Some(RealSign::Positive)
            );
        }
    }

    /// For y=x⁵ and the quadratic (2t,0) the gradient pullback
    /// has nine slots. Refusing its column must identify both operands.
    /// The sole intersection at the origin has parallel tangents.
    #[test]
    fn rational_section_ordered_refusal() {
        use crate::test_support::{
            assert_same_point, check_rational_dispatch, point, polynomial_graph,
        };
        let branch = polynomial_graph(&[&[0, 1], &[], &[], &[], &[], &[-1]]);
        let span = Curve2::try_from(crate::QuadraticBezier2::new(
            point(0, 0),
            point(1, 0),
            point(2, 0),
        ))
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (a, b) in [(&branch, &span), (&span, &branch)] {
                let query = || intersect(a, b, &policy);
                assert_eq!(
                    crate::storage::refuse_workspace_for::<Real, _>(9, query).unwrap_err(),
                    span_pair_storage_error([a.family(), b.family()])
                );
                let report = check_rational_dispatch((15, 728), query).unwrap().unwrap();
                assert!(report.is_complete() && report.overlaps().is_empty());
                let [contact] = report.contacts() else {
                    panic!("one root at zero")
                };
                assert_same_point(contact.point(), &point(0, 0).into(), &policy);
                assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Zero));
            }
        }
    }
}
