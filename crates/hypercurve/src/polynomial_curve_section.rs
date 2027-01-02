//! Sections of retained polynomial graph branches by exact lines.
//!
//! A graph branch is parameterized by the first coordinate of its source
//! polynomial. The branch's own fiber authority selects every point it shares
//! with a line of that plane. The line parameter is an affine form of that
//! correlated image point, using its ordinate on a nonhorizontal line and
//! its abscissa on a horizontal line. Generated chords retain parameters
//! defined by points on their supporting line. Both active domains clip the
//! result before publication.

use std::cmp::Ordering;

use super::*;
use crate::CurveFamily2;
use crate::curve::PolynomialLineSections2;

#[path = "polynomial_curve_chord.rs"]
mod polynomial_curve_chord;
pub(super) use polynomial_curve_chord::PolynomialChordCorrespondence2;

/// A line view proved to have the same parameterization as the original
/// source span. A general collinear rational span is insufficient: its
/// nonlinear parameter correspondence must keep its own incidence path.
fn parameterized_line(
    curve: &Curve2,
    span: &crate::curve::CurveSourceSpan2,
    mapped_branch: bool,
    policy: &CurveContext,
) -> ExactCurveResult<Option<crate::LineSeg2>> {
    let source = curve
        .source_restriction()
        .map_or(curve, |(source, _, _)| source);
    if let Some(CurveGeometry2::Line(line)) = source.geometry() {
        return Ok(Some(line.clone()));
    }
    // Unmapped rational incidence already owns component and tangent recipes.
    // Use this additional view when an image map needs line pullback instead.
    if !mapped_branch {
        return Ok(None);
    }
    Ok(decided(
        crate::curve_support::CurveSupport2::from_fragment(&span.fragment)
            .exact_rational_component(policy),
    )?
    .and_then(|rational| rational.exact_linear_parameterization_line()))
}

/// Translate the line-section predicate outcome into a value, a typed blocker or invalid input.
fn decided<T>(value: CurveResult<Classification<T>>) -> ExactCurveResult<T> {
    let family = CurveFamily2::ImplicitPolynomial;
    match value
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Intersection, family, cause))?
    {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::Intersection,
            family,
            reason,
        )),
    }
}

/// Recover the caller's operand order for errors on graph and chord sections.
fn section_families(line: &Curve2, branch_first: bool) -> [CurveFamily2; 2] {
    if branch_first {
        [CurveFamily2::ImplicitPolynomial, line.family()]
    } else {
        [line.family(), CurveFamily2::ImplicitPolynomial]
    }
}

/// Clips a caller-certified common supporting line in the original source
/// chart. Reuse the same correspondence authority as native line overlaps;
/// source abscissas and native parameters are never rebased on the trim.
fn shared_line_section(
    branch_curve: &Curve2,
    line_curve: &Curve2,
    branch_first: bool,
    abscissas: [Real; 2],
    chart: &CurveSpanRange2,
    policy: &CurveContext,
) -> ExactCurveResult<CurveIntersectionResult2> {
    let [x0, x1] = abscissas;
    let reversed_map = decided(
        CurveParameter2::from(x0.clone())
            .cmp_by_refinement(&x1.clone().into(), &policy.strict_counterpart()),
    )? == Ordering::Greater;
    let correspondence = CurveOverlapCorrespondence2::affine(
        &ParamRange::new(x0.clone(), x1.clone()),
        &ParamRange::new(Real::zero(), Real::one()),
    );
    let ranges = decided(correspondence.clipped_ranges(
        branch_curve.parameter_domain(),
        line_curve.parameter_domain(),
        policy,
    ))?;
    if let Some((mut branch_range, mut line_range)) = ranges {
        let branch_reversed = branch_curve.source_traversal_is_reversed();
        let line_reversed = line_curve.source_traversal_is_reversed();
        let reverse_pair = if branch_first {
            branch_reversed
        } else {
            reversed_map != line_reversed
        };
        if reverse_pair {
            branch_range = CurveParameterRange2::new_validated(
                branch_range.end().clone(),
                branch_range.start().clone(),
            );
            line_range = CurveParameterRange2::new_validated(
                line_range.end().clone(),
                line_range.start().clone(),
            );
        }
        let (first_range, second_range, parameter_correspondence) = if branch_first {
            (branch_range, line_range, correspondence)
        } else {
            let CurveOverlapCorrespondence2::Rational { source, .. } = correspondence else {
                unreachable!("the certified affine constructor returns a rational correspondence")
            };
            (
                line_range,
                branch_range,
                CurveOverlapCorrespondence2::Rational {
                    source,
                    swapped: true,
                },
            )
        };
        return publish_complete_intersection(
            section_families(line_curve, branch_first),
            1,
            Vec::new(),
            singleton_intersection_entry(
                section_families(line_curve, branch_first),
                CurveIntersectionOverlap2 {
                    first_span_index: 0,
                    second_span_index: 0,
                    first_range,
                    second_range,
                    orientation: if reversed_map ^ branch_reversed ^ line_reversed {
                        CurveOverlapOrientation2::Reversed
                    } else {
                        CurveOverlapOrientation2::Same
                    },
                    endpoint_inclusion: [true, true],
                    parameter_correspondence,
                },
            )?,
        );
    }

    // Positive-length clipping deliberately omits singleton intersections.
    // Two closed nonempty intervals meet at one point only when the lower
    // end of one equals the upper end of the other.
    let dx = &x1 - &x0;
    let source_start = decided(
        line_curve
            .parameter_domain()
            .start()
            .affine_image_unbounded(&dx, &x0, policy),
    )?;
    let source_end = decided(
        line_curve
            .parameter_domain()
            .end()
            .affine_image_unbounded(&dx, &x0, policy),
    )?;
    let line_source_range = CurveParameterRange2::new_validated(source_start, source_end);
    let [line_low, line_high] = decided(line_source_range.ordered_endpoints(policy))?;
    let [branch_low, branch_high] =
        decided(branch_curve.parameter_domain().ordered_endpoints(policy))?;
    for (branch_parameter, line_boundary) in [(branch_low, line_high), (branch_high, line_low)] {
        if decided(branch_parameter.cmp_by_refinement(line_boundary, policy))? != Ordering::Equal {
            continue;
        }
        let point = branch_curve
            .point_at_with_policy(branch_parameter, policy)?
            .into_value();
        let parameter = decided(correspondence.map_parameter(branch_parameter, true, policy))?
            .ok_or_else(|| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    CurveFamily2::Line,
                    CurveError::InvalidCurveParameter,
                )
            })?;
        let parameter =
            admit_line_parameter(line_curve, parameter, &point, policy)?.ok_or_else(|| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    CurveFamily2::Line,
                    CurveError::InvalidCurveParameter,
                )
            })?;
        let branch_location = CurveLocation2 {
            span_index: 0,
            span_range: CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
            local_parameter: branch_parameter.clone(),
        };
        let line_location = CurveLocation2 {
            span_index: 0,
            span_range: chart.clone(),
            local_parameter: parameter,
        };
        let (first, second) = if branch_first {
            (branch_location, line_location)
        } else {
            (line_location, branch_location)
        };
        return publish_complete_intersection(
            section_families(line_curve, branch_first),
            1,
            singleton_intersection_entry(
                section_families(line_curve, branch_first),
                CurveIntersectionContact2 {
                    first,
                    second,
                    point,
                    certified_transverse: false,
                    tangent_cross_sign: Some(hyperreal::RealSign::Zero),
                },
            )?,
            Vec::new(),
        );
    }
    publish_complete_intersection(
        section_families(line_curve, branch_first),
        1,
        Vec::new(),
        Vec::new(),
    )
}

/// Admits a line parameter in the active domain of `curve`.
///
/// The caller establishes incidence and supplies the point for this
/// parameter. The chart is injective, so endpoint coincidence can resolve
/// a geometrically undecided order. Return the retained parameter on a
/// boundary and no parameter outside the trim. Work or storage refusal in
/// either proof blocks admission before any further comparison.
pub(super) fn admit_line_parameter(
    curve: &Curve2,
    parameter: CurveParameter2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveParameter2>> {
    let domain = curve.parameter_domain();
    let endpoints = if curve.source_traversal_is_reversed() {
        [curve.end(), curve.start()]
    } else {
        [curve.start(), curve.end()]
    };
    let mut uncertainty = None;
    for (boundary, endpoint, outside) in [
        (domain.start(), &endpoints[0], Ordering::Less),
        (domain.end(), &endpoints[1], Ordering::Greater),
    ] {
        let reason = match parameter
            .cmp_by_refinement(boundary, policy)
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Intersection, curve.family(), cause)
            })? {
            Classification::Decided(Ordering::Equal) => return Ok(Some(boundary.clone())),
            Classification::Decided(order) if order == outside => return Ok(None),
            Classification::Decided(_) => continue,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    curve.family(),
                    reason,
                ));
            }
            Classification::Uncertain(reason) => reason,
        };
        let coincident = ExactCurveError::decided_for(
            CurveOperation2::Intersection,
            curve.family(),
            crate::policy::optional_predicate(point.same_point(endpoint, policy)),
        )?;
        if coincident == Some(true) {
            return Ok(Some(boundary.clone()));
        }
        uncertainty.get_or_insert(reason);
    }
    match uncertainty {
        Some(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::Intersection,
            curve.family(),
            reason,
        )),
        None => Ok(Some(parameter)),
    }
}

/// Reverse a classified crossing sign while retaining a zero tangent determinant.
fn negate(sign: hyperreal::RealSign) -> hyperreal::RealSign {
    match sign {
        hyperreal::RealSign::Positive => hyperreal::RealSign::Negative,
        hyperreal::RealSign::Negative => hyperreal::RealSign::Positive,
        hyperreal::RealSign::Zero => hyperreal::RealSign::Zero,
    }
}

/// Intersect a selected polynomial branch with a native line, an admitted
/// parameter-preserving rational line or a generated chord. Mapped branches
/// use the available exact section in their source chart. Return `None` when
/// this dispatch has no applicable representation or correspondence.
/// Both active domains are checked. A generated chord retains point
/// parameters. For isolated contacts on a scalar line chart, use
/// `(y - y0) / dy` or, on a horizontal line, `(x - x0) / dx`. A contact
/// is certified transverse only when the branch classifies a nonzero tangent
/// cross sign; a certified tangency publishes a zero sign. Reversing either
/// traversal or swapping the operands negates the sign.
pub(super) fn polynomial_line_section(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    let (branch, line_curve, branch_first) =
        match (first.polynomial_branch(), second.polynomial_branch()) {
            (Some(branch), None) => (branch, second, true),
            (None, Some(branch)) => (branch, first, false),
            _ => return Ok(None),
        };
    let spans = pair_decision(
        first,
        second,
        line_curve.source_span_table(policy, CurveOperation2::Intersection)?,
    )?;
    let [span] = &spans[..] else {
        return Ok(None);
    };
    let Some(line) =
        parameterized_line(line_curve, span, !branch.rational_maps().is_empty(), policy)?
    else {
        return polynomial_curve_chord::intersect(
            if branch_first { first } else { second },
            line_curve,
            branch_first,
            policy,
        );
    };
    let chart = span.chart();
    if chart.endpoints() != (&Real::zero(), &Real::one()) {
        // Transporting a selected parameter into another local chart would
        // drop the affine source that lets the line replay the branch point.
        return Ok(None);
    }
    let Some(sections) = branch
        .line_sections(&line, policy)
        .map_err(|error| error.with_operation(CurveOperation2::Intersection))?
    else {
        return Ok(None);
    };
    let sections = match sections {
        PolynomialLineSections2::Isolated(points) => points,
        PolynomialLineSections2::SharedLine(abscissas) => {
            return shared_line_section(
                if branch_first { first } else { second },
                line_curve,
                branch_first,
                abscissas,
                &chart,
                policy,
            )
            .map(Some);
        }
    };
    let (dx, dy) = line.delta();
    let inverse = |delta: &Real| {
        (Real::one() / delta).map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Intersection,
                line_curve.family(),
                cause.into(),
            )
        })
    };
    let horizontal = decided(
        CurveParameter2::from(dy.clone())
            .cmp_by_refinement(&Real::zero().into(), &policy.strict_counterpart()),
    )? == Ordering::Equal;
    let form = if horizontal {
        let scale = inverse(&dx)?;
        let offset = -(line.start().x() * &scale);
        [scale, Real::zero(), offset]
    } else {
        let scale = inverse(&dy)?;
        let offset = -(line.start().y() * &scale);
        [Real::zero(), scale, offset]
    };
    // The branch reports the sign toward increasing abscissa, along the
    // line's source direction, with the branch first. Each reversed traversal
    // and the swapped operand order negates it.
    let flip = (branch.is_reversed() != line_curve.source_traversal_is_reversed()) == branch_first;
    let mut contacts = Vec::new();
    for section in sections {
        let parameter = decided(crate::bezier_offset::point_affine_form_parameter(
            &section.point,
            &form,
            policy,
        ))?;
        let Some(parameter) = admit_line_parameter(line_curve, parameter, &section.point, policy)?
        else {
            continue;
        };
        let tangent_cross_sign = section
            .cross
            .map(|sign| if flip { negate(sign) } else { sign });
        let branch_location = CurveLocation2 {
            span_index: 0,
            span_range: CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
            local_parameter: section.parameter,
        };
        let line_location = CurveLocation2 {
            span_index: 0,
            span_range: chart.clone(),
            local_parameter: parameter,
        };
        let (first, second) = if branch_first {
            (branch_location, line_location)
        } else {
            (line_location, branch_location)
        };
        append_intersection_entries(
            section_families(line_curve, branch_first),
            &mut contacts,
            [CurveIntersectionContact2 {
                first,
                second,
                point: section.point,
                certified_transverse: tangent_cross_sign
                    .is_some_and(|sign| sign != hyperreal::RealSign::Zero),
                tangent_cross_sign,
            }],
        )?;
    }
    Ok(Some(publish_complete_intersection(
        section_families(line_curve, branch_first),
        1,
        contacts,
        Vec::new(),
    )?))
}

#[cfg(test)]
/// Check original source charts through subdivision and overlap transport.
mod tests {
    use super::*;
    use crate::test_support::{polynomial_diagonal, polynomial_graph};

    /// Refuse each shared map in turn, then check both directions at x = 1/4
    /// on the diagonal. The second visit of a retracing span must survive retry.
    fn check_overlap_owners<T>(other: &Curve2, expected: &[CurveOverlapOrientation2]) {
        use crate::test_support::{assert_same_point, certified, ratio};
        let branch = polynomial_diagonal();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (a, b, swapped) in [(&branch, other, false), (other, &branch, true)] {
                let query = || a.intersect_curve_with_policy(b, &policy);
                let families = [a.family(), b.family()];
                for skip in 0..expected.len() {
                    let denied = crate::storage::interrupt_owner::<T, _>(skip, None, query);
                    assert_eq!(denied.unwrap_err(), span_pair_storage_error(families));
                    let token = crate::CancellationToken::new();
                    let attempt = crate::evaluate_with_cancellable_budget(
                        policy.predicate_policy(),
                        crate::WorkBudget::UNLIMITED,
                        &token,
                        || {
                            let stopped = crate::storage::interrupt_owner::<T, _>(
                                skip,
                                Some(token.clone()),
                                query,
                            );
                            assert_eq!(
                                stopped.unwrap_err(),
                                ExactCurveError::blocked_pair(
                                    CurveOperation2::Intersection,
                                    families[0],
                                    families[1],
                                    UncertaintyReason::BudgetExhausted,
                                )
                            );
                        },
                    );
                    assert_eq!(
                        attempt.result.unwrap_err().kind(),
                        crate::WorkKind::Cancellation
                    );
                }
                let result = certified(query().unwrap());
                assert!(result.is_complete() && result.contacts().is_empty());
                assert_eq!(result.overlaps().len(), expected.len());
                for (overlap, orientation) in result.overlaps().iter().zip(expected) {
                    assert_eq!(overlap.orientation(), *orientation);
                    let x = CurveParameter2::from(ratio(1, 4));
                    let mapped = overlap.paired_parameter(&x, !swapped).unwrap().unwrap();
                    let inverse = overlap.paired_parameter(&mapped, swapped).unwrap().unwrap();
                    if expected.len() == 2 {
                        // The two inverse branches at 1/4 have distinct parameters.
                        let t = match orientation {
                            CurveOverlapOrientation2::Reversed => ratio(1, 4),
                            CurveOverlapOrientation2::Same => ratio(3, 4),
                        };
                        assert_eq!(mapped.compare(&t.into()).unwrap(), Ordering::Equal);
                    }
                    assert_eq!(inverse.compare(&x).unwrap(), Ordering::Equal);
                    let image = certified(other.point_at_with_policy(&mapped, &policy).unwrap());
                    assert_same_point(
                        &image,
                        &Point2::new(ratio(1, 4), ratio(1, 4)).into(),
                        &policy,
                    );
                }
            }
        }
    }

    /// A refused span table precedes the overlap map. Attribute that
    /// failure to the same ordered pair even when the chord comes first.
    #[test]
    fn polynomial_section_span_refusal_and_retry() {
        use crate::test_support::{certified, point};
        let branch = polynomial_diagonal();
        let chord = Curve2::try_line(point(1, 1).into(), point(-1, -1).into()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (a, b) in [(&branch, &chord), (&chord, &branch)] {
                let query = || a.intersect_curve_with_policy(b, &policy);
                let denied = crate::storage::refuse_workspace_for::<
                    crate::curve::CurveSourceSpan2,
                    _,
                >(1, query);
                assert_eq!(
                    denied.unwrap_err(),
                    span_pair_storage_error([a.family(), b.family()])
                );
                let report = certified(query().unwrap());
                assert!(report.is_complete());
                assert_eq!(report.overlaps().len(), 1);
            }
        }
    }

    /// The rational section builds a second table after line dispatch
    /// declines the quadratic. Refuse that table directly in both orders.
    #[test]
    fn polynomial_rational_span_refusal_and_retry() {
        use crate::test_support::point;
        let branch = polynomial_diagonal();
        let span = Curve2::try_from(crate::QuadraticBezier2::new(
            point(1, 1),
            point(-1, -1),
            point(1, 1),
        ))
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (a, b) in [(&span, &branch), (&branch, &span)] {
                let query = || polynomial_curve_rational::intersect(a, b, &policy);
                let denied = crate::storage::refuse_workspace_for::<
                    crate::curve::CurveSourceSpan2,
                    _,
                >(1, query);
                assert_eq!(
                    denied.unwrap_err(),
                    span_pair_storage_error([a.family(), b.family()])
                );
                let report = query().unwrap().unwrap();
                assert!(report.is_complete());
                assert_eq!(report.overlaps().len(), 2);
            }
        }
    }

    /// A half turn maps the diagonal back onto itself with opposite traversal.
    #[test]
    fn polynomial_pair_owner_retry() {
        let source = polynomial_diagonal();
        let turn = crate::Similarity2::try_from_real_affine(
            (-1).into(),
            0.into(),
            0.into(),
            (-1).into(),
            0.into(),
            0.into(),
        )
        .unwrap();
        check_overlap_owners::<polynomial_curve_pair::PolynomialPairCorrespondence2>(
            &source.transform_similarity(&turn).unwrap(),
            &[CurveOverlapOrientation2::Reversed],
        );
    }

    /// A generated chord uses point parameters even on the rational diagonal.
    #[test]
    fn polynomial_chord_owner_retry() {
        use crate::test_support::point;
        let chord = Curve2::try_line(point(1, 1).into(), point(-1, -1).into()).unwrap();
        check_overlap_owners::<PolynomialChordCorrespondence2>(
            &chord,
            &[CurveOverlapOrientation2::Reversed],
        );
    }

    /// A shared support alone needs no retained map. Keep the denial armed
    /// through disjoint and singleton sections until a proper overlap occurs.
    #[test]
    fn polynomial_chord_owner_requires_positive_length() {
        use crate::test_support::{assert_same_point, certified, point};
        let branch = polynomial_diagonal();
        let chord = |x| Curve2::try_line(point(x, x).into(), point(3, 3).into()).unwrap();
        let [outside, touching, crossing] = [2, 1, 0].map(chord);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = |line| branch.intersect_curve_with_policy(line, &policy);
            let denied = crate::storage::interrupt_owner::<PolynomialChordCorrespondence2, _>(
                0,
                None,
                || {
                    assert!(certified(query(&outside).unwrap()).is_disjoint());
                    let hit = certified(query(&touching).unwrap());
                    assert!(hit.is_complete() && hit.overlaps().is_empty());
                    let [contact] = hit.contacts() else {
                        panic!("one endpoint")
                    };
                    assert_same_point(contact.point(), &point(1, 1).into(), &policy);
                    query(&crossing)
                },
            );
            assert_eq!(
                denied.unwrap_err(),
                span_pair_storage_error([branch.family(), crossing.family()])
            );
            assert_eq!(certified(query(&crossing).unwrap()).overlaps().len(), 1);
        }
    }

    /// The quadratic x = y = (2t − 1)² covers the positive half twice.
    #[test]
    fn polynomial_rational_owner_retry() {
        use crate::test_support::point;
        let other = Curve2::try_from(crate::QuadraticBezier2::new(
            point(1, 1),
            point(-1, -1),
            point(1, 1),
        ))
        .unwrap();
        check_overlap_owners::<polynomial_curve_rational::PolynomialRationalCorrespondence2>(
            &other,
            &[
                CurveOverlapOrientation2::Reversed,
                CurveOverlapOrientation2::Same,
            ],
        );
    }

    /// Refuse or cancel the selected span table before the consumer can
    /// observe the fragment. Retry must still share the original graph.
    #[test]
    fn polynomial_span_owner_retry() {
        let branch = polynomial_diagonal();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let operation = CurveOperation2::Subdivision;
            let query = || branch.source_spans(&policy, operation);
            let denied =
                crate::storage::refuse_workspace_for::<crate::curve::CurveSourceSpan2, _>(1, query);
            assert_eq!(
                denied.unwrap_err(),
                ExactCurveError::blocked(
                    operation,
                    branch.family(),
                    UncertaintyReason::StorageUnavailable
                )
            );
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let stopped = crate::storage::interrupt_workspace_for::<
                        crate::curve::CurveSourceSpan2,
                        _,
                    >(1, 0, Some(token.clone()), query);
                    assert_eq!(
                        stopped.unwrap_err(),
                        ExactCurveError::blocked(
                            operation,
                            branch.family(),
                            UncertaintyReason::BudgetExhausted
                        )
                    );
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            let spans = query().unwrap();
            assert_eq!(spans.len(), 1);
            let restored = spans[0].curve(crate::CurveOperation2::Evaluation).unwrap();
            assert_eq!(restored, branch);
            assert!(std::ptr::eq(
                restored.polynomial_branch().unwrap(),
                branch.polynomial_branch().unwrap()
            ));
        }
    }

    /// On y = x² the diagonal meets the graph at x = 0 and 1.
    /// Refuse the source coefficient grid and the ordered root table separately.
    #[test]
    fn polynomial_shared_candidate_retry() {
        use crate::test_support::{assert_same_point, certified, point};
        let a = polynomial_graph(&[&[0, 1], &[], &[-1]]);
        let b = polynomial_diagonal();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || a.intersect_curve_with_policy(&b, &policy);
            let expected = span_pair_storage_error([a.family(), b.family()]);
            assert_eq!(
                crate::storage::refuse_workspace_for::<Vec<Real>, _>(3, query).unwrap_err(),
                expected
            );
            assert_eq!(
                crate::storage::interrupt_growth::<CurveParameter2, _>(0, None, query).unwrap_err(),
                expected
            );
            let report = certified(query().unwrap());
            assert!(report.is_complete() && report.overlaps().is_empty());
            assert_eq!(report.contacts().len(), 2);
            for (i, contact) in report.contacts().iter().enumerate() {
                assert_same_point(contact.point(), &point(i as i32, i as i32).into(), &policy);
                assert_eq!(
                    contact.tangent_cross_sign(),
                    Some(if i == 0 {
                        hyperreal::RealSign::Positive
                    } else {
                        hyperreal::RealSign::Negative
                    })
                );
            }
        }
    }

    /// A translated half turn maps the diagonal to itself on `[0,1]`.
    /// Both boundary cuts and the inverse chart must survive retry.
    #[test]
    fn polynomial_chart_cuts_retry() {
        use crate::test_support::{certified, ratio};
        let a = polynomial_diagonal();
        let turn = crate::Similarity2::try_from_real_affine(
            (-1).into(),
            0.into(),
            0.into(),
            (-1).into(),
            1.into(),
            1.into(),
        )
        .unwrap();
        let b = a.transform_similarity(&turn).unwrap();
        for (a, b) in [
            (a.clone(), b.clone()),
            (a.reversed().unwrap(), b.reversed().unwrap()),
        ] {
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                for (first, second) in [(&a, &b), (&b, &a)] {
                    let query = || first.intersect_curve_with_policy(second, &policy);
                    let expected = span_pair_storage_error([first.family(), second.family()]);
                    assert_eq!(
                        crate::storage::refuse_workspace_for::<CurveParameter2, _>(4, query)
                            .unwrap_err(),
                        expected
                    );
                    let report = certified(query().unwrap());
                    assert!(report.is_complete() && report.contacts().is_empty());
                    let [overlap] = report.overlaps() else {
                        panic!("one shared diagonal")
                    };
                    assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Reversed);
                    for t in [0, 1, 4] {
                        let mapped = overlap
                            .second_parameter(&ratio(t, 4).into())
                            .unwrap()
                            .unwrap();
                        assert_eq!(
                            mapped.compare(&ratio(4 - t, 4).into()).unwrap(),
                            Ordering::Equal
                        );
                    }
                }
            }
        }
    }

    /// The shear (x+y,y) sends the diagonal to y = x/2. The only
    /// common point is the origin, recovered in two affine charts.
    #[test]
    fn polynomial_affine_candidates_retry() {
        use crate::test_support::{assert_same_point, bivariate, certified, point};
        let a = polynomial_diagonal();
        let shear = crate::RationalMap2::new(
            [bivariate(&[&[0, 1], &[1]]), bivariate(&[&[0, 1]])],
            bivariate(&[&[1]]),
        );
        let b = a.rational_image(&shear).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (first, second) in [(&a, &b), (&b, &a)] {
                let query = || first.intersect_curve_with_policy(second, &policy);
                for skip in 0..2 {
                    let denied = crate::storage::interrupt_growth::<
                        (CurveParameter2, CurvePoint2),
                        _,
                    >(skip, None, query);
                    assert_eq!(
                        denied.unwrap_err(),
                        span_pair_storage_error([first.family(), second.family()])
                    );
                }
                let report = certified(query().unwrap());
                assert!(report.is_complete() && report.overlaps().is_empty());
                let [contact] = report.contacts() else {
                    panic!("one crossing")
                };
                assert_same_point(contact.point(), &point(0, 0).into(), &policy);
                assert_eq!(contact.tangent_cross_sign(), None);
            }
        }
    }

    /// The retraced span needs both endpoints and the stationary cut.
    /// A missing partition blocks both visits in either operand order.
    #[test]
    fn polynomial_derivative_break_retry() {
        use crate::test_support::{certified, point, ratio};
        let a = polynomial_diagonal();
        let b = Curve2::try_from(crate::QuadraticBezier2::new(
            point(1, 1),
            point(-1, -1),
            point(1, 1),
        ))
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (first, second, swapped) in [(&a, &b, false), (&b, &a, true)] {
                let query = || first.intersect_curve_with_policy(second, &policy);
                let denied = crate::storage::refuse_workspace_for::<CurveParameter2, _>(3, query);
                assert_eq!(
                    denied.unwrap_err(),
                    span_pair_storage_error([first.family(), second.family()])
                );
                let report = certified(query().unwrap());
                assert!(report.is_complete() && report.contacts().is_empty());
                assert_eq!(report.overlaps().len(), 2);
                for (t, overlap) in [1, 3].into_iter().zip(report.overlaps()) {
                    let mapped = overlap
                        .paired_parameter(&ratio(1, 4).into(), !swapped)
                        .unwrap()
                        .unwrap();
                    assert_eq!(
                        mapped.compare(&ratio(t, 4).into()).unwrap(),
                        Ordering::Equal
                    );
                }
            }
        }
    }

    /// Check repeated, boundary and out-of-range cuts against the original source chart.
    #[test]
    fn polynomial_cuts_stay_in_the_source_chart() {
        use crate::test_support::ratio;
        // The unique ordinate of y⁵ + 5y + 5 = x on [−1, 1].
        let source = polynomial_graph(&[&[5, 5, 0, 0, 0, 1], &[-1]]);
        let policy = CurveContext::STRICT;
        for curve in [source.clone(), source.reversed().unwrap()] {
            let cut = |cuts: &[(usize, Real)]| {
                split_curve(
                    &curve,
                    cuts.iter()
                        .map(|(span, value)| (*span, value.clone().into())),
                    &policy,
                )
            };
            let whole = std::slice::from_ref(&curve);
            assert_eq!(cut(&[]).unwrap(), whole);
            // Endpoint and repeated cuts do not create empty pieces.
            assert_eq!(cut(&[(0, (-1).into()), (0, 1.into())]).unwrap(), whole);
            let pieces = cut(&[
                (0, ratio(1, 2)),
                (0, ratio(-1, 2)),
                (0, ratio(1, 2)),
                (0, 1.into()),
            ])
            .unwrap();
            assert_eq!(pieces.len(), 3);
            let reversed = curve.polynomial_branch().unwrap().is_reversed();
            let bounds = [(-1).into(), ratio(-1, 2), ratio(1, 2), 1.into()];
            for (index, piece) in pieces.iter().enumerate() {
                let index = if reversed { 2 - index } else { index };
                let domain = piece.parameter_domain();
                assert_eq!(domain.start().scalar(), Some(&bounds[index]));
                assert_eq!(domain.end().scalar(), Some(&bounds[index + 1]));
                assert_eq!(piece.polynomial_branch().unwrap().is_reversed(), reversed);
            }
            for pair in pieces.windows(2) {
                assert!(pair[0].end().coincides_with(&pair[1].start()).unwrap());
            }
            // A span other than the graph chart, or a cut outside the active
            // range, is malformed rather than ignored.
            for malformed in [
                &[(1, Real::zero())][..],
                &[(0, Real::zero()), (0, 2.into())],
            ] {
                assert!(matches!(
                    cut(malformed),
                    Err(ExactCurveError::Invalid {
                        operation: CurveOperation2::Arrangement,
                        ..
                    })
                ));
            }
        }
    }

    /// A previously denied scope must block even at an exact boundary,
    /// in the interior and beyond either end of a native segment.
    #[test]
    fn line_admission_work_retry() {
        use crate::test_support::{after_denial, point, ratio};
        let line =
            Curve2::try_from(crate::LineSeg2::try_new(point(0, 0), point(2, 0)).unwrap()).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for x in [0, 1, 2, -1, 3] {
                let parameter = CurveParameter2::from(ratio(i64::from(x), 2));
                let point = point(x, 0).into();
                let query = || admit_line_parameter(&line, parameter.clone(), &point, &policy);
                after_denial(|| {
                    assert_eq!(
                        query(),
                        Err(ExactCurveError::blocked(
                            CurveOperation2::Intersection,
                            line.family(),
                            UncertaintyReason::BudgetExhausted
                        ))
                    )
                });
                assert_eq!(query().unwrap(), (0..=2).contains(&x).then_some(parameter));
            }
        }
    }

    /// The repeated root of (1−8t³)² is the lower trim at 1/2.
    /// A coincident endpoint cannot rescue a refused Sturm row.
    /// On retry the retained boundary replaces the selected root.
    #[test]
    fn line_admission_storage_retry() {
        use crate::bezier_offset::refuse_comparison_row;
        use crate::test_support::{check_rational_dispatch, point, ratio, repeated_half_parameter};
        let line =
            Curve2::try_from(crate::LineSeg2::try_new(point(0, 0), point(2, 0)).unwrap()).unwrap();
        let half = CurveParameter2::from(ratio(1, 2));
        let trim = line
            .restrict_source(
                CurveParameterRange2::try_new(half.clone(), Real::one().into()).unwrap(),
            )
            .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for curve in [&trim, &trim.reversed().unwrap()] {
                let selected =
                    CurveParameter2::from(BezierParameter2::Algebraic(repeated_half_parameter()));
                let endpoint = point(1, 0).into();
                let query = || admit_line_parameter(curve, selected.clone(), &endpoint, &policy);
                assert_eq!(
                    refuse_comparison_row(query),
                    Err(ExactCurveError::blocked(
                        CurveOperation2::Intersection,
                        curve.family(),
                        UncertaintyReason::StorageUnavailable
                    ))
                );
                assert_eq!(
                    check_rational_dispatch((13, 19), query).unwrap(),
                    Some(half.clone())
                );
            }
        }
    }
}
