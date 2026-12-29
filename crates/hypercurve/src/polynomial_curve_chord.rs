//! Polynomial sections retain generated chords' point-based parameters.

use super::*;
use crate::{Axis2, BezierAlgebraicChord2, BezierSplitFragment2, LineSeg2};

/// Parameter transport for an overlap between a selected graph and a generated chord.
#[derive(Clone, Debug)]
pub(crate) struct PolynomialChordCorrespondence2 {
    /// Graph with its active source domain and retained image maps.
    branch: Curve2,
    /// Line support and endpoints used to construct point-based chord parameters.
    chord: BezierAlgebraicChord2,
    /// Affine inverse abscissa, when available. A certified injective nonlinear
    /// branch recovers its unique source parameter by selected point incidence.
    source_x: Option<[Real; 3]>,
    /// Whether forward transport starts on the chord.
    chord_first: bool,
    /// Chord domain admitted for transport. For a nonlinear inverse, these are
    /// the images of the two source bounds in increasing source-parameter order.
    chord_range: CurveParameterRange2,
}

impl PolynomialChordCorrespondence2 {
    /// Transport a parameter on the certified common support through its represented point.
    pub(crate) fn map_parameter(
        &self,
        parameter: &CurveParameter2,
        forward: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        if forward == self.chord_first {
            let point = parameter
                .as_algebraic_chord()
                .ok_or(CurveError::InvalidCurveParameter)?
                .point();
            if let Some(source_x) = &self.source_x {
                return Ok(crate::bezier_offset::point_affine_form_parameter(
                    point, source_x, policy,
                )?
                .map(Some));
            }
            let branch = self
                .branch
                .polynomial_branch()
                .expect("selected polynomial graph");
            return ExactCurveError::classify_result(branch.point_parameter(point, policy));
        }
        let point = match self.branch.point_at_with_policy(parameter, policy) {
            Ok(point) => point.into_value(),
            Err(ExactCurveError::Invalid { cause, .. }) => return Err(cause),
            Err(ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
        };
        self.chord
            .parameter_at_certified_support_point(point, policy)
            .map(|parameter| {
                Classification::Decided(Some(CurveParameter2::from_algebraic_chord(parameter)))
            })
    }

    /// Intersect both active ranges using forward and inverse transport on the common line.
    pub(crate) fn clipped_ranges(
        &self,
        first: &CurveParameterRange2,
        second: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        let branch_range = self.branch.parameter_domain();
        let (first_range, second_range) = if self.chord_first {
            (&self.chord_range, branch_range)
        } else {
            (branch_range, &self.chord_range)
        };
        crate::bezier_split::clip_corresponding_parameter_ranges(
            first_range,
            second_range,
            first,
            second,
            policy,
            |parameter| self.map_parameter(parameter, true, policy),
            |parameter| self.map_parameter(parameter, false, policy),
        )
    }
}

/// Evaluate an affine form on a joint point as an exact curve parameter.
fn coordinate(
    point: &CurvePoint2,
    form: &[Real; 3],
    policy: &CurveContext,
) -> ExactCurveResult<CurveParameter2> {
    decided(crate::bezier_offset::point_affine_form_parameter(
        point, form, policy,
    ))
}

/// Decide the ordering of two retained parameters under the caller's predicate policy.
fn order(
    first: &CurveParameter2,
    second: &CurveParameter2,
    policy: &CurveContext,
) -> ExactCurveResult<Ordering> {
    decided(first.cmp_by_refinement(second, policy))
}

/// Attach intersection and implicit-polynomial attribution to a curve error.
fn invalid(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(
        CurveOperation2::Intersection,
        CurveFamily2::ImplicitPolynomial,
        cause,
    )
}

/// Recover the two source coordinate forms from an inverse similarity or affine view.
/// Return the identity forms in the source plane and no forms for a general rational image.
fn source_forms(
    branch: &crate::PolynomialCurveBranch2,
) -> ExactCurveResult<Option<[[Real; 3]; 2]>> {
    // Similarity-certified maps contribute their proved affine view.
    let Some(view) = decided(Ok(crate::policy::optional_predicate(
        branch.certify_similarity_view(),
    )))?
    else {
        // Other exact nonsingular affine views contribute their inverse.
        return Ok(decided(Ok(branch.inverse_affine_view()))?
            .map(|([a, b, d, e, x, y], _)| [[a, b, x], [d, e, y]]));
    };
    let Some(image) = view.as_ref() else {
        return Ok(Some([
            [Real::one(), Real::zero(), Real::zero()],
            [Real::zero(), Real::one(), Real::zero()],
        ]));
    };
    let inverse = image.inverse().map_err(invalid)?;
    let (a, b, d, e, x, y) = inverse.affine_components();
    Ok(Some([
        [a.clone(), b.clone(), x.clone()],
        [d.clone(), e.clone(), y.clone()],
    ]))
}

/// Oriented support used to section a graph in the chart where the line was proved.
enum PolynomialChordSupport {
    /// Oriented line in image coordinates.
    World(
        /// World support for the branch's line pullback.
        LineSeg2,
    ),
    /// Oriented line in the polynomial's original coordinates.
    Source(
        /// Certified support used directly in the source chart.
        LineSeg2,
    ),
}

/// An exact world line supporting the whole chord: its retained exact line,
/// or a vertical support certified by equal represented abscissas, oriented
/// along the chord's traversal.
fn world_support(
    chord: &BezierAlgebraicChord2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<LineSeg2>> {
    chord.validate_policy(policy).map_err(invalid)?;
    if let Some(mut line) = chord
        .exact_line()
        .or_else(|| chord.retained_support().exact_line())
    {
        let (dx, dy) = line.delta();
        let (axis, delta) =
            if order(&dx.clone().into(), &Real::zero().into(), policy)? != Ordering::Equal {
                (Axis2::X, dx)
            } else {
                (Axis2::Y, dy)
            };
        let sign = decided(chord.tangent_axis_sign(axis, policy))?;
        let positive = order(&delta.into(), &Real::zero().into(), policy)? == Ordering::Greater;
        if positive != (sign == hyperreal::RealSign::Positive) {
            line = line.reversed();
        }
        return Ok(Some(line));
    }
    // A represented source abscissa can certify an entire vertical support
    // while both ordinates remain selected fibers. No ordinate is projected.
    let x_form = [Real::one(), Real::zero(), Real::zero()];
    let x = coordinate(chord.start(), &x_form, policy)?;
    if let Some(value) = x.scalar()
        && order(&x, &coordinate(chord.end(), &x_form, policy)?, policy)? == Ordering::Equal
    {
        let sign = decided(chord.tangent_axis_sign(Axis2::Y, policy))?;
        let dy = match sign {
            hyperreal::RealSign::Positive => Real::one(),
            hyperreal::RealSign::Negative => -Real::one(),
            hyperreal::RealSign::Zero => return Err(invalid(CurveError::InvalidCurveParameter)),
        };
        return LineSeg2::coordinate_level(Axis2::X, value, dy)
            .map(Some)
            .map_err(invalid);
    }
    Ok(None)
}

/// A native support view does not replace this chord's selected endpoints.
fn supporting_line(
    chord: &BezierAlgebraicChord2,
    branch: &crate::PolynomialCurveBranch2,
    source_x: &[Real; 3],
    source_y: &[Real; 3],
    policy: &CurveContext,
) -> ExactCurveResult<Option<PolynomialChordSupport>> {
    if let Some(line) = world_support(chord, policy)? {
        return Ok(Some(PolynomialChordSupport::World(line)));
    }
    if branch.image_transform().is_none() {
        return Ok(None);
    }
    // The same certificate can live in the retained source chart. Pull back
    // the coordinate forms and retain the source support directly; do not
    // materialize ordinates or expand a similarity/inverse roundtrip.
    let x = coordinate(chord.start(), source_x, policy)?;
    let Some(value) = x.scalar() else {
        return Ok(None);
    };
    if order(&x, &coordinate(chord.end(), source_x, policy)?, policy)? != Ordering::Equal {
        return Ok(None);
    }
    let dy = match order(
        &coordinate(chord.start(), source_y, policy)?,
        &coordinate(chord.end(), source_y, policy)?,
        policy,
    )? {
        Ordering::Less => Real::one(),
        Ordering::Greater => -Real::one(),
        Ordering::Equal => return Err(invalid(CurveError::InvalidCurveParameter)),
    };
    let line = LineSeg2::coordinate_level(Axis2::X, value, dy).map_err(invalid)?;
    Ok(Some(PolynomialChordSupport::Source(line)))
}

/// Pair source parameters in operand order and qualify transversality from an available crossing sign.
fn contact(
    branch_parameter: CurveParameter2,
    chord_parameter: CurveParameter2,
    point: CurvePoint2,
    cross: Option<hyperreal::RealSign>,
    branch_first: bool,
) -> CurveIntersectionContact2 {
    let location = |local_parameter| CurveLocation2 {
        span_index: 0,
        span_range: CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
        local_parameter,
    };
    let (first, second) = if branch_first {
        (branch_parameter, chord_parameter)
    } else {
        (chord_parameter, branch_parameter)
    };
    CurveIntersectionContact2 {
        first: location(first),
        second: location(second),
        point,
        tangent_cross_sign: cross,
        certified_transverse: cross.is_some_and(|sign| sign != hyperreal::RealSign::Zero),
    }
}

/// Clip a certified common line to both active domains. Only a positive-length
/// overlap needs a shared map. A singleton uses the local chart for incidence.
fn shared(
    branch_curve: &Curve2,
    line_curve: &Curve2,
    chord: &BezierAlgebraicChord2,
    source_x: Option<[Real; 3]>,
    branch_first: bool,
    policy: &CurveContext,
) -> ExactCurveResult<CurveIntersectionResult2> {
    // For a nonlinear inverse, a chord endpoint outside the branch has no
    // preimage. First bound the correspondence by the entire branch image on
    // the common line. Both operand orders then clip before requesting inverses.
    let chord_range = if source_x.is_none() {
        let parameter = |endpoint| {
            chord
                .parameter_at_certified_support_point(endpoint, policy)
                .map(CurveParameter2::from_algebraic_chord)
                .map_err(invalid)
        };
        let (start, end) = if branch_curve.source_traversal_is_reversed() {
            (branch_curve.end(), branch_curve.start())
        } else {
            (branch_curve.start(), branch_curve.end())
        };
        CurveParameterRange2::new_validated(parameter(start)?, parameter(end)?)
    } else {
        line_curve.parameter_domain().clone()
    };
    let (first_curve, second_curve) = if branch_first {
        (branch_curve, line_curve)
    } else {
        (line_curve, branch_curve)
    };
    let source = PolynomialChordCorrespondence2 {
        branch: branch_curve.clone(),
        chord: chord.clone(),
        source_x,
        chord_first: !branch_first,
        chord_range,
    };
    let families = section_families(line_curve, branch_first);
    if let Some((mut first, mut second)) = decided(source.clipped_ranges(
        first_curve.parameter_domain(),
        second_curve.parameter_domain(),
        policy,
    ))? {
        if first_curve.source_traversal_is_reversed() {
            first = CurveParameterRange2::new_validated(first.end().clone(), first.start().clone());
            second =
                CurveParameterRange2::new_validated(second.end().clone(), second.start().clone());
        }
        let direction = if let Some(source_x) = &source.source_x {
            let start = coordinate(chord.start(), source_x, policy)?;
            let end = coordinate(chord.end(), source_x, policy)?;
            order(&start, &end, policy)?
        } else {
            order(source.chord_range.start(), source.chord_range.end(), policy)?
        };
        let reversed = (direction == Ordering::Greater)
            ^ branch_curve.source_traversal_is_reversed()
            ^ line_curve.source_traversal_is_reversed();
        let source = CurveOverlapCorrespondence2::share_source(
            source,
            CurveOperation2::Intersection,
            families,
        )?;
        return publish_complete_intersection(
            families,
            1,
            Vec::new(),
            singleton_intersection_entry(
                families,
                CurveIntersectionOverlap2 {
                    first_span_index: 0,
                    second_span_index: 0,
                    first_range: first,
                    second_range: second,
                    orientation: if reversed {
                        CurveOverlapOrientation2::Reversed
                    } else {
                        CurveOverlapOrientation2::Same
                    },
                    endpoint_inclusion: [true, true],
                    parameter_correspondence: CurveOverlapCorrespondence2::PolynomialChord(source),
                },
            )?,
        );
    }
    for (parameter, image_bound) in [
        (
            branch_curve.parameter_domain().start(),
            source.chord_range.start(),
        ),
        (
            branch_curve.parameter_domain().end(),
            source.chord_range.end(),
        ),
    ] {
        for boundary in [
            line_curve.parameter_domain().start(),
            line_curve.parameter_domain().end(),
        ] {
            let matches = if source.source_x.is_none() {
                // These bounds already pair the source endpoint with its
                // image. Even a completely disjoint chord needs no inverse.
                order(image_bound, boundary, policy)? == Ordering::Equal
            } else {
                let Some(mapped) = decided(source.map_parameter(boundary, !branch_first, policy))?
                else {
                    continue;
                };
                order(parameter, &mapped, policy)? == Ordering::Equal
            };
            if matches {
                let point = branch_curve
                    .point_at_with_policy(parameter, policy)?
                    .into_value();
                return publish_complete_intersection(
                    families,
                    1,
                    singleton_intersection_entry(
                        families,
                        contact(
                            parameter.clone(),
                            boundary.clone(),
                            point,
                            Some(hyperreal::RealSign::Zero),
                            branch_first,
                        ),
                    )?,
                    Vec::new(),
                );
            }
        }
    }
    publish_complete_intersection(families, 1, Vec::new(), Vec::new())
}

/// Run chord predicates strictly while retaining the caller's authority for replaying selected points.
pub(super) fn intersect(
    branch_curve: &Curve2,
    line_curve: &Curve2,
    branch_first: bool,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    // Disable terminal approximation without replacing the caller's replay
    // authority. A point created in an APPROXIMATE_512 operation may retain
    // that policy even when this particular section has a strict proof.
    policy.strict_predicate_pass(|| {
        intersect_certified(branch_curve, line_curve, branch_first, policy)
    })
}

/// Select a certified world or source line, a shared constant ordinate or a point-based chord section.
fn intersect_certified(
    branch_curve: &Curve2,
    line_curve: &Curve2,
    branch_first: bool,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CurveIntersectionResult2>> {
    let source = line_curve
        .source_restriction()
        .map_or(line_curve, |(source, _, _)| source);
    let Some(BezierSplitFragment2::AlgebraicChord(chord)) = source.retained_fragment() else {
        return Ok(None);
    };
    let branch = branch_curve
        .polynomial_branch()
        .expect("polynomial section dispatch");
    let Some([source_x, source_y]) = source_forms(branch)? else {
        // A nonlinear image has no source coordinate forms. Its chord still
        // meets it through the branch's pullback of an exact world support.
        let Some(line) = world_support(chord, policy)? else {
            if let Some(points) = branch.mapped_selected_chord_sections(chord, policy)? {
                return chord_contacts(branch, chord, line_curve, points, branch_first, policy)
                    .map(Some);
            }
            // A continuous injective map of a closed interval into a line is
            // strictly monotone there. Its endpoints bound its entire image.
            if !decided(Ok(branch.has_injective_parameter_coordinate()))?
                && decided(Ok(branch.injective_image_orientation()))?.is_none()
            {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    CurveFamily2::ImplicitPolynomial,
                    UncertaintyReason::Unsupported,
                ));
            }
            return shared(branch_curve, line_curve, chord, None, branch_first, policy).map(Some);
        };
        let Some(sections) = branch.line_sections(&line, policy)? else {
            return Ok(None);
        };
        let PolynomialLineSections2::Isolated(points) = sections else {
            return Ok(None);
        };
        return chord_contacts(branch, chord, line_curve, points, branch_first, policy).map(Some);
    };
    let sections = if let Some(line) = supporting_line(chord, branch, &source_x, &source_y, policy)?
    {
        match line {
            PolynomialChordSupport::World(line) => branch.line_sections(&line, policy)?,
            PolynomialChordSupport::Source(line) => {
                Some(branch.source_chart_line_sections(&line, policy)?)
            }
        }
    } else {
        if branch.has_constant_source_ordinate(policy)? {
            // Independence of x proves every selected source graph is a straight
            // support. Endpoint equality selects that constant branch; it is not
            // used as a substitute for the support proof.
            let expected = coordinate(&branch_curve.start(), &source_y, policy)?;
            let start = coordinate(chord.start(), &source_y, policy)?;
            let end = coordinate(chord.end(), &source_y, policy)?;
            if order(&start, &end, policy)? == Ordering::Equal {
                return if order(&start, &expected, policy)? == Ordering::Equal {
                    shared(
                        branch_curve,
                        line_curve,
                        chord,
                        Some(source_x),
                        branch_first,
                        policy,
                    )
                    .map(Some)
                } else {
                    // Distinct selected constant ordinates give disjoint entire
                    // supports, regardless of the finite interval overlap.
                    Ok(Some(publish_complete_intersection(
                        section_families(line_curve, branch_first),
                        1,
                        Vec::new(),
                        Vec::new(),
                    )?))
                };
            }
        }
        match branch.selected_chord_sections(chord, policy)? {
            Some(points) => Some(PolynomialLineSections2::Isolated(points)),
            None => {
                return shared(
                    branch_curve,
                    line_curve,
                    chord,
                    Some(source_x),
                    branch_first,
                    policy,
                )
                .map(Some);
            }
        }
    };
    let Some(sections) = sections else {
        return Ok(None);
    };
    let points = match sections {
        PolynomialLineSections2::SharedLine(_) => {
            return shared(
                branch_curve,
                line_curve,
                chord,
                Some(source_x),
                branch_first,
                policy,
            )
            .map(Some);
        }
        PolynomialLineSections2::Isolated(points) => points,
    };
    chord_contacts(branch, chord, line_curve, points, branch_first, policy).map(Some)
}

/// Publishes isolated branch sections that lie on the chord's active domain.
fn chord_contacts(
    branch: &crate::PolynomialCurveBranch2,
    chord: &BezierAlgebraicChord2,
    line_curve: &Curve2,
    points: Vec<crate::curve::PolynomialLineSection2>,
    branch_first: bool,
    policy: &CurveContext,
) -> ExactCurveResult<CurveIntersectionResult2> {
    let flip = (branch.is_reversed() != line_curve.source_traversal_is_reversed()) == branch_first;
    let mut contacts = Vec::new();
    for section in points {
        let Some(parameter) =
            decided(chord.parameter_at_certified_point(section.point.clone(), policy))?
        else {
            continue;
        };
        let parameter = CurveParameter2::from_algebraic_chord(parameter);
        let Some(parameter) = admit_line_parameter(line_curve, parameter, &section.point, policy)?
        else {
            continue;
        };
        append_intersection_entries(
            section_families(line_curve, branch_first),
            &mut contacts,
            [contact(
                section.parameter,
                parameter,
                section.point,
                section
                    .cross
                    .map(|sign| if flip { negate(sign) } else { sign }),
                branch_first,
            )],
        )?;
    }
    publish_complete_intersection(
        section_families(line_curve, branch_first),
        1,
        contacts,
        Vec::new(),
    )
}

/// Both point owners on a vertical support are fallible. Retry in both
/// directions with the same selected ordinate satisfying y³ = 1/2.
#[test]
fn vertical_chord_support_owners() {
    use crate::Point2;
    use crate::bezier_offset::refuse_matching_row;
    use crate::test_support::{assert_storage_blocker, cube_root_half_point, decided_ok, ratio};

    let x = ratio(1, 2);
    let low = cube_root_half_point();
    let high = CurvePoint2::from(Point2::new(x.clone(), 2.into()));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b, step) in [(&low, &high, 1), (&high, &low, -1)] {
            let chord = decided_ok(BezierAlgebraicChord2::try_new(
                a.clone(),
                b.clone(),
                &policy,
            ));
            assert!(
                chord.exact_line().is_none() && chord.retained_support().exact_line().is_none()
            );
            let support = || world_support(&chord, &policy);
            for skip in 0..2 {
                assert_storage_blocker(
                    refuse_matching_row::<(usize, [Real; 2]), _>(1, skip, support),
                    CurveOperation2::Intersection,
                );
            }
            let line = support().unwrap().unwrap();
            assert_eq!(line.start(), &Point2::new(x.clone(), Real::zero()));
            assert_eq!(line.end(), &Point2::new(x.clone(), step.into()));
        }
    }
}
