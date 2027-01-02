//! Support intersections restricted by retained parameter domains.
//!
//! A range is independent of the support's equations and parameter chart.
//! In particular, selected cuts do not require a new rational control net.

use super::*;
use crate::bezier_offset::{
    BezierAlgebraicChordPairIntersection2, BezierAlgebraicChordRationalIntersections2,
};
use crate::curve_support::CurveSupport2;
use crate::policy::{optional_coordinate_proof, optional_predicate, optional_specialization};
use crate::{BezierSplitFragment2, BezierSubcurve2, CurveFamily2};

#[cfg(test)]
#[path = "curve_support_intersection/endpoint_admission_tests.rs"]
mod endpoint_admission_tests;
#[cfg(test)]
#[path = "curve_support_intersection/projection_tests.rs"]
mod projection_tests;

/// Accumulate incidences in span order before publishing an immutable intersection
/// report. A resource failure discards the pending report.
#[derive(Default)]
struct Evidence {
    /// Paired local parameters and their common images, including isolated singleton
    /// intersections left by clipping.
    contacts: Vec<CurveIntersectionContact2>,
    /// Shared intervals with traversal, endpoint ownership and cut transport.
    overlaps: Vec<CurveIntersectionOverlap2>,
    /// Span pairs for which geometric discovery remains incomplete.
    blockers: Vec<CurveIntersectionPairBlocker2>,
    /// Non-isolated parameter sets, including free axes of constant images.
    parameter_components: Vec<CurveIntersectionParameterComponent2>,
}

/// One retained support with its active domain and original parameter chart.
pub(super) struct Span {
    /// Geometry used for predicates, independent of the trim bounds.
    support: CurveSupport2,
    /// Active support parameters. Materialized spans use the unit interval.
    range: CurveParameterRange2,
    /// Map local visits back to the authored curve for seam and diagonal tests.
    pub(super) chart: CurveSpanRange2,
    /// Whether the fragment traverses the support in reverse.
    reversed: bool,
    /// Point witnesses in the source range's endpoint order.
    endpoint_points: Option<[CurvePoint2; 2]>,
}

/// Attach the queried support family and intersection operation to a kernel failure.
pub(super) fn decided<T>(
    value: CurveResult<Classification<T>>,
    family: CurveFamily2,
) -> ExactCurveResult<T> {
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

/// Extract source spans in curve order. Preserve selected endpoint witnesses in
/// support order and keep chart reversal separate from the active range.
pub(super) fn spans(curve: &Curve2, policy: &CurveContext) -> ExactCurveResult<Vec<Span>> {
    ExactCurveError::decided_for(
        CurveOperation2::Intersection,
        curve.family(),
        collect_spans(curve, policy)?,
    )
}

impl Span {
    /// Keep local endpoints in increasing parameter order. Unchanged
    /// polynomial supports share the selected graph, including its endpoints.
    fn project(span: &crate::curve::CurveSourceSpan2) -> Self {
        let fragment = &span.fragment;
        Self {
            range: if matches!(fragment, BezierSplitFragment2::Materialized { .. }) {
                CurveParameterRange2::unit()
            } else {
                fragment.curve_region_parameter_range()
            },
            chart: span.chart(),
            reversed: fragment.source_is_reversed(),
            endpoint_points: match fragment {
                BezierSplitFragment2::SelectedFiber(fragment) => Some(if fragment.is_reversed() {
                    [fragment.end_point().clone(), fragment.start_point().clone()]
                } else {
                    [fragment.start_point().clone(), fragment.end_point().clone()]
                }),
                _ => None,
            },
            support: CurveSupport2::from_fragment(fragment),
        }
    }
}

/// Keep errors preparing an individual operand separate from a refusal
/// to allocate or finish the support table, which a pair query attributes
/// to both operands. Check work before each cached projection and before
/// publication. Cancellation discards the row and preserves the source cache.
fn collect_spans(
    curve: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<Vec<Span>>> {
    let operation = CurveOperation2::Intersection;
    if let Some(spans) = curve.restricted_source_spans(policy, operation)? {
        let row = crate::storage::collect_proof(spans.iter().map(|span| {
            crate::storage::proof_slots(crate::policy::poll_work())?;
            Ok(Span::project(span))
        }));
        return Ok(row.into());
    }
    curve.map_uncached_source_spans(policy, operation, |span| Span::project(&span))
}

/// Test finite parameter membership and report unresolved order against the queried
/// family.
fn contains(
    range: &CurveParameterRange2,
    parameter: &CurveParameter2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    decided(
        crate::bezier_split::CurveParameterDomain2::new(range, None)
            .contains_finite_parameter(parameter, policy),
        family,
    )
}

/// One ordered pair of active spans sharing a predicate context.
struct Pair<'a> {
    /// First operand, whose traversal orders published overlaps.
    first: &'a Span,
    /// Second operand, whose chart supplies the paired local parameters.
    second: &'a Span,
    /// Source span indices in operand order, including equal indices for self queries.
    indices: [usize; 2],
    /// Policy used for discovery, clipping and replay of this pair.
    policy: &'a CurveContext,
}

/// Negate an ordered tangent determinant sign when exchanging operands or reversing
/// one traversal. Zero is invariant.
fn reverse_sign(sign: hyperreal::RealSign) -> hyperreal::RealSign {
    match sign {
        hyperreal::RealSign::Positive => hyperreal::RealSign::Negative,
        hyperreal::RealSign::Negative => hyperreal::RealSign::Positive,
        hyperreal::RealSign::Zero => hyperreal::RealSign::Zero,
    }
}

impl Pair<'_> {
    /// Identify the support operands in report order, including when
    /// an internal solver visits them in the opposite order.
    fn families(&self) -> [CurveFamily2; 2] {
        [self.first.support.family(), self.second.support.family()]
    }

    /// Order both ranges along the first traversal and reverse endpoint flags with the
    /// ranges. Flip the relative orientation when exactly one span is reversed.
    fn overlap(
        &self,
        [mut first_range, mut second_range]: [CurveParameterRange2; 2],
        mut orientation: CurveOverlapOrientation2,
        mut inclusion: [bool; 2],
        correspondence: CurveOverlapCorrespondence2,
    ) -> ExactCurveResult<CurveIntersectionOverlap2> {
        let descending = decided(
            first_range
                .start()
                .cmp_by_refinement(first_range.end(), self.policy),
            self.first.support.family(),
        )?
        .is_gt();
        if descending != self.first.reversed {
            first_range = CurveParameterRange2::new_validated(
                first_range.end().clone(),
                first_range.start().clone(),
            );
            second_range = CurveParameterRange2::new_validated(
                second_range.end().clone(),
                second_range.start().clone(),
            );
            inclusion.reverse();
        }
        if self.first.reversed != self.second.reversed {
            orientation = match orientation {
                CurveOverlapOrientation2::Same => CurveOverlapOrientation2::Reversed,
                CurveOverlapOrientation2::Reversed => CurveOverlapOrientation2::Same,
            };
        }
        Ok(CurveIntersectionOverlap2 {
            first_span_index: self.indices[0],
            second_span_index: self.indices[1],
            first_range,
            second_range,
            orientation,
            endpoint_inclusion: inclusion,
            parameter_correspondence: correspondence,
        })
    }

    /// Intersect restricted algebraic chords on their local domains. Retain the exact
    /// chord parameters and both charts for overlap transport.
    fn chords(
        &self,
        first: &crate::BezierAlgebraicChord2,
        second: &crate::BezierAlgebraicChord2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        // Chord restrictions own new finite chord supports, so their local
        // domains already match the finite-domain authority below.
        match decided(
            first.chord_intersections(second, self.policy),
            CurveFamily2::Line,
        )? {
            BezierAlgebraicChordPairIntersection2::Disjoint => {}
            BezierAlgebraicChordPairIntersection2::Contact(contact) => {
                self.append_contact(
                    result,
                    self.contact(
                        CurveParameter2::from_algebraic_chord(contact.first_parameter().clone()),
                        CurveParameter2::from_algebraic_chord(contact.second_parameter().clone()),
                        contact.point().clone(),
                        contact.tangent_cross_sign() != hyperreal::RealSign::Zero,
                        Some(contact.tangent_cross_sign()),
                    ),
                )?;
            }
            BezierAlgebraicChordPairIntersection2::Overlap(overlap) => {
                let convert = |[start, end]: [&crate::bezier_offset::BezierAlgebraicChordParameter2;
                                   2]| {
                    CurveParameterRange2::new_validated(
                        CurveParameter2::from_algebraic_chord(start.clone()),
                        CurveParameter2::from_algebraic_chord(end.clone()),
                    )
                };
                let first_range = convert(overlap.first_range());
                let second_range = convert(overlap.second_range());
                let correspondence = CurveOverlapCorrespondence2::Chords {
                    first: first.clone(),
                    second: second.clone(),
                    first_range: first_range.clone(),
                    second_range: second_range.clone(),
                };
                append_intersection_entries(
                    self.families(),
                    &mut result.overlaps,
                    [self.overlap(
                        [first_range, second_range],
                        overlap.orientation(),
                        [true, true],
                        correspondence,
                    )?],
                )?;
            }
        }
        Ok(())
    }

    /// Clip chord and rational contacts to the active ranges, accounting for operand
    /// order. Recover singleton contacts and constant-image fibers when possible and
    /// report unresolved shared components.
    fn chord_rational(
        &self,
        chord: &crate::BezierAlgebraicChord2,
        source: &RationalBezier2,
        chord_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let span = if chord_first { self.second } else { self.first };
        let family = span.support.family();
        let (contacts, overlaps) = match decided(
            chord.rational_intersections(source, &span.range, None, self.policy),
            family,
        )? {
            BezierAlgebraicChordRationalIntersections2::Contacts(contacts) => {
                (contacts, Vec::new())
            }
            BezierAlgebraicChordRationalIntersections2::Overlaps(overlaps) => {
                (Vec::new(), overlaps)
            }
            BezierAlgebraicChordRationalIntersections2::ContactsAndOverlaps {
                contacts,
                overlaps,
            } => (contacts, overlaps),
            BezierAlgebraicChordRationalIntersections2::DegenerateProjection => {
                let image = BezierSubcurve2::Rational(source.clone())
                    .point_image(&self.policy.strict_counterpart());
                if let Some(point) = ExactCurveError::decided_for(
                    CurveOperation2::Intersection,
                    family,
                    optional_specialization(image),
                )? {
                    let point = CurvePoint2::from(point);
                    if decided(chord.contains_point(&point, self.policy), family)? {
                        let parameter = chord
                            .parameter_at_certified_support_point(point.clone(), self.policy)
                            .map_err(|cause| {
                                ExactCurveError::invalid(
                                    CurveOperation2::Intersection,
                                    family,
                                    cause,
                                )
                            })?;
                        let parameter = Some(CurveParameter2::from_algebraic_chord(parameter));
                        self.point_image_component(
                            if chord_first {
                                [parameter, None]
                            } else {
                                [None, parameter]
                            },
                            &point,
                            result,
                        )?;
                    }
                    return Ok(());
                }
                self.blocker(result, CurveIntersectionPairBlockerKind2::SharedComponent)?;
                return Ok(());
            }
            BezierAlgebraicChordRationalIntersections2::NotSourceRelated => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    family,
                    UncertaintyReason::Unsupported,
                ));
            }
        };
        let contact = |chord: CurveParameter2, source: CurveParameter2, point, cross| {
            let (first, second, cross) = if chord_first {
                (chord, source, cross)
            } else {
                (source, chord, reverse_sign(cross))
            };
            self.contact(
                first,
                second,
                point,
                cross != hyperreal::RealSign::Zero,
                Some(cross),
            )
        };
        for evidence in contacts {
            if contains(&span.range, evidence.other_parameter(), family, self.policy)? {
                self.append_contact(
                    result,
                    contact(
                        CurveParameter2::from_algebraic_chord(evidence.chord_parameter().clone()),
                        evidence.other_parameter().clone(),
                        evidence.point().clone(),
                        evidence.tangent_cross_sign(),
                    ),
                )?;
            }
        }
        let chord_span = if chord_first { self.first } else { self.second };
        for overlap in overlaps {
            if let Some((chord_range, source_range)) = decided(
                overlap.clipped_ranges(&chord_span.range, &span.range, self.policy),
                family,
            )? {
                let ranges = if chord_first {
                    [chord_range, source_range]
                } else {
                    [source_range, chord_range]
                };
                append_intersection_entries(
                    self.families(),
                    &mut result.overlaps,
                    [self.overlap(
                        ranges,
                        overlap.orientation(),
                        [true, true],
                        CurveOverlapCorrespondence2::chord_rational(
                            overlap,
                            chord_first,
                            CurveOperation2::Intersection,
                            self.families(),
                        )?,
                    )?],
                )?;
            } else {
                // Positive-length clipping intentionally omits a singleton;
                // open curves retain it as an exact endpoint contact.
                for parameter in [span.range.start(), span.range.end()] {
                    if !contains(overlap.source_range(), parameter, family, self.policy)? {
                        continue;
                    }
                    let mapped = decided(
                        overlap.chord_parameter_at_source_parameter(parameter, self.policy),
                        family,
                    )?
                    .ok_or_else(|| {
                        ExactCurveError::blocked(
                            CurveOperation2::Intersection,
                            family,
                            UncertaintyReason::Boundary,
                        )
                    })?;
                    let point = mapped.point().clone();
                    self.append_contact(
                        result,
                        contact(
                            CurveParameter2::from_algebraic_chord(mapped),
                            parameter.clone(),
                            point,
                            hyperreal::RealSign::Zero,
                        ),
                    )?;
                }
            }
        }
        Ok(())
    }

    /// Attach both local charts to an incident point and adjust the determinant sign
    /// for traversal parity. Preserve the separate transversality proof.
    fn contact(
        &self,
        first: CurveParameter2,
        second: CurveParameter2,
        point: CurvePoint2,
        transverse: bool,
        cross: Option<hyperreal::RealSign>,
    ) -> CurveIntersectionContact2 {
        let cross = cross.map(|sign| {
            if self.first.reversed != self.second.reversed {
                reverse_sign(sign)
            } else {
                sign
            }
        });
        CurveIntersectionContact2 {
            first: CurveLocation2 {
                span_index: self.indices[0],
                span_range: self.first.chart.clone(),
                local_parameter: first,
            },
            second: CurveLocation2 {
                span_index: self.indices[1],
                span_range: self.second.chart.clone(),
                local_parameter: second,
            },
            point,
            certified_transverse: transverse,
            tangent_cross_sign: cross,
        }
    }

    /// Merge evidence for a repeated visit pair, keeping a known sign and either proof
    /// of transversality. A failed identity comparison blocks insertion.
    fn append_contact(
        &self,
        result: &mut Evidence,
        contact: CurveIntersectionContact2,
    ) -> ExactCurveResult<()> {
        let index = match matching_contact_index(&result.contacts, &contact, self.policy) {
            Classification::Decided(index) => index,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    self.first.support.family(),
                    reason,
                ));
            }
        };
        if let Some(index) = index {
            result.contacts[index].certified_transverse |= contact.certified_transverse;
            if result.contacts[index].tangent_cross_sign.is_none() {
                result.contacts[index].tangent_cross_sign = contact.tangent_cross_sign;
            }
        } else {
            append_intersection_entries(self.families(), &mut result.contacts, [contact])?;
        }
        Ok(())
    }

    /// Reuse an equal endpoint witness only inside a common injective unit chart.
    /// Otherwise test the active domain directly. Replace the admitted parameter when
    /// a witness identifies the original cut.
    fn admit_parameter(
        &self,
        span: &Span,
        parameter: &mut CurveParameter2,
        point: &CurvePoint2,
    ) -> ExactCurveResult<bool> {
        // A retained endpoint identity can settle equality without any new
        // scalar refinement. Check its injective chart before falling back to
        // the complete domain predicate.
        if let Some(points) = &span.endpoint_points {
            let strict = self.policy.strict_counterpart();
            let endpoint = strict.bounded_exact_predicate_pass(|| {
                let unit = CurveParameterRange2::unit();
                let domain = crate::bezier_split::CurveParameterDomain2::new(&unit, None);
                // Point equality identifies a parameter only in an injective
                // chart containing both the contact and retained endpoints.
                if !decided!(span.support.certified_injective_image(&unit, &strict), Ok) {
                    return Ok(Classification::Decided(None));
                }
                match domain.contains_finite_range(&span.range, &strict)? {
                    Classification::Decided(true) => {}
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    _ => return Ok(Classification::Decided(None)),
                }
                match domain.contains_finite_parameter(parameter, &strict)? {
                    Classification::Decided(true) => {}
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    _ => return Ok(Classification::Decided(None)),
                }
                for (boundary, endpoint) in [span.range.start(), span.range.end()]
                    .into_iter()
                    .zip(points)
                {
                    match point.same_point(endpoint, &strict) {
                        Classification::Decided(true) => {
                            return Ok(Classification::Decided(Some(boundary.clone())));
                        }
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        _ => {}
                    }
                }
                Ok(Classification::Decided(None))
            });
            if let Some(endpoint) = decided(endpoint, span.support.family())? {
                *parameter = endpoint;
                return Ok(true);
            }
        }
        let domain = crate::bezier_split::CurveParameterDomain2::new(&span.range, None);
        decided(
            domain.contains_finite_parameter(parameter, self.policy),
            span.support.family(),
        )
    }

    /// Require both visits to lie in their active domains before merging the contact
    /// into this report.
    fn admit_contact(
        &self,
        result: &mut Evidence,
        mut contact: CurveIntersectionContact2,
    ) -> ExactCurveResult<()> {
        if self.admit_parameter(
            self.first,
            &mut contact.first.local_parameter,
            &contact.point,
        )? && self.admit_parameter(
            self.second,
            &mut contact.second.local_parameter,
            &contact.point,
        )? {
            self.append_contact(result, contact)?;
        }
        Ok(())
    }

    /// Recover retained circle endpoints and affine line parameters before clipping.
    /// Reuse the point witness when available and correct tangent order for a circle
    /// in the second operand.
    fn circle_contact(
        &self,
        circle: &crate::BezierAlgebraicCuspSemicircleFragment2,
        circle_parameter: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
        mut other_parameter: CurveParameter2,
        point: Option<CurvePoint2>,
        cross: Option<hyperreal::RealSign>,
        circle_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let mut circle_parameter = CurveParameter2::from_algebraic_cusp(circle_parameter);
        // Identify either endpoint before ordering against the complete
        // range. The retained endpoint can be much cheaper to order against
        // its opposite boundary than an independently isolated equal contact.
        // Keep this optional canonicalization bounded; domain admission below
        // still owns every required exact comparison.
        let mut point = point;
        let mut reused_endpoint = false;
        for at_start in [true, false] {
            let endpoint =
                CurveParameter2::from_algebraic_cusp(circle.endpoint_parameter(at_start).clone());
            let comparison = self.policy.bounded_exact_predicate_pass(|| {
                circle_parameter.cmp_by_refinement(&endpoint, self.policy)
            });
            if decided(
                comparison.map(optional_predicate),
                CurveFamily2::CircularArc,
            )? != Some(std::cmp::Ordering::Equal)
            {
                continue;
            }
            if let Some(retained) = decided(
                circle
                    .endpoint_point_evidence(at_start, self.policy)
                    .map(optional_specialization),
                CurveFamily2::CircularArc,
            )? {
                circle_parameter = endpoint;
                point = Some(retained);
                reused_endpoint = true;
            }
            break;
        }
        let other = if circle_first {
            self.second
        } else {
            self.first
        };
        let chord_parameter = other_parameter.as_algebraic_chord();
        if (reused_endpoint || chord_parameter.is_some())
            && let CurveSupport2::Bezier(source) = &other.support
        {
            let source = RationalBezier2::try_from_subcurve(source).map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    other.support.family(),
                    cause,
                )
            })?;
            if let Some(line) = source.exact_linear_parameterization_line() {
                let witness = point
                    .as_ref()
                    .or_else(|| chord_parameter.map(|parameter| parameter.point()))
                    .expect("a reused endpoint or chord contact retains its point");
                let parameter = self
                    .policy
                    .strict_predicate_pass(|| {
                        crate::bezier_offset::affine_line_parameter_at_incident_point(
                            &line,
                            witness,
                            self.policy,
                        )
                    })
                    .map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Intersection,
                            other.support.family(),
                            cause,
                        )
                    })?;
                match parameter {
                    Classification::Decided(parameter) => other_parameter = parameter,
                    Classification::Uncertain(reason)
                        if chord_parameter.is_some() || reason.is_resource_failure() =>
                    {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Intersection,
                            other.support.family(),
                            reason,
                        ));
                    }
                    Classification::Uncertain(_) => {}
                }
            }
        }
        let (first, second) = if circle_first {
            (circle_parameter.clone(), other_parameter)
        } else {
            (other_parameter, circle_parameter.clone())
        };
        if !contains(
            &self.first.range,
            &first,
            self.first.support.family(),
            self.policy,
        )? || !contains(
            &self.second.range,
            &second,
            self.second.support.family(),
            self.policy,
        )? {
            return Ok(());
        }
        let point = match point {
            Some(point) => point,
            None => Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicCuspSemicircle(
                circle.clone(),
            ))
            .map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    CurveFamily2::CircularArc,
                    cause,
                )
            })?
            .point_at_with_policy(&circle_parameter, self.policy)?
            .into_value(),
        };
        let cross = cross.map(|sign| {
            if circle_first {
                sign
            } else {
                reverse_sign(sign)
            }
        });
        self.append_contact(
            result,
            self.contact(
                first,
                second,
                point,
                matches!(
                    cross,
                    Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Negative)
                ),
                cross,
            ),
        )
    }

    /// Clip a circle correspondence to both active domains. Keep a singleton as a
    /// point contact when no positive-length interval survives.
    fn circle_overlap(
        &self,
        circle: &crate::BezierAlgebraicCuspSemicircleFragment2,
        source: CurveCircleOverlap2,
        circle_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let orientation = source.orientation();
        let correspondence = CurveOverlapCorrespondence2::Circle {
            source: source.clone(),
            swapped: !circle_first,
        };
        if let Some((first, second)) = decided(
            correspondence.clipped_ranges(&self.first.range, &self.second.range, self.policy),
            self.first.support.family(),
        )? {
            append_intersection_entries(
                self.families(),
                &mut result.overlaps,
                [self.overlap([first, second], orientation, [true, true], correspondence)?],
            )?;
            return Ok(());
        }
        let (circle_span, other_span) = if circle_first {
            (self.first, self.second)
        } else {
            (self.second, self.first)
        };
        if let Some([parameter, mapped]) = decided(
            source.singleton_contact(&circle_span.range, &other_span.range, self.policy),
            circle_span.support.family(),
        )? {
            self.circle_contact(
                circle,
                parameter
                    .as_algebraic_cusp()
                    .ok_or_else(|| {
                        ExactCurveError::invalid(
                            CurveOperation2::Intersection,
                            crate::CurveFamily2::CircularArc,
                            CurveError::InvalidCurveParameter,
                        )
                    })?
                    .clone(),
                mapped,
                None,
                Some(hyperreal::RealSign::Zero),
                circle_first,
                result,
            )?;
        }
        Ok(())
    }

    /// Dispatch two selected circular supports, replaying ordinary and endpoint
    /// contacts or clipping their shared angular interval.
    fn circles(
        &self,
        first: &crate::BezierAlgebraicCuspSemicircleFragment2,
        second: &crate::BezierAlgebraicCuspSemicircleFragment2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        use crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2 as Intersections;
        match decided(
            first
                .semicircle()
                .pair_intersections(second.semicircle(), self.policy),
            self.first.support.family(),
        )? {
            Intersections::NoContacts => {}
            Intersections::Contacts {
                contacts,
                parameter_map,
            } => {
                for contact in contacts {
                    self.circle_contact(
                        first,
                        parameter_map.first_contact_parameter(&contact),
                        CurveParameter2::from_algebraic_cusp(
                            parameter_map.second_contact_parameter(&contact),
                        ),
                        None,
                        Some(contact.tangent_cross_sign),
                        true,
                        result,
                    )?;
                }
            }
            Intersections::EndpointContacts(contacts) => {
                for contact in contacts {
                    self.circle_contact(
                        first,
                        contact
                            .first_location
                            .endpoint_parameter()
                            .expect("endpoint contact"),
                        CurveParameter2::from_algebraic_cusp(
                            contact
                                .second_location
                                .endpoint_parameter()
                                .expect("endpoint contact"),
                        ),
                        None,
                        Some(contact.tangent_cross_sign),
                        true,
                        result,
                    )?;
                }
            }
            Intersections::Overlap(source) => {
                self.circle_overlap(first, CurveCircleOverlap2::Pair(source), true, result)?
            }
        }
        Ok(())
    }

    /// Admit a certified sole endpoint directly. Otherwise intersect the full
    /// selected semicircle with the chord and admit each retained visit.
    fn circle_chord(
        &self,
        circle: &crate::BezierAlgebraicCuspSemicircleFragment2,
        chord: &crate::BezierAlgebraicChord2,
        circle_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let mut admit =
            |contact: crate::bezier_offset::BezierAlgebraicCuspSemicircleRetainedChordContact2| {
                self.circle_contact(
                    circle,
                    contact.cusp_parameter,
                    CurveParameter2::from_algebraic_chord(contact.chord_parameter),
                    Some(contact.point),
                    Some(contact.tangent_cross_sign),
                    circle_first,
                    result,
                )
            };
        if let Some(contact) = decided(
            circle
                .certified_chord_endpoint_contact(chord, self.policy)
                .map(optional_specialization),
            CurveFamily2::CircularArc,
        )? {
            return admit(contact);
        }
        decided(
            circle.semicircle().chord_intersections(chord, self.policy),
            CurveFamily2::CircularArc,
        )?
        .into_iter()
        .try_for_each(admit)
    }

    /// Transfer contacts selected in the source fiber to the common circle admission
    /// path without changing operand order.
    fn circle_selected_contacts(
        &self,
        circle: &crate::BezierAlgebraicCuspSemicircleFragment2,
        contacts: Vec<crate::bezier_offset::BezierAlgebraicCuspSemicircleSelectedFiberContact2>,
        circle_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        for contact in contacts {
            self.circle_contact(
                circle,
                contact.cusp_parameter(),
                CurveParameter2::from_selected_fiber(contact.other_parameter().clone()),
                Some(contact.point_evidence().map_err(|cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::Intersection,
                        CurveFamily2::CircularArc,
                        cause,
                    )
                })?),
                Some(contact.tangent_cross_sign()),
                circle_first,
                result,
            )?;
        }
        Ok(())
    }

    /// Try a bounded exact proof that the active range lies in the unit chart. A
    /// geometric decline selects finite-domain replay. A resource refusal propagates.
    fn unit_domain_covers(&self, span: &Span) -> ExactCurveResult<bool> {
        let proof = self.policy.bounded_exact_predicate_pass(|| {
            crate::bezier_split::CurveParameterDomain2::new(&CurveParameterRange2::unit(), None)
                .contains_finite_range(&span.range, self.policy)
        });
        Ok(ExactCurveError::decided_for(
            CurveOperation2::Intersection,
            span.support.family(),
            optional_coordinate_proof(proof),
        )? == Some(true))
    }

    /// Reduce affine lines to retained chords. For other rational images replay mapped
    /// or selected circle contacts and overlaps, recording a blocker on degenerate
    /// projection.
    fn circle_rational(
        &self,
        circle: &crate::BezierAlgebraicCuspSemicircleFragment2,
        rational: &RationalBezier2,
        circle_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        use crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2 as Intersections;
        let span = if circle_first {
            self.second
        } else {
            self.first
        };
        if let Some(line) = rational.exact_linear_parameterization_line() {
            let chord = decided(
                crate::BezierAlgebraicChord2::from_affine_line_range(
                    &line,
                    &span.range,
                    self.policy,
                ),
                span.support.family(),
            )?;
            return self.circle_chord(circle, &chord, circle_first, result);
        }
        let (intersections, map) = decided(
            circle
                .semicircle()
                .rational_intersections_with_parameter_map(rational, &span.range, self.policy),
            crate::CurveFamily2::CircularArc,
        )?;
        match intersections {
            Intersections::Mapped { contacts, overlaps } => {
                for contact in contacts {
                    let parameter = contact.location.endpoint_parameter().unwrap_or_else(|| {
                        map.as_ref()
                            .expect("interior contact retains its map")
                            .contact_parameter(&contact)
                    });
                    self.circle_contact(
                        circle,
                        parameter,
                        contact.other_parameter,
                        Some(contact.point),
                        Some(contact.tangent_cross_sign),
                        circle_first,
                        result,
                    )?;
                }
                for source in overlaps {
                    self.circle_overlap(
                        circle,
                        CurveCircleOverlap2::Mapped(source),
                        circle_first,
                        result,
                    )?;
                }
            }
            Intersections::SelectedFiber { contacts, overlaps } => {
                self.circle_selected_contacts(circle, contacts, circle_first, result)?;
                for source in overlaps {
                    self.circle_overlap(
                        circle,
                        CurveCircleOverlap2::Selected(source),
                        circle_first,
                        result,
                    )?;
                }
            }
            Intersections::DegenerateProjection => self.blocker(
                result,
                CurveIntersectionPairBlockerKind2::Uncertain(UncertaintyReason::Unsupported),
            )?,
        }
        Ok(())
    }

    /// Try an exact rational image of a regular parallel in its existing chart. If
    /// that proof is inconclusive, replay native selected or mapped circle evidence.
    /// Do not publish a partial shortcut.
    fn circle_parallel(
        &self,
        circle: &crate::BezierAlgebraicCuspSemicircleFragment2,
        parallel: &crate::BezierParallel2,
        circle_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        use crate::bezier_offset::BezierAlgebraicCuspSemicircleParallelIntersections2 as Intersections;
        let span = if circle_first {
            self.second
        } else {
            self.first
        };
        // The rational component is optional. Keep its attempt separate so a
        // failed projection cannot erase the native selected-circle replay.
        if let Some(component) = decided(
            self.policy
                .bounded_exact_predicate_pass(|| {
                    parallel.exact_rational_parallel_component_on_regular_range(
                        &span.range,
                        self.policy,
                    )
                })
                .map(optional_specialization),
            span.support.family(),
        )? {
            // This image has the same parameters on the certified regular
            // range. Publish against that support without changing the chart,
            // so affine chord contacts use the common source-parameter map.
            let image = Span {
                support: CurveSupport2::Bezier(BezierSubcurve2::Rational(
                    component.curve().clone(),
                )),
                range: span.range.clone(),
                chart: span.chart.clone(),
                reversed: span.reversed,
                endpoint_points: span.endpoint_points.clone(),
            };
            let mut candidate = Evidence::default();
            let replay = (Pair {
                first: if circle_first { self.first } else { &image },
                second: if circle_first { &image } else { self.second },
                indices: self.indices,
                policy: self.policy,
            })
            .circle_rational(circle, component.curve(), circle_first, &mut candidate);
            if crate::error::optional_exact_proof(replay)?.is_some()
                && candidate.blockers.is_empty()
            {
                for contact in candidate.contacts {
                    self.append_contact(result, contact)?;
                }
                append_intersection_entries(
                    self.families(),
                    &mut result.overlaps,
                    candidate.overlaps,
                )?;
                return Ok(());
            }
        }
        let intersections =
            circle
                .semicircle()
                .parallel_intersections(parallel, &span.range, None, self.policy);
        match decided(intersections, crate::CurveFamily2::CircularArc)? {
            Intersections::Mapped { contacts, overlaps } => {
                let map = if contacts
                    .iter()
                    .any(|c| c.retained_cusp_parameter().is_none())
                {
                    Some(decided(
                        circle
                            .semicircle()
                            .parallel_parameter_map(parallel, self.policy),
                        crate::CurveFamily2::CircularArc,
                    )?)
                } else {
                    None
                };
                for contact in contacts {
                    let parameter = contact.retained_cusp_parameter().unwrap_or_else(|| {
                        map.as_ref()
                            .expect("interior contact retains its map")
                            .contact_parameter(&contact)
                    });
                    self.circle_contact(
                        circle,
                        parameter,
                        CurveParameter2::from(contact.parallel_parameter),
                        None,
                        contact.tangent_cross_sign,
                        circle_first,
                        result,
                    )?;
                }
                for source in overlaps {
                    self.circle_overlap(
                        circle,
                        CurveCircleOverlap2::Mapped(source),
                        circle_first,
                        result,
                    )?;
                }
            }
            Intersections::SelectedFiber { contacts, overlaps } => {
                self.circle_selected_contacts(circle, contacts, circle_first, result)?;
                for source in overlaps {
                    self.circle_overlap(
                        circle,
                        CurveCircleOverlap2::Selected(source),
                        circle_first,
                        result,
                    )?;
                }
            }
            Intersections::RetainedContacts(contacts) => {
                for contact in contacts {
                    self.circle_contact(
                        circle,
                        contact.cusp_parameter(),
                        contact.other_parameter().clone(),
                        Some(contact.point_evidence()),
                        Some(contact.tangent_cross_sign()),
                        circle_first,
                        result,
                    )?;
                }
            }
            Intersections::CoincidentCircleComponent => {
                self.blocker(result, CurveIntersectionPairBlockerKind2::SharedComponent)?
            }
            Intersections::DegenerateProjection => self.blocker(
                result,
                CurveIntersectionPairBlockerKind2::Uncertain(UncertaintyReason::Unsupported),
            )?,
        }
        Ok(())
    }

    /// Use unit-chart dispatch only for covered, pole-free ranges. Route constant
    /// images through the zero-distance parallel kernel to preserve entire parameter
    /// fibers.
    fn rational(
        &self,
        first: &RationalBezier2,
        second: &RationalBezier2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let unit = CurveParameterRange2::unit();
        let unit_domain = crate::bezier_split::CurveParameterDomain2::new(&unit, None);
        for span in [self.first, self.second] {
            let proof =
                unit_domain.contains_finite_range(&span.range, &self.policy.strict_counterpart());
            if ExactCurveError::decided_for(
                CurveOperation2::Intersection,
                span.support.family(),
                optional_coordinate_proof(proof),
            )? != Some(true)
            {
                return self.finite_rational(first, second, false, result);
            }
        }
        for (source, span) in [(first, self.first), (second, self.second)] {
            let sign = optional_predicate(source.denominator_sign(&unit));
            if !matches!(
                ExactCurveError::decided_for(
                    CurveOperation2::Intersection,
                    span.support.family(),
                    sign
                )?,
                Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Negative)
            ) {
                return self.finite_rational(first, second, false, result);
            }
        }
        if self.rational_unit_circles(first, second, result)? {
            return Ok(());
        }
        // A collapsed rational map has an entire parameter fiber, rather
        // than one isolated root. Reuse the zero-distance kernel's complete
        // point-component replay and the common finite-domain publication.
        let strict = self.policy.strict_counterpart();
        for (curve, span) in [(first, self.first), (second, self.second)] {
            let image = BezierSubcurve2::Rational(curve.clone()).point_image(&strict);
            if ExactCurveError::decided_for(
                CurveOperation2::Intersection,
                span.support.family(),
                optional_specialization(image),
            )?
            .is_none()
            {
                continue;
            }
            let parallel = first.parallel_left(Real::zero()).map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    self.first.support.family(),
                    cause,
                )
            })?;
            return self.parallel_rational(&parallel, second, true, result);
        }
        let context = RationalBezierIntersectionContext::try_new(first, second, self.policy)?;
        self.rational_context(&context, result)
    }

    /// Use isolated symmetric self-contacts on covered unit charts. Fall back to
    /// finite-domain solving for unresolved geometry and shared components.
    fn rational_self(
        &self,
        source: &RationalBezier2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let unit = CurveParameterRange2::unit();
        let family = self.first.support.family();
        let contains = crate::bezier_split::CurveParameterDomain2::new(&unit, None)
            .contains_finite_range(&self.first.range, &self.policy.strict_counterpart());
        if ExactCurveError::decided_for(
            CurveOperation2::Intersection,
            family,
            optional_coordinate_proof(contains),
        )? == Some(true)
        {
            // Keep the symmetric unit-chart projection as a cheap authority
            // for isolated self-contacts. Degenerate or shared components
            // fall through to the same finite kernel as ordinary pairs.
            if let Some(evidence) = ExactCurveError::decided_for(
                CurveOperation2::Intersection,
                family,
                optional_coordinate_proof(
                    source.self_intersection_contacts_classified(self.policy),
                ),
            )? && matches!(
                evidence,
                RationalBezierIntersectionContacts2::NoIntersection
                    | RationalBezierIntersectionContacts2::Contacts(_)
            ) {
                for contact in evidence.isolated_contacts() {
                    self.admit_contact(
                        result,
                        self.contact(
                            contact.first_parameter().clone().into(),
                            contact.second_parameter().clone().into(),
                            contact.point().clone(),
                            contact.is_certified_transverse(),
                            contact.tangent_cross_sign(),
                        ),
                    )?;
                }
                return Ok(());
            }
        }
        self.finite_rational(source, source, true, result)
    }

    /// Try angular incidence only for retained circles with quadratic frames. Admit
    /// the native contacts and overlaps on the active ranges and preserve resource
    /// failures.
    fn rational_unit_circles(
        &self,
        first: &RationalBezier2,
        second: &RationalBezier2,
        result: &mut Evidence,
    ) -> ExactCurveResult<bool> {
        // A circle equation alone does not prove that an arbitrary rational
        // parameterization is injective. Exact quadratic charts (including
        // degree elevations) can reuse native angular incidence. The caller
        // has already proved that the unit charts cover the active ranges.
        for (curve, span) in [(first, self.first), (second, self.second)] {
            if curve.retained_circular_conic().is_none()
                || ExactCurveError::decided_for(
                    CurveOperation2::Intersection,
                    span.support.family(),
                    optional_coordinate_proof(curve.quadratic_homogeneous_controls(self.policy)),
                )?
                .flatten()
                .is_none()
            {
                return Ok(false);
            }
        }
        let first_curve = Curve2::try_from(first.clone()).map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Intersection,
                self.first.support.family(),
                cause,
            )
        })?;
        let second_curve = Curve2::try_from(second.clone()).map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Intersection,
                self.second.support.family(),
                cause,
            )
        })?;
        let Some(native) = native_arc_intersection(&first_curve, &second_curve, self.policy, None)?
        else {
            return Ok(false);
        };
        let evidence = match native {
            NativeArcIntersectionDispatch::Points {
                first_arc,
                second_arc,
                points,
            } => build_native_arc_evidence(
                &first_curve,
                &second_curve,
                &first_arc,
                &second_arc,
                &points,
                self.policy,
                1,
            ),
            NativeArcIntersectionDispatch::Coincident {
                first_arc,
                second_arc,
            } => build_native_coincident_arc_evidence(
                &first_curve,
                &second_curve,
                &first_arc,
                &second_arc,
                self.policy,
                1,
            ),
        };
        let Some(evidence) = crate::error::optional_exact_proof(evidence)? else {
            return Ok(false);
        };
        for contact in evidence.contacts() {
            self.admit_contact(
                result,
                self.contact(
                    contact.first().local_parameter().clone(),
                    contact.second().local_parameter().clone(),
                    contact.point().clone(),
                    contact.is_certified_transverse(),
                    contact.tangent_cross_sign(),
                ),
            )?;
        }
        for overlap in evidence.overlaps() {
            self.rational_overlap(first, overlap, result)?;
        }
        Ok(true)
    }

    /// Replay prepared rational evidence. Use the finite solver for unresolved
    /// components, possible additional branch visits or contacts that lack the field
    /// relations needed by a trim.
    fn rational_context(
        &self,
        context: &RationalBezierIntersectionContext,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let [first, second] = context.curves();
        let evidence = context.try_contacts()?;
        // The scalar context is a cheap complete authority for isolated
        // contacts and correspondences with an injective union. Otherwise a
        // shared image can cross itself at a node away from the overlap, so
        // every component and off-diagonal pair on the active domains is
        // needed.
        if matches!(
            evidence.as_ref(),
            RationalBezierIntersectionContacts2::Incomplete { .. }
                | RationalBezierIntersectionContacts2::DegenerateResultant
        ) {
            return self.finite_rational(first, second, false, result);
        }
        if evidence.overlap().is_some() {
            match first.has_certified_injective_union(second, false, self.policy) {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return self.finite_rational(first, second, false, result);
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked_pair(
                        CurveOperation2::Intersection,
                        self.first.support.family(),
                        self.second.support.family(),
                        reason,
                    ));
                }
            }
        }

        // Scalar formulas may evaluate a contact without retaining the field
        // relation required by a selected trim. Keep their cheap exact result
        // only when its domains can consume it; otherwise reuse the native
        // rational-pair authority with its selected parameters and points.
        let mut candidate = Evidence::default();
        for contact in evidence.isolated_contacts() {
            let admitted = self.policy.bounded_exact_predicate_pass(|| {
                self.admit_contact(
                    &mut candidate,
                    self.contact(
                        contact.first_parameter().clone().into(),
                        contact.second_parameter().clone().into(),
                        contact.point().clone(),
                        contact.is_certified_transverse(),
                        contact.tangent_cross_sign(),
                    ),
                )
            });
            match admitted {
                Ok(()) => {}
                Err(ExactCurveError::Blocked(blocker))
                    if !blocker.reason().is_resource_failure() =>
                {
                    return self.finite_rational(first, second, false, result);
                }
                Err(error) => return Err(error),
            }
        }
        for contact in candidate.contacts {
            self.append_contact(result, contact)?;
        }
        if let Some(overlap) = evidence.overlap() {
            self.rational_overlap(
                first,
                &CurveIntersectionOverlap2 {
                    first_span_index: self.indices[0],
                    second_span_index: self.indices[1],
                    first_range: CurveParameterRange2::from_bezier_range(
                        overlap.first_range().clone(),
                    ),
                    second_range: CurveParameterRange2::from_bezier_range(
                        overlap.second_range().clone(),
                    ),
                    orientation: overlap.orientation(),
                    endpoint_inclusion: [overlap.includes_start(), overlap.includes_end()],
                    parameter_correspondence: CurveOverlapCorrespondence2::Rational {
                        source: RationalCurveOverlap2::new(
                            ExactCurveError::decided_for(
                                CurveOperation2::Intersection,
                                self.first.support.family(),
                                context.overlap_parameter_correspondence(overlap),
                            )?,
                            overlap,
                        ),
                        swapped: false,
                    },
                },
                result,
            )?;
        }
        Ok(())
    }

    /// Restrict a rational overlap to the active pair. Check endpoint contacts if the
    /// intersection has no retained interval.
    fn rational_overlap(
        &self,
        first: &RationalBezier2,
        overlap: &CurveIntersectionOverlap2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        if let Some(clipped) = decided(
            overlap.restrict_raw(&self.first.range, &self.second.range, self.policy),
            self.first.support.family(),
        )? {
            append_intersection_entries(
                self.families(),
                &mut result.overlaps,
                [self.overlap(
                    [clipped.first_range, clipped.second_range],
                    clipped.orientation,
                    clipped.endpoint_inclusion,
                    clipped.parameter_correspondence,
                )?],
            )?;
        } else {
            // A regularized filled region can discard a singleton overlap.
            // An open curve must retain the shared endpoint contact.
            self.overlap_endpoint_contacts(first, overlap, result)?;
        }
        Ok(())
    }

    /// Exclude a cut equal to either open endpoint of the first oriented range. The
    /// caller checks ordinary range membership.
    fn overlap_includes(
        &self,
        range: &CurveParameterRange2,
        inclusion: [bool; 2],
        parameter: &CurveParameter2,
    ) -> ExactCurveResult<bool> {
        for (boundary, included) in [(range.start(), inclusion[0]), (range.end(), inclusion[1])] {
            if !included
                && decided(
                    parameter.same_value(boundary, self.policy),
                    self.first.support.family(),
                )?
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Map candidate endpoints from both charts and admit only paired values inside
    /// the other trim with valid inclusion. Evaluate the first curve to retain the
    /// point.
    fn overlap_endpoint_contacts(
        &self,
        first: &RationalBezier2,
        overlap: &CurveIntersectionOverlap2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let CurveOverlapCorrespondence2::Rational {
            source: correspondence,
            swapped: false,
        } = &overlap.parameter_correspondence
        else {
            unreachable!("rational and native circle components retain their rational transport");
        };
        let first_overlap = overlap.first_range();
        let second_overlap = overlap.second_range();
        for forward in [true, false] {
            let (span, range, other) = if forward {
                (self.first, first_overlap, self.second)
            } else {
                (self.second, second_overlap, self.first)
            };
            for parameter in [span.range.start(), span.range.end()] {
                if !contains(range, parameter, span.support.family(), self.policy)? {
                    continue;
                }
                let mapped = if forward {
                    correspondence.source.map_first_to_second_region_parameter(
                        parameter,
                        &correspondence.first_range,
                        &correspondence.second_range,
                        self.policy,
                    )
                } else {
                    correspondence.source.map_second_to_first_region_parameter(
                        parameter,
                        &correspondence.first_range,
                        &correspondence.second_range,
                        self.policy,
                    )
                };
                let Some(mapped) = decided(mapped, span.support.family())? else {
                    continue;
                };
                if !contains(&other.range, &mapped, other.support.family(), self.policy)? {
                    continue;
                }
                let (first_parameter, second_parameter) = if forward {
                    (parameter.clone(), mapped)
                } else {
                    (mapped, parameter.clone())
                };
                if !self.overlap_includes(
                    overlap.first_range(),
                    overlap.endpoint_inclusion,
                    &first_parameter,
                )? {
                    continue;
                }
                let point = Curve2::try_from(first.clone())
                    .map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Intersection,
                            self.first.support.family(),
                            cause,
                        )
                    })?
                    .point_at_with_policy(&first_parameter, self.policy)?
                    .into_value();
                self.append_contact(
                    result,
                    self.contact(
                        first_parameter,
                        second_parameter,
                        point,
                        false,
                        Some(hyperreal::RealSign::Zero),
                    ),
                )?;
            }
        }
        Ok(())
    }

    /// Record a point-image component as the product of fixed visits and free ranges.
    /// Verify the original rational denominator before accepting a whole free axis.
    fn point_image_component(
        &self,
        parameters: [Option<CurveParameter2>; 2],
        point: &CurvePoint2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let domain = |span: &Span,
                      parameter: Option<&CurveParameter2>|
         -> ExactCurveResult<Option<CurveParameterSet2>> {
            Ok(Some(if let Some(parameter) = parameter {
                let parameter = parameter.clone();
                if !contains(&span.range, &parameter, span.support.family(), self.policy)? {
                    return Ok(None);
                }
                CurveParameterSet2::Single(parameter)
            } else {
                let source = match &span.support {
                    CurveSupport2::Bezier(BezierSubcurve2::Rational(source)) => {
                        Some(source.clone())
                    }
                    CurveSupport2::Bezier(BezierSubcurve2::RationalQuadratic(source)) => {
                        Some(crate::RationalBezier2::try_from(source).map_err(|cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Intersection,
                                span.support.family(),
                                cause,
                            )
                        })?)
                    }
                    CurveSupport2::Parallel(parallel) => match parallel.source() {
                        crate::BezierParallelSource2::Rational(source) => Some(source.clone()),
                        _ => None,
                    },
                    _ => None,
                };
                if let Some(source) = source {
                    let weight = &source
                        .homogeneous_power_basis()
                        .map_err(|cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Intersection,
                                span.support.family(),
                                cause,
                            )
                        })?
                        .weight;
                    if !decided(
                        crate::bezier_offset::polynomial_is_nonzero_on_parameter_range(
                            weight,
                            &span.range,
                            &self.policy.strict_counterpart(),
                        ),
                        span.support.family(),
                    )? {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Intersection,
                            span.support.family(),
                            UncertaintyReason::Boundary,
                        ));
                    }
                }
                let range = if span.reversed {
                    CurveParameterRange2::new_validated(
                        span.range.end().clone(),
                        span.range.start().clone(),
                    )
                } else {
                    span.range.clone()
                };
                CurveParameterSet2::Range(range)
            }))
        };
        let Some(first_parameters) = domain(self.first, parameters[0].as_ref())? else {
            return Ok(());
        };
        let Some(second_parameters) = domain(self.second, parameters[1].as_ref())? else {
            return Ok(());
        };
        append_intersection_entries(
            self.families(),
            &mut result.parameter_components,
            [CurveIntersectionParameterComponent2 {
                first_span_index: self.indices[0],
                second_span_index: self.indices[1],
                first_parameters,
                second_parameters,
                point: point.clone(),
            }],
        )?;
        Ok(())
    }

    /// Recover the first analytic image at a retained parameter, using a zero-distance
    /// parallel for a Bézier chart. Other support families block this route.
    fn analytic_contact_point(&self, parameter: &CurveParameter2) -> ExactCurveResult<CurvePoint2> {
        match &self.first.support {
            CurveSupport2::Parallel(parallel) => decided(
                parallel.point_evidence_on_regular_range(parameter, &self.first.range, self.policy),
                self.first.support.family(),
            ),
            CurveSupport2::Bezier(source) => {
                let parallel = RationalBezier2::try_from_subcurve(source)
                    .and_then(|source| source.parallel_left(Real::zero()))
                    .map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Intersection,
                            self.first.support.family(),
                            cause,
                        )
                    })?;
                crate::bezier_offset::BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                    parallel, parameter, Real::zero(), self.policy,
                )
                .map(CurvePoint2::from)
                .ok_or_else(|| ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    self.first.support.family(),
                    UncertaintyReason::Unsupported,
                ))
            }
            _ => Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                self.first.support.family(),
                UncertaintyReason::Unsupported,
            )),
        }
    }

    /// Clip the paired analytic ranges and transport endpoint ownership in kernel
    /// order. On a singleton, replay both directions to retain the shared point.
    fn analytic_overlap(
        &self,
        overlap: &crate::RationalBezierIntersectionOverlap2,
        correspondence: CurveOverlapCorrespondence2,
        swapped: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let family = self.first.support.family();
        if let Some((first_range, second_range)) = decided(
            correspondence.clipped_ranges(&self.first.range, &self.second.range, self.policy),
            family,
        )? {
            let lower_first = if swapped { &second_range } else { &first_range };
            let inclusion = [
                self.overlap_includes(
                    &CurveParameterRange2::from_bezier_range(overlap.first_range().clone()),
                    [overlap.includes_start(), overlap.includes_end()],
                    lower_first.start(),
                )?,
                self.overlap_includes(
                    &CurveParameterRange2::from_bezier_range(overlap.first_range().clone()),
                    [overlap.includes_start(), overlap.includes_end()],
                    lower_first.end(),
                )?,
            ];
            append_intersection_entries(
                self.families(),
                &mut result.overlaps,
                [self.overlap(
                    [first_range, second_range],
                    overlap.orientation(),
                    inclusion,
                    correspondence,
                )?],
            )?;
            return Ok(());
        }
        // Filled regions discard a singleton. Open curves retain its exact
        // paired parameters, including when the active intervals only touch.
        let lower_ranges = [
            CurveParameterRange2::from_bezier_range(overlap.first_range().clone()),
            CurveParameterRange2::from_bezier_range(overlap.second_range().clone()),
        ];
        for forward in [true, false] {
            let (span, other) = if forward {
                (self.first, self.second)
            } else {
                (self.second, self.first)
            };
            let lower_forward = forward != swapped;
            let original = &lower_ranges[usize::from(!lower_forward)];
            for parameter in [span.range.start(), span.range.end()] {
                if !contains(original, parameter, span.support.family(), self.policy)? {
                    continue;
                }
                let Some(mapped) = decided(
                    correspondence.map_parameter(parameter, forward, self.policy),
                    family,
                )?
                else {
                    continue;
                };
                if !contains(&other.range, &mapped, other.support.family(), self.policy)? {
                    continue;
                }
                let (first, second) = if forward {
                    (parameter.clone(), mapped)
                } else {
                    (mapped, parameter.clone())
                };
                if !self.overlap_includes(
                    &CurveParameterRange2::from_bezier_range(overlap.first_range().clone()),
                    [overlap.includes_start(), overlap.includes_end()],
                    if swapped { &second } else { &first },
                )? {
                    continue;
                }
                let point = self.analytic_contact_point(&first)?;
                self.append_contact(
                    result,
                    self.contact(first, second, point, false, Some(hyperreal::RealSign::Zero)),
                )?;
            }
        }
        Ok(())
    }

    /// Attach every analytic correspondence carrying this overlap. Report whether any
    /// matched, even if clipping removed its interval.
    fn analytic_component_overlaps(
        &self,
        overlap: &crate::RationalBezierIntersectionOverlap2,
        components: &[crate::bezier_offset::BezierParameterComponentOverlap2],
        swapped: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<bool> {
        let mut retained = false;
        for source in components
            .iter()
            .filter(|source| source.overlap() == overlap)
        {
            retained = true;
            self.analytic_overlap(
                overlap,
                CurveOverlapCorrespondence2::ParameterComponent {
                    source: source.clone(),
                    swapped,
                },
                swapped,
                result,
            )?;
        }
        Ok(retained)
    }

    /// Construct a rational map for a raw analytic overlap and clip in operand order.
    /// A refused map cannot enter the result.
    fn analytic_rational_overlap(
        &self,
        overlap: &crate::RationalBezierIntersectionOverlap2,
        first: &RationalBezier2,
        second: &RationalBezier2,
        swapped: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let map = ExactCurveError::decided_for(
            CurveOperation2::Intersection,
            self.first.support.family(),
            RationalBezierOverlapParameterCorrespondence2::for_overlap(
                first,
                second,
                overlap,
                self.policy,
            ),
        )?;
        let source = RationalCurveOverlap2::new(map, overlap);
        self.analytic_overlap(
            overlap,
            CurveOverlapCorrespondence2::Rational { source, swapped },
            swapped,
            result,
        )
    }

    /// Try complete unit evidence for a parallel and a rational chart. Otherwise solve
    /// on the active ranges using a zero-distance parallel for the rational operand.
    fn parallel_rational(
        &self,
        parallel: &crate::BezierParallel2,
        rational: &RationalBezier2,
        parallel_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let span = if parallel_first {
            self.first
        } else {
            self.second
        };
        let family = span.support.family();
        // Containment in the native chart does not prove the whole source is
        // finite or regular. An unused pole can block native discovery while
        // both retained ranges remain valid. Only complete native evidence
        // may replace the finite-domain authority.
        let evidence =
            if self.unit_domain_covers(self.first)? && self.unit_domain_covers(self.second)? {
                decided(
                    parallel
                        .intersections_on_regular_range(rational, &span.range, self.policy)
                        .map(optional_predicate),
                    family,
                )?
                .filter(|evidence| evidence.is_complete())
            } else {
                None
            };
        let Some(evidence) = evidence else {
            let zero = rational.parallel_left(Real::zero()).map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    if parallel_first {
                        self.second
                    } else {
                        self.first
                    }
                    .support
                    .family(),
                    cause,
                )
            })?;
            return if parallel_first {
                self.finite_parallels(parallel, &zero, result)
            } else {
                self.finite_parallels(&zero, parallel, result)
            };
        };
        for contact in evidence.contacts() {
            let parameters = [
                contact.parallel_parameter().clone().into(),
                contact.other_parameter().clone().into(),
            ];
            let [first, second] = if parallel_first {
                parameters
            } else {
                let [a, b] = parameters;
                [b, a]
            };
            if contains(
                &self.first.range,
                &first,
                self.first.support.family(),
                self.policy,
            )? && contains(
                &self.second.range,
                &second,
                self.second.support.family(),
                self.policy,
            )? {
                let cross = contact.tangent_cross_sign().map(|sign| {
                    if parallel_first {
                        sign
                    } else {
                        reverse_sign(sign)
                    }
                });
                self.append_contact(
                    result,
                    self.contact(
                        first,
                        second,
                        contact.point().clone(),
                        contact.is_certified_transverse(),
                        cross,
                    ),
                )?;
            }
        }
        for component in evidence.parameter_components() {
            let parameters = [component.parallel_parameter(), component.other_parameter()]
                .map(|parameter| parameter.cloned().map(Into::into));
            self.point_image_component(
                if parallel_first {
                    parameters
                } else {
                    {
                        let [first, second] = parameters;
                        [second, first]
                    }
                },
                component.point(),
                result,
            )?;
        }
        let mut rational_image = None;
        for overlap in evidence.overlaps() {
            if self.analytic_component_overlaps(
                overlap,
                evidence.component_overlaps(),
                !parallel_first,
                result,
            )? {
                continue;
            }
            let image = match &rational_image {
                Some(image) => image,
                None => {
                    let Some(image) = decided(
                        parallel.exact_rational_parallel_component_on_regular_range(
                            &span.range,
                            &self.policy.strict_counterpart(),
                        ),
                        family,
                    )?
                    else {
                        self.blocker(result, CurveIntersectionPairBlockerKind2::SharedComponent)?;
                        continue;
                    };
                    rational_image.insert(image)
                }
            };
            self.analytic_rational_overlap(
                overlap,
                image.curve(),
                rational,
                !parallel_first,
                result,
            )?;
        }
        if !evidence.is_complete() {
            self.blocker(result, CurveIntersectionPairBlockerKind2::IncompleteReplay)?;
        }
        Ok(())
    }

    /// Admit finite pair contacts and point components, constructing the point only
    /// for retained visits. Record unresolved residual candidates separately.
    fn pair_contacts(
        &self,
        evidence: &crate::BezierParallelPairIntersectionSet2,
        mut point: impl FnMut(&CurveParameter2) -> ExactCurveResult<CurvePoint2>,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let family = self.first.support.family();
        for contact in evidence.contacts() {
            let first = contact.first_parameter();
            let second = contact.second_parameter();
            if contains(&self.first.range, first, family, self.policy)?
                && contains(
                    &self.second.range,
                    second,
                    self.second.support.family(),
                    self.policy,
                )?
            {
                let point = point(first)?;
                self.append_contact(
                    result,
                    self.contact(
                        first.clone(),
                        second.clone(),
                        point,
                        contact.is_certified_transverse(),
                        contact.tangent_cross_sign(),
                    ),
                )?;
            }
        }
        for component in evidence.parameter_components() {
            self.point_image_component(
                [component.first_parameter(), component.second_parameter()]
                    .map(|parameter| parameter.cloned().map(Into::into)),
                component.point(),
                result,
            )?;
        }
        if !evidence.is_complete() {
            self.blocker(result, CurveIntersectionPairBlockerKind2::IncompleteReplay)?;
        }
        Ok(())
    }

    /// Solve rational pairs or off-diagonal self-incidence directly on retained
    /// ranges. Build a zero-distance point evaluator lazily and preserve all overlap
    /// correspondences.
    fn finite_rational(
        &self,
        first: &RationalBezier2,
        second: &RationalBezier2,
        off_diagonal: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let family = self.first.support.family();
        let evidence = decided(
            crate::bezier_offset::rational_pair_intersections_on_ranges(
                first,
                second,
                [&self.first.range, &self.second.range],
                off_diagonal,
                self.policy,
            ),
            family,
        )?;
        let mut point_support = None;
        self.pair_contacts(&evidence, |parameter| {
            let support = match &point_support {
                Some(support) => support,
                None => point_support.insert(first.parallel_left(Real::zero()).map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Intersection, family, cause)
                })?),
            };
            crate::bezier_offset::BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                support.clone(), parameter, Real::zero(), self.policy,
            ).map(CurvePoint2::from).ok_or_else(|| ExactCurveError::blocked(
                CurveOperation2::Intersection, family, UncertaintyReason::Unsupported,
            ))
        }, result)?;
        for overlap in evidence.overlaps() {
            if !self.analytic_component_overlaps(
                overlap,
                evidence.component_overlaps(),
                false,
                result,
            )? {
                self.blocker(result, CurveIntersectionPairBlockerKind2::SharedComponent)?;
            }
        }
        Ok(())
    }

    /// Use complete unit evidence when both parallel ranges permit it. Otherwise solve
    /// directly on their finite domains.
    fn parallels(
        &self,
        first: &crate::BezierParallel2,
        second: &crate::BezierParallel2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        if !self.unit_domain_covers(self.first)? || !self.unit_domain_covers(self.second)? {
            return self.finite_parallels(first, second, result);
        }
        let family = self.first.support.family();
        let evidence = decided(
            first
                .parallel_intersections_on_regular_ranges(
                    second,
                    &self.first.range,
                    &self.second.range,
                    self.policy,
                )
                .map(optional_predicate),
            family,
        )?;
        let Some(evidence) = evidence.filter(|evidence| evidence.is_complete()) else {
            return self.finite_parallels(first, second, result);
        };
        self.parallel_evidence(first, second, &evidence, result)
    }

    /// Obtain finite parallel contacts and component maps in the original charts, then
    /// publish them through the common parallel admission path.
    fn finite_parallels(
        &self,
        first: &crate::BezierParallel2,
        second: &crate::BezierParallel2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let (evidence, components) = decided(
            first.parallel_intersections_in_domain(
                second,
                [self.first, self.second]
                    .map(|span| crate::bezier_split::CurveParameterDomain2::new(&span.range, None)),
                crate::bezier_offset::ParameterComponentQuery2::RetainFinite,
                self.policy,
            ),
            self.first.support.family(),
        )?
        .into_parts();
        debug_assert!(components.is_empty(), "finite pairs retain every component");
        self.parallel_evidence(first, second, &evidence, result)
    }

    /// Clip complete unit evidence to the retained span. If unit discovery is geometrically
    /// inconclusive, search the finite range directly. A resource refusal ends both searches.
    fn parallel_self(
        &self,
        source: &crate::BezierParallel2,
        cached: Option<&UnitParallelSelfIntersections>,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let unit = CurveParameterRange2::unit();
        let inside_unit = crate::bezier_split::CurveParameterDomain2::new(&unit, None)
            .contains_finite_range(&self.first.range, &self.policy.strict_counterpart());
        let use_unit = match inside_unit {
            Ok(Classification::Decided(value)) => value,
            Ok(Classification::Uncertain(reason)) if reason.is_resource_failure() => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Intersection,
                    self.first.support.family(),
                    reason,
                ));
            }
            _ => false,
        };
        if use_unit {
            let evidence = match cached {
                Some(cached) => {
                    debug_assert_eq!(cached.source, *source);
                    debug_assert_eq!(cached.policy, *self.policy);
                    cached.result().map(std::borrow::Cow::into_owned)
                }
                None => decided(
                    source.unit_self_intersections(self.policy),
                    self.first.support.family(),
                ),
            };
            match evidence {
                Ok(evidence) if evidence.is_complete() => {
                    return self.parallel_evidence(source, source, &evidence, result);
                }
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason().is_resource_failure() =>
                {
                    return Err(ExactCurveError::Blocked(blocker));
                }
                _ => {}
            }
        }
        let (evidence, components) = decided(
            source.self_intersections_in_domain(
                [crate::bezier_split::CurveParameterDomain2::new(&self.first.range, None); 2],
                crate::bezier_offset::ParameterComponentQuery2::RetainFinite,
                false,
                self.policy,
            ),
            self.first.support.family(),
        )?
        .into_parts();
        debug_assert!(
            components.is_empty(),
            "finite self queries retain their components"
        );
        self.parallel_evidence(source, source, &evidence, result)
    }

    /// Replay parallel pair evidence and all matching component maps. Raw overlaps use
    /// rational images or certified unchanged source charts.
    fn parallel_evidence(
        &self,
        first: &crate::BezierParallel2,
        second: &crate::BezierParallel2,
        evidence: &crate::BezierParallelPairIntersectionSet2,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let family = self.first.support.family();
        self.pair_contacts(
            evidence,
            |parameter| self.analytic_contact_point(parameter),
            result,
        )?;
        let mut rational_images = None;
        for overlap in evidence.overlaps() {
            if self.analytic_component_overlaps(
                overlap,
                evidence.component_overlaps(),
                false,
                result,
            )? {
                continue;
            }
            let (a, b) = match &rational_images {
                Some(images) => images,
                None => {
                    let strict = self.policy.strict_counterpart();
                    let a = decided(
                        first.exact_rational_parallel_component_on_regular_range(
                            &self.first.range,
                            &strict,
                        ),
                        family,
                    )?;
                    let b = decided(
                        second.exact_rational_parallel_component_on_regular_range(
                            &self.second.range,
                            &strict,
                        ),
                        family,
                    )?;
                    match (a, b) {
                        (Some(a), Some(b)) => {
                            rational_images.insert((a.curve().clone(), b.curve().clone()))
                        }
                        _ => {
                            // Non-rational selected components carry their own maps.
                            // The remaining raw overlaps are certified source-image
                            // correspondences with the unchanged source parameters.
                            rational_images.insert((
                                first.source().to_rational_bezier().map_err(|cause| {
                                    ExactCurveError::invalid(
                                        CurveOperation2::Intersection,
                                        family,
                                        cause,
                                    )
                                })?,
                                second.source().to_rational_bezier().map_err(|cause| {
                                    ExactCurveError::invalid(
                                        CurveOperation2::Intersection,
                                        family,
                                        cause,
                                    )
                                })?,
                            ))
                        }
                    }
                }
            };
            self.analytic_rational_overlap(overlap, a, b, false, result)?;
        }
        Ok(())
    }

    /// Use an exact rational image when the parallel admits one. Otherwise retain the
    /// native chord contacts and mark unresolved components or projections.
    fn chord_parallel(
        &self,
        chord: &crate::BezierAlgebraicChord2,
        parallel: &crate::BezierParallel2,
        chord_first: bool,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        use crate::bezier_offset::BezierAlgebraicChordParallelIntersections2 as Intersections;
        let span = if chord_first { self.second } else { self.first };
        let strict = self.policy.strict_counterpart();
        // A branch-local rational image uses exactly the original parameter
        // chart and gives finite overlaps the existing chord correspondence.
        if let Some(image) = decided(
            parallel
                .exact_rational_parallel_component_on_regular_range(&span.range, &strict)
                .map(optional_specialization),
            span.support.family(),
        )? {
            return self.chord_rational(chord, image.curve(), chord_first, result);
        }
        match decided(
            chord.parallel_intersections_on_regular_range(parallel, &span.range, self.policy),
            span.support.family(),
        )? {
            Intersections::Contacts(contacts) => {
                for contact in contacts {
                    let source = contact.parallel_parameter().clone();
                    if !contains(&span.range, &source, span.support.family(), self.policy)? {
                        continue;
                    }
                    let chord =
                        CurveParameter2::from_algebraic_chord(contact.chord_parameter().clone());
                    let cross = contact.tangent_cross_sign();
                    let (first, second, cross) = if chord_first {
                        (chord, source, cross)
                    } else {
                        (source, chord, reverse_sign(cross))
                    };
                    self.append_contact(
                        result,
                        self.contact(
                            first,
                            second,
                            contact.point().clone(),
                            cross != hyperreal::RealSign::Zero,
                            Some(cross),
                        ),
                    )?;
                }
            }
            Intersections::CoincidentSupportComponent { .. } => {
                self.blocker(result, CurveIntersectionPairBlockerKind2::SharedComponent)?
            }
            Intersections::DegenerateProjection => self.blocker(
                result,
                CurveIntersectionPairBlockerKind2::Uncertain(UncertaintyReason::Unsupported),
            )?,
        }
        Ok(())
    }

    /// Record the unresolved geometric condition against the original ordered span
    /// indices.
    fn blocker(
        &self,
        result: &mut Evidence,
        kind: CurveIntersectionPairBlockerKind2,
    ) -> ExactCurveResult<()> {
        append_intersection_entries(
            self.families(),
            &mut result.blockers,
            [CurveIntersectionPairBlocker2 {
                first_span_index: self.indices[0],
                second_span_index: self.indices[1],
                kind,
            }],
        )?;
        Ok(())
    }
}

/// Counts one self context per span plus its unordered pairs with other spans.
/// Halving the even factor first preserves representable triangular counts.
fn self_span_pair_count(count: usize, family: CurveFamily2) -> ExactCurveResult<usize> {
    let factors = if count.is_multiple_of(2) {
        [count / 2, count + 1]
    } else {
        [count, count.div_ceil(2)]
    };
    checked_span_pair_count(factors, [family; 2])
}

/// A lineage shortcut must not append a span while work is refused.
/// A fresh attempt retains the opposite traversal on the second chart.
#[test]
fn prepared_lineage_refuses_work_before_retaining_a_map() {
    let a = crate::test_support::weighted_cubic();
    let b = a.reversed().unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let first = spans(&Curve2::try_from(a.clone()).unwrap(), &policy)
            .unwrap()
            .pop()
            .unwrap();
        let second = spans(&Curve2::try_from(b.clone()).unwrap(), &policy)
            .unwrap()
            .pop()
            .unwrap();
        let pair = Pair {
            first: &first,
            second: &second,
            indices: [0, 0],
            policy: &policy,
        };
        let prepared = PreparedRationalPair::RetainedLineageOverlap {
            first_range: ParamRange::new(r!(0), r!(1)),
            second_range: ParamRange::new(r!(1), r!(0)),
            orientation: CurveOverlapOrientation2::Reversed,
        };
        let mut evidence = Evidence::default();
        crate::test_support::after_denial(|| {
            assert_eq!(
                pair.evidence(Some(&prepared), &mut evidence),
                Err(ExactCurveError::blocked_pair(
                    CurveOperation2::Intersection,
                    first.support.family(),
                    second.support.family(),
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert!(evidence.overlaps.is_empty());
        pair.evidence(Some(&prepared), &mut evidence).unwrap();
        let [overlap] = evidence.overlaps.as_slice() else {
            panic!("one retained overlap")
        };
        assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Reversed);
        assert_eq!(
            overlap.second_range().scalar_endpoints(),
            Some((&r!(1), &r!(0)))
        );
    }
}

/// Only geometric uncertainty may survive as an incomplete span pair.
/// A storage or work failure aborts evidence publication.
#[test]
fn prepared_pair_refuses_resource_blockers_before_publication() {
    let policy = CurveContext::STRICT;
    let curve = Curve2::try_from(crate::test_support::weighted_cubic()).unwrap();
    let span = spans(&curve, &policy).unwrap().pop().unwrap();
    let pair = Pair {
        first: &span,
        second: &span,
        indices: [0, 0],
        policy: &policy,
    };
    let mut evidence = Evidence::default();
    for reason in [
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        assert!(
            matches!(pair.evidence(Some(&PreparedRationalPair::Blocked(reason)), &mut evidence),
            Err(ExactCurveError::Blocked(b)) if b.reason() == reason
                && b.family()==Some(span.support.family()) && b.counterpart_family()==b.family())
        );
        assert!(evidence.blockers.is_empty());
    }
    pair.evidence(
        Some(&PreparedRationalPair::Blocked(UncertaintyReason::Ordering)),
        &mut evidence,
    )
    .unwrap();
    let [blocker] = evidence.blockers.as_slice() else {
        panic!("one geometric blocker")
    };
    assert_eq!(
        blocker.kind(),
        &CurveIntersectionPairBlockerKind2::Uncertain(UncertaintyReason::Ordering)
    );
}

/// The triangular result can fit even when the undivided product wraps.
#[test]
fn self_span_pair_count_preserves_the_last_representable_products() {
    let family = CurveFamily2::Nurbs;
    let power = 1usize << (usize::BITS / 2);
    // n(n+1)/2 fits exactly through floor((sqrt(1+8*usize::MAX)-1)/2).
    let last = (((1 + 8 * usize::MAX as u128).isqrt() - 1) / 2) as usize;
    for n in [
        0,
        1,
        2,
        power - 1,
        power,
        power + 1,
        last,
        last + 1,
        usize::MAX,
    ] {
        let wide = n as u128;
        let expected = usize::try_from(wide * (wide + 1) / 2);
        match expected {
            Ok(exact) => assert_eq!(self_span_pair_count(n, family), Ok(exact)),
            Err(_) => assert!(matches!(self_span_pair_count(n, family),
                Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::StorageUnavailable)),
        }
    }
}

/// Self-incidence for one curve, excluding the identity diagonal.
///
/// Each span's own incidence divides the diagonal before projection and
/// retains one order of each off-diagonal contact and retracing component.
/// Distinct spans are ordinary pairs; only a contact at one common curve
/// parameter, a shared span joint, lies on the diagonal. Closed seams join
/// distinct parameters and remain contacts.
pub(super) fn self_intersections(
    curve: &Curve2,
    policy: &CurveContext,
    unit_parallel: Option<&UnitParallelSelfIntersections>,
) -> ExactCurveResult<CurveIntersectionResult2> {
    let spans =
        spans(curve, policy).map_err(|error| attribute_pair_refusal(error, [curve.family(); 2]))?;
    let family = curve.family();
    let count = self_span_pair_count(spans.len(), family)?;
    let mut result = Evidence::default();
    for (index, span) in spans.iter().enumerate() {
        span_self_intersections(
            span,
            index,
            policy,
            unit_parallel.filter(|_| spans.len() == 1),
            &mut result,
        )?;
    }
    for (first_index, first) in spans.iter().enumerate() {
        for (offset, second) in spans[first_index + 1..].iter().enumerate() {
            let mut pair_result = Evidence::default();
            Pair {
                first,
                second,
                indices: [first_index, first_index + 1 + offset],
                policy,
            }
            .evidence(None, &mut pair_result)?;
            for contact in pair_result.contacts {
                if !on_identity_diagonal(contact.first(), contact.second(), family, policy)? {
                    append_intersection_entries([family; 2], &mut result.contacts, [contact])?;
                }
            }
            append_intersection_entries([family; 2], &mut result.overlaps, pair_result.overlaps)?;
            append_intersection_entries([family; 2], &mut result.blockers, pair_result.blockers)?;
            append_intersection_entries(
                [family; 2],
                &mut result.parameter_components,
                pair_result.parameter_components,
            )?;
        }
    }
    result.publish([family; 2], count)
}

/// A joint belongs to the identity diagonal if both local visits
/// map to the same authored parameter. Distinct seam parameters remain
/// distinct even when their positions agree.
fn on_identity_diagonal(
    first: &CurveLocation2,
    second: &CurveLocation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    let first = decided(first.parameter_with_policy(policy), family)?;
    let second = decided(second.parameter_with_policy(policy), family)?;
    decided(first.same_value(&second, policy), family)
}

/// Find distinct visits within one span, retaining only one ordering of symmetric
/// pairs. Skip intrinsically injective supports and keep geometric blockers separate
/// from resource failures.
fn span_self_intersections(
    span: &Span,
    index: usize,
    policy: &CurveContext,
    unit_parallel: Option<&UnitParallelSelfIntersections>,
    evidence: &mut Evidence,
) -> ExactCurveResult<()> {
    let pair = Pair {
        first: span,
        second: span,
        indices: [index, index],
        policy,
    };
    let mut result = Evidence::default();
    let incidence = match &span.support {
        CurveSupport2::Polynomial(_) => {
            if ExactCurveError::decided_for(
                CurveOperation2::Intersection,
                span.support.family(),
                span.support.certified_injective_image(&span.range, policy),
            )? {
                return Ok(());
            }
            Err(ExactCurveError::blocked(
                CurveOperation2::Intersection,
                CurveFamily2::ImplicitPolynomial,
                UncertaintyReason::Unsupported,
            ))
        }
        CurveSupport2::Bezier(source) => {
            let source = RationalBezier2::try_from_subcurve(source).map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Intersection,
                    span.support.family(),
                    cause,
                )
            })?;
            pair.rational_self(&source, &mut result)
        }
        CurveSupport2::Parallel(source) => pair.parallel_self(source, unit_parallel, &mut result),
        // Lines and circular arcs are intrinsically injective.
        CurveSupport2::Line(_) | CurveSupport2::Circle(_) => return Ok(()),
    };
    match incidence {
        Ok(()) => {}
        Err(ExactCurveError::Blocked(blocker)) if !blocker.reason().is_resource_failure() => pair
            .blocker(
            &mut result,
            CurveIntersectionPairBlockerKind2::Uncertain(blocker.reason()),
        )?,
        Err(error) => return Err(error),
    }
    for contact in result.contacts {
        if decided(
            contact
                .first()
                .local_parameter()
                .cmp_by_refinement(contact.second().local_parameter(), policy),
            span.support.family(),
        )?
        .is_lt()
        {
            append_intersection_entries(pair.families(), &mut evidence.contacts, [contact])?;
        }
    }
    for overlap in result.overlaps {
        let mut order = decided(
            overlap
                .first_range()
                .start()
                .cmp_by_refinement(overlap.second_range().start(), policy),
            span.support.family(),
        )?;
        if order.is_eq() {
            order = decided(
                overlap
                    .first_range()
                    .end()
                    .cmp_by_refinement(overlap.second_range().end(), policy),
                span.support.family(),
            )?;
        }
        if order.is_lt() {
            append_intersection_entries(pair.families(), &mut evidence.overlaps, [overlap])?;
        }
    }
    append_intersection_entries(pair.families(), &mut evidence.blockers, result.blockers)?;
    append_intersection_entries(
        pair.families(),
        &mut evidence.parameter_components,
        result.parameter_components,
    )?;
    Ok(())
}

impl Pair<'_> {
    /// Dispatch prepared or native support evidence for one pair. Record
    /// geometric uncertainty by span indices. Refuse the whole operation
    /// on invalid inputs, denied work or storage failure. Attribute resource
    /// refusals during pair discovery to both supports in operand order.
    fn evidence(
        &self,
        prepared: Option<&PreparedRationalPair>,
        result: &mut Evidence,
    ) -> ExactCurveResult<()> {
        let pair = self;
        let attribute_refusal = |error| attribute_pair_refusal(error, self.families());
        let rational = |curve: &BezierSubcurve2| {
            RationalBezier2::try_from_subcurve(curve)
                .map_err(|cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::Intersection,
                        CurveFamily2::RationalBezier,
                        cause,
                    )
                })
                .map_err(attribute_refusal)
        };
        // Native scheduling may retain a shared circle certificate or an
        // injective lineage map. Publication still uses the same authority
        // as restricted and generated supports, including every parameter
        // component and residual contact of non-injective rational images.
        let outcome = match prepared {
            Some(PreparedRationalPair::Rational(context)) => pair.rational_context(context, result),
            Some(PreparedRationalPair::RetainedLineageOverlap {
                first_range,
                second_range,
                orientation,
            }) => {
                append_intersection_entries(
                    self.families(),
                    &mut result.overlaps,
                    [pair
                        .overlap(
                            [
                                CurveParameterRange2::new_validated(
                                    first_range.start().clone().into(),
                                    first_range.end().clone().into(),
                                ),
                                CurveParameterRange2::new_validated(
                                    second_range.start().clone().into(),
                                    second_range.end().clone().into(),
                                ),
                            ],
                            *orientation,
                            [true, true],
                            CurveOverlapCorrespondence2::affine(first_range, second_range),
                        )
                        .map_err(attribute_refusal)?],
                )?;
                Ok(())
            }
            Some(PreparedRationalPair::Blocked(reason)) => Err(ExactCurveError::blocked_pair(
                CurveOperation2::Intersection,
                self.first.support.family(),
                self.second.support.family(),
                *reason,
            )),
            None => match (&pair.first.support, &pair.second.support) {
                (CurveSupport2::Polynomial(_), _) | (_, CurveSupport2::Polynomial(_)) => {
                    Err(ExactCurveError::blocked(
                        CurveOperation2::Intersection,
                        CurveFamily2::ImplicitPolynomial,
                        UncertaintyReason::Unsupported,
                    ))
                }
                (CurveSupport2::Bezier(first), CurveSupport2::Bezier(second)) => {
                    pair.rational(&rational(first)?, &rational(second)?, result)
                }
                (CurveSupport2::Line(first), CurveSupport2::Line(second)) => {
                    pair.chords(first, second, result)
                }
                (CurveSupport2::Line(chord), CurveSupport2::Bezier(source)) => {
                    pair.chord_rational(chord, &rational(source)?, true, result)
                }
                (CurveSupport2::Bezier(source), CurveSupport2::Line(chord)) => {
                    pair.chord_rational(chord, &rational(source)?, false, result)
                }
                (CurveSupport2::Circle(first), CurveSupport2::Circle(second)) => {
                    pair.circles(first, second, result)
                }
                (CurveSupport2::Circle(circle), CurveSupport2::Line(chord)) => {
                    pair.circle_chord(circle, chord, true, result)
                }
                (CurveSupport2::Line(chord), CurveSupport2::Circle(circle)) => {
                    pair.circle_chord(circle, chord, false, result)
                }
                (CurveSupport2::Circle(circle), CurveSupport2::Bezier(source)) => {
                    pair.circle_rational(circle, &rational(source)?, true, result)
                }
                (CurveSupport2::Bezier(source), CurveSupport2::Circle(circle)) => {
                    pair.circle_rational(circle, &rational(source)?, false, result)
                }
                (CurveSupport2::Circle(circle), CurveSupport2::Parallel(parallel)) => {
                    pair.circle_parallel(circle, parallel, true, result)
                }
                (CurveSupport2::Parallel(parallel), CurveSupport2::Circle(circle)) => {
                    pair.circle_parallel(circle, parallel, false, result)
                }
                (CurveSupport2::Parallel(parallel), CurveSupport2::Bezier(source)) => {
                    pair.parallel_rational(parallel, &rational(source)?, true, result)
                }
                (CurveSupport2::Bezier(source), CurveSupport2::Parallel(parallel)) => {
                    pair.parallel_rational(parallel, &rational(source)?, false, result)
                }
                (CurveSupport2::Parallel(first), CurveSupport2::Parallel(second)) => {
                    pair.parallels(first, second, result)
                }
                (CurveSupport2::Line(chord), CurveSupport2::Parallel(parallel)) => {
                    pair.chord_parallel(chord, parallel, true, result)
                }
                (CurveSupport2::Parallel(parallel), CurveSupport2::Line(chord)) => {
                    pair.chord_parallel(chord, parallel, false, result)
                }
            },
        };
        match outcome {
            Ok(()) => Ok(()),
            Err(ExactCurveError::Blocked(blocker)) if !blocker.reason().is_resource_failure() => {
                pair.blocker(
                    result,
                    CurveIntersectionPairBlockerKind2::Uncertain(blocker.reason()),
                )?;
                Ok(())
            }
            Err(error) => Err(attribute_refusal(error)),
        }
    }
}

/// Evaluate the Cartesian span pairs in operand order using matching prepared entries
/// when present. Polynomial branches require their dedicated dispatch. Return errors
/// before publishing partial evidence.
pub(super) fn intersect(
    first: &Curve2,
    second: &Curve2,
    policy: &CurveContext,
    prepared: Option<&[PreparedRationalPair]>,
) -> ExactCurveResult<CurveIntersectionResult2> {
    // Polynomial pairs use their source/selector-aware dispatch before this
    // fallback. Admission to a region does not give the generic support path
    // an algorithm for other images or mixed families. Preserve its typed
    // representation failure rather than publishing a new partial result.
    if first.polynomial_branch().is_some() || second.polynomial_branch().is_some() {
        return Err(ExactCurveError::blocked_pair(
            CurveOperation2::Intersection,
            first.family(),
            second.family(),
            UncertaintyReason::Unsupported,
        ));
    }
    let first_spans = pair_decision(first, second, collect_spans(first, policy)?)?;
    let second_spans = pair_decision(first, second, collect_spans(second, policy)?)?;
    let count = checked_span_pair_count(
        [first_spans.len(), second_spans.len()],
        [first.family(), second.family()],
    )?;
    debug_assert!(prepared.is_none_or(|pairs| pairs.len() == count));
    let mut result = Evidence::default();
    for (first_index, first) in first_spans.iter().enumerate() {
        for (second_index, second) in second_spans.iter().enumerate() {
            Pair {
                first,
                second,
                indices: [first_index, second_index],
                policy,
            }
            .evidence(
                prepared.map(|pairs| &pairs[first_index * second_spans.len() + second_index]),
                &mut result,
            )?;
        }
    }
    result.publish([first.family(), second.family()], count)
}

impl Evidence {
    /// Move every list into one report. Owner refusal discards the
    /// pending evidence, even when some pairs already have blockers.
    fn publish(
        self,
        families: [CurveFamily2; 2],
        span_pair_count: usize,
    ) -> ExactCurveResult<CurveIntersectionResult2> {
        publish_intersection(
            families,
            span_pair_count,
            self.contacts,
            self.overlaps,
            self.blockers,
            self.parameter_components,
        )
    }
}

/// Check selected and rational circle intersections through public pair dispatch and
/// replay in both source charts.
#[cfg(test)]
mod circle_dispatch_tests {
    use super::*;
    use crate::bezier_offset::{
        BezierAlgebraicCuspSemicircle2, BezierAlgebraicCuspSemicircleFragment2,
    };
    use crate::{CurveCertainty, LineSeg2, QuadraticBezier2};

    use crate::test_support::{
        assert_same_point as same, decided as exact, point as p, ratio as q,
    };

    /// Select `t = 1/√d` on `[1/2,3/4]` along `(d t² − 1,y)`. The selected center `(0,y)`
    /// and upward normal define a counterclockwise unit semicircle.
    fn circle(y: i32, scale: i32, policy: &CurveContext) -> Curve2 {
        let polynomial = exact(
            crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![Real::from(-1), Real::zero(), Real::from(scale)],
                policy,
            )
            .unwrap(),
        );
        let interval = exact(
            crate::BezierParameterInterval::try_new_with_policy(q(1, 2), q(3, 4), policy).unwrap(),
        );
        let parameter = exact(
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy)
                .unwrap(),
        );
        let support = QuadraticBezier2::new(p(-1, y), p(-1, y), p(scale - 1, y))
            .parallel_left(Real::zero())
            .unwrap();
        let circle = exact(
            BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                support,
                BezierParameter2::Algebraic(parameter).into(),
                Real::one(),
                false,
                policy,
            )
            .unwrap(),
        )
        .unwrap();
        Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicCuspSemicircle(
            BezierAlgebraicCuspSemicircleFragment2::full(circle, policy).unwrap(),
        ))
        .unwrap()
    }

    /// Clone the authored curve or require a certified reversal before testing traversal
    /// dependence.
    pub(super) fn oriented(curve: &Curve2, reversed: bool, policy: &CurveContext) -> Curve2 {
        if reversed {
            let out = curve.reversed_with_policy(policy).unwrap();
            assert_eq!(out.certainty, CurveCertainty::Certified);
            out.value
        } else {
            curve.clone()
        }
    }
    /// Evaluate both authored parameters of each contact. Map overlap endpoints through
    /// their span charts and require certified coincidence at each paired end.
    fn replay(
        first: &Curve2,
        second: &Curve2,
        result: &CurveIntersectionResult2,
        policy: &CurveContext,
    ) {
        for contact in result.contacts() {
            for (curve, location) in [(first, contact.first()), (second, contact.second())] {
                let parameter = exact(location.parameter_with_policy(policy).unwrap());
                let point = curve.point_at_with_policy(&parameter, policy).unwrap();
                assert_eq!(point.certainty, CurveCertainty::Certified);
                same(&point.value, contact.point(), policy);
            }
        }
        let first_spans = spans(first, policy).unwrap();
        let second_spans = spans(second, policy).unwrap();
        for overlap in result.overlaps() {
            for (first_parameter, second_parameter) in [
                (
                    overlap.first_range().start(),
                    overlap.second_range().start(),
                ),
                (overlap.first_range().end(), overlap.second_range().end()),
            ] {
                let first_parameter = exact(
                    CurveLocation2::new(
                        overlap.first_span_index(),
                        first_spans[overlap.first_span_index()].chart.clone(),
                        first_parameter.clone(),
                    )
                    .parameter_with_policy(policy)
                    .unwrap(),
                );
                let second_parameter = exact(
                    CurveLocation2::new(
                        overlap.second_span_index(),
                        second_spans[overlap.second_span_index()].chart.clone(),
                        second_parameter.clone(),
                    )
                    .parameter_with_policy(policy)
                    .unwrap(),
                );
                let a = first
                    .point_at_with_policy(&first_parameter, policy)
                    .unwrap();
                let b = second
                    .point_at_with_policy(&second_parameter, policy)
                    .unwrap();
                assert_eq!(a.certainty, CurveCertainty::Certified);
                assert_eq!(b.certainty, CurveCertainty::Certified);
                same(&a.value, &b.value, policy);
            }
        }
    }

    /// Unit circles at (0,0) and (0,1) cross on their left halves at
    /// (−√3/2, 1/2). Between that cut and either chart midpoint the
    /// x coordinate strictly decreases toward −1. Retry after a refused
    /// query, then use the interior scalar to split each original curve.
    #[test]
    fn selected_circle_contact_and_scalar_bound_an_interior_cut() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            crate::evaluate_under(policy.predicate_policy(), || {
                let lower = circle(0, 2, &policy);
                let upper = circle(1, 3, &policy);
                let result = query(&lower, &upper, &policy);
                let [contact] = result.contacts() else {
                    panic!("expected the left crossing")
                };
                let crossing = Point2::new(-q(3, 4).sqrt().unwrap(), q(1, 2)).into();
                same(contact.point(), &crossing, &policy);
                for (curve, location, cut_first) in [
                    (&lower, contact.first(), true),
                    (&upper, contact.second(), false),
                ] {
                    let cut = location.parameter().unwrap();
                    assert!(cut.is_algebraic_cusp() && cut.scalar().is_none());
                    let middle = CurveParameter2::from(q(1, 2));
                    let (lo, hi) = if cut_first {
                        (&cut, &middle)
                    } else {
                        (&middle, &cut)
                    };
                    for (start, end) in [(lo, hi), (hi, lo)] {
                        let range =
                            crate::CurveParameterRange2::try_new(start.clone(), end.clone())
                                .unwrap();
                        crate::test_support::after_denial(|| {
                            assert!(matches!(
                                range.interior_scalar(),
                                Err(crate::ExactCurveError::Blocked(blocker))
                                    if blocker.reason() == crate::UncertaintyReason::BudgetExhausted
                            ));
                        });
                        let t = CurveParameter2::from(range.interior_scalar().unwrap());
                        assert!(lo.compare(&t).unwrap().is_lt());
                        assert!(hi.compare(&t).unwrap().is_gt());
                        let image = curve.point_at(&t).unwrap();
                        assert!(
                            image
                                .compare_coordinate(&crossing, crate::Axis2::X)
                                .unwrap()
                                .is_lt()
                        );
                        let (a, b) = curve.split_at(t).unwrap();
                        same(&image, &a.end(), &policy);
                        same(&image, &b.start(), &policy);
                    }
                }
            })
            .certified()
            .unwrap();
        }
    }

    /// Require certified complete intersections and replay the resulting points and
    /// overlap boundaries on both operands.
    #[track_caller]
    pub(super) fn query(
        first: &Curve2,
        second: &Curve2,
        policy: &CurveContext,
    ) -> CurveIntersectionResult2 {
        let result = first.intersect_curve_with_policy(second, policy).unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        assert!(result.value.is_complete(), "{:?}", result.value.blockers());
        replay(first, second, &result.value, policy);
        result.value
    }

    /// Reject the stationary selected normal as a boundary case and admit the regular
    /// parameter under both policies.
    #[test]
    fn selected_circle_normal_requires_a_regular_selected_source_point() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = QuadraticBezier2::new(p(-1, 0), p(-1, 0), p(1, 0))
                .parallel_left(Real::zero())
                .unwrap();
            let singular = BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                source.clone(),
                BezierParameter2::Exact(Real::zero()).into(),
                Real::one(),
                false,
                &policy,
            )
            .unwrap();
            assert!(matches!(
                singular,
                Classification::Uncertain(UncertaintyReason::Boundary)
            ));
            let regular = BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                source,
                BezierParameter2::Exact(q(1, 2)).into(),
                Real::one(),
                false,
                &policy,
            )
            .unwrap();
            assert!(matches!(regular, Classification::Decided(Some(_))));
        }
    }

    /// Replay crossing, tangent and separated semicircles in both orders, tracking
    /// determinant sign changes on reversal.
    #[test]
    fn selected_circle_pairs_replay_crossings_tangencies_and_disjointness() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let original = circle(0, 2, &policy);
            for (y, expected) in [
                (1, Some(Point2::new(-q(3, 4).sqrt().unwrap(), q(1, 2)))),
                (2, Some(p(0, 1))),
                (3, None),
            ] {
                let other = circle(y, 3, &policy);
                for a in [false, true] {
                    for b in [false, true] {
                        for swapped in [false, true] {
                            let first = oriented(&original, a, &policy);
                            let second = oriented(&other, b, &policy);
                            let (first, second) = if swapped {
                                (&second, &first)
                            } else {
                                (&first, &second)
                            };
                            let result = query(first, second, &policy);
                            assert!(result.overlaps().is_empty());
                            assert_eq!(result.contacts().len(), usize::from(expected.is_some()));
                            if let Some(point) = &expected {
                                let contact = &result.contacts()[0];
                                same(contact.point(), &point.clone().into(), &policy);
                                let sign = if y == 2 {
                                    hyperreal::RealSign::Zero
                                } else if a ^ b ^ swapped {
                                    hyperreal::RealSign::Negative
                                } else {
                                    hyperreal::RealSign::Positive
                                };
                                assert_eq!(contact.tangent_cross_sign(), Some(sign));
                            }
                        }
                    }
                }
            }
        }
    }

    /// Retain both shared endpoints of complementary halves with zero tangent
    /// determinants and no common span.
    #[test]
    fn complementary_circle_halves_keep_both_endpoint_contacts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let first = circle(0, 2, &policy);
            let BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) =
                first.retained_fragment().unwrap()
            else {
                unreachable!()
            };
            let second =
                Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicCuspSemicircle(
                    BezierAlgebraicCuspSemicircleFragment2::full(
                        fragment.semicircle().complementary_half().unwrap(),
                        &policy,
                    )
                    .unwrap(),
                ))
                .unwrap();
            for a in [false, true] {
                for b in [false, true] {
                    for swapped in [false, true] {
                        let first = oriented(&first, a, &policy);
                        let second = oriented(&second, b, &policy);
                        let (first, second) = if swapped {
                            (&second, &first)
                        } else {
                            (&first, &second)
                        };
                        let result = query(first, second, &policy);
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), 2);
                        for point in [p(0, 1), p(0, -1)] {
                            assert!(result.contacts().iter().any(|contact| {
                                contact
                                    .point()
                                    .coincides_with_with_policy(&point.clone().into(), &policy)
                                    .value
                                    == Classification::Decided(true)
                            }));
                        }
                        assert!(
                            result
                                .contacts()
                                .iter()
                                .all(|contact| contact.tangent_cross_sign()
                                    == Some(hyperreal::RealSign::Zero))
                        );
                    }
                }
            }
        }
    }

    /// Keep the original affine line chart at heights zero and one half, checking
    /// exterior roots and crossing signs, and exclude the line at height two.
    #[test]
    fn selected_circle_affine_domains_keep_exterior_and_algebraic_parameters() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let circle = circle(0, 2, &policy);
            let selected = |shift: i32| {
                let polynomial = exact(
                    crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                        vec![
                            Real::from(2 * shift * shift - 1),
                            Real::from(-4 * shift),
                            Real::from(2),
                        ],
                        &policy,
                    )
                    .unwrap(),
                );
                let interval = exact(
                    crate::BezierParameterInterval::try_new_with_policy(
                        Real::from(shift) + q(1, 2),
                        Real::from(shift) + q(3, 4),
                        &policy,
                    )
                    .unwrap(),
                );
                BezierParameter2::Algebraic(exact(
                    crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                        polynomial, interval, &policy,
                    )
                    .unwrap(),
                ))
            };
            for y in [Real::zero(), q(1, 2), Real::from(2)] {
                for (origin, delta, start, end, elevated) in [
                    (
                        -3,
                        2,
                        BezierParameter2::Exact(Real::one()),
                        BezierParameter2::Exact(Real::from(2)),
                        false,
                    ),
                    (
                        3,
                        -2,
                        BezierParameter2::Exact(Real::one()),
                        BezierParameter2::Exact(Real::from(2)),
                        false,
                    ),
                    (
                        3,
                        2,
                        BezierParameter2::Exact(Real::from(-2)),
                        BezierParameter2::Exact(Real::from(-1)),
                        false,
                    ),
                    (-3, 2, selected(0), selected(2), false),
                    (
                        -3,
                        2,
                        BezierParameter2::Exact(Real::one()),
                        BezierParameter2::Exact(Real::from(2)),
                        true,
                    ),
                ] {
                    let point = |x| Point2::new(Real::from(x), y.clone());
                    let source = if elevated {
                        BezierSubcurve2::Rational(
                            RationalBezier2::try_new_with_exact_line_image(
                                vec![point(origin), point(origin + delta)],
                                vec![Real::one(); 2],
                                LineSeg2::try_new(point(origin), point(origin + delta)).unwrap(),
                            )
                            .unwrap()
                            .elevated_to_degree(5)
                            .unwrap(),
                        )
                    } else {
                        BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                            point(origin),
                            point(origin + delta / 2),
                            point(origin + delta),
                        ))
                    };
                    let line =
                        Curve2::from_retained_fragment(BezierSplitFragment2::RetainedBezier {
                            reversed: false,
                            source_curve: source,
                            start,
                            end,
                            start_image: None,
                            end_image: None,
                        })
                        .unwrap();
                    for reverse_circle in [false, true] {
                        for reverse_line in [false, true] {
                            let circle = oriented(&circle, reverse_circle, &policy);
                            let line = oriented(&line, reverse_line, &policy);
                            for (swapped, (first, second)) in
                                [(&circle, &line), (&line, &circle)].into_iter().enumerate()
                            {
                                let outcome =
                                    first.intersect_curve_with_policy(second, &policy).unwrap();
                                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                                assert!(
                                    outcome.value.is_complete(),
                                    "{:?}",
                                    outcome.value.blockers()
                                );
                                assert_eq!(
                                    outcome.value.contacts().len(),
                                    usize::from(y != Real::from(2))
                                );
                                assert!(outcome.value.overlaps().is_empty());
                                for contact in outcome.value.contacts() {
                                    let negative = reverse_circle
                                        ^ reverse_line
                                        ^ (delta < 0)
                                        ^ (swapped == 1);
                                    assert_eq!(
                                        contact.tangent_cross_sign(),
                                        Some(if negative {
                                            hyperreal::RealSign::Negative
                                        } else {
                                            hyperreal::RealSign::Positive
                                        })
                                    );
                                    assert!(contact.is_certified_transverse());
                                }
                                replay(first, second, &outcome.value, &policy);
                            }
                        }
                    }
                }
            }
        }
    }

    /// Clip at `3/2 − √3/4` represented independently as a radical and an isolated
    /// root. Require the same transverse endpoint.
    #[test]
    fn selected_circle_affine_clipping_replays_exact_boundary_identity() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let circle = circle(0, 2, &policy);
            // P(t)=(-3+2t,1/2) meets the left half of the unit circle at
            // t=3/2-sqrt(3)/4. Isolate the same scalar independently of its
            // represented radical so endpoint equality must replay evidence.
            let polynomial = exact(
                crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![Real::from(33), Real::from(-48), Real::from(16)],
                    &policy,
                )
                .unwrap(),
            );
            let interval = exact(
                crate::BezierParameterInterval::try_new_with_policy(Real::one(), q(9, 8), &policy)
                    .unwrap(),
            );
            let selected = BezierParameter2::Algebraic(exact(
                crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                    polynomial, interval, &policy,
                )
                .unwrap(),
            ));
            for boundary in [
                BezierParameter2::Exact(q(3, 2) - q(3, 16).sqrt().unwrap()),
                selected,
            ] {
                for (start, end) in [
                    (boundary.clone(), BezierParameter2::Exact(Real::from(2))),
                    (BezierParameter2::Exact(Real::one()), boundary.clone()),
                ] {
                    let point = |x| Point2::new(Real::from(x), q(1, 2));
                    let line =
                        Curve2::from_retained_fragment(BezierSplitFragment2::RetainedBezier {
                            reversed: false,
                            source_curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                                point(-3),
                                point(-2),
                                point(-1),
                            )),
                            start,
                            end,
                            start_image: None,
                            end_image: None,
                        })
                        .unwrap();
                    for reverse_line in [false, true] {
                        let line = oriented(&line, reverse_line, &policy);
                        for (first, second) in [(&circle, &line), (&line, &circle)] {
                            let result = query(first, second, &policy);
                            let [contact] = result.contacts() else {
                                panic!("one transverse boundary contact")
                            };
                            assert!(contact.is_certified_transverse());
                            let point = line
                                .point_at_with_policy(
                                    &CurveParameter2::from(boundary.clone()),
                                    &policy,
                                )
                                .unwrap();
                            assert_eq!(point.certainty, CurveCertainty::Certified);
                            same(&point.value, contact.point(), &policy);
                        }
                    }
                }
            }
        }
    }

    /// Intersect displaced horizontal lines on interior and exterior source intervals,
    /// preserving the original parameter for either offset sign.
    #[test]
    fn selected_circle_affine_parallel_domains_preserve_source_parameters() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let circle = circle(0, 2, &policy);
            for y in [Real::zero(), q(1, 2), Real::from(2)] {
                for (origin, delta, start, end) in
                    [(-1, 2, 0, 1), (-3, 2, 1, 2), (3, -2, 1, 2), (3, 2, -2, -1)]
                {
                    let point = |x| Point2::new(Real::from(x), y.clone());
                    let image = LineSeg2::try_new(point(origin), point(origin + delta)).unwrap();
                    for distance in [Real::one(), Real::from(-1)] {
                        let source = image.offset_left(-distance.clone()).unwrap();
                        let parallel = QuadraticBezier2::from_line_segment(source)
                            .unwrap()
                            .parallel_left(distance)
                            .unwrap();
                        // A constant nonzero tangent certifies this entire
                        // affine source domain, including its exterior part.
                        let line = Curve2::from_retained_fragment(
                            CurveSupport2::Parallel(parallel)
                                .restrict_certified(
                                    CurveParameterRange2::new_validated(
                                        Real::from(start).into(),
                                        Real::from(end).into(),
                                    ),
                                    None,
                                    false,
                                    &policy,
                                )
                                .unwrap(),
                        )
                        .unwrap();
                        for reverse_line in [false, true] {
                            let line = oriented(&line, reverse_line, &policy);
                            for (swapped, (first, second)) in
                                [(&circle, &line), (&line, &circle)].into_iter().enumerate()
                            {
                                let result = query(first, second, &policy);
                                assert_eq!(
                                    result.contacts().len(),
                                    usize::from(y != Real::from(2))
                                );
                                assert!(result.overlaps().is_empty());
                                for contact in result.contacts() {
                                    assert!(contact.is_certified_transverse());
                                    assert_eq!(
                                        contact.tangent_cross_sign(),
                                        Some(if reverse_line ^ (delta < 0) ^ (swapped == 1) {
                                            hyperreal::RealSign::Negative
                                        } else {
                                            hyperreal::RealSign::Positive
                                        })
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Recover a single certified fillet tangency against the extended line and its
    /// analytic image in both operand orders.
    #[test]
    fn selected_fillet_tangency_replays_an_exterior_affine_source_chart() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for [a, b, c, d] in [[1, 0, 0, 1], [1, 1, -1, 1]] {
                let p = |x: i32, y: i32| Point2::from_values(a * x + b * y + 2, c * x + d * y - 3);
                let scale = Real::from(a * a + c * c).sqrt().unwrap();
                let path = crate::CurvePath2::try_new(vec![
                    LineSeg2::try_new(p(-4, 0), p(0, 0))
                        .unwrap()
                        .try_into()
                        .unwrap(),
                    QuadraticBezier2::new(p(0, 0), p(0, 1), p(1, 2))
                        .try_into()
                        .unwrap(),
                ])
                .unwrap();
                let path = {
                    let solutions = path
                        .fillet_vertex_with_policy(
                            1,
                            &crate::CurveFillet2::new(scale * q(1, 4)),
                            crate::CurveCornerMode2::TrimOnly,
                            &policy,
                        )
                        .unwrap()
                        .value;
                    let mut candidates = solutions.into_solutions();
                    assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                    candidates.pop().unwrap()
                };
                let circle = &path.curves()[1];
                let line = Curve2::from_retained_fragment(BezierSplitFragment2::RetainedBezier {
                    reversed: false,
                    source_curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                        p(-3, 0),
                        p(-2, 0),
                        p(-1, 0),
                    )),
                    start: BezierParameter2::Exact(Real::one()),
                    end: BezierParameter2::Exact(Real::from(2)),
                    start_image: None,
                    end_image: None,
                })
                .unwrap();
                let parallel = QuadraticBezier2::from_line_segment(
                    LineSeg2::try_new(p(-3, 0), p(-1, 0))
                        .unwrap()
                        .offset_left(-q(1, 3))
                        .unwrap(),
                )
                .unwrap()
                .parallel_left(q(1, 3))
                .unwrap();
                let analytic = Curve2::from_retained_fragment(
                    CurveSupport2::Parallel(parallel)
                        .restrict_certified(
                            CurveParameterRange2::new_validated(
                                Real::one().into(),
                                Real::from(2).into(),
                            ),
                            None,
                            false,
                            &policy,
                        )
                        .unwrap(),
                )
                .unwrap();
                for line in [line, analytic] {
                    for reverse_line in [false, true] {
                        let line = oriented(&line, reverse_line, &policy);
                        for (first, second) in [(circle, &line), (&line, circle)] {
                            let outcome =
                                first.intersect_curve_with_policy(second, &policy).unwrap();
                            assert_eq!(outcome.certainty, CurveCertainty::Certified);
                            assert!(
                                outcome.value.is_complete(),
                                "{:?}",
                                outcome.value.blockers()
                            );
                            let [contact] = outcome.value.contacts() else {
                                panic!("one tangency")
                            };
                            assert_eq!(
                                contact.tangent_cross_sign(),
                                Some(hyperreal::RealSign::Zero)
                            );
                            same(contact.point(), &circle.start(), &policy);
                            replay(first, second, &outcome.value, &policy);
                            let topology = first
                                .intersection_topology_with_policy(second, &policy)
                                .unwrap();
                            assert_eq!(topology.certainty, CurveCertainty::Certified);
                            assert!(topology.value.result().is_complete());
                        }
                    }
                }
            }
        }
    }

    /// The tangent y=1 touches the selected left unit half only at its
    /// upper endpoint. Reuse the certified contact without allocating
    /// a temporary one-element row before admission.
    #[test]
    fn tangent_chord_uses_endpoint_directly() {
        use crate::bezier_offset::{
            BezierAlgebraicCuspSemicircleRetainedChordContact2 as Contact, matching_rows,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = circle(0, 2, &policy);
            let first = spans(&source, &policy).unwrap().pop().unwrap();
            let CurveSupport2::Circle(arc) = &first.support else {
                panic!("expected circle")
            };
            let endpoint = exact(arc.endpoint_point_evidence(true, &policy).unwrap()).unwrap();
            same(&endpoint, &p(0, 1).into(), &policy);
            let line = Curve2::try_line(endpoint.clone(), p(2, 1).into()).unwrap();
            let second = spans(&line, &policy).unwrap().pop().unwrap();
            let CurveSupport2::Line(chord) = &second.support else {
                panic!("expected chord")
            };
            let proof = || {
                exact(
                    arc.certified_chord_endpoint_contact(chord, &policy)
                        .unwrap(),
                )
                .unwrap()
            };
            assert_eq!(proof().tangent_cross_sign, hyperreal::RealSign::Zero);
            let pair = Pair {
                first: &first,
                second: &second,
                indices: [0, 0],
                policy: &policy,
            };
            let mut result = Evidence::default();
            let rows = matching_rows::<Contact>(1, || {
                pair.circle_chord(arc, chord, true, &mut result).unwrap();
            });
            let [contact] = result.contacts.as_slice() else {
                panic!("expected one tangent")
            };
            same(contact.point(), &endpoint, &policy);
            assert_eq!(
                contact.tangent_cross_sign(),
                Some(hyperreal::RealSign::Zero)
            );
            assert!(!contact.is_certified_transverse());
            assert_eq!(rows, 0);
        }
    }

    /// Replay one selected-circle contact with rational and retained chord carriers,
    /// distinguishing tangent from transverse visits.
    #[test]
    fn selected_circle_intersects_rational_curves_and_retained_chords() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = circle(0, 2, &policy);
            let chord = exact(
                crate::BezierAlgebraicChord2::try_new(p(-2, 0).into(), p(2, 0).into(), &policy)
                    .unwrap(),
            );
            let root = (Real::from(5).sqrt().unwrap() - Real::one()) * q(1, 2);
            let nonlinear_point = Point2::new(-root.clone().sqrt().unwrap(), root);
            for (other, point, tangent) in [
                (
                    Curve2::try_from(LineSeg2::try_new(p(-2, 0), p(2, 0)).unwrap()).unwrap(),
                    p(-1, 0),
                    false,
                ),
                (
                    Curve2::try_polynomial_bspline_with_policy(
                        1,
                        vec![p(-2, 0), p(0, 0), p(2, 0)],
                        vec![
                            Real::from(4),
                            Real::from(4),
                            Real::from(6),
                            Real::from(10),
                            Real::from(10),
                        ],
                        &policy,
                    )
                    .unwrap()
                    .value,
                    p(-1, 0),
                    false,
                ),
                (
                    Curve2::try_nurbs_with_policy(
                        1,
                        vec![p(-2, 0), p(0, 0), p(2, 0)],
                        vec![Real::one(), Real::from(2), Real::one()],
                        vec![
                            Real::from(4),
                            Real::from(4),
                            Real::from(6),
                            Real::from(10),
                            Real::from(10),
                        ],
                        &policy,
                    )
                    .unwrap()
                    .value,
                    p(-1, 0),
                    false,
                ),
                (
                    Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(chord))
                        .unwrap(),
                    p(-1, 0),
                    false,
                ),
                (
                    Curve2::try_from(QuadraticBezier2::new(p(-2, 0), p(0, 2), p(2, 0))).unwrap(),
                    p(0, 1),
                    true,
                ),
                (
                    Curve2::try_from(QuadraticBezier2::new(p(-2, 4), p(0, -4), p(2, 4))).unwrap(),
                    nonlinear_point,
                    false,
                ),
            ] {
                for a in [false, true] {
                    for b in [false, true] {
                        for swapped in [false, true] {
                            let first = oriented(&source, a, &policy);
                            let second = oriented(&other, b, &policy);
                            let (first, second) = if swapped {
                                (&second, &first)
                            } else {
                                (&first, &second)
                            };
                            let result = query(first, second, &policy);
                            assert!(result.overlaps().is_empty());
                            assert_eq!(result.contacts().len(), 1);
                            same(result.contacts()[0].point(), &point.clone().into(), &policy);
                            assert_eq!(result.contacts()[0].is_certified_transverse(), !tangent);
                        }
                    }
                }
            }
        }
    }

    /// Trace the left unit semicircle from top to bottom with homogeneous middle control
    /// `(−1,0,0)`. Its zero weight leaves the denominator positive.
    fn rational_semicircle(policy: &CurveContext) -> Curve2 {
        use crate::HomogeneousControl2;
        exact(
            RationalBezier2::from_homogeneous_controls_with_policy(
                vec![
                    HomogeneousControl2::new(Real::zero(), Real::one(), Real::one()),
                    HomogeneousControl2::new(Real::from(-1), Real::zero(), Real::zero()),
                    HomogeneousControl2::new(Real::zero(), Real::from(-1), Real::one()),
                ],
                policy,
            )
            .unwrap(),
        )
        .try_into()
        .unwrap()
    }

    /// Clip major and minor quadratic circle charts and their degree-five elevations
    /// to a common interval, a shared endpoint or disjoint trims.
    #[test]
    fn retained_quadratic_circle_pairs_clip_components_and_endpoint_contacts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for major in [false, true] {
                let arc =
                    crate::CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), major).unwrap();
                let (implicit, circle) =
                    crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
                let weight = q(1, 2).sqrt().unwrap();
                let source = RationalBezier2::try_new(
                    vec![p(1, 0), p(1, 1), p(0, 1)],
                    vec![
                        Real::one(),
                        if major { -weight } else { weight },
                        Real::one(),
                    ],
                )
                .unwrap()
                .with_implicit_quadratic_conic(implicit, Some(circle));
                for degree in [2, 5] {
                    let source = source.elevated_to_degree(degree).unwrap();
                    let retain = |a, b| {
                        Curve2::from_retained_fragment(BezierSplitFragment2::RetainedBezier {
                            source_curve: BezierSubcurve2::Rational(source.clone()),
                            start: BezierParameter2::Exact(q(a, 8)),
                            end: BezierParameter2::Exact(q(b, 8)),
                            reversed: false,
                            start_image: None,
                            end_image: None,
                        })
                        .unwrap()
                    };
                    // Each discovery starts with the same complete circle
                    // chart. Its retained intervals own a component, one
                    // isolated endpoint, or an empty intersection.
                    for (a, b, contacts, overlaps) in [
                        ((2, 6), (4, 8), 0, 1),
                        ((0, 4), (4, 8), 1, 0),
                        ((1, 3), (5, 7), 0, 0),
                    ] {
                        let first = retain(a.0, a.1);
                        let second = retain(b.0, b.1);
                        for first_reversed in [false, true] {
                            for second_reversed in [false, true] {
                                let first = oriented(&first, first_reversed, &policy);
                                let second = oriented(&second, second_reversed, &policy);
                                for (first, second) in [(&first, &second), (&second, &first)] {
                                    let result = query(first, second, &policy);
                                    assert_eq!(result.contacts().len(), contacts);
                                    assert_eq!(result.overlaps().len(), overlaps);
                                    assert!(result.parameter_components().is_empty());
                                    if let Some(overlap) = result.overlaps().first() {
                                        let mut endpoints = [
                                            overlap.first_range().start().scalar().unwrap().clone(),
                                            overlap.first_range().end().scalar().unwrap().clone(),
                                        ];
                                        if endpoints[0] == q(6, 8) {
                                            endpoints.reverse();
                                        }
                                        assert_eq!(endpoints, [q(4, 8), q(6, 8)]);
                                        assert!(overlap.includes_start() && overlap.includes_end());
                                        assert_eq!(
                                            overlap.orientation(),
                                            if first_reversed == second_reversed {
                                                CurveOverlapOrientation2::Same
                                            } else {
                                                CurveOverlapOrientation2::Reversed
                                            }
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Check relative orientation of shared circle intervals and retain singleton
    /// intersections with selected and rational semicircles.
    #[test]
    fn selected_circle_overlaps_preserve_oriented_ranges_and_singleton_contacts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = circle(0, 2, &policy);
            for other in [circle(0, 3, &policy), rational_semicircle(&policy)] {
                for (first_range, second_range, contacts, overlaps) in [
                    ((q(0, 1), q(1, 1)), (q(0, 1), q(1, 1)), 0, 1),
                    ((q(1, 4), q(3, 4)), (q(1, 2), q(1, 1)), 0, 1),
                    ((q(0, 1), q(1, 2)), (q(1, 2), q(1, 1)), 1, 0),
                    ((q(0, 1), q(1, 4)), (q(3, 4), q(1, 1)), 0, 0),
                ] {
                    let first = source
                        .subcurve_with_policy(first_range.0.into(), first_range.1.into(), &policy)
                        .unwrap()
                        .value;
                    let second = other
                        .subcurve_with_policy(second_range.0.into(), second_range.1.into(), &policy)
                        .unwrap()
                        .value;
                    for a in [false, true] {
                        for b in [false, true] {
                            for swapped in [false, true] {
                                let first = oriented(&first, a, &policy);
                                let second = oriented(&second, b, &policy);
                                let (first, second) = if swapped {
                                    (&second, &first)
                                } else {
                                    (&first, &second)
                                };
                                let result = query(first, second, &policy);
                                assert_eq!(result.contacts().len(), contacts);
                                assert_eq!(result.overlaps().len(), overlaps);
                                if contacts == 1 {
                                    same(result.contacts()[0].point(), &p(-1, 0).into(), &policy);
                                }
                                if let Some(overlap) = result.overlaps().first() {
                                    assert_eq!(
                                        overlap.orientation(),
                                        if a ^ b {
                                            CurveOverlapOrientation2::Reversed
                                        } else {
                                            CurveOverlapOrientation2::Same
                                        }
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Keep the isolated selected-circle and parallel contact in either operand order
    /// and both traversals.
    #[test]
    fn selected_circle_and_analytic_parallel_keep_contact_authority() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = circle(0, 2, &policy);
            let parallel = QuadraticBezier2::new(p(-2, 0), p(0, 0), p(2, 0))
                .parallel_left(q(1, 2))
                .unwrap();
            let fragment = exact(
                crate::BezierParallelFragment2::try_new(
                    parallel,
                    BezierParameterRange2::from_exact(Real::zero(), Real::one()),
                    &policy,
                )
                .unwrap(),
            );
            let other =
                Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(fragment))
                    .unwrap();
            for a in [false, true] {
                for b in [false, true] {
                    for swapped in [false, true] {
                        let first = oriented(&source, a, &policy);
                        let second = oriented(&other, b, &policy);
                        let (first, second) = if swapped {
                            (&second, &first)
                        } else {
                            (&first, &second)
                        };
                        let result = query(first, second, &policy);
                        assert!(result.overlaps().is_empty());
                        assert_eq!(result.contacts().len(), 1);
                        same(
                            result.contacts()[0].point(),
                            &Point2::new(-q(3, 4).sqrt().unwrap(), q(1, 2)).into(),
                            &policy,
                        );
                    }
                }
            }
        }
    }

    /// Require both transverse visits when intersecting the selected arc with a
    /// parallel whose source speed is nonpolynomial.
    #[test]
    fn selected_circle_and_non_ph_parallel_keep_both_crossings() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = circle(0, 2, &policy);
            let parallel = QuadraticBezier2::new(p(-2, 0), p(-1, 0), p(0, 1))
                .parallel_left(q(1, 8))
                .unwrap();
            let fragment = exact(
                crate::BezierParallelFragment2::try_new(
                    parallel,
                    BezierParameterRange2::from_exact(Real::zero(), Real::one()),
                    &policy,
                )
                .unwrap(),
            );
            let other =
                Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(fragment))
                    .unwrap();
            for swapped in [false, true] {
                let (first, second) = if swapped {
                    (&other, &source)
                } else {
                    (&source, &other)
                };
                let result = query(first, second, &policy);
                assert!(result.overlaps().is_empty());
                assert_eq!(result.contacts().len(), 2);
                assert!(
                    result
                        .contacts()
                        .iter()
                        .all(|contact| contact.is_certified_transverse())
                );
            }
        }
    }

    /// Reject the source pole at one half while retaining the circle selected at the
    /// regular root of `t² = 1/2` on the same source.
    #[test]
    fn selected_circle_retains_only_its_finite_source_frame() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // P(t) = ((2t^2 - 1)/(2t - 1), 0) has a pole at 1/2.
            // At alpha = sqrt(1/2), its point is the origin and its
            // tangent points right: the derivative numerator is
            // 4(t - 1/2)^2 + 1. The retained circle is therefore the
            // ordinary radius-one left semicircle, despite the remote pole.
            let source = exact(
                RationalBezier2::from_homogeneous_controls_with_policy(
                    [(-1, -1), (-1, 0), (1, 1)]
                        .into_iter()
                        .map(|(x, w)| {
                            crate::HomogeneousControl2::new(
                                Real::from(x),
                                Real::zero(),
                                Real::from(w),
                            )
                        })
                        .collect(),
                    &policy,
                )
                .unwrap(),
            )
            .parallel_left(Real::zero())
            .unwrap();
            assert!(matches!(
                BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                    source.clone(),
                    BezierParameter2::Exact(q(1, 2)).into(),
                    Real::one(),
                    false,
                    &policy,
                )
                .unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary),
            ));
            let polynomial = exact(
                crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![Real::from(-1), Real::zero(), Real::from(2)],
                    &policy,
                )
                .unwrap(),
            );
            let interval = exact(
                crate::BezierParameterInterval::try_new_with_policy(q(1, 2), q(3, 4), &policy)
                    .unwrap(),
            );
            let parameter = exact(
                crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                    polynomial, interval, &policy,
                )
                .unwrap(),
            );
            let circle = exact(
                BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                    source,
                    BezierParameter2::Algebraic(parameter).into(),
                    Real::one(),
                    false,
                    &policy,
                )
                .unwrap(),
            )
            .unwrap();
            let circle =
                Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicCuspSemicircle(
                    BezierAlgebraicCuspSemicircleFragment2::full(circle, &policy).unwrap(),
                ))
                .unwrap();
            let overlap = query(&circle, &rational_semicircle(&policy), &policy);
            assert_eq!(overlap.overlaps().len(), 1);
            assert!(overlap.contacts().is_empty());
            let line = Curve2::try_from(LineSeg2::try_new(p(-2, 0), p(0, 0)).unwrap()).unwrap();
            let contact = query(&circle, &line, &policy);
            assert_eq!(contact.contacts().len(), 1);
            same(contact.contacts()[0].point(), &p(-1, 0).into(), &policy);

            let parallel = QuadraticBezier2::new(p(-2, 0), p(-1, 0), p(0, 1))
                .parallel_left(q(1, 8))
                .unwrap();
            let parallel =
                Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(exact(
                    crate::BezierParallelFragment2::try_new(
                        parallel,
                        BezierParameterRange2::from_exact(Real::zero(), Real::one()),
                        &policy,
                    )
                    .unwrap(),
                )))
                .unwrap();
            for first_reversed in [false, true] {
                for second_reversed in [false, true] {
                    let first = oriented(&circle, first_reversed, &policy);
                    let second = oriented(&parallel, second_reversed, &policy);
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (&second, &first)
                        } else {
                            (&first, &second)
                        };
                        let result = query(first, second, &policy);
                        assert_eq!(result.contacts().len(), 2);
                        assert!(result.overlaps().is_empty());
                        assert!(
                            result
                                .contacts()
                                .iter()
                                .all(|contact| contact.is_certified_transverse())
                        );
                    }
                }
            }
        }
    }

    /// Split both operands at their certified incidence and intersect the resulting
    /// pieces again, distinguishing intervals from singleton contacts.
    #[test]
    fn selected_circle_split_results_reenter_intersections() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = circle(0, 2, &policy);
            let line = Curve2::try_from(LineSeg2::try_new(p(-2, 0), p(0, 0)).unwrap()).unwrap();
            let topology = source
                .intersection_topology_with_policy(&line, &policy)
                .unwrap();
            assert_eq!(topology.certainty, CurveCertainty::Certified);
            assert_eq!(topology.value.first().len(), 2);
            assert_eq!(topology.value.second().len(), 2);
            for piece in topology.value.first() {
                let result = query(piece, piece, &policy);
                assert_eq!(result.overlaps().len(), 1);
                assert!(result.contacts().is_empty());
            }
            let result = query(
                &topology.value.first()[0],
                &topology.value.first()[1],
                &policy,
            );
            assert_eq!(result.contacts().len(), 1);
            assert!(result.overlaps().is_empty());
            same(result.contacts()[0].point(), &p(-1, 0).into(), &policy);
        }
    }
}

/// Exercise finite support restrictions, contact ordering and correspondence on analytic
/// parallels and rational curves.
#[cfg(test)]
mod analytic_dispatch_tests {
    use super::circle_dispatch_tests::{oriented, query};
    use super::*;
    use crate::{BezierParallel2, BezierParallelFragment2, CurvePath2, LineSeg2, QuadraticBezier2};

    use crate::test_support::{
        assert_same_point as same, certified, decided as exact, point as p, ratio as q,
    };

    /// Require the analytic parallel to admit the full unit interval as a retained
    /// fragment.
    fn curve(parallel: BezierParallel2, policy: &CurveContext) -> Curve2 {
        let fragment = exact(
            BezierParallelFragment2::try_new(
                parallel,
                BezierParameterRange2::from_exact(Real::zero(), Real::one()),
                policy,
            )
            .unwrap(),
        );
        Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(fragment)).unwrap()
    }

    /// Offset `(2t,t²)` one unit to the left and keep its original unit parameter domain.
    fn parabola(policy: &CurveContext) -> Curve2 {
        curve(
            QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
                .parallel_left(Real::one())
                .unwrap(),
            policy,
        )
    }

    /// Require certified restriction to the supplied bounds in the curve’s own chart.
    fn trim(curve: &Curve2, start: Real, end: Real, policy: &CurveContext) -> Curve2 {
        certified(
            curve
                .subcurve_with_policy(start.into(), end.into(), policy)
                .unwrap(),
        )
    }

    /// Restrict a quadratic’s signed left offset directly to the given finite bounds so
    /// excluded singularities stay outside the query.
    fn finite_parallel(
        source: QuadraticBezier2,
        distance: Real,
        bounds: [Real; 2],
        policy: &CurveContext,
    ) -> Curve2 {
        Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(exact(
            BezierParallelFragment2::try_new(
                source.parallel_left(distance).unwrap(),
                BezierParameterRange2::from_exact(bounds[0].clone(), bounds[1].clone()),
                policy,
            )
            .unwrap(),
        )))
        .unwrap()
    }

    /// Compare a pole-bearing line restricted to its first quarter with its unit
    /// reparameterization, including displaced crossings and traversal changes.
    #[test]
    fn finite_analytic_pairs_exclude_unused_native_poles() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for native in [false, true] {
                // P(t)=(-t/(1-2t),-t/(1-2t)), t in [0,1/4], and
                // P(u/4), u in [0,1]. Only the first source has a native pole.
                let (end, weight, stop) = if native {
                    (Point2::new(q(-1, 2), q(-1, 2)), q(1, 2), Real::one())
                } else {
                    (p(1, 1), -Real::one(), q(1, 4))
                };
                let source =
                    RationalBezier2::try_new(vec![p(0, 0), end], vec![Real::one(), weight])
                        .unwrap();
                for displaced in [false, true] {
                    let distance = if displaced {
                        q(1, 4) * Real::from(2).sqrt().unwrap()
                    } else {
                        Real::zero()
                    };
                    let first = Curve2::from_retained_fragment(
                        BezierSplitFragment2::AnalyticParallel(exact(
                            BezierParallelFragment2::try_new(
                                source.parallel_left(distance).unwrap(),
                                BezierParameterRange2::from_exact(Real::zero(), stop.clone()),
                                &policy,
                            )
                            .unwrap(),
                        )),
                    )
                    .unwrap();
                    let expected = if displaced {
                        Point2::new(q(1, 12), q(-5, 12))
                    } else {
                        Point2::new(q(-1, 6), q(-1, 6))
                    };
                    let horizontal = QuadraticBezier2::new(
                        Point2::new((-1).into(), expected.y().clone()),
                        Point2::new(Real::zero(), expected.y().clone()),
                        Point2::new(Real::one(), expected.y().clone()),
                    );
                    for second in [
                        Curve2::try_from(horizontal.clone()).unwrap(),
                        curve(horizontal.parallel_left(Real::zero()).unwrap(), &policy),
                    ] {
                        for a in [false, true] {
                            for b in [false, true] {
                                let first = oriented(&first, a, &policy);
                                let second = oriented(&second, b, &policy);
                                for (swapped, (first, second)) in
                                    [(&first, &second), (&second, &first)]
                                        .into_iter()
                                        .enumerate()
                                {
                                    let result = query(first, second, &policy);
                                    assert_eq!(result.contacts().len(), 1);
                                    let contact = &result.contacts()[0];
                                    // Zero-distance native rational discovery can
                                    // defer tangent evidence. The displaced
                                    // replay retains its transverse certificate.
                                    if displaced {
                                        assert!(contact.is_certified_transverse());
                                    }
                                    if let Some(cross) = contact.tangent_cross_sign() {
                                        assert_eq!(
                                            cross,
                                            if a ^ b ^ (swapped != 0) {
                                                hyperreal::RealSign::Negative
                                            } else {
                                                hyperreal::RealSign::Positive
                                            }
                                        );
                                    }
                                    assert!(result.overlaps().is_empty());
                                    assert!(result.parameter_components().is_empty());
                                    same(
                                        result.contacts()[0].point(),
                                        &expected.clone().into(),
                                        &policy,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Use the displaced parabola minimum at `(2, −1/4)` to distinguish crossing,
    /// tangency and separation outside the unit chart.
    #[test]
    fn finite_analytic_pairs_replay_transverse_and_tangent_contacts() {
        // P(t)=(t,(t-2)^2), d=-1/4: x is strictly increasing,
        // and its unique minimum is the exact point (2,-1/4).
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let cap = finite_parallel(
                QuadraticBezier2::new(p(0, 4), Point2::new(q(1, 2), 2.into()), p(1, 1)),
                q(-1, 4),
                [1.into(), 3.into()],
                &policy,
            );
            let vertical = finite_parallel(
                QuadraticBezier2::new(
                    Point2::new(q(9, 4), 0.into()),
                    Point2::new(q(9, 4), q(1, 2)),
                    Point2::new(q(9, 4), 1.into()),
                ),
                q(1, 4),
                [(-1).into(), 1.into()],
                &policy,
            );
            let rational_vertical =
                Curve2::try_from(LineSeg2::try_new(p(2, -1), p(2, 1)).unwrap()).unwrap();
            let exterior_vertical = finite_rational(
                RationalBezier2::try_new(vec![p(2, 0), p(2, 1)], vec![Real::one(); 2]).unwrap(),
                [(-1).into(), 1.into()],
                false,
                &policy,
            );
            let selected_vertical = finite_rational(
                RationalBezier2::try_new(vec![p(2, 0), p(2, 1)], vec![Real::one(); 2]).unwrap(),
                [(-1).into(), 1.into()],
                true,
                &policy,
            );
            let tangent = Curve2::try_from(
                LineSeg2::try_new(
                    Point2::new(1.into(), q(-1, 4)),
                    Point2::new(3.into(), q(-1, 4)),
                )
                .unwrap(),
            )
            .unwrap();
            let disjoint =
                Curve2::try_from(LineSeg2::try_new(p(1, -1), p(3, -1)).unwrap()).unwrap();
            for (other, count, transverse) in [
                (&vertical, 1, true),
                (&rational_vertical, 1, true),
                (&exterior_vertical, 1, true),
                (&selected_vertical, 1, true),
                (&tangent, 1, false),
                (&disjoint, 0, false),
            ] {
                for reverse in [false, true] {
                    let cap = oriented(&cap, reverse, &policy);
                    for swapped in [false, true] {
                        let (first, second) = if swapped {
                            (other, &cap)
                        } else {
                            (&cap, other)
                        };
                        let result = query(first, second, &policy);
                        assert_eq!(result.contacts().len(), count);
                        assert!(result.overlaps().is_empty());
                        for contact in result.contacts() {
                            assert_eq!(contact.is_certified_transverse(), transverse);
                            let expected = Point2::new(2.into(), q(-1, 4)).into();
                            same(contact.point(), &expected, &policy);
                            for (curve, location) in
                                [(first, contact.first()), (second, contact.second())]
                            {
                                let point = certified(
                                    curve
                                        .point_at_with_policy(
                                            &exact(
                                                location.parameter_with_policy(&policy).unwrap(),
                                            ),
                                            &policy,
                                        )
                                        .unwrap(),
                                );
                                same(&point, &expected, &policy);
                            }
                        }
                    }
                }
            }
        }
    }

    /// Retain a common analytic interval on its finite source charts and change its
    /// orientation when one operand reverses.
    #[test]
    fn finite_analytic_pairs_retain_components_in_the_original_charts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let finite = finite_parallel(
                QuadraticBezier2::new(p(0, 4), Point2::new(q(1, 2), 2.into()), p(1, 1)),
                q(-1, 4),
                [1.into(), 3.into()],
                &policy,
            );
            let native = finite_parallel(
                QuadraticBezier2::new(p(1, 1), p(2, -1), p(3, 1)),
                q(-1, 4),
                [0.into(), 1.into()],
                &policy,
            );
            for reverse in [false, true] {
                let native = oriented(&native, reverse, &policy);
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&native, &finite)
                    } else {
                        (&finite, &native)
                    };
                    let result = query(first, second, &policy);
                    assert_eq!(result.overlaps().len(), 1, "{result:?}");
                    assert!(result.contacts().is_empty());
                    assert_eq!(
                        result.overlaps()[0].orientation(),
                        if reverse {
                            CurveOverlapOrientation2::Reversed
                        } else {
                            CurveOverlapOrientation2::Same
                        },
                    );
                }
            }
        }
    }

    /// Pair the cap visit at two with the full constant domain from two to three and
    /// retain both axes for coincident point images.
    #[test]
    fn finite_analytic_constant_images_retain_the_complete_parameter_fiber() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let cap = finite_parallel(
                QuadraticBezier2::new(p(0, 4), Point2::new(q(1, 2), 2.into()), p(1, 1)),
                q(-1, 4),
                [1.into(), 3.into()],
                &policy,
            );
            let point = Point2::new(2.into(), q(-1, 4));
            let constant = finite_parallel(
                QuadraticBezier2::new(point.clone(), point.clone(), point.clone()),
                Real::zero(),
                [2.into(), 3.into()],
                &policy,
            );
            let rational = RationalBezier2::try_new(
                vec![point.clone(), point.clone()],
                vec![Real::one(), -Real::one()],
            )
            .unwrap();
            let rational =
                Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(exact(
                    BezierParallelFragment2::try_new(
                        rational.parallel_left(Real::zero()).unwrap(),
                        BezierParameterRange2::from_exact(2.into(), 3.into()),
                        &policy,
                    )
                    .unwrap(),
                )))
                .unwrap();
            for constant in [constant, rational] {
                for swapped in [false, true] {
                    let (first, second) = if swapped {
                        (&constant, &cap)
                    } else {
                        (&cap, &constant)
                    };
                    let result = query(first, second, &policy);
                    let [component] = result.parameter_components() else {
                        panic!("one point-image fiber: {result:?}")
                    };
                    same(component.point(), &point.clone().into(), &policy);
                    let (single, fiber) = if swapped {
                        (component.second_parameters(), component.first_parameters())
                    } else {
                        (component.first_parameters(), component.second_parameters())
                    };
                    let CurveParameterSet2::Single(parameter) = single else {
                        panic!("one cap visit")
                    };
                    assert_eq!(
                        parameter
                            .same_value(&Real::from(2).into(), &policy)
                            .unwrap(),
                        Classification::Decided(true),
                    );
                    let CurveParameterSet2::Range(range) = fiber else {
                        panic!("the full constant domain")
                    };
                    assert_eq!(
                        range.scalar_endpoints(),
                        Some((&Real::from(2), &Real::from(3)))
                    );
                }
                // Ordinary incidence retains the whole parameter rectangle,
                // even when both operands are the same constant support.
                // It does not apply the off-diagonal self-intersection rule.
                let result = query(&constant, &constant, &policy);
                let [component] = result.parameter_components() else {
                    panic!("one constant-image parameter rectangle: {result:?}")
                };
                assert!(result.contacts().is_empty() && result.overlaps().is_empty());
                same(component.point(), &point.clone().into(), &policy);
                for parameters in [component.first_parameters(), component.second_parameters()] {
                    let CurveParameterSet2::Range(range) = parameters else {
                        panic!("the complete constant domain")
                    };
                    assert_eq!(
                        range.scalar_endpoints(),
                        Some((&Real::from(2), &Real::from(3)))
                    );
                }
                let disjoint = finite_parallel(
                    QuadraticBezier2::new(p(7, 8), p(7, 8), p(7, 8)),
                    Real::zero(),
                    [2.into(), 3.into()],
                    &policy,
                );
                for (first, second) in [(&constant, &disjoint), (&disjoint, &constant)] {
                    assert!(query(first, second, &policy).is_disjoint());
                }
            }
        }
    }

    /// Count contacts with a line, chord and second parallel under reversal and
    /// operand exchange. Exclude spurious intervals and point fibers.
    #[test]
    fn common_analytic_pairs_replay_contacts_in_both_orders_and_traversals() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let first = parabola(&policy);
            let second = curve(
                QuadraticBezier2::new(p(1, 1), p(1, 2), p(2, 3))
                    .parallel_left(Real::one())
                    .unwrap(),
                &policy,
            );
            let line = Curve2::try_from(
                LineSeg2::try_new(
                    Point2::new((-1).into(), q(3, 2)),
                    Point2::new(3.into(), q(3, 2)),
                )
                .unwrap(),
            )
            .unwrap();
            let chord =
                Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(exact(
                    crate::BezierAlgebraicChord2::try_new(first.end(), first.start(), &policy)
                        .unwrap(),
                )))
                .unwrap();
            for (other, count) in [(&line, 1), (&chord, 2), (&second, 1)] {
                for reversed in [false, true] {
                    let a = oriented(&first, reversed, &policy);
                    for swapped in [false, true] {
                        let (a, b) = if swapped { (other, &a) } else { (&a, other) };
                        let result = query(a, b, &policy);
                        assert_eq!(result.contacts().len(), count);
                        assert!(result.overlaps().is_empty());
                        assert!(result.parameter_components().is_empty());
                    }
                }
            }
        }
    }

    /// Recover the closed common interval from three eighths to five eighths, then
    /// check the singleton where two trims only touch.
    #[test]
    fn common_analytic_overlaps_preserve_clips_and_singleton_contacts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let first = parabola(&policy);
            let middle = trim(&first, q(1, 4), q(3, 4), &policy);
            let left = trim(&first, Real::zero(), q(1, 2), &policy);
            let right = trim(&first, q(1, 2), Real::one(), &policy);
            for reversed in [false, true] {
                let middle = oriented(&middle, reversed, &policy);
                for swapped in [false, true] {
                    let (a, b) = if swapped {
                        (&middle, &first)
                    } else {
                        (&first, &middle)
                    };
                    let result = query(a, b, &policy);
                    assert_eq!(result.overlaps().len(), 1);
                    assert!(result.contacts().is_empty());
                    let overlap = &result.overlaps()[0];
                    assert!(overlap.includes_start() && overlap.includes_end());
                    assert_eq!(
                        overlap.orientation(),
                        if reversed {
                            CurveOverlapOrientation2::Reversed
                        } else {
                            CurveOverlapOrientation2::Same
                        }
                    );
                    let smaller =
                        CurveParameterRange2::new_validated(q(3, 8).into(), q(5, 8).into());
                    let ranges = exact(
                        overlap
                            .parameter_correspondence
                            .clipped_ranges(&smaller, &smaller, &policy)
                            .unwrap(),
                    )
                    .unwrap();
                    assert_eq!(ranges.0.scalar_endpoints(), Some((&q(3, 8), &q(5, 8))));
                    assert_eq!(ranges.1.scalar_endpoints(), Some((&q(3, 8), &q(5, 8))));
                }
            }
            for (a, b) in [(&left, &right), (&right, &left)] {
                let result = query(a, b, &policy);
                assert_eq!(result.contacts().len(), 1);
                assert!(result.overlaps().is_empty());
                assert_eq!(
                    result.contacts()[0].first().local_parameter().scalar(),
                    Some(&q(1, 2))
                );
                assert_eq!(
                    result.contacts()[0].second().local_parameter().scalar(),
                    Some(&q(1, 2))
                );
            }
        }
    }

    /// Transport a shared span across distinct source charts, including reversed and
    /// disjoint trims and mixed rational and chord operands.
    #[test]
    fn common_analytic_overlaps_transport_distinct_source_charts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1));
            let subcurve = source
                .subcurve_between_exact_with_policy(&q(1, 4), &q(3, 4), &policy)
                .unwrap();
            let first = curve(source.parallel_left(Real::one()).unwrap(), &policy);
            let second = subcurve.parallel_left(Real::one()).unwrap();
            for reverse_source in [false, true] {
                let second = curve(
                    if reverse_source {
                        second.reversed().unwrap()
                    } else {
                        second.clone()
                    },
                    &policy,
                );
                let a = trim(&first, q(3, 8), q(5, 8), &policy);
                let b = trim(&second, q(1, 4), q(3, 4), &policy);
                for swapped in [false, true] {
                    let (a, b) = if swapped { (&b, &a) } else { (&a, &b) };
                    let result = query(a, b, &policy);
                    assert_eq!(result.overlaps().len(), 1);
                    assert!(result.contacts().is_empty());
                    assert_eq!(
                        result.overlaps()[0].orientation(),
                        if reverse_source {
                            CurveOverlapOrientation2::Reversed
                        } else {
                            CurveOverlapOrientation2::Same
                        }
                    );
                }
                let disjoint = trim(&first, Real::zero(), q(1, 8), &policy);
                assert!(query(&disjoint, &second, &policy).is_disjoint());
            }
            let parallel = curve(
                QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0))
                    .parallel_left(Real::one())
                    .unwrap(),
                &policy,
            );
            let rational = Curve2::try_from(LineSeg2::try_new(p(0, 1), p(2, 1)).unwrap()).unwrap();
            let chord =
                Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(exact(
                    crate::BezierAlgebraicChord2::try_new(p(2, 1).into(), p(0, 1).into(), &policy)
                        .unwrap(),
                )))
                .unwrap();
            let parallel = trim(&parallel, q(1, 4), q(3, 4), &policy);
            for other in [&rational, &chord] {
                for swapped in [false, true] {
                    let (a, b) = if swapped {
                        (other, &parallel)
                    } else {
                        (&parallel, other)
                    };
                    let result = query(a, b, &policy);
                    assert_eq!(result.overlaps().len(), 1);
                    assert!(result.contacts().is_empty());
                }
            }
        }
    }

    /// Pair a fixed midpoint with a free axis and verify that clones, path aggregation
    /// and topology cuts keep the parameter component.
    #[test]
    fn common_parameter_components_survive_paths_cuts_and_cloning() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let line = curve(
                QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0))
                    .parallel_left(Real::one())
                    .unwrap(),
                &policy,
            );
            let constant =
                Curve2::try_from(QuadraticBezier2::new(p(1, 1), p(1, 1), p(1, 1))).unwrap();
            let constant = trim(&constant, q(1, 4), q(3, 4), &policy);
            for swapped in [false, true] {
                let (a, b) = if swapped {
                    (&constant, &line)
                } else {
                    (&line, &constant)
                };
                let result = query(a, b, &policy);
                assert!(!result.is_disjoint());
                assert!(result.contacts().is_empty() && result.overlaps().is_empty());
                let [component] = result.parameter_components() else {
                    panic!("one complete point-image component")
                };
                let (fixed, free) = if swapped {
                    (component.second_parameters(), component.first_parameters())
                } else {
                    (component.first_parameters(), component.second_parameters())
                };
                assert!(
                    matches!(fixed,CurveParameterSet2::Single(parameter) if parameter.scalar()==Some(&q(1,2)))
                );
                assert!(matches!(free, CurveParameterSet2::Range(_)));
                same(component.point(), &p(1, 1).into(), &policy);
                let cloned = result.clone();
                assert!(std::ptr::eq(
                    result.parameter_components().as_ptr(),
                    cloned.parameter_components().as_ptr()
                ));
                let first_path = CurvePath2::try_new(vec![a.clone()]).unwrap();
                let second_path = CurvePath2::try_new(vec![b.clone()]).unwrap();
                let path_result = certified(
                    first_path
                        .intersect_path_with_policy(&second_path, &policy)
                        .unwrap(),
                );
                assert!(path_result.is_complete() && !path_result.is_disjoint());
                assert_eq!(path_result.parameter_components().len(), 1);
                assert_eq!(path_result.parameter_components()[0].component(), component);
                let topology = certified(
                    first_path
                        .intersection_topology_with_policy(&second_path, &policy)
                        .unwrap(),
                );
                assert_eq!(topology.result().parameter_components().len(), 1);
                let pieces = if swapped {
                    topology.second()
                } else {
                    topology.first()
                };
                assert_eq!(pieces[0].curves().len(), 2);
                let curve_topology =
                    certified(a.intersection_topology_with_policy(b, &policy).unwrap());
                assert_eq!(curve_topology.result().parameter_components().len(), 1);
            }
            let excluded = trim(&line, Real::zero(), q(1, 4), &policy);
            assert!(query(&excluded, &constant, &policy).is_disjoint());
        }
    }

    /// Recover the Cartesian product of two different retained intervals on coincident
    /// constant parallels.
    #[test]
    fn coincident_constant_parallels_retain_the_parameter_rectangle() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let first = curve(
                QuadraticBezier2::new(p(3, 4), p(3, 4), p(3, 4))
                    .parallel_left(Real::zero())
                    .unwrap(),
                &policy,
            );
            let a = trim(&first, q(1, 8), q(3, 8), &policy);
            let b = trim(&first, q(5, 8), q(7, 8), &policy);
            let result = query(&a, &b, &policy);
            assert!(!result.is_disjoint());
            let [component] = result.parameter_components() else {
                panic!("one parameter rectangle")
            };
            for (domain, start, end) in [
                (component.first_parameters(), q(1, 8), q(3, 8)),
                (component.second_parameters(), q(5, 8), q(7, 8)),
            ] {
                let CurveParameterSet2::Range(range) = domain else {
                    panic!("whole retained domain")
                };
                assert_eq!(range.scalar_endpoints(), Some((&start, &end)));
            }
        }
    }

    /// Encode a known scalar as a fiber value over the positive root of `2t² − 1`
    /// isolated on `[1/2,3/4]`.
    fn selected(value: Real, policy: &CurveContext) -> CurveParameter2 {
        let polynomial = exact(
            crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![(-1).into(), Real::zero(), 2.into()],
                policy,
            )
            .unwrap(),
        );
        let interval = exact(
            crate::BezierParameterInterval::try_new_with_policy(q(1, 2), q(3, 4), policy).unwrap(),
        );
        let root = exact(
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy)
                .unwrap(),
        );
        CurveParameter2::from_selected_fiber(
            crate::bezier_offset::exact_selected_fiber_parameter_for_test(root, value, policy),
        )
    }

    /// Restrict a rational source to finite affine bounds. For selected bounds, also
    /// supply the endpoint images computed in the original chart.
    fn finite_rational(
        source: RationalBezier2,
        bounds: [Real; 2],
        selected_bounds: bool,
        policy: &CurveContext,
    ) -> Curve2 {
        let images = selected_bounds.then(|| {
            bounds.each_ref().map(|parameter| {
                CurvePoint2::from(exact(source.point_at_affine_classified(parameter, policy)))
            })
        });
        let [start, end] = bounds.map(|value| {
            if selected_bounds {
                selected(value, policy)
            } else {
                value.into()
            }
        });
        Curve2::from_retained_fragment(
            CurveSupport2::Bezier(BezierSubcurve2::Rational(source))
                .restrict_certified(
                    CurveParameterRange2::new_validated(start, end),
                    images,
                    false,
                    policy,
                )
                .unwrap(),
        )
        .unwrap()
    }

    /// Retain the line through two distinct points as an algebraic chord with its own
    /// parameter chart.
    fn retained_chord(start: Point2, end: Point2, policy: &CurveContext) -> Curve2 {
        Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(exact(
            crate::BezierAlgebraicChord2::try_new(start.into(), end.into(), policy).unwrap(),
        )))
        .unwrap()
    }

    /// Use the quartic in `t²` and its branch bounds to isolate the transverse
    /// self-contact on the selected normal sheet with scalar and fiber trims.
    #[test]
    fn finite_analytic_self_contacts_keep_the_selected_normal_sheet() {
        let source = crate::CubicBezier2::new(
            p(-1, 0),
            Point2::new((-1).into(), q(-1, 3)),
            Point2::new(q(-2, 3), q(-2, 3)),
            p(0, 0),
        )
        .parallel_left(q(1, 10))
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for selected_bounds in [false, true] {
                let bounds = [Real::from(-2), Real::from(2)];
                let images = bounds.each_ref().map(|t| {
                    CurvePoint2::from(exact(source.point_at_with_policy(t, &policy).unwrap()))
                });
                let [start, end] = bounds.map(|t| {
                    if selected_bounds {
                        selected(t, &policy)
                    } else {
                        t.into()
                    }
                });
                let curve = Curve2::from_retained_fragment(
                    CurveSupport2::Parallel(source.clone())
                        .restrict_certified(
                            CurveParameterRange2::new_validated(start, end),
                            Some(images),
                            false,
                            &policy,
                        )
                        .unwrap(),
                )
                .unwrap();
                let result = self_intersections(&curve, &policy, None).unwrap();
                assert!(result.is_complete(), "{result:?}");
                assert!(result.overlaps().is_empty());
                let [contact] = result.contacts() else {
                    panic!("one selected-sheet node: {result:?}")
                };
                assert!(contact.is_certified_transverse());
                let first = contact.first().local_parameter();
                let second = contact.second().local_parameter();
                // z=t² obeys 225z⁴-500z³+350z²-100z+24=0.
                // The actual positive normal sheet has 9/10<z<1; the
                // squared equation's z>1 conjugate must not be published.
                for parameter in [first, second] {
                    assert_eq!(
                        parameter
                            .polynomial_sign(
                                &[
                                    24.into(),
                                    0.into(),
                                    (-100).into(),
                                    0.into(),
                                    350.into(),
                                    0.into(),
                                    (-500).into(),
                                    0.into(),
                                    225.into()
                                ],
                                &policy
                            )
                            .unwrap(),
                        Classification::Decided(hyperreal::RealSign::Zero)
                    );
                    assert_eq!(
                        parameter
                            .polynomial_sign(&[-q(9, 10), 0.into(), 1.into()], &policy)
                            .unwrap(),
                        Classification::Decided(hyperreal::RealSign::Positive)
                    );
                    assert_eq!(
                        parameter
                            .polynomial_sign(&[(-1).into(), 0.into(), 1.into()], &policy)
                            .unwrap(),
                        Classification::Decided(hyperreal::RealSign::Negative)
                    );
                }
                let reflected = exact(
                    first
                        .affine_image_unbounded(&(-Real::one()), &Real::zero(), &policy)
                        .unwrap(),
                );
                assert_eq!(
                    reflected.same_value(second, &policy).unwrap(),
                    Classification::Decided(true)
                );
                for location in [contact.first(), contact.second()] {
                    let point = certified(
                        curve
                            .point_at_with_policy(
                                &exact(location.parameter_with_policy(&policy).unwrap()),
                                &policy,
                            )
                            .unwrap(),
                    );
                    same(&point, contact.point(), &policy);
                }
            }
        }
    }

    /// Keep the two visits at minus one and one to the origin of `(t²−1,t³−t)` only
    /// when both lie inside the retained cubic or elevated span.
    #[test]
    fn finite_bezier_self_contacts_retain_domain_and_point_evidence() {
        // P(t)=(t²-1,t³-t): the unit chart is injective, while the
        // full retained interval visits the origin at -1 and 1.
        let source = RationalBezier2::try_new(
            vec![
                p(-1, 0),
                Point2::new((-1).into(), q(-1, 3)),
                Point2::new(q(-2, 3), q(-2, 3)),
                p(0, 0),
            ],
            vec![Real::one(); 4],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for degree in [3, 5] {
                let source = source.elevated_to_degree(degree).unwrap();
                let root = Real::from(2).sqrt().unwrap();
                for (bounds, expected) in [
                    ([(-2).into(), 2.into()], 1),
                    ([(-1).into(), 1.into()], 1),
                    ([-root.clone(), root], 1),
                    ([(-2).into(), 0.into()], 0),
                    ([0.into(), 1.into()], 0),
                ] {
                    for selected_bounds in [false, true] {
                        let curve = finite_rational(
                            source.clone(),
                            bounds.clone(),
                            selected_bounds,
                            &policy,
                        );
                        for reversed in [false, true] {
                            let curve = oriented(&curve, reversed, &policy);
                            let result = self_intersections(&curve, &policy, None).unwrap();
                            assert!(result.is_complete(), "{result:?}");
                            assert_eq!(result.contacts().len(), expected);
                            assert!(result.overlaps().is_empty());
                            for contact in result.contacts() {
                                assert!(contact.is_certified_transverse());
                                assert_eq!(
                                    contact
                                        .first()
                                        .local_parameter()
                                        .same_value(&Real::from(-1).into(), &policy)
                                        .unwrap(),
                                    Classification::Decided(true)
                                );
                                assert_eq!(
                                    contact
                                        .second()
                                        .local_parameter()
                                        .same_value(&Real::one().into(), &policy)
                                        .unwrap(),
                                    Classification::Decided(true)
                                );
                                same(contact.point(), &p(0, 0).into(), &policy);
                                for location in [contact.first(), contact.second()] {
                                    let parameter =
                                        exact(location.parameter_with_policy(&policy).unwrap());
                                    same(
                                        &certified(
                                            curve
                                                .point_at_with_policy(&parameter, &policy)
                                                .unwrap(),
                                        ),
                                        contact.point(),
                                        &policy,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Retain the unordered retracing of `(t²,t⁴)` while excluding the stationary fold
    /// on the identity diagonal.
    #[test]
    fn finite_bezier_self_components_exclude_the_identity_diagonal() {
        // P(t)=(t²,t⁴) retraces a parabolic image. On [-2,1], only
        // [-1,0) corresponds to (0,1]; the fold itself is diagonal.
        let source = RationalBezier2::try_new(
            vec![
                p(0, 0),
                p(0, 0),
                Point2::new(q(1, 6), Real::zero()),
                Point2::new(q(1, 2), Real::zero()),
                p(1, 1),
            ],
            vec![Real::one(); 5],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for selected_bounds in [false, true] {
                let curve = finite_rational(
                    source.clone(),
                    [(-2).into(), 1.into()],
                    selected_bounds,
                    &policy,
                );
                let path = CurvePath2::try_new(vec![
                    curve.clone(),
                    Curve2::try_from(LineSeg2::try_new(p(1, 1), p(4, 16)).unwrap()).unwrap(),
                ])
                .unwrap();
                let region = certified(
                    crate::CurveRegion2::try_from_boundary_paths_with_loop_semantics_with_policy(
                        &[path],
                        &[crate::CurveRegionLoopRole::Material],
                        &[crate::FillRule::NonZero],
                        &policy,
                    )
                    .unwrap(),
                );
                let region = certified(region.regularized_region_with_policy(&policy).unwrap());
                for (point, expected) in [
                    (p(2, 5), crate::RegionPointLocation::Inside),
                    (p(0, 0), crate::RegionPointLocation::Outside),
                    (
                        Point2::new(q(1, 2), q(1, 4)),
                        crate::RegionPointLocation::Outside,
                    ),
                    (p(1, 1), crate::RegionPointLocation::Boundary),
                ] {
                    assert_eq!(
                        certified(
                            region
                                .classify_point_with_policy(&point.clone().into(), &policy)
                                .unwrap()
                        ),
                        Classification::Decided(expected)
                    );
                }
                let result = self_intersections(&curve, &policy, None).unwrap();
                assert!(result.is_complete(), "{result:?}");
                assert!(
                    result.contacts().is_empty(),
                    "a stationary fold is not an off-diagonal contact"
                );
                let [overlap] = result.overlaps() else {
                    panic!("one unordered retracing component: {result:?}")
                };
                assert_eq!(
                    overlap
                        .first_range()
                        .start()
                        .same_value(&Real::from(-1).into(), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
                assert_eq!(
                    overlap
                        .first_range()
                        .end()
                        .same_value(&Real::zero().into(), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
                assert_eq!(
                    overlap
                        .second_range()
                        .start()
                        .same_value(&Real::one().into(), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
                assert_eq!(
                    overlap
                        .second_range()
                        .end()
                        .same_value(&Real::zero().into(), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
                assert_eq!(overlap.endpoint_inclusion, [true, false]);
                let CurveOverlapCorrespondence2::ParameterComponent {
                    source,
                    swapped: false,
                } = &overlap.parameter_correspondence
                else {
                    panic!("retained component replay")
                };
                let parameter = selected(q(-1, 2), &policy);
                let mapped = exact(
                    source
                        .map_curve_parameter(
                            hypersolve::CurveResultantParameter::First,
                            &parameter,
                            &policy,
                        )
                        .unwrap(),
                )
                .unwrap();
                assert_eq!(
                    mapped.same_value(&q(1, 2).into(), &policy).unwrap(),
                    Classification::Decided(true)
                );
                let restored = exact(
                    source
                        .map_curve_parameter(
                            hypersolve::CurveResultantParameter::Second,
                            &mapped,
                            &policy,
                        )
                        .unwrap(),
                )
                .unwrap();
                assert_eq!(
                    restored.same_value(&parameter, &policy).unwrap(),
                    Classification::Decided(true)
                );
                same(
                    &certified(curve.point_at_with_policy(&parameter, &policy).unwrap()),
                    &certified(curve.point_at_with_policy(&mapped, &policy).unwrap()),
                    &policy,
                );
            }
        }
    }

    /// Replay exterior and stationary rational contacts using a native line as the
    /// cutter.
    #[test]
    fn finite_rational_pairs_replay_all_roots_and_stationary_points() {
        finite_rational_contact_cases(false);
    }

    /// Check the same rational contact parameters and images when the cutter retains an
    /// algebraic chord chart. Refuse the three-root list and require a
    /// pair-level storage blocker before replaying all three contacts.
    #[test]
    fn finite_chord_rational_contacts_replay_all_roots_and_stationary_points() {
        finite_rational_contact_cases(true);
    }

    /// Test finite domains with scalar and selected bounds in both operand orders and
    /// traversals. Include a parabola, cubic roots at 2, 3 and 4, and a stationary cusp
    /// at 2.
    fn finite_rational_contact_cases(retained_line: bool) {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let cutter = |a: Point2, b: Point2| {
                if retained_line {
                    retained_chord(a, b, &policy)
                } else {
                    Curve2::try_from(LineSeg2::try_new(a, b).unwrap()).unwrap()
                }
            };
            let parabola = RationalBezier2::try_from_subcurve(&BezierSubcurve2::Quadratic(
                QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), Real::zero()), p(1, 1)),
            ))
            .unwrap();
            // y=(t-2)(t-3)(t-4): three exterior roots in the original chart.
            let cubic = RationalBezier2::try_new(
                vec![
                    p(0, -24),
                    Point2::new(q(1, 3), -q(46, 3)),
                    Point2::new(q(2, 3), -q(29, 3)),
                    p(1, -6),
                ],
                vec![Real::one(); 4],
            )
            .unwrap();
            // (x,y)=((t-2)^2,(t-2)^3): the contact at t=2 has zero speed.
            let cusp = RationalBezier2::try_new(
                vec![
                    p(4, -8),
                    Point2::new(q(8, 3), (-4).into()),
                    Point2::new(q(5, 3), (-2).into()),
                    p(1, -1),
                ],
                vec![Real::one(); 4],
            )
            .unwrap();
            for (source, bounds, chord, count, stationary) in [
                (
                    parabola.clone(),
                    [1.into(), 2.into()],
                    cutter(p(0, 2), p(2, 2)),
                    1,
                    false,
                ),
                (
                    parabola,
                    [1.into(), 2.into()],
                    cutter(p(1, 1), p(2, 4)),
                    2,
                    false,
                ),
                (
                    cubic,
                    [1.into(), 5.into()],
                    cutter(p(0, 0), p(6, 0)),
                    3,
                    false,
                ),
                (
                    cusp,
                    [1.into(), 3.into()],
                    cutter(p(0, -1), p(0, 1)),
                    1,
                    true,
                ),
            ] {
                for selected_bounds in [false, true] {
                    let source =
                        finite_rational(source.clone(), bounds.clone(), selected_bounds, &policy);
                    for reversed in [false, true] {
                        let source = oriented(&source, reversed, &policy);
                        for (a, b) in [(&source, &chord), (&chord, &source)] {
                            if retained_line && count == 3 {
                                use crate::bezier_offset::BezierAlgebraicChordRationalContact2;
                                let refused = crate::storage::refuse_workspace_for::<
                                    BezierAlgebraicChordRationalContact2,
                                    _,
                                >(3, || {
                                    a.intersect_curve_with_policy(b, &policy)
                                });
                                assert_eq!(
                                    refused.unwrap_err(),
                                    span_pair_storage_error([a.family(), b.family()])
                                );
                            }
                            let result = query(a, b, &policy);
                            assert_eq!(result.contacts().len(), count);
                            assert!(result.overlaps().is_empty());
                            assert!(result.parameter_components().is_empty());
                            if stationary {
                                assert_eq!(
                                    result.contacts()[0].tangent_cross_sign(),
                                    Some(hyperreal::RealSign::Zero)
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    /// Recover both retraced chord overlaps or the single fold contact as the chord
    /// moves. Refuse each shared source map in turn before retrying
    /// the same query. Check transport after clipping either branch.
    #[test]
    fn finite_chord_rational_retracing_keeps_all_overlap_branches() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = RationalBezier2::try_from_subcurve(&BezierSubcurve2::Quadratic(
                QuadraticBezier2::new(p(0, 0), p(0, 0), p(1, 0)),
            ))
            .unwrap();
            for selected_bounds in [false, true] {
                let source = finite_rational(
                    source.clone(),
                    [(-2).into(), 2.into()],
                    selected_bounds,
                    &policy,
                );
                for (start, end, contacts, overlaps) in [(1, 4, 0, 2), (0, 1, 0, 2), (-1, 0, 1, 0)]
                {
                    let chord = retained_chord(p(start, 0), p(end, 0), &policy);
                    for reversed in [false, true] {
                        let source = oriented(&source, reversed, &policy);
                        for (a, b) in [(&source, &chord), (&chord, &source)] {
                            if overlaps == 2 && start == 1 && !selected_bounds && !reversed {
                                use crate::bezier_offset::BezierAlgebraicChordRationalOverlap2;
                                let discover = || a.intersect_curve_with_policy(b, &policy);
                                for skip in 0..2 {
                                    let denied = crate::storage::interrupt_owner::<
                                        BezierAlgebraicChordRationalOverlap2,
                                        _,
                                    >(
                                        skip, None, discover
                                    );
                                    assert_eq!(
                                        denied.unwrap_err(),
                                        span_pair_storage_error([a.family(), b.family()])
                                    );
                                }
                            }
                            let result = query(a, b, &policy);
                            assert_eq!(result.contacts().len(), contacts);
                            assert_eq!(result.overlaps().len(), overlaps);
                            for overlap in result.overlaps() {
                                let CurveOverlapCorrespondence2::ChordRational { source, .. } =
                                    &overlap.parameter_correspondence
                                else {
                                    panic!("the overlap must retain its chord/source transport");
                                };
                                let sample = CurveParameter2::from(exact(
                                    source
                                        .source_range()
                                        .strict_interior_scalar(&policy)
                                        .unwrap(),
                                ));
                                let mapped = exact(
                                    source
                                        .chord_parameter_at_source_parameter(&sample, &policy)
                                        .unwrap(),
                                )
                                .unwrap();
                                let chord_range = CurveParameterRange2::new_validated(
                                    CurveParameter2::from_algebraic_chord(mapped),
                                    CurveParameter2::from_algebraic_chord(
                                        source.chord_range()[1].clone(),
                                    ),
                                );
                                let (_, clipped) = exact(
                                    source
                                        .clipped_ranges(
                                            &chord_range,
                                            source.source_range(),
                                            &policy,
                                        )
                                        .unwrap(),
                                )
                                .unwrap();
                                assert!([clipped.start(), clipped.end()].into_iter().any(
                                    |parameter| {
                                        parameter.same_value(&sample, &policy).unwrap()
                                            == Classification::Decided(true)
                                    }
                                ));
                            }
                        }
                    }
                }
            }
        }
    }

    /// Distinguish a point on the retained chord from a disjoint one and require the
    /// full free axis to avoid authored poles.
    #[test]
    fn finite_chord_rational_point_fibers_and_poles_use_the_active_domain() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let constant =
                RationalBezier2::try_new(vec![p(2, 0); 3], vec![Real::one(); 3]).unwrap();
            let point = finite_rational(constant, [1.into(), 3.into()], true, &policy);
            for (y, expected) in [(0, 1), (1, 0)] {
                let chord = retained_chord(p(0, y), p(4, y), &policy);
                for (a, b) in [(&point, &chord), (&chord, &point)] {
                    let result = query(a, b, &policy);
                    assert_eq!(result.parameter_components().len(), expected);
                    assert!(result.contacts().is_empty());
                    assert!(result.overlaps().is_empty());
                }
            }
            // A pole elsewhere in the unit chart must not constrain a retained
            // finite fragment. The point fiber still owns its entire active range.
            let rootful_point = exact(
                RationalBezier2::from_homogeneous_controls_with_policy(
                    vec![
                        crate::HomogeneousControl2::new(1.into(), 0.into(), 1.into()),
                        crate::HomogeneousControl2::new((-1).into(), 0.into(), (-1).into()),
                    ],
                    &policy,
                )
                .unwrap(),
            );
            let chord = retained_chord(p(0, 0), p(2, 0), &policy);
            for bounds in [[Real::zero(), q(1, 4)], [q(3, 4), Real::one()]] {
                let point = finite_rational(rootful_point.clone(), bounds, true, &policy);
                for (a, b) in [(&point, &chord), (&chord, &point)] {
                    assert_eq!(query(a, b, &policy).parameter_components().len(), 1);
                }
            }
            let undefined = Curve2::try_from(rootful_point).unwrap();
            assert!(
                !certified(
                    chord
                        .intersect_curve_with_policy(&undefined, &policy)
                        .unwrap()
                )
                .is_complete()
            );
            // x=t/(2-t) is finite on [3,4], while [1,3] contains its pole.
            let source = exact(
                RationalBezier2::from_homogeneous_controls_with_policy(
                    vec![
                        crate::HomogeneousControl2::new(0.into(), 0.into(), 2.into()),
                        crate::HomogeneousControl2::new(1.into(), 0.into(), 1.into()),
                    ],
                    &policy,
                )
                .unwrap(),
            );
            let chord = retained_chord(p(-4, 0), p(-1, 0), &policy);
            let finite = finite_rational(source.clone(), [3.into(), 4.into()], false, &policy);
            assert_eq!(query(&chord, &finite, &policy).overlaps().len(), 1);
            let pole = finite_rational(source, [1.into(), 3.into()], false, &policy);
            let result = certified(chord.intersect_curve_with_policy(&pole, &policy).unwrap());
            assert!(!result.is_complete());
            assert!(result.contacts().is_empty());
            assert!(result.overlaps().is_empty());
        }
    }

    /// Recover the nonlinear chart of `(u²,u⁴)` on a parabola and check that shared
    /// components do not erase residual isolated visits.
    #[test]
    fn finite_rational_pairs_keep_nonlinear_correspondences_and_residual_contacts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parabola = RationalBezier2::try_new(
                vec![p(0, 0), Point2::new(q(1, 2), Real::zero()), p(1, 1)],
                vec![Real::one(); 3],
            )
            .unwrap();
            // (u^2,u^4) traverses the same parabola with a nonlinear chart.
            let squared = RationalBezier2::try_new(
                vec![
                    p(0, 0),
                    p(0, 0),
                    Point2::new(q(1, 6), Real::zero()),
                    Point2::new(q(1, 2), Real::zero()),
                    p(1, 1),
                ],
                vec![Real::one(); 5],
            )
            .unwrap();
            for selected_bounds in [false, true] {
                let first = finite_rational(
                    parabola.clone(),
                    [1.into(), 4.into()],
                    selected_bounds,
                    &policy,
                );
                let second = finite_rational(
                    squared.clone(),
                    [1.into(), 2.into()],
                    selected_bounds,
                    &policy,
                );
                for reversed in [false, true] {
                    let first = oriented(&first, reversed, &policy);
                    for swapped in [false, true] {
                        let (a, b, source, image) = if swapped {
                            (&second, &first, q(3, 2), q(9, 4))
                        } else {
                            (&first, &second, q(9, 4), q(3, 2))
                        };
                        let result = query(a, b, &policy);
                        let [overlap] = result.overlaps() else {
                            panic!("one nonlinear finite correspondence: {result:?}")
                        };
                        assert!(result.contacts().is_empty());
                        let parameter = selected(source, &policy);
                        let CurveOverlapCorrespondence2::ParameterComponent {
                            source,
                            swapped: false,
                        } = &overlap.parameter_correspondence
                        else {
                            panic!("the finite overlap retains its component proof")
                        };
                        let mapped = exact(
                            source
                                .map_curve_parameter(
                                    hypersolve::CurveResultantParameter::First,
                                    &parameter,
                                    &policy,
                                )
                                .unwrap(),
                        )
                        .unwrap();
                        assert_eq!(
                            mapped.same_value(&image.into(), &policy).unwrap(),
                            Classification::Decided(true)
                        );
                        let restored = exact(
                            source
                                .map_curve_parameter(
                                    hypersolve::CurveResultantParameter::Second,
                                    &mapped,
                                    &policy,
                                )
                                .unwrap(),
                        )
                        .unwrap();
                        assert_eq!(
                            restored.same_value(&parameter, &policy).unwrap(),
                            Classification::Decided(true)
                        );
                        same(
                            &certified(a.point_at_with_policy(&parameter, &policy).unwrap()),
                            &certified(b.point_at_with_policy(&mapped, &policy).unwrap()),
                            &policy,
                        );
                    }
                }
            }
            // Identical nodal cubics share the diagonal but also meet at
            // ordered off-diagonal pairs (-2,2) and (2,-2).
            let nodal = RationalBezier2::try_new(
                vec![
                    p(0, 0),
                    Point2::new(Real::zero(), -q(4, 3)),
                    Point2::new(q(1, 3), -q(8, 3)),
                    p(1, -3),
                ],
                vec![Real::one(); 4],
            )
            .unwrap();
            let nodal = finite_rational(nodal, [(-3).into(), 3.into()], true, &policy);
            let result = query(&nodal, &nodal, &policy);
            assert_eq!(result.overlaps().len(), 1);
            assert_eq!(result.contacts().len(), 2);
            for contact in result.contacts() {
                assert_eq!(
                    contact
                        .first()
                        .local_parameter()
                        .same_value(contact.second().local_parameter(), &policy)
                        .unwrap(),
                    Classification::Decided(false)
                );
                same(contact.point(), &p(4, 0).into(), &policy);
                assert!(contact.is_certified_transverse());
            }
        }
    }

    /// Separate retracing intervals from fold contacts, constant-image rectangles and
    /// the two fibers of a repeated point.
    #[test]
    fn finite_rational_pairs_keep_retracing_and_point_fibers() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let squared =
                RationalBezier2::try_new(vec![p(0, 0), p(0, 0), p(1, 0)], vec![Real::one(); 3])
                    .unwrap();
            let squared = finite_rational(squared, [(-2).into(), 2.into()], true, &policy);
            for (start, end, contacts, overlaps) in [(1, 4, 0, 2), (0, 1, 0, 2), (-1, 0, 1, 0)] {
                let line =
                    Curve2::try_from(LineSeg2::new_unchecked(p(start, 0), p(end, 0))).unwrap();
                for (a, b) in [(&squared, &line), (&line, &squared)] {
                    let result = query(a, b, &policy);
                    assert_eq!(result.contacts().len(), contacts);
                    assert_eq!(result.overlaps().len(), overlaps);
                }
            }
            let constant =
                RationalBezier2::try_new(vec![p(2, 0); 2], vec![Real::one(); 2]).unwrap();
            let first = finite_rational(constant.clone(), [2.into(), 3.into()], true, &policy);
            let second = finite_rational(constant, [(-3).into(), (-2).into()], false, &policy);
            assert_eq!(
                query(&first, &second, &policy).parameter_components().len(),
                1
            );
            for (a, b) in [(&squared, &first), (&first, &squared)] {
                let result = query(a, b, &policy);
                assert_eq!(result.parameter_components().len(), 2);
                assert!(result.contacts().is_empty() && result.overlaps().is_empty());
                for component in result.parameter_components() {
                    same(component.point(), &p(2, 0).into(), &policy);
                }
            }
        }
    }

    /// Require pole-free active intervals for rational overlaps and point fibers even
    /// when the native domain contains an unused pole.
    #[test]
    fn finite_rational_pairs_certify_poles_on_the_active_domain() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = exact(
                RationalBezier2::from_homogeneous_controls_with_policy(
                    vec![
                        crate::HomogeneousControl2::new(0.into(), 0.into(), 2.into()),
                        crate::HomogeneousControl2::new(1.into(), 0.into(), 1.into()),
                    ],
                    &policy,
                )
                .unwrap(),
            );
            let line = Curve2::try_from(LineSeg2::new_unchecked(p(-4, 0), p(-1, 0))).unwrap();
            let finite = finite_rational(source.clone(), [3.into(), 4.into()], true, &policy);
            assert_eq!(query(&line, &finite, &policy).overlaps().len(), 1);
            let pole = finite_rational(source, [1.into(), 3.into()], false, &policy);
            assert!(
                !certified(line.intersect_curve_with_policy(&pole, &policy).unwrap()).is_complete()
            );
            let rootful_point = exact(
                RationalBezier2::from_homogeneous_controls_with_policy(
                    vec![
                        crate::HomogeneousControl2::new(1.into(), 0.into(), 1.into()),
                        crate::HomogeneousControl2::new((-1).into(), 0.into(), (-1).into()),
                    ],
                    &policy,
                )
                .unwrap(),
            );
            let line = Curve2::try_from(LineSeg2::new_unchecked(p(0, 0), p(2, 0))).unwrap();
            for bounds in [
                [Real::zero(), q(1, 4)],
                [q(3, 4), Real::one()],
                [2.into(), 3.into()],
            ] {
                let point = finite_rational(rootful_point.clone(), bounds, true, &policy);
                for (a, b) in [(&point, &line), (&line, &point)] {
                    assert_eq!(query(a, b, &policy).parameter_components().len(), 1);
                }
            }
        }
    }

    /// Retain the exterior transverse crossing of a finite parallel and chord under
    /// reversal and operand exchange.
    #[test]
    fn finite_chord_analytic_parallel_replays_exterior_contacts() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parallel =
                QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), Real::zero()), p(1, 1))
                    .parallel_left(Real::one())
                    .unwrap();
            let source = Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(
                BezierParallelFragment2::from_certified_range(
                    parallel,
                    BezierParameterRange2::from_exact(1.into(), 2.into()),
                    false,
                ),
            ))
            .unwrap();
            let chord = retained_chord(p(1, 0), p(1, 7), &policy);
            for reversed in [false, true] {
                let source = oriented(&source, reversed, &policy);
                for (a, b) in [(&source, &chord), (&chord, &source)] {
                    let result = query(a, b, &policy);
                    assert_eq!(result.contacts().len(), 1);
                    assert!(result.contacts()[0].is_certified_transverse());
                    assert!(result.overlaps().is_empty());
                }
            }
        }
    }

    /// Transport selected cuts by `t = (4u−u²)/(6−3u)` on the common parallel,
    /// retaining local field evidence in either order.
    #[test]
    fn common_nonlinear_overlap_keeps_selected_parameter_charts() {
        // Q(u) is P(t)'s unit parallel through t=(4u-u^2)/(6-3u).
        // Neither its map nor a selected endpoint may be replaced with an
        // affine interpolation or a reconstructed global parameter root.
        let rational = RationalBezier2::try_new(
            vec![
                p(0, 1),
                Point2::new(q(-1, 18), Real::one()),
                Point2::new(q(-15, 134), q(133, 134)),
                Point2::new(q(-43, 264), q(43, 44)),
                Point2::new(q(-117, 580), q(1111, 1160)),
                Point2::new(q(-25, 112), q(211, 224)),
                Point2::new(q(-9, 40), q(301, 320)),
            ],
            vec![
                Real::one(),
                q(3, 4),
                q(67, 120),
                q(33, 80),
                q(29, 96),
                q(7, 32),
                q(5, 32),
            ],
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parallel = curve(
                QuadraticBezier2::new(
                    p(0, 0),
                    Point2::new(q(3, 16), Real::zero()),
                    Point2::new(q(3, 8), q(9, 64)),
                )
                .parallel_left(Real::one())
                .unwrap(),
                &policy,
            );
            let start = selected(q(5, 28), &policy);
            let end = selected(q(13, 20), &policy);
            assert!(start.as_bezier_parameter().is_none());
            let parallel = certified(parallel.subcurve_with_policy(start, end, &policy).unwrap());
            for other in [
                Curve2::try_from(rational.clone()).unwrap(),
                curve(rational.parallel_left(Real::zero()).unwrap(), &policy),
            ] {
                let other = certified(
                    other
                        .subcurve_with_policy(
                            selected(q(1, 4), &policy),
                            selected(q(3, 4), &policy),
                            &policy,
                        )
                        .unwrap(),
                );
                for swapped in [false, true] {
                    let (a, b) = if swapped {
                        (&other, &parallel)
                    } else {
                        (&parallel, &other)
                    };
                    let result = query(a, b, &policy);
                    assert!(result.contacts().is_empty());
                    assert_eq!(result.overlaps().len(), 1);
                    let overlap = &result.overlaps()[0];
                    assert!(overlap.includes_start() && overlap.includes_end());
                    let (first, second) = if swapped {
                        (overlap.second_range(), overlap.first_range())
                    } else {
                        (overlap.first_range(), overlap.second_range())
                    };
                    assert!(first.start().as_bezier_parameter().is_none());
                    assert!(second.start().as_bezier_parameter().is_none());
                    let first_clip = CurveParameterRange2::new_validated(
                        selected(q(5, 28), &policy),
                        selected(q(1, 2), &policy),
                    );
                    let second_clip = CurveParameterRange2::new_validated(
                        selected(q(1, 4), &policy),
                        selected(q(3, 4), &policy),
                    );
                    let (a_clip, b_clip) = if swapped {
                        (&second_clip, &first_clip)
                    } else {
                        (&first_clip, &second_clip)
                    };
                    let restricted = certified(
                        overlap
                            .restrict_with_policy(
                                [a_clip.start().clone(), a_clip.end().clone()],
                                [b_clip.start().clone(), b_clip.end().clone()],
                                &policy,
                            )
                            .unwrap(),
                    );
                    let restricted = exact(restricted).unwrap();
                    let repeated = exact(certified(
                        restricted
                            .restrict_with_policy(
                                [
                                    overlap.first_range().start().clone(),
                                    overlap.first_range().end().clone(),
                                ],
                                [
                                    overlap.second_range().start().clone(),
                                    overlap.second_range().end().clone(),
                                ],
                                &policy,
                            )
                            .unwrap(),
                    ))
                    .unwrap();
                    assert_eq!(
                        repeated, restricted,
                        "restriction must never widen to the original map domain"
                    );
                    let clipped = (restricted.first_range(), restricted.second_range());
                    for (x, y) in [
                        (clipped.0.start(), clipped.1.start()),
                        (clipped.0.end(), clipped.1.end()),
                    ] {
                        same(
                            &certified(a.point_at_with_policy(x, &policy).unwrap()),
                            &certified(b.point_at_with_policy(y, &policy).unwrap()),
                            &policy,
                        );
                    }
                }
            }
        }
    }

    /// Compare simple and double zeros of the source velocity at one half. Only
    /// matching one-sided normals give the boundary contact.
    #[test]
    fn stationary_source_touch_replays_the_selected_normal_limits() {
        // P'=(2t-1)^2(1,t) has equal normal limits at t=1/2.
        // P'=(2t-1)(1,t) has opposite limits. Both sources are non-PH,
        // so the complete component projection must retain this distinction.
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (source, touches) in [
                (
                    RationalBezier2::try_new(
                        vec![
                            p(0, 0),
                            Point2::new(q(1, 4), Real::zero()),
                            Point2::new(q(1, 6), q(1, 12)),
                            Point2::new(q(1, 12), q(-1, 12)),
                            Point2::new(q(1, 3), q(1, 6)),
                        ],
                        vec![Real::one(); 5],
                    )
                    .unwrap(),
                    true,
                ),
                (
                    RationalBezier2::try_new(
                        vec![
                            p(0, 0),
                            Point2::new(q(-1, 3), Real::zero()),
                            Point2::new(q(-1, 3), q(-1, 6)),
                            Point2::new(Real::zero(), q(1, 6)),
                        ],
                        vec![Real::one(); 4],
                    )
                    .unwrap(),
                    false,
                ),
            ] {
                let parallel = source.parallel_left((-1).into()).unwrap();
                let retained = |start, end| {
                    Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(
                        BezierParallelFragment2::from_certified_range(
                            parallel.clone(),
                            BezierParameterRange2::from_exact(start, end),
                            false,
                        ),
                    ))
                    .unwrap()
                };
                let a = retained(Real::zero(), q(1, 2));
                let b = retained(q(1, 2), Real::one());
                let reversed_source =
                    Curve2::from_retained_fragment(BezierSplitFragment2::AnalyticParallel(
                        BezierParallelFragment2::from_certified_range(
                            parallel.reversed().unwrap(),
                            BezierParameterRange2::from_exact(Real::zero(), q(1, 2)),
                            false,
                        ),
                    ))
                    .unwrap();
                for (first, second) in [
                    (&a, &b),
                    (&b, &a),
                    (&a, &reversed_source),
                    (&reversed_source, &a),
                ] {
                    let result = query(first, second, &policy);
                    assert!(result.overlaps().is_empty());
                    let boundary_contacts = result
                        .contacts()
                        .iter()
                        .filter(|contact| {
                            contact.first().local_parameter().scalar() == Some(&q(1, 2))
                                && contact.second().local_parameter().scalar() == Some(&q(1, 2))
                        })
                        .count();
                    assert_eq!(boundary_contacts, usize::from(touches));
                }
            }
        }
    }

    /// Preserve chord and point components through topology cuts and reject a free
    /// axis containing an authored denominator root.
    #[test]
    fn point_image_components_retain_chord_cuts_and_authored_poles() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let chord =
                Curve2::from_retained_fragment(BezierSplitFragment2::AlgebraicChord(exact(
                    crate::BezierAlgebraicChord2::try_new(p(0, 1).into(), p(2, 1).into(), &policy)
                        .unwrap(),
                )))
                .unwrap();
            let constant = QuadraticBezier2::new(p(1, 1), p(1, 1), p(1, 1));
            for point in [
                Curve2::try_from(constant.clone()).unwrap(),
                curve(constant.parallel_left(Real::zero()).unwrap(), &policy),
            ] {
                for (a, b) in [(&chord, &point), (&point, &chord)] {
                    let result = query(a, b, &policy);
                    assert_eq!(result.parameter_components().len(), 1);
                    let topology =
                        certified(a.intersection_topology_with_policy(b, &policy).unwrap());
                    assert_eq!(topology.result().parameter_components().len(), 1);
                }
            }
            let rootful = Curve2::try_from(exact(
                RationalBezier2::from_homogeneous_controls_with_policy(
                    [-1, 0, 1]
                        .into_iter()
                        .map(|weight| {
                            crate::HomogeneousControl2::new(
                                weight.into(),
                                weight.into(),
                                weight.into(),
                            )
                        })
                        .collect(),
                    &policy,
                )
                .unwrap(),
            ))
            .unwrap();
            let line = curve(
                QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0))
                    .parallel_left(Real::one())
                    .unwrap(),
                &policy,
            );
            let quadratic = Curve2::try_from(
                crate::RationalQuadraticBezier2::try_new(
                    p(1, 1),
                    p(1, 1),
                    p(1, 1),
                    (-1).into(),
                    (-1).into(),
                    Real::one(),
                )
                .unwrap(),
            )
            .unwrap();
            for rootful in [rootful, quadratic] {
                let result =
                    certified(line.intersect_curve_with_policy(&rootful, &policy).unwrap());
                assert!(!result.is_complete());
                assert!(result.parameter_components().is_empty());
                let finite = trim(&rootful, Real::zero(), q(1, 4), &policy);
                assert_eq!(
                    query(&line, &finite, &policy).parameter_components().len(),
                    1
                );
            }
        }
    }
}
