//! Decide which adjacent offset ends can share a connector and which
//! need an extra sector. Both spans must come from consecutive source
//! pieces at the same signed distance. Keep the original normal side
//! even where a parallel reverses relative to its source.

use super::*;

/// Decide whether adjacent span bands already cover the corner and, if
/// a sector is needed, which side of its traversal contains the sector.
/// The side bit is meaningful only when emitting an outer sector.
/// Equal offset ends need no sector. A nonzero radial cross decides the
/// turn even if a circle has collapsed. Without either proof a missing
/// tangent leaves the corner unresolved.
pub(in crate::bezier_region) fn exact_offset_join_band_semantics(
    previous: &ExactOffsetSpan2,
    next: &ExactOffsetSpan2,
    distance: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<(bool, bool)>> {
    if decided!(
        offset_ends_meet_at_tangent_junction(previous, next, distance, policy),
        Ok
    ) {
        return Ok(Classification::Decided((true, true)));
    }
    let endpoint_reason = match previous.offset_end.same_point(&next.offset_start, policy) {
        Classification::Decided(true) => {
            // A span that collapses to a point intentionally has no tangent.
            // Its adjacent offset spans already meet at the retained center,
            // so no corner band exists and no synthetic tangent is needed.
            return Ok(Classification::Decided((true, true)));
        }
        Classification::Decided(false) => None,
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Ok(Classification::Uncertain(reason));
        }
        Classification::Uncertain(reason) => Some(reason),
    };
    // Inner and outer joins are a property of the source path's turn. With
    // source vertex V, the offset ends are V + d*n_previous and
    // V + d*n_next, so their orientation about V is the sign of
    // d^2 * cross(n_previous, n_next): the source turn for either offset
    // side. Offset tangents can run against their source where the offset
    // exceeds the curvature radius, so they decide only when the offset ends
    // are collinear with V.
    let turn = match decided!(offset_end_source_turn(previous, next, policy)?, Ok) {
        Some(turn) => turn,
        None => {
            let Some((previous_tangent, next_tangent)) = previous
                .end_tangent
                .as_ref()
                .zip(next.start_tangent.as_ref())
            else {
                return Ok(Classification::Uncertain(
                    endpoint_reason.unwrap_or(UncertaintyReason::Unsupported),
                ));
            };

            decided!(
                curve_tangent_cross_sign(previous_tangent, next_tangent, policy),
                Ok
            )
        }
    };
    let distance = match real_sign(distance, policy) {
        Some(distance) => distance,
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    };
    Ok(crate::policy::decided_after_work((
        exact_sign_product(turn, distance) == RealSign::Positive,
        turn == RealSign::Positive,
    )))
}

/// Proves that the offset ends meet at a tangent-continuous source junction
/// without an exact equality of their representations.
///
/// Offset tangents are parallel to their source tangents, so parallel offset
/// tangents, in either direction, imply parallel source tangents at the
/// shared source vertex `V`. Equal source tangents put both ends at
/// `V + d n`; opposite ones, a 180-degree source turn, put them at
/// `V +/- d n`, `2|d|` apart. A certified enclosure placing the ends closer
/// than `|d|` on both axes therefore decides the first case. Equal generated
/// points can be expensive to compare exactly, whereas this needs only
/// coarse boxes. A false result declines sharing. A resource refusal
/// stops the caller before it can try another proof.
fn offset_ends_meet_at_tangent_junction(
    previous: &ExactOffsetSpan2,
    next: &ExactOffsetSpan2,
    distance: &Real,
    policy: &CurveContext,
) -> Classification<bool> {
    decided!(crate::policy::decided_after_work(()));
    let Some((previous_tangent, next_tangent)) = previous
        .end_tangent
        .as_ref()
        .zip(next.start_tangent.as_ref())
    else {
        return Classification::Decided(false);
    };
    if decided!(crate::policy::optional_predicate(curve_tangent_cross_sign(
        previous_tangent,
        next_tangent,
        policy
    ))) != Some(RealSign::Zero)
    {
        return Classification::Decided(false);
    }
    let Some(separation) = distance.exact_rational_ref().map(|_| distance.abs()) else {
        return Classification::Decided(false);
    };
    for refinement_steps in [0_usize, 4, 16] {
        let bounds = crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
            &previous.offset_end,
            refinement_steps,
            policy,
        )
        .zip(
            crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                &next.offset_start,
                refinement_steps,
                policy,
            ),
        );
        let Some((first, second)) = decided!(crate::policy::optional_predicate(bounds)) else {
            continue;
        };
        let closer =
            |first_low: &Real, first_high: &Real, second_low: &Real, second_high: &Real| {
                [first_high - second_low, second_high - first_low]
                    .iter()
                    .all(|gap| {
                        compare_reals(gap, &separation, policy) == Some(std::cmp::Ordering::Less)
                    })
            };
        if closer(
            first.min().x(),
            first.max().x(),
            second.min().x(),
            second.max().x(),
        ) && closer(
            first.min().y(),
            first.max().y(),
            second.min().y(),
            second.max().y(),
        ) {
            return crate::policy::decided_after_work(true);
        }
    }
    crate::policy::decided_after_work(false)
}

/// Share a smooth connector endpoint only under the strict counterpart.
/// Prefer a circular endpoint whose defining evidence preserves incidence,
/// including a selected point without independent coordinates. The two ends
/// must pass the tangent and separation proof. If neither end is circular
/// or the proof declines, retain both representations.
///
/// The caller supplies consecutive spans around a certified source loop.
/// Preserve every original fragment and its source consumption count.
/// Discard this operation-local list on refusal because earlier junctions
/// may already share points.
pub(in crate::bezier_region) fn share_exact_offset_band_endpoints(
    spans: &mut [(ExactOffsetSpan2, usize)],
    distance: &Real,
    policy: &CurveContext,
) -> Classification<()> {
    decided!(crate::policy::decided_after_work(()));
    let strict = policy.strict_counterpart();
    let policy = &strict;
    for index in 0..spans.len() {
        let next = (index + 1) % spans.len();
        let circular = |span: &ExactOffsetSpan2, at_start: bool| {
            let fragment = if at_start {
                span.fragments.first()
            } else {
                span.fragments.last()
            };
            let curve = match fragment {
                Some(BezierSplitFragment2::AlgebraicCuspSemicircle(_)) => return true,
                Some(BezierSplitFragment2::Materialized { curve, .. }) => Some(curve),
                Some(BezierSplitFragment2::RetainedBezier { source_curve, .. }) => {
                    Some(source_curve)
                }
                _ => None,
            };
            match curve {
                Some(BezierSubcurve2::RationalQuadratic(curve)) => {
                    curve.retained_circular_conic().is_some()
                }
                Some(BezierSubcurve2::Rational(curve)) => curve.retained_circular_conic().is_some(),
                _ => false,
            }
        };
        let (previous, _) = &spans[index];
        let (following, _) = &spans[next];
        let point = if circular(previous, false) {
            &previous.offset_end
        } else if circular(following, true) {
            &following.offset_start
        } else {
            continue;
        };
        if !decided!(offset_ends_meet_at_tangent_junction(
            previous, following, distance, policy
        )) {
            continue;
        }
        let point = point.clone();
        spans[index].0.offset_end = point.clone();
        spans[next].0.offset_start = point;
    }
    crate::policy::decided_after_work(())
}

/// Signs `cross(previous.offset_end - V, next.offset_start - V)` for the
/// shared source vertex V at a nonzero offset. Zero and ordinary
/// predicate declines allow
/// the tangent fallback. Propagate refused work or storage.
///
/// Both displacements are the same signed distance times their respective
/// left unit normals. Their cross is the source tangent cross scaled by
/// the squared distance, including at radius collapse.
pub(in crate::bezier_region) fn offset_end_source_turn(
    previous: &ExactOffsetSpan2,
    next: &ExactOffsetSpan2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let vertex = &previous.source_end;
    if let (Some(vertex), Some(first), Some(second)) = (
        vertex.coordinates(),
        previous.offset_end.coordinates(),
        next.offset_start.coordinates(),
    ) {
        let cross = Real::diff_of_products(
            &(first.x() - vertex.x()),
            &(second.y() - vertex.y()),
            &(first.y() - vertex.y()),
            &(second.x() - vertex.x()),
        );
        return Ok(crate::policy::decided_after_work(
            match real_sign(&cross, policy) {
                Some(sign @ (RealSign::Positive | RealSign::Negative)) => Some(sign),
                Some(RealSign::Zero) | None => None,
            },
        ));
    }
    let Some(radial) = decided!(
        crate::policy::optional_predicate(crate::BezierAlgebraicChord2::try_new(
            vertex.clone(),
            previous.offset_end.clone(),
            policy
        )?,),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    Ok(
        crate::policy::optional_predicate(
            radial.oriented_support_side(&next.offset_start, policy)?,
        )
        .map(|side| match side {
            Some(crate::classify::LineSide::Left) => Some(RealSign::Positive),
            Some(crate::classify::LineSide::Right) => Some(RealSign::Negative),
            Some(crate::classify::LineSide::On) | None => None,
        }),
    )
}

/// Check for parallel and opposite incident offset tangents. A missing
/// tangent gives no reversal event. A failed cross or direction predicate
/// propagates uncertainty to the stroke builder.
pub(in crate::bezier_region) fn exact_offset_spans_form_reversal(
    previous: &ExactOffsetSpan2,
    next: &ExactOffsetSpan2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let Some((previous_tangent, next_tangent)) = previous
        .end_tangent
        .as_ref()
        .zip(next.start_tangent.as_ref())
    else {
        return Ok(Classification::Decided(false));
    };
    match curve_tangent_cross_sign(previous_tangent, next_tangent, policy) {
        Classification::Decided(RealSign::Positive | RealSign::Negative) => {
            Ok(Classification::Decided(false))
        }
        Classification::Decided(RealSign::Zero) => Ok(curve_tangents_are_opposite(
            previous_tangent,
            next_tangent,
            policy,
        )),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}
