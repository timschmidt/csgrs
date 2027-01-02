//! Signed offsets of a regularized filled region. A certified surviving
//! boundary can use a dilation walk. General contractions and possible
//! hole collapse require both sides of each source span.

use super::*;

impl CurveRegion2 {
    /// Offsets every boundary so positive distance expands the filled region.
    ///
    /// Validate the corner style even for the empty region. Empty input
    /// then stays empty without a sign query. At zero distance return the
    /// regularized source. For a round erosion, a certified strip narrower
    /// than the disk diameter can prove that no material survives. The
    /// proof bounds the retained boundary. It requires the source topology
    /// to be admissible and preserves its qualification on the empty result.
    ///
    /// The filled side determines each signed left offset. Dilation uses
    /// an offset boundary walk when every hole is certified to survive by
    /// the circle or convex polygon tests, including when there are no
    /// holes. Other dilations and erosions assemble the span and corner
    /// bands before combining them with the source. Both routes use the
    /// exact arrangement to resolve overlaps and select filled boundaries.
    ///
    /// A circular parallel can contract to its center. Adjacent ends
    /// already there need no join. At a certified outer turn, the offset
    /// radii can select a minor round join even without a tangent at the
    /// center. Missing tangent or selection evidence can still block other
    /// corners. Unsupported constructions and undecided predicates return
    /// typed errors. Refused work or storage during tangent comparison
    /// blocks the offset, including when testing a convexity shortcut.
    /// Both the dilation walk and the band construction stop on refused
    /// boundary storage. A partial walk or incomplete set of bands cannot
    /// stand in for a completed offset.
    /// A failed curvature proof identifies its retained support. Options
    /// and region-wide failures can have no family. No display approximation
    /// supplies boundary geometry.
    pub fn offset(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
    ) -> crate::ExactCurveResult<Self> {
        self.offset_with_policy(distance, corner_style, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::offset`] under an explicit predicate policy.
    pub(crate) fn offset_with_policy(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Offset, None, policy, |attempt| {
            ExactCurveError::decided(
                CurveOperation2::Offset,
                self.offset_raw(distance.clone(), corner_style, attempt)?,
            )
        })
    }

    /// Validate options, try the round erosion strip proof and obtain a
    /// regularized source before dispatching the signed offset.
    fn offset_raw(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        match crate::offset::validate_offset_corner_style(corner_style, policy)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        if matches!(corner_style, OffsetCornerStyle2::Round) && !self.data.boundary_loops.is_empty()
        {
            // The strip proof bypasses regularized_region_raw. Its control
            // hull cannot bound material discarded by earlier normalization.
            self.validate_regularized_topology_replay(CurveOperation2::Offset, policy)?;
            if real_sign(&distance, policy) == Some(RealSign::Negative)
                && decided!(
                    self.boundary_fits_strip_narrower_than(&(Real::zero() - &distance), policy),
                    Ok
                )
            {
                return Ok(Classification::Decided(
                    Self::empty()
                        .with_consumed_topology_policy(policy)
                        .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                ));
            }
        }
        // Offsets act on the regularized filled set. Obtain its boundary
        // ownership from the arrangement before asking for incident sides;
        // authored Green integrals are neither necessary nor sufficient for
        // that topology. Already-certified boundaries share their retained
        // data, including for the zero-distance identity.
        self.regularized_region_raw(policy)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))?
            .offset_exact_general_raw(distance, corner_style, policy)
    }

    /// For a positive disk radius, try the chord directions of at most 256 polynomial fragments.
    /// A strip enclosing all their controls encloses their convex hull
    /// and hence the entire bounded region. For chord e the strip width
    /// is the range of cross(e, p) over the controls p divided by |e|.
    /// Compare squared widths to the squared disk diameter. Equality
    /// gives no strict exclusion. Skip a direction with unresolved order.
    ///
    /// Decline other carriers, larger inputs and empty boundaries. Borrow
    /// the same control nets for both passes, preserving traversal and
    /// avoiding temporary point and chord vectors. Work refusal blocks
    /// the offset even when this optional proof would decline.
    pub(super) fn boundary_fits_strip_narrower_than(
        &self,
        radius: &Real,
        policy: &CurveContext,
    ) -> Classification<bool> {
        /// Bound the quadratic direction search across all boundary loops.
        const MAX_STRIP_FRAGMENTS: usize = 256;
        decided!(crate::policy::decided_after_work(()));
        let fragments = self
            .data
            .boundary_loops
            .iter()
            .flat_map(|boundary| boundary.fragments());
        let mut count = 0;
        for fragment in fragments.clone() {
            count += 1;
            if count > MAX_STRIP_FRAGMENTS
                || !matches!(
                    fragment,
                    BezierSplitFragment2::Materialized {
                        curve: BezierSubcurve2::Quadratic(_) | BezierSubcurve2::Cubic(_),
                        ..
                    }
                )
            {
                return crate::policy::decided_after_work(false);
            }
        }
        if count == 0 {
            return crate::policy::decided_after_work(false);
        }
        let controls = fragments.map(|fragment| match fragment {
            BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::Quadratic(q),
                ..
            } => (q.control_points(), None),
            BezierSplitFragment2::Materialized {
                curve: BezierSubcurve2::Cubic(c),
                ..
            } => {
                let [a, b, c, d] = c.control_points();
                ([a, b, c], Some(d))
            }
            _ => unreachable!("the strip pass admitted only polynomial fragments"),
        });
        let four_radius_squared = Real::from(4) * radius * radius;
        'direction: for ([start, _, last], fourth) in controls.clone() {
            decided!(crate::policy::decided_after_work(()));
            let end = fourth.unwrap_or(last);
            let dx = end.x() - start.x();
            let dy = end.y() - start.y();
            let length_squared = &dx * &dx + &dy * &dy;
            if real_sign(&length_squared, policy) != Some(RealSign::Positive) {
                continue;
            }
            let mut extent: Option<(Real, Real)> = None;
            for point in controls
                .clone()
                .flat_map(|(first, last)| first.into_iter().chain(last))
            {
                decided!(crate::policy::decided_after_work(()));
                let cross = &dx * (point.y() - start.y()) - &dy * (point.x() - start.x());
                extent = Some(match extent {
                    None => (cross.clone(), cross),
                    Some((low, high)) => {
                        let below = compare_reals(&cross, &low, policy);
                        let above = compare_reals(&cross, &high, policy);
                        let (Some(below), Some(above)) = (below, above) else {
                            continue 'direction;
                        };
                        (
                            if below.is_lt() { cross.clone() } else { low },
                            if above.is_gt() { cross } else { high },
                        )
                    }
                });
            }
            let Some((low, high)) = extent else {
                continue;
            };
            let width = high - low;
            if real_sign(
                &(&width * &width - &four_radius_squared * &length_squared),
                policy,
            ) == Some(RealSign::Negative)
            {
                return crate::policy::decided_after_work(true);
            }
        }
        crate::policy::decided_after_work(false)
    }

    /// Assemble a dilation walk for loops whose roles and filled sides
    /// are known. Keep nonzero coverage through folds and require a
    /// separate convexity proof to bypass general regularization.
    /// Reserve the output loops, fragment rows and any convex source
    /// indices before publishing their respective results. Refusal at
    /// any stage drops the entire walk.
    fn offset_exact_boundary_walk_raw(
        &self,
        distance: &Real,
        corner_style: &OffsetCornerStyle2,
        filled_sides: &[bool],
        roles: Vec<CurveRegionLoopRole>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        // The input is a normalized filled boundary. Its authored fill rule
        // has already been consumed. The offset walk can cover an interior
        // face more than once around a fold; parity would incorrectly turn
        // that face into a hole. Retain its nonzero oriented coverage until
        // the arrangement selects the regularized boundary.
        if roles.len() != self.data.boundary_loops.len()
            || filled_sides.len() != self.data.boundary_loops.len()
        {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology(
                    "exact offset semantics are inconsistent with boundary loops".into(),
                ),
            ));
        }

        let mut certified_convex_filled_left_dilation = self.data.boundary_loops.len() == 1
            && roles[0] == CurveRegionLoopRole::Material
            && filled_sides[0]
            && self.has_regularized_filled_left_topology(policy);
        let mut offset_loops = decided!(
            crate::policy::classification_after_work(storage::workspace(self.len())),
            Ok
        );
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            if certified_convex_filled_left_dilation {
                for fragment in boundary_loop.fragments() {
                    if !fragment_certifies_nonnegative_turn(fragment, policy).map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Offset,
                            CurveSupport2::from_fragment(fragment).family(),
                            cause,
                        )
                    })? {
                        certified_convex_filled_left_dilation = false;
                        break;
                    }
                }
            }
            let signed_left_distance = if filled_sides[loop_index] {
                Real::zero() - distance
            } else {
                distance.clone()
            };
            let spans = decided!(
                exact_offset_span_runs_from_boundary_loop(
                    boundary_loop,
                    &signed_left_distance,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            if spans.is_empty() {
                return Err(curve_region_edit_error(
                    CurveOperation2::Offset,
                    CurveError::Topology("exact offset loop has no source spans".into()),
                ));
            }
            if certified_convex_filled_left_dilation {
                for (span_index, (span, _)) in spans.iter().enumerate() {
                    let next_index = (span_index + 1) % spans.len();
                    let Some((previous_tangent, next_tangent)) = span
                        .end_tangent
                        .as_ref()
                        .zip(spans[next_index].0.start_tangent.as_ref())
                    else {
                        certified_convex_filled_left_dilation = false;
                        break;
                    };
                    if !decided!(
                        join_certifies_nonnegative_turn(previous_tangent, next_tangent, policy),
                        Ok
                    ) {
                        certified_convex_filled_left_dilation = false;
                        break;
                    }
                }
            }
            // Allow two join pieces per span up front. Longer joins
            // use checked growth and can consume the next span's space.
            let fragment_capacity = spans
                .iter()
                .fold(spans.len().saturating_mul(2), |count, (span, _)| {
                    count.saturating_add(span.fragments.len())
                });
            let mut fragments = decided!(
                crate::policy::classification_after_work(storage::workspace(fragment_capacity)),
                Ok
            );
            for (span_index, (span, _)) in spans.iter().enumerate() {
                let pieces = &span.fragments;
                decided!(
                    crate::policy::classification_after_work(storage::reserve_for_append(
                        &mut fragments,
                        pieces.len()
                    )),
                    Ok
                );
                fragments.extend(pieces.iter().cloned());
                let next_index = (span_index + 1) % spans.len();
                match append_exact_offset_join(
                    &mut fragments,
                    span,
                    &spans[next_index].0,
                    &signed_left_distance,
                    corner_style,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
                {
                    Classification::Decided(corner) => corner,
                    Classification::Uncertain(reason) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "curve-region-exact-offset-blocker",
                            "join",
                        );
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let arrangement_sources = if certified_convex_filled_left_dilation {
                let mut sources = decided!(
                    crate::policy::classification_after_work(storage::workspace(fragments.len())),
                    Ok
                );
                sources
                    .extend((0..fragments.len()).map(|i| CurveRegionFragmentSource2::new(i, i, 0)));
                Some(sources)
            } else {
                None
            };
            offset_loops.push(
                CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(
                    fragments,
                    arrangement_sources,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            );
        }

        let mut raw = Self::new(offset_loops)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        raw.data_mut_for_construction()
            .and_then(|data| {
                data.set_authored_semantics(
                    roles.into_iter(),
                    std::iter::repeat_n(FillRule::NonZero, self.len()),
                )
            })
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        raw = raw
            .with_certified_filled_side_is_left(filled_sides.iter().copied())
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
        if certified_convex_filled_left_dilation {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-regularization",
                "convex-boundary-certificate",
            );
            raw = raw
                .with_regularized_filled_left_topology(policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
            // The convex certificate required the single material role
            // already retained above.
            return Ok(Classification::Decided(raw));
        }
        let regularized = raw.regularized_region_raw(policy);
        #[cfg(feature = "dispatch-trace")]
        if regularized.is_err() {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-blocker",
                "regularization",
            );
        }
        regularized
            .map(Classification::Decided)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))
    }

    /// Select the dilation walk or combine opposite span bands with
    /// corner sectors for the complete regularized source. Reject
    /// inconsistent loop metadata or unmatched source subdivisions.
    fn offset_exact_general_raw(
        &self,
        distance: Real,
        corner_style: &OffsetCornerStyle2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        if self.is_empty() || is_zero(&distance, policy) == Some(true) {
            return Ok(Classification::Decided(self.clone()));
        }
        let distance_positive = match real_sign(&distance, policy) {
            Some(RealSign::Positive) => true,
            Some(RealSign::Negative) => false,
            Some(RealSign::Zero) => return Ok(Classification::Decided(self.clone())),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let filled_sides = decided!(
            self.filled_side_is_left_raw(policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            Ok
        );
        if filled_sides.len() != self.data.boundary_loops.len() {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology(
                    "exact offset filled-side semantics are inconsistent with boundary loops"
                        .into(),
                ),
            ));
        }
        if distance_positive {
            let roles = decided!(
                self.loop_roles_raw(policy)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            // Dilation is represented most compactly by its complete offset
            // boundary walk, whose unary arrangement regularizes concave
            // self-contacts of material loops. A hole that closes past its
            // medial axis, wholly or in a channel, leaves a folded raw loop
            // that keeps the hole's orientation and so its negative winding;
            // the walk would report it as a surviving hole. Such holes use the
            // boundary bands, which encode medial collapse as exact set union
            // just as they encode it as subtraction for contraction. A circular
            // or convex polygonal hole that is certified to survive shrinks
            // without folding, so it keeps the cheaper walk.
            let walk_is_exact =
                roles
                    .iter()
                    .zip(&self.data.boundary_loops)
                    .all(|(role, boundary_loop)| {
                        *role == CurveRegionLoopRole::Material
                            || hole_loop_is_circle_wider_than(boundary_loop, &distance, policy)
                            || hole_loop_is_convex_polygon_wider_than(
                                boundary_loop,
                                &distance,
                                policy,
                            )
                    });
            if walk_is_exact {
                return self.offset_exact_boundary_walk_raw(
                    &distance,
                    corner_style,
                    filled_sides,
                    roles,
                    policy,
                );
            }
        }

        // Union the exact span and corner bands first, then apply the complete
        // band once. This prevents overlapping strips from becoming signed
        // multiplicity while retaining one authoritative Boolean application
        // for post-collapse neck removal.
        let mut bands = OffsetBands::default();
        for (loop_index, boundary_loop) in self.data.boundary_loops.iter().enumerate() {
            let signed_left_distance = if filled_sides[loop_index] {
                Real::zero() - &distance
            } else {
                distance.clone()
            };
            let band_filled_side_is_left = match real_sign(&signed_left_distance, policy) {
                Some(RealSign::Positive) => true,
                Some(RealSign::Negative) => false,
                Some(RealSign::Zero) => unreachable!("zero offset returned before band assembly"),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            let opposite_distance = -signed_left_distance.clone();
            let mut spans = decided!(
                exact_offset_span_runs_from_boundary_loop(
                    boundary_loop,
                    &signed_left_distance,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            let mut opposite_spans = match exact_offset_span_runs_from_boundary_loop(
                boundary_loop,
                &opposite_distance,
                policy,
            )
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
            {
                Classification::Decided(runs) => runs,
                Classification::Uncertain(reason) => {
                    #[cfg(feature = "dispatch-trace")]
                    hyperreal::dispatch_trace::record(
                        "hypercurve",
                        "curve-region-exact-offset-blocker",
                        "opposite-band-span",
                    );
                    return Ok(Classification::Uncertain(reason));
                }
            };
            if spans.len() != opposite_spans.len()
                || spans
                    .iter()
                    .zip(&opposite_spans)
                    .any(|((_, consumed), (_, opposite_consumed))| consumed != opposite_consumed)
            {
                return Err(curve_region_edit_error(
                    CurveOperation2::Offset,
                    CurveError::Topology(
                        "opposite exact offset bands coalesced different source runs".into(),
                    ),
                ));
            }
            if spans.is_empty() {
                return Err(curve_region_edit_error(
                    CurveOperation2::Offset,
                    CurveError::Topology("exact offset loop has no source spans".into()),
                ));
            }

            decided!(
                share_exact_offset_band_endpoints(&mut spans, &signed_left_distance, policy),
                Ok
            );
            decided!(
                share_exact_offset_band_endpoints(&mut opposite_spans, &opposite_distance, policy),
                Ok
            );

            for (span_index, (span, _)) in spans.iter().enumerate() {
                let previous_index = (span_index + spans.len() - 1) % spans.len();
                let next_index = (span_index + 1) % spans.len();
                // A certified corner has non-parallel adjacent tangents, so the
                // adjacent connectors cross transversally at the vertex. A
                // tangent-continuous or reversing vertex shares one connector
                // line and is left to the arrangement.
                // Straight spans meet at crossings exact arithmetic already
                // decides; retained identity matters where a curved span's
                // vertex has no cheaply recomputable form.
                let straight = |span: &ExactOffsetSpan2| {
                    span.fragments.iter().all(|fragment| match fragment {
                        BezierSplitFragment2::AlgebraicChord(_) => true,
                        BezierSplitFragment2::Materialized {
                            curve: BezierSubcurve2::Quadratic(curve),
                            ..
                        } => curve.retained_exact_line_image().is_some(),
                        _ => false,
                    })
                };
                let is_corner = |previous: &ExactOffsetSpan2, next: &ExactOffsetSpan2| {
                    if spans.len() <= 1 || (straight(previous) && straight(next)) {
                        return Classification::Decided(false);
                    }
                    let Some((a, b)) = previous
                        .end_tangent
                        .as_ref()
                        .zip(next.start_tangent.as_ref())
                    else {
                        return Classification::Decided(false);
                    };
                    crate::policy::optional_predicate(curve_tangent_cross_sign(a, b, policy))
                        .map(|sign| matches!(sign, Some(RealSign::Positive | RealSign::Negative)))
                };
                let start_vertex = decided!(is_corner(&spans[previous_index].0, span), Ok)
                    .then_some(&spans[previous_index].0.source_end);
                let end_vertex =
                    decided!(is_corner(span, &spans[next_index].0), Ok).then_some(&span.source_end);
                let band = decided!(
                    exact_offset_span_band_loop(
                        &opposite_spans[span_index].0,
                        span,
                        start_vertex,
                        end_vertex,
                        policy,
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                    Ok
                );
                decided!(bands.push(band, band_filled_side_is_left), Ok);
            }

            for (span_index, (span, _)) in spans.iter().enumerate() {
                let next_index = (span_index + 1) % spans.len();
                let corner = match exact_offset_corner_band(
                    span,
                    &spans[next_index].0,
                    &signed_left_distance,
                    corner_style,
                    policy,
                )
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
                {
                    Classification::Decided(corner) => corner,
                    Classification::Uncertain(reason) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "curve-region-exact-offset-blocker",
                            "join",
                        );
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                // Adjacent span bands already own inner corners. Add only the
                // exact outward sector selected by the shared corner solver.
                let Some((band, corner_filled_side_is_left)) = corner else {
                    continue;
                };
                decided!(bands.push(band, corner_filled_side_is_left), Ok);
            }
        }

        if bands.is_empty() {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology("exact offset produced no boundary bands".into()),
            ));
        }
        let bands = bands.regularized(policy)?;
        let regularized = self.boolean_region_raw(
            &bands,
            if distance_positive {
                BooleanOp::Union
            } else {
                BooleanOp::Difference
            },
            policy,
        );
        #[cfg(feature = "dispatch-trace")]
        if regularized.is_err() {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-exact-offset-blocker",
                "band-application",
            );
        }
        regularized
            .map(Classification::Decided)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))
    }
}
