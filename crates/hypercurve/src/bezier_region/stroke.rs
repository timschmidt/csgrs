//! Stroke connected curve paths through the same span offsets and
//! regularized material bands used by filled regions. Certified single
//! lines with butt or round caps have a direct native construction.

use super::*;

impl CurveRegion2 {
    /// Builds the exact filled stroke of a connected curve path.
    ///
    /// `half_width` must be strictly positive. Each promoted source span is
    /// bounded by its two exact analytic parallels, every authored corner uses
    /// `corner_style`, and open endpoints use `cap_style`. The resulting span,
    /// corner, and cap loops enter the same single signed arrangement as region
    /// offset bands, so self-crossing paths and overlapping stroke bands do not
    /// escape as raw linework or create sequential intermediate regions. Closed
    /// paths receive their cyclic corner and ignore endpoint caps.
    ///
    /// A single line with certified distinct endpoints retains its two exact
    /// parallels and butt or semicircular endpoint caps. Its native boundary
    /// remains reusable for exact area, bounds, point queries and subsequent
    /// region operations. Boundary subdivisions are an implementation detail;
    /// this construction can change them while preserving the represented set.
    /// Unresolved endpoint distinctness retains the general certified path.
    ///
    /// General polynomial, rational, B-spline, and NURBS paths retain analytic
    /// parallel carriers rather than being chordized. `STRICT` accepts only
    /// certified predicates; `APPROXIMATE_512` may consume its terminal
    /// equality policy while returning the same exact carrier geometry.
    /// The general path requires represented endpoints. Square caps also
    /// need a usable one-sided tangent at each end. An unresolved join,
    /// storage refusal or cancelled band construction stops the stroke
    /// before any partial region can be returned.
    pub fn stroke_path(
        path: &CurvePath2,
        half_width: Real,
        corner_style: &OffsetCornerStyle2,
        cap_style: OffsetCap,
    ) -> crate::ExactCurveResult<Self> {
        Self::stroke_path_with_policy(
            path,
            half_width,
            corner_style,
            cap_style,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::stroke_path`] under an explicit predicate policy.
    pub(crate) fn stroke_path_with_policy(
        path: &CurvePath2,
        half_width: Real,
        corner_style: &OffsetCornerStyle2,
        cap_style: OffsetCap,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        let family = path.curves()[0].family();
        resolve_certified_operation(policy, |attempt| {
            match Self::stroke_path_raw(path, half_width.clone(), corner_style, cap_style, attempt)?
            {
                Classification::Decided(region) => Ok(region),
                Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                    CurveOperation2::Offset,
                    family,
                    reason,
                )),
            }
        })
    }

    /// Build a filled band from the path, signed parallels, joins and applicable end
    /// caps. Validate stroke options and preserve any blocker from the selected
    /// construction. Reject inconsistent span inventories before pairing sides.
    fn stroke_path_raw(
        path: &CurvePath2,
        half_width: Real,
        corner_style: &OffsetCornerStyle2,
        cap_style: OffsetCap,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<Self>> {
        let family = path.curves()[0].family();
        match crate::curve::validate_curve_path_connectivity(path, policy)
            .map_err(|error| error.with_operation(CurveOperation2::Offset))?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        match real_sign(&half_width, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero | RealSign::Negative) => {
                return Err(ExactCurveError::invalid(
                    CurveOperation2::Offset,
                    family,
                    CurveError::InvalidOffsetOptions,
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        match crate::offset::validate_offset_corner_style(corner_style, policy)
            .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        if let [curve] = path.curves()
            && let Some(CurveGeometry2::Line(line)) = curve.geometry()
            && line.endpoints_decided_distinct()
            && matches!(cap_style, OffsetCap::Butt | OffsetCap::Round)
        {
            return linear_stroke::native_line_stroke(line, &half_width, cap_style, policy)
                .map(Classification::Decided);
        }
        let closed = decided!(crate::curve::curve_path_is_closed(path, policy), Ok);
        // Generated curves keep their retained fragments, so a stroke of a
        // filleted or chamfered path offsets the same exact carriers a region
        // offset would, rather than requiring a native Bezier image.
        let source_fragments = decided!(
            path_retained_fragments(path, policy)
                .map_err(|error| error.with_operation(CurveOperation2::Offset))?,
            Ok
        );
        let (start_point, end_point) = (path.start(), path.end());
        let (Some(path_start), Some(path_end)) =
            (start_point.coordinates(), end_point.coordinates())
        else {
            // Caps are centered on represented path endpoints.
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let (path_start, path_end) = (path_start.clone(), path_end.clone());
        let left_spans = decided!(
            exact_offset_span_runs_from_open_path(&source_fragments, &half_width, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            Ok
        );
        let right_distance = -half_width.clone();
        let right_spans = decided!(
            exact_offset_span_runs_from_open_path(&source_fragments, &right_distance, policy)
                .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
            Ok
        );
        if left_spans.len() != right_spans.len() || left_spans.is_empty() {
            return Err(curve_region_edit_error(
                CurveOperation2::Offset,
                CurveError::Topology(
                    "exact path stroke produced inconsistent source-span inventories".into(),
                ),
            ));
        }

        let join_count = if closed {
            left_spans.len()
        } else {
            left_spans.len().saturating_sub(1)
        };
        let band_capacity = left_spans
            .len()
            .saturating_add(join_count.saturating_mul(2))
            .saturating_add(if closed || matches!(cap_style, OffsetCap::Butt) {
                0
            } else {
                2
            });
        let mut bands = decided!(OffsetBands::for_stroke(band_capacity), Ok);
        for (right, left) in right_spans.iter().zip(&left_spans) {
            let boundary = decided!(
                exact_offset_span_band_loop(right, left, None, None, policy)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            decided!(bands.push(boundary, true), Ok);
        }

        for index in 0..join_count {
            let next = (index + 1) % left_spans.len();
            let reversal = decided!(
                exact_offset_spans_form_reversal(&left_spans[index], &left_spans[next], policy,)
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                Ok
            );
            // Both signed offset sides describe the same join at an exact
            // 180-degree turn. Round owns one oriented semicircular sector
            // from the positive side; bevel and bounded miter reduce to the
            // butt edge already owned by the adjacent span bands.
            if reversal && !matches!(corner_style, OffsetCornerStyle2::Round) {
                continue;
            }
            let sides = [(&left_spans, &half_width), (&right_spans, &right_distance)];
            for (spans, distance) in sides.into_iter().take(if reversal { 1 } else { 2 }) {
                let corner = decided!(
                    exact_offset_corner_band(
                        &spans[index],
                        &spans[next],
                        distance,
                        corner_style,
                        policy,
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?,
                    Ok
                );
                if let Some((boundary, filled_side_is_left)) = corner {
                    decided!(bands.push(boundary, filled_side_is_left), Ok);
                }
            }
        }

        if !closed {
            match cap_style {
                OffsetCap::Butt => {}
                OffsetCap::Round => {
                    for center in [&path_start, &path_end] {
                        decided!(
                            bands.push(
                                exact_round_path_cap_band(center, &half_width, policy)?,
                                true
                            ),
                            Ok
                        );
                    }
                }
                OffsetCap::Square => {
                    let start_tangent =
                        decided!(exact_path_endpoint_unit_tangent(path, true, policy)?, Ok);
                    let end_tangent =
                        decided!(exact_path_endpoint_unit_tangent(path, false, policy)?, Ok);
                    let start_dx = &start_tangent.0 * &half_width;
                    let start_dy = &start_tangent.1 * &half_width;
                    let start_extension = LineSeg2::try_new(
                        path_start.translated(-start_dx, -start_dy),
                        path_start.clone(),
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
                    let end_extension = LineSeg2::try_new(
                        path_end.clone(),
                        path_end
                            .translated(&end_tangent.0 * &half_width, &end_tangent.1 * &half_width),
                    )
                    .map_err(|cause| curve_region_edit_error(CurveOperation2::Offset, cause))?;
                    for extension in [start_extension, end_extension] {
                        match exact_line_stroke_band(extension, &half_width, policy)? {
                            Classification::Decided(boundary) => {
                                decided!(bands.push(boundary, true), Ok);
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                }
            }
        }

        // Span, join, and cap loops are all positive stroke material. One
        // signed arrangement computes their exact union and self-contact
        // regularization without growing a chain of intermediate regions.
        let region = bands.regularized(policy)?;
        Ok(Classification::Decided(region))
    }
}
