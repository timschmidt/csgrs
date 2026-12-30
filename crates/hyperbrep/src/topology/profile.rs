//! Planar profile admission and loop semantics for construction, replay and Booleans.

use super::*;

/// Rebuild a single component from its exterior followed by the holes
/// assigned to it by the caller. Use nonzero winding on each path.
/// Preserve the original path order and propagate failed role and fill
/// reservations before passing the complete set to Hypercurve.
pub(crate) fn region_from_outer_and_holes(
    paths: &[CurvePath2],
) -> Result<CurveRegion2, GeometryError> {
    use crate::reservation::geometry_table;
    use hypercurve::{CurveRegionLoopRole, FillRule};

    let roles = geometry_table((0..paths.len()).map(|index| {
        if index == 0 {
            CurveRegionLoopRole::Material
        } else {
            CurveRegionLoopRole::Hole
        }
    }))?;
    let fills = geometry_table(std::iter::repeat_n(FillRule::NonZero, paths.len()))?;
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(paths, &roles, &fills)
        .map_err(GeometryError::from)
}

/// Distinguish a witnessed contact from a missing simplicity proof.
/// The caller supplies the construction or shell diagnostic.
pub(crate) enum NativeLoopCheck {
    /// All spans are injective and meet only at the expected seams.
    Simple,
    /// Fewer than two native Bézier fragments remain after decomposition.
    TooSmall,
    /// A span lacks a monotone coordinate or a pair has incomplete incidence.
    Unsupported,
    /// A pair overlaps or meets away from its shared seam parameters.
    SelfContact,
}

/// Compare on the source chart so a second visit to the same point
/// cannot pass as the designated seam.
fn curve_location_is(
    location: &hypercurve::CurveLocation2,
    expected: &hypercurve::CurveParameter2,
) -> Result<bool, GeometryError> {
    let parameter = resolve_planar_classification(
        crate::error::classified(location.parameter()).map_err(GeometryError::from)?,
    )?;
    Ok(resolve_planar_classification(
        crate::error::classified(parameter.compare(expected)).map_err(GeometryError::from)?,
    )?
    .is_eq())
}

/// Check a connected, closed native path, with no assumed winding.
/// A strictly monotone coordinate proves each span injective. Test all
/// pairs, allowing both end contacts of a two-span loop. Geometric errors
/// propagate separately from an incomplete pair report. Pair work is
/// quadratic in the fragment count before the cost of each intersection.
/// Reserve one curve per fragment before testing pairs. A refusal cannot
/// establish simplicity or self-contact.
pub(crate) fn check_native_loop(profile: &CurvePath2) -> Result<NativeLoopCheck, GeometryError> {
    let fragments = profile
        .native_bezier_fragments()
        .map_err(GeometryError::from)?;
    if fragments.len() < 2 {
        return Ok(NativeLoopCheck::TooSmall);
    }
    for fragment in fragments {
        if !fragment
            .has_certified_injective_axis()
            .map_err(GeometryError::from)?
        {
            return Ok(NativeLoopCheck::Unsupported);
        }
    }
    let curves = publish_native_spans(fragments)?;
    for first_index in 0..curves.len() {
        for second_index in first_index + 1..curves.len() {
            let result = curves[first_index]
                .intersect_curve(&curves[second_index])
                .map_err(GeometryError::from)?;
            if !result.blockers().is_empty() {
                return Ok(NativeLoopCheck::Unsupported);
            }
            if !result.overlaps().is_empty() || !result.parameter_components().is_empty() {
                return Ok(NativeLoopCheck::SelfContact);
            }
            for contact in result.contacts() {
                let forward_seam = second_index == first_index + 1
                    && curve_location_is(
                        contact.first(),
                        curves[first_index].parameter_domain().end(),
                    )?
                    && curve_location_is(
                        contact.second(),
                        curves[second_index].parameter_domain().start(),
                    )?;
                let closing_seam = first_index == 0
                    && second_index + 1 == curves.len()
                    && curve_location_is(
                        contact.first(),
                        curves[first_index].parameter_domain().start(),
                    )?
                    && curve_location_is(
                        contact.second(),
                        curves[second_index].parameter_domain().end(),
                    )?;
                if !forward_seam && !closing_seam {
                    return Ok(NativeLoopCheck::SelfContact);
                }
            }
        }
    }
    Ok(NativeLoopCheck::Simple)
}

/// Prove strict radial clearance of a continuous meridian in the (r, z)
/// plane. A positive lower bound suffices. A control hull reaching the
/// axis is inconclusive, so certify the starting side and test the entire
/// curve against an axis segment extending beyond both axial bounds.
/// A complete empty intersection then proves positivity by continuity.
pub(crate) fn positive_radius(curve: &Curve2) -> Result<bool, GeometryError> {
    let bounds = curve.bounds()?;
    if decided_model_order(compare_reals(
        bounds.min_x(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?
    .is_gt()
    {
        return Ok(true);
    }
    let axis_start = CurvePoint2::new(Real::zero(), bounds.min_y() - Real::one());
    if !curve
        .start()
        .compare_coordinate(&axis_start.clone().into(), hypercurve::Axis2::X)?
        .is_gt()
    {
        return Ok(false);
    }
    let axis_end = CurvePoint2::new(Real::zero(), bounds.max_y() + Real::one());
    let axis = Curve2::try_from(LineSeg2::try_new(axis_start, axis_end)?)?;
    let hits = curve.intersect_curve(&axis)?;
    if !hits.is_complete() {
        return Err(GeometryError::UnsupportedIntersection);
    }
    Ok(hits.contacts().is_empty()
        && hits.overlaps().is_empty()
        && hits.parameter_components().is_empty())
}

/// Publish every prepared span in traversal order. Reserve the complete
/// row first. If a curve owner is refused, release the prefix and keep
/// Hypercurve's operation, family and storage diagnosis.
pub(crate) fn publish_native_spans(
    fragments: &[hypercurve::NativeBezierFragment2],
) -> Result<Vec<Curve2>, GeometryError> {
    let mut curves = crate::reservation::reserved_geometry_buffer(fragments.len())?;
    for fragment in fragments {
        curves.push(fragment.clone().into_curve()?);
    }
    Ok(curves)
}
