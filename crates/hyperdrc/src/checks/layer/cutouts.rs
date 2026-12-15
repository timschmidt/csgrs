//! Native board contour containment and cutout clearance.
//!
//! Preserve separate authored outlines before their aggregate fill erases
//! nesting. A generated profile contributes its actual boundary, including
//! holes. Each distinct loop defines an enclosed set. Coincident sets count
//! once and proper containment determines the parent relation.
//!
//! The spatial index discards only certified disjoint pairs. Nested inputs
//! can still require quadratic work and ancestor storage. The enclosing
//! STRICT scope rejects shared work denial before publication.

use crate::checks::{
    boundaries_within_for_check, difference_for_check, geometry_result_for_check,
    intersection_for_check, is_empty_for_check, measurements, offset_for_check, record_result,
    review_layers, spatial::NativeRegionSpatialIndex,
};
use crate::geometry::{SourceGridFacts, axis_aligned_rectangle};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};
use hypercurve::{Aabb2, CurveRegion2, FillRule};

/// Rule used for subject and cutout findings, including geometry failures.
const CLEARANCE: &str = "board-outline-cutout-clearance";
/// Rule used for grouped outline containment markers.
const NESTING: &str = "board-outline-nesting-readiness";

/// A single closed outline, considered filled independently of its winding.
struct Boundary {
    /// The exact region enclosed by this contour, before island subtraction.
    fill: PcbRegion,
    /// Optional proof that containment reduces to two opposite corners.
    rectangle: Option<Aabb2>,
    /// Source-order indices of all distinct strict supersets.
    ancestors: Vec<usize>,
    /// A previous contour encloses exactly the same set.
    repeated: bool,
}

impl Boundary {
    /// Keep a certified single loop and its source label for later operations.
    fn new(native: CurveRegion2, name: &str) -> Self {
        let rectangle = axis_aligned_rectangle(&native);
        Self {
            fill: PcbRegion::new(native, Some(super::metadata(name))),
            rectangle,
            ancestors: Vec::new(),
            repeated: false,
        }
    }

    /// Closed containment includes equality. For nonempty regular closed
    /// regions an empty regularized remainder proves set inclusion. A failed
    /// rectangular proof leaves the general native predicate available.
    fn covers(&self, other: &Self, check: &str, layers: &[&str]) -> Result<bool, Box<Violation>> {
        if let (Some(a), Some(b)) = (&self.rectangle, &other.rectangle)
            && let (Ok(lo), Ok(hi)) = (a.contains_point(b.min()), a.contains_point(b.max()))
        {
            return Ok(lo && hi);
        }
        let names = || layers.iter().map(|s| (*s).to_owned()).collect();
        let remainder = difference_for_check(&other.fill, &self.fill, check, names())?;
        is_empty_for_check(&remainder, check, names())
    }
}

/// Split normalized profiles only where necessary. Refill each selected
/// boundary path independently under parity so a clockwise hole supplies
/// the enclosed window. No finite projection participates in this step.
fn boundaries(outline: &PcbRegion, name: &str) -> Result<Vec<Boundary>, PcbGeometryUncertainty> {
    let mut result = Vec::new();
    for source in outline.native_profiles()? {
        let owner = source.region(name);
        let native = owner.regularized_geometry("outline-boundary")?;
        if native.is_empty() {
            continue;
        }
        if native.boundary_loops().len() == 1 {
            result.push(Boundary::new(native, name));
            continue;
        }
        let failure = |error| owner.geometry_uncertainty("outline-boundary", error);
        for path in native.boundary_paths().map_err(failure)? {
            let region = CurveRegion2::try_from_boundary_paths(
                std::slice::from_ref(&path),
                FillRule::EvenOdd,
            )
            .map_err(failure)?;
            result.push(Boundary::new(region, name));
        }
    }
    Ok(result)
}

/// Compare both inclusions before assigning depth. Keep the first
/// occurrence of each set. Drop earlier references to later duplicates
/// only after all candidate pairs have been visited.
fn classify(contours: &mut [Boundary], check: &str, layers: &[&str]) -> Result<(), Box<Violation>> {
    let zero = Scalar::zero();
    let index = NativeRegionSpatialIndex::new(contours.iter().map(|c| &c.fill), &zero);
    for i in 0..contours.len() {
        if contours[i].repeated {
            continue;
        }
        for j in index.later_candidates_near(i, &zero) {
            if contours[j].repeated {
                continue;
            }
            let a = &contours[i];
            let b = &contours[j];
            match (a.covers(b, check, layers)?, b.covers(a, check, layers)?) {
                (true, true) => contours[j].repeated = true,
                (true, false) => contours[j].ancestors.push(i),
                (false, true) => contours[i].ancestors.push(j),
                (false, false) => {}
            }
        }
    }
    let repeated: Vec<_> = contours.iter().map(|c| c.repeated).collect();
    for c in contours {
        c.ancestors.retain(|&i| !repeated[i]);
    }
    Ok(())
}

/// For a chain of k containers, exactly one has k−1 ancestors.
/// Incomparable immediate owners cannot determine a unique material
/// side by nesting depth. Refuse that outline before emitting cutouts.
fn children(contours: &[Boundary], name: &str) -> Result<Vec<Vec<usize>>, PcbGeometryUncertainty> {
    let mut children = vec![Vec::new(); contours.len()];
    for (i, c) in contours.iter().enumerate() {
        if c.repeated || c.ancestors.is_empty() {
            continue;
        }
        let parent = c
            .ancestors
            .iter()
            .copied()
            .find(|&a| contours[a].ancestors.len() + 1 == c.ancestors.len())
            .ok_or_else(|| {
                crate::operations::failure(
                    "outline-nesting",
                    Some(name),
                    "nested contour has no unique innermost enclosing contour",
                )
            })?;
        children[parent].push(i);
    }
    Ok(children)
}

/// Flag each distinct nested contour, including explicit holes and
/// material islands. A proper subset can share part of its boundary
/// with the parent. Partial overlap and exact repetition alone are clear.
/// Markers are display box centers and need not be interior points.
/// Different contours can legitimately have the same marker.
pub fn board_outline_nesting_readiness(layer_name: &str, outline: &PcbRegion) -> Vec<Violation> {
    board_outline_nesting_readiness_with_grid(
        layer_name,
        outline,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [`board_outline_nesting_readiness`] to native coordinates.
/// The grid argument describes the input boundary and does not snap
/// or rescale geometry. A failed containment proof blocks the grouping.
/// A failed marker records uncertainty alongside other nested contours.
pub fn board_outline_nesting_readiness_with_grid(
    layer_name: &str,
    outline: &PcbRegion,
    _grid: SourceGridFacts,
) -> Vec<Violation> {
    let layers = [layer_name];
    review_layers(NESTING, &layers, |findings| {
        let mut contours = boundaries(outline, layer_name)?;
        if record_result(findings, classify(&mut contours, NESTING, &layers)).is_none() {
            return Ok(());
        }
        let mut locations = Vec::new();
        for c in contours
            .iter()
            .filter(|c| !c.repeated && !c.ancestors.is_empty())
        {
            let marker = c.fill.try_native_bounds().and_then(|bounds| {
                let bounds = bounds.ok_or_else(|| {
                    crate::operations::failure(
                        "outline-marker",
                        Some(layer_name),
                        "missing nonempty contour bounds",
                    )
                })?;
                measurements::report_point(&measurements::bounds_center(&bounds))
            });
            if let Some(point) = geometry_result_for_check(marker, NESTING, &layers, findings) {
                locations.push(point);
            }
        }
        if !locations.is_empty() {
            findings.push(Violation::new(
                NESTING,
                Severity::Warning,
                vec![layer_name.to_owned()],
                None,
                Vec::new(),
                locations,
                Some("board outline contains nested contour geometry".to_string()),
            ));
        }
        Ok(())
    })
}

/// Warn once per nested window intruded on by subject material.
///
/// Top-level contours describe board exteriors. Each distinct level
/// alternates between window and material, independent of traversal.
/// Subtract immediate islands before applying the clearance. Overlapping
/// siblings remain separate reviews. Ambiguous parentage is uncertainty.
///
/// A positive clearance expands each window with round joins. At zero
/// use the window itself. A negative value tests unexpanded intrusion
/// alone. Report each connected intersection above `min_area`. Without
/// such a shape, a nonnegative clearance still warns on an inclusive
/// native boundary gap within that distance. This fallback needs exact
/// line or circular arc boundaries.
///
/// With multiple windows or no report polygons, `island_index` records
/// the zero-based contour index. This distinguishes findings when two
/// expanded windows clip exactly the same subject material.
pub fn board_outline_cutout_clearance(
    subject_name: &str,
    subject: &PcbRegion,
    outline_name: &str,
    outline: &PcbRegion,
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    board_outline_cutout_clearance_with_grid(
        subject_name,
        subject,
        outline_name,
        outline,
        clearance,
        min_area,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Apply [`board_outline_cutout_clearance`] without re-quantizing the
/// native inputs to the supplied grid. Validate both sources before
/// empty exits. Required topology and shared budget failures block the
/// batch. A failed local operation or projection leaves independent
/// findings visible. Only qualifying shapes need finite coordinates.
pub fn board_outline_cutout_clearance_with_grid(
    subject_name: &str,
    subject: &PcbRegion,
    outline_name: &str,
    outline: &PcbRegion,
    clearance: &Scalar,
    min_area: &Scalar,
    _grid: SourceGridFacts,
) -> Vec<Violation> {
    let layers = [subject_name, outline_name];
    review_layers(CLEARANCE, &layers, |findings| {
        let empty = subject.try_is_empty()?;
        let mut contours = boundaries(outline, outline_name)?;
        if empty || contours.len() < 2 {
            return Ok(());
        }
        if record_result(findings, classify(&mut contours, CLEARANCE, &layers)).is_none() {
            return Ok(());
        }
        let children = children(&contours, outline_name)?;
        let windows = contours
            .iter()
            .enumerate()
            .filter(|(_, c)| !c.repeated && c.ancestors.len() % 2 == 1);
        let window_count = windows.clone().count();
        if window_count == 0 {
            return Ok(());
        }
        let order = crate::scalar::try_compare(clearance, &Scalar::zero())?;
        for (i, c) in windows {
            let names = || layers.map(str::to_owned).into();
            let mut cutout = c.fill.clone();
            let clipped = (|| {
                for &child in &children[i] {
                    cutout =
                        difference_for_check(&cutout, &contours[child].fill, CLEARANCE, names())?;
                }
                let band = if order.is_gt() {
                    offset_for_check(&cutout, clearance.clone(), CLEARANCE, names())?
                } else {
                    cutout.clone()
                };
                intersection_for_check(subject, &band, CLEARANCE, names())
            })();
            let Some(intrusion) = record_result(findings, clipped) else {
                continue;
            };
            let before = findings.len();
            let shapes = super::material_shapes(
                &intrusion,
                subject_name,
                min_area,
                CLEARANCE,
                &layers,
                findings,
            );
            if shapes.is_empty()
                && (findings.len() != before
                    || order.is_lt()
                    || boundaries_within_for_check(
                        subject, &cutout, clearance, CLEARANCE, &layers, findings,
                    ) != Some(true))
            {
                continue;
            }
            let message = format!(
                "subject geometry touches or intrudes into a nested board contour (cutout) with clearance {clearance}"
            );
            findings.push(Violation::new(
                CLEARANCE,
                Severity::Warning,
                names(),
                (window_count > 1 || shapes.is_empty()).then_some(i),
                shapes,
                Vec::new(),
                Some(message),
            ));
        }
        Ok(())
    })
}
