//! Exact sources behind editable display projections.
//!
//! Source reuse requires the current editor records to match their snapshot.
//! An edit that changes a compared field makes the retained source inapplicable.
//! Serialization exports those finite authoring records; sources stay in memory.

use super::{
    Classification, Curve2, CurveGeometry2, CurvePath2, CurvePrimitive, CurveRegion2,
    CurveRegionLoopRole, FillRule, Polyline, RegionSource, Segment2, Shape, Vertex,
};
use std::sync::Arc;

#[cfg(test)]
mod tests;

#[derive(Clone, Debug, PartialEq)]
/// An exact path or display-only marker tied to one set of finite editor records.
pub(super) struct RetainedPath {
    /// Original connected path, or a projection whose exact path is unavailable.
    source: Option<CurvePath2>,
    /// Ordered finite controls, including the rational weights.
    curves: Vec<CurvePrimitive>,
    /// Ordered legacy vertices with their outgoing bulges.
    vertices: Vec<Vertex>,
    /// Whether the editor joins the last vertex back to the first.
    closed: bool,
}

impl RetainedPath {
    /// Snapshot both editor representations and their closure flag at projection time.
    pub(super) fn new(source: Option<CurvePath2>, display: &Polyline) -> Self {
        Self {
            source,
            curves: display.curve_data.clone(),
            vertices: display.vertex_data.clone(),
            closed: display.is_closed,
        }
    }

    /// Return the saved path or its display-only marker when the records still match.
    /// Changing the hole flag alone changes region semantics and leaves the path intact.
    pub(super) fn source_for(&self, display: &Polyline) -> Option<&Option<CurvePath2>> {
        (self.curves == display.curve_data
            && self.vertices == display.vertex_data
            && self.closed == display.is_closed)
            .then_some(&self.source)
    }
}

#[derive(Clone, Debug)]
/// Region snapshot that preserves exact fill and per-loop source provenance.
pub(super) struct RetainedRegion {
    /// Original filled set, or a display-only marker for an approximate result.
    source: Option<CurveRegion2>,
    /// Material loops in editor order, including any retained paths.
    materials: Vec<Polyline>,
    /// Hole loops compared separately so moving a loop between bins invalidates reuse.
    holes: Vec<Polyline>,
}

impl RetainedRegion {
    /// Save the original region and the two ordered lists displayed for it.
    pub(super) fn new(source: Option<CurveRegion2>, display: &Shape) -> Self {
        Self {
            source,
            materials: display.materials.clone(),
            holes: display.holes.clone(),
        }
    }

    /// Borrow the original region or its display-only marker while both lists match their snapshot.
    pub(super) fn source_for(&self, display: &Shape) -> Option<&Option<CurveRegion2>> {
        (self.materials == display.materials && self.holes == display.holes).then_some(&self.source)
    }
}

impl Polyline {
    /// Borrow the matching exact source. An unmatched snapshot permits fresh
    /// authoring. A matching display-only projection produces an error.
    pub(super) fn retained_path(&self) -> Result<Option<&CurvePath2>, String> {
        self.retained
            .as_ref()
            .and_then(|source| source.source_for(self))
            .map(|source| {
                source.as_ref().ok_or_else(|| {
                    "the projected boundary has no reusable exact path; retain its exact shape"
                        .to_owned()
                })
            })
            .transpose()
    }

    /// Snapshot the current records. The caller supplies the path used to produce
    /// them, or marks the projection as display-only.
    pub(crate) fn retain_path(&mut self, source: Option<CurvePath2>) {
        self.retained = Some(Arc::new(RetainedPath::new(source, self)));
    }
}

impl Shape {
    /// Validate the editor coordinates and reuse the matching region. On a new
    /// or edited shape, admit the paths with their explicit roles and nonzero fill.
    /// Reject roles inferred from sampled winding even if the paths are exact.
    pub fn to_curve_region(&self) -> Result<CurveRegion2, String> {
        self.validate_finite()?;
        match &self.source {
            RegionSource::DisplayWinding => {
                return Err(
                    "sampled winding cannot establish exact material and hole roles".into(),
                );
            }
            RegionSource::Snapshot(snapshot) => {
                if let Some(source) = snapshot.source_for(self) {
                    return source
                        .clone()
                        .ok_or_else(|| "the sampled buffer has no reusable exact region".into());
                }
            }
            RegionSource::Authored => {}
        }
        let mut paths = Vec::with_capacity(self.materials.len() + self.holes.len());
        let mut roles = Vec::with_capacity(paths.capacity());
        for material in &self.materials {
            paths.push(material.to_curve_path()?);
            roles.push(CurveRegionLoopRole::Material);
        }
        for hole in &self.holes {
            paths.push(hole.to_curve_path()?);
            roles.push(CurveRegionLoopRole::Hole);
        }
        let fill_rules = vec![FillRule::NonZero; paths.len()];
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(&paths, &roles, &fill_rules)
            .map_err(|error| error.to_string())
    }

    /// Build editable loops from exact boundary paths where possible, using finite
    /// projections for display when needed. Keep the full region behind the preview.
    /// Empty geometry produces a reusable empty shape. Unresolved projection or
    /// role evidence yields `Ok(None)`. Conversion errors propagate to the UI.
    pub fn from_curve_region(region: &CurveRegion2) -> Result<Option<Self>, String> {
        if region.is_empty() {
            let mut shape = Self::default();
            shape.retain_region(Some(region.clone()));
            return Ok(Some(shape));
        }
        let exact_paths = match crate::geometry::classified(region.boundary_paths())
            .map_err(|error| error.to_string())?
        {
            Classification::Decided(paths) => Some(paths),
            Classification::Uncertain(_) => None,
        };
        let editable = match &exact_paths {
            Some(paths) => match crate::geometry::classified(
                paths
                    .iter()
                    .map(|path| Polyline::from_curve_path(path, true))
                    .collect(),
            )
            .map_err(|error| error.to_string())?
            {
                Classification::Decided(polylines) => Some(polylines),
                Classification::Uncertain(_) => None,
            },
            None => None,
        };
        let polylines = match editable {
            Some(polylines) => polylines,
            None => {
                match crate::geometry::classified(region.project_to_finite_curve_paths())
                    .map_err(|error| error.to_string())?
                {
                    Classification::Decided(paths) => paths
                        .iter()
                        .map(|path| Polyline::from_curve_path(path, true))
                        .collect::<Result<Vec<_>, _>>()
                        .map_err(|error| error.to_string())?,
                    Classification::Uncertain(_) => return Ok(None),
                }
            }
        };
        if polylines.len() != region.boundary_loops().len() {
            return Err("hypercurve returned mismatched region and display loop counts".into());
        }
        if exact_paths
            .as_ref()
            .is_some_and(|paths| paths.len() != polylines.len())
        {
            return Err("hypercurve returned mismatched exact and projected boundary paths".into());
        }
        let roles = match crate::geometry::classified(region.loop_roles())
            .map_err(|error| error.to_string())?
        {
            Classification::Decided(roles) => Some(roles),
            Classification::Uncertain(_) => None,
        };
        let filled_sides = if roles.is_none() {
            match crate::geometry::classified(region.filled_side_is_left())
                .map_err(|error| error.to_string())?
            {
                Classification::Decided(sides) => Some(sides),
                Classification::Uncertain(_) => return Ok(None),
            }
        } else {
            None
        };
        if roles
            .as_ref()
            .is_some_and(|roles| polylines.len() != roles.len())
            || filled_sides
                .as_ref()
                .is_some_and(|sides| polylines.len() != sides.len())
        {
            return Err("hypercurve returned mismatched boundary paths and loop roles".into());
        }

        let mut shape = Self::default();
        for (index, mut polyline) in polylines.into_iter().enumerate() {
            polyline.retain_path(exact_paths.as_ref().map(|paths| paths[index].clone()));
            let role = if let Some(roles) = &roles {
                roles[index]
            } else {
                let side = filled_sides
                    .as_ref()
                    .expect("filled sides accompany projected roles")[index];
                let Some(role) = role_from_material_side(
                    exact_paths.as_ref().map(|paths| &paths[index]),
                    &region.boundary_loops()[index],
                    side,
                )?
                else {
                    return Ok(None);
                };
                role
            };
            match role {
                CurveRegionLoopRole::Material => shape.materials.push(polyline),
                CurveRegionLoopRole::Hole => {
                    polyline.is_hole = true;
                    shape.holes.push(polyline);
                }
            }
        }
        shape.retain_region(Some(region.clone()));
        Ok(Some(shape))
    }

    /// Bind the current loop lists to the region they were projected from, or
    /// mark a sampled result for which the caller has no exact region.
    pub(crate) fn retain_region(&mut self, source: Option<CurveRegion2>) {
        self.source = RegionSource::Snapshot(Arc::new(RetainedRegion::new(source, self)));
    }
}

/// Converts each native segment to the corresponding exact curve and checks
/// nonempty, ordered endpoint connectivity through the general path constructor.
pub(super) fn path_from_segments(segments: &[Segment2]) -> Result<CurvePath2, String> {
    let curves = segments
        .iter()
        .cloned()
        .map(Curve2::try_from)
        .collect::<Result<Vec<_>, _>>()
        .map_err(|error| error.to_string())?;
    CurvePath2::try_new(curves).map_err(|error| error.to_string())
}

/// Copies native lines and arcs in traversal order. A curve with another
/// support or without directly represented geometry requires a general path.
pub(super) fn native_path_segments(path: &CurvePath2) -> Result<Vec<Segment2>, String> {
    path.curves()
        .iter()
        .map(|curve| match curve.geometry() {
            Some(CurveGeometry2::Line(line)) => Ok(Segment2::Line(line.clone())),
            Some(CurveGeometry2::CircularArc(arc)) => Ok(Segment2::Arc(arc.clone())),
            _ => Err(
                "the exact boundary needs curve-path operations; display chords cannot replace it"
                    .into(),
            ),
        })
        .collect()
}

/// Compare the original boundary's traversal with the certified material side.
/// Material occupies the bounded side of an exterior loop and the unbounded
/// side of a hole. An unresolved traversal leaves the role unresolved.
fn role_from_material_side(
    path: Option<&CurvePath2>,
    boundary: &hypercurve::CurveRegionBoundaryLoop2,
    filled_left: bool,
) -> Result<Option<CurveRegionLoopRole>, String> {
    Ok(
        loop_is_counterclockwise(path, || boundary.signed_area())?.map(|ccw| {
            if ccw == filled_left {
                CurveRegionLoopRole::Material
            } else {
                CurveRegionLoopRole::Hole
            }
        }),
    )
}

/// Use the sign of the original signed area when available. If the integral or
/// its bounded sign proof is unavailable, the kernel may still certify a simple
/// path's traversal using winding. Resource and validation errors propagate.
pub(super) fn loop_is_counterclockwise(
    path: Option<&CurvePath2>,
    area: impl FnOnce() -> hypercurve::ExactCurveResult<Option<super::Real>>,
) -> Result<Option<bool>, String> {
    use hypercurve::{CurveLoopOrientation2, PredicatePolicy, RealSign};
    if let Classification::Decided(Some(area)) =
        crate::geometry::classified(area()).map_err(|error| error.to_string())?
    {
        match area
            .certified_sign_until(PredicatePolicy::MAX_REFINEMENT_PRECISION)
            .sign()
        {
            Some(RealSign::Positive) => return Ok(Some(true)),
            Some(RealSign::Negative) => return Ok(Some(false)),
            Some(RealSign::Zero) | None => {}
        }
    }
    let Some(path) = path else {
        return Ok(None);
    };
    match crate::geometry::classified(path.simple_loop_orientation())
        .map_err(|error| error.to_string())?
    {
        Classification::Decided(orientation) => {
            Ok(Some(orientation == CurveLoopOrientation2::Counterclockwise))
        }
        Classification::Uncertain(_) => Ok(None),
    }
}
