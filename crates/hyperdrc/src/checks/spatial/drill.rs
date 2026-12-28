//! Native circle envelopes shared by drills and fixture probes.

use crate::Scalar;
use crate::geometry::{Coord, Rect};
use crate::kicad::DrillFeature;

use super::{Candidates, envelope::EnvelopeSpatialIndex};
use crate::PcbGeometryUncertainty;

/// Each circle retains its original source index. Missing or invalid diameters
/// remain unindexed candidates; callers decide their required-field semantics.
/// Unknown, unrepresentable and oversized circle envelopes use the shared
/// fallback while retaining the original diameter.
pub(in crate::checks) struct NativeCircleSpatialIndex {
    /// Shared box index including entries with absent or undecided diameters.
    envelopes: EnvelopeSpatialIndex,
}

impl NativeCircleSpatialIndex {
    /// Keep one slot per input. The nominal spacing sizes the grid without limiting later queries.
    pub(in crate::checks) fn new<'a>(
        circles: impl IntoIterator<Item = (&'a [Scalar; 2], Option<&'a Scalar>)>,
        nominal_spacing: &Scalar,
    ) -> Result<Self, PcbGeometryUncertainty> {
        Ok(Self {
            envelopes: EnvelopeSpatialIndex::new(
                crate::operations::collect_buffer(
                    circles.into_iter().map(|(center, diameter)| {
                        diameter.and_then(|diameter| circle_enclosure(center, diameter))
                    }),
                    "spatial-bounds",
                    None,
                )?,
                super::native_radius_upper(nominal_spacing),
            )?,
        })
    }

    /// Count occupied grid cells for trace output.
    pub(in crate::checks) fn bucket_count(&self) -> usize {
        self.envelopes.bucket_count()
    }

    /// Search from a valid source index and retain only later positions.
    /// An unavailable finite spacing bound disables grid rejection.
    pub(in crate::checks) fn later_candidates_within_spacing(
        &self,
        index: usize,
        spacing: &Scalar,
    ) -> Candidates {
        let mut hits = self
            .envelopes
            .near_index(index, super::native_radius_upper(spacing))?;
        hits.retain(|&other| other > index);
        Ok(hits)
    }
}

/// Check a nonnegative diameter and enclose all four native disk extrema.
/// A missing certificate or exhausted budget leaves the disk unindexed.
fn circle_enclosure(center: &[Scalar; 2], diameter: &Scalar) -> Option<Rect<f64>> {
    crate::operations::evaluate("drill-bound-enclosure", None, || {
        let radius = crate::checks::measurements::drill_radius(diameter)?;
        let [x, y] = center;
        let bounds = [x - &radius, y - &radius, x + &radius, y + &radius];
        let [Some(x0), Some(y0), Some(x1), Some(y1)] =
            bounds.each_ref().map(crate::projection::finite_enclosure)
        else {
            return Ok(None);
        };
        Ok(Some(Rect::new(
            Coord { x: x0[0], y: y0[0] },
            Coord { x: x1[1], y: y1[1] },
        )))
    })
    .ok()
    .flatten()
}

/// Drill-specific view of the native circle scheduler for signed edge-gap checks.
pub(in crate::checks) struct DrillSpatialIndex(
    /// Circle grid with one position for every supplied drill.
    NativeCircleSpatialIndex,
);

impl DrillSpatialIndex {
    /// Schedule all drills in their input order using their authored diameters.
    pub(in crate::checks) fn new(
        drills: &[DrillFeature],
        nominal_spacing: &Scalar,
    ) -> Result<Self, PcbGeometryUncertainty> {
        Ok(Self(NativeCircleSpatialIndex::new(
            drills
                .iter()
                .map(|drill| (&drill.location, Some(&drill.diameter))),
            nominal_spacing,
        )?))
    }
    /// Count occupied circle buckets, excluding unknown boxes.
    pub(in crate::checks) fn bucket_count(&self) -> usize {
        self.0.bucket_count()
    }
    /// Return possible later neighbors of this drill in ascending index order.
    pub(in crate::checks) fn later_candidates_within_spacing(
        &self,
        index: usize,
        spacing: &Scalar,
    ) -> Candidates {
        self.0.later_candidates_within_spacing(index, spacing)
    }
}
