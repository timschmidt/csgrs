//! Measure regularized material and hole boundaries under STRICT.
//!
//! The native queries require line or circular arc contours. A filled
//! region containing another can still have positive boundary separation.
//! Preparation validates both operands even at a negative limit or with
//! an empty partner. Unsupported curves and construction failures remain
//! explicit. Valid empty boundaries have no minimum and cannot witness
//! an inclusive threshold. Distances are in board millimeters.
//!
//! Outward boxes schedule candidates without rounding the source.
//! Missing bounds can require every pair. Shared work denial rejects
//! the result even on an otherwise successful shortcut. The finite
//! ring walk exists only for the historical test fixtures.

#[cfg(test)]
mod finite_legacy;
mod native;
#[cfg(test)]
mod native_regressions;

pub(super) use native::{
    PreparedRegionBoundary, compare_metrics, finite_enclosure, minimum_metric,
    point_region_boundary_within, region_boundaries_within, region_boundary_distance,
};

#[cfg(test)]
use crate::geometry::{Coord, LineString, Polygon};

#[cfg(test)]
/// Close a counterclockwise axis-aligned positive-size fixture square at its lower left corner.
fn square(x: f64, y: f64, size: f64) -> Polygon<f64> {
    Polygon::new(
        LineString(vec![
            Coord { x, y },
            Coord { x: x + size, y },
            Coord {
                x: x + size,
                y: y + size,
            },
            Coord { x, y: y + size },
            Coord { x, y },
        ]),
        Vec::new(),
    )
}
