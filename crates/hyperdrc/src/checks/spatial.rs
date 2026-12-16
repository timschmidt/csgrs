//! Small spatial indexes shared by readiness checks.
//!
//! These indexes are broad-phase filters only: callers must still run their
//! exact CSG or distance predicate on every returned candidate. The design is
//! intentionally simple and deterministic because readiness reports are easier
//! to review when candidate ordering is stable across platforms and runs.

mod drill;
mod envelope;

pub(super) use drill::{DrillSpatialIndex, NativeCircleSpatialIndex};

use std::collections::HashMap;

#[cfg(test)]
use crate::geometry::Polygon;
use crate::geometry::Rect;
use crate::kicad::CopperFeature;

/// Minimum positive grid stride. This affects scheduling only and never merges geometry.
const SPATIAL_GRID_EPSILON: f64 = 1.0e-9;

/// Layer-aware grid index over parsed KiCad copper features.
///
/// This compatibility grid buckets projected feature anchors. Feature
/// queries inflate distances by estimated spans about those anchors.
/// A missing span disables rejection. The grid cannot recover precision
/// lost in a caller's finite query center or distance. For native point
/// queries against shapes, use [`NativeRegionSpatialIndex`] and decide
/// retained pairs with the required geometric predicate.
pub(super) struct CopperSpatialIndex<'a> {
    /// Borrowed source order, retained even when an anchor cannot be bucketed.
    features: &'a [&'a CopperFeature],
    /// Cell contents partitioned by exact layer name for local searches.
    buckets_by_layer: HashMap<String, HashMap<(i64, i64), Vec<usize>>>,
    /// Source indices keyed by cell without a layer restriction.
    all_layer_buckets: HashMap<(i64, i64), Vec<usize>>,
    /// Stride chosen from the radius hint, span estimate and positive floor.
    cell_size: f64,
    /// Largest estimated diameter about an anchor. Missing data disables culling.
    maximum_span: Option<f64>,
}

impl<'a> CopperSpatialIndex<'a> {
    /// Build an index with a nominal query radius.
    pub(super) fn new(features: &'a [&'a CopperFeature], nominal_radius: f64) -> Self {
        let maximum_span = features
            .iter()
            .map(|feature| feature_span(feature))
            .try_fold(0.0_f64, |maximum, span| span.map(|span| maximum.max(span)));
        let cell_size = nominal_radius
            .max(maximum_span.unwrap_or(1.0))
            .max(SPATIAL_GRID_EPSILON);
        let mut buckets_by_layer: HashMap<String, HashMap<(i64, i64), Vec<usize>>> = HashMap::new();
        let mut all_layer_buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();

        for (index, feature) in features.iter().enumerate() {
            let Some(location) = feature.location_f64_compatibility() else {
                continue;
            };
            let (bucket_x, bucket_y) = center_bucket_key(location, cell_size);
            buckets_by_layer
                .entry(feature.layer.clone())
                .or_default()
                .entry((bucket_x, bucket_y))
                .or_default()
                .push(index);
            all_layer_buckets
                .entry((bucket_x, bucket_y))
                .or_default()
                .push(index);
        }

        Self {
            features,
            buckets_by_layer,
            all_layer_buckets,
            cell_size,
            maximum_span,
        }
    }

    /// Number of populated grid buckets, useful for trace diagnostics.
    pub(super) fn bucket_count(&self) -> usize {
        self.buckets_by_layer.values().map(HashMap::len).sum()
    }

    /// Return same-layer candidate features near the queried feature.
    pub(super) fn same_layer_near_feature(
        &self,
        feature: &CopperFeature,
        radius: f64,
    ) -> Vec<usize> {
        let Some(((span, maximum), location)) = feature_span(feature)
            .zip(self.maximum_span)
            .zip(feature.location_f64_compatibility())
        else {
            return self
                .features
                .iter()
                .enumerate()
                .filter_map(|(index, other)| (other.layer == feature.layer).then_some(index))
                .collect();
        };
        let query_radius = (radius + span / 2.0 + maximum / 2.0).next_up();
        self.near_center_on_layer(location, &feature.layer, query_radius)
    }

    /// Return candidate features on any layer near the queried feature.
    ///
    /// This supports checks such as reference-plane review, where signal copper
    /// on one layer is intentionally compared with ground copper on another
    /// layer. It is still only a conservative broad phase; callers must run
    /// exact CSG or distance predicates on returned candidates.
    pub(super) fn all_layers_near_feature(
        &self,
        feature: &CopperFeature,
        radius: f64,
    ) -> Vec<usize> {
        let Some(((span, maximum), location)) = feature_span(feature)
            .zip(self.maximum_span)
            .zip(feature.location_f64_compatibility())
        else {
            return (0..self.features.len()).collect();
        };
        let query_radius = (radius + span / 2.0 + maximum / 2.0).next_up();
        self.near_center_all_layers(location, query_radius)
    }

    /// Return same-layer candidate centers within a circle.
    ///
    /// This preserves checks that intentionally reason about parsed locations
    /// rather than copper outlines, such as looking for a ground-stitching via
    /// near an RF feed.
    #[cfg(test)]
    pub(super) fn same_layer_centers_within(
        &self,
        center: [f64; 2],
        layer: &str,
        radius: f64,
    ) -> Vec<usize> {
        let radius_squared = radius * radius;
        self.near_center_on_layer(center, layer, radius)
            .into_iter()
            .filter(|&index| {
                let candidate = self.features[index];
                let Some(location) = candidate.location_f64_compatibility() else {
                    return true;
                };
                let dx = location[0] - center[0];
                let dy = location[1] - center[1];
                dx * dx + dy * dy <= radius_squared
            })
            .collect()
    }

    /// Search the combined buckets, returning every index if any span was unavailable.
    fn near_center_all_layers(&self, center: [f64; 2], radius: f64) -> Vec<usize> {
        if self.maximum_span.is_none() {
            return (0..self.features.len()).collect();
        }
        candidate_centers_within(&self.all_layer_buckets, self.cell_size, center, radius)
    }

    /// Limit the grid search or complete fallback scan to one layer name.
    fn near_center_on_layer(&self, center: [f64; 2], layer: &str, radius: f64) -> Vec<usize> {
        if self.maximum_span.is_none() {
            return self
                .features
                .iter()
                .enumerate()
                .filter_map(|(index, other)| (other.layer == layer).then_some(index))
                .collect();
        }
        let Some(buckets) = self.buckets_by_layer.get(layer) else {
            return Vec::new();
        };
        candidate_centers_within(buckets, self.cell_size, center, radius)
    }
}

/// Grid over certified native polygon enclosures. Unknown or oversized boxes
/// retain candidates; exact narrow predicates remain the caller's responsibility.
pub(super) struct LayerPolygonSpatialIndex {
    /// Native polygon boxes and unindexed fallback positions.
    envelopes: envelope::EnvelopeSpatialIndex,
}

impl LayerPolygonSpatialIndex {
    /// Schedule source profiles for zero-distance overlap review. Reuse
    /// the native enclosure builder without requiring projected polygons.
    pub(super) fn from_profiles(
        profiles: &[crate::projection::NativeProfile<'_>],
        name: &str,
    ) -> Self {
        Self {
            envelopes: NativeRegionSpatialIndex::from_profiles(
                profiles,
                name,
                &crate::Scalar::zero(),
            )
            .envelopes,
        }
    }

    /// Build one entry per test polygon. Missing bounds never shift indices.
    #[cfg(test)]
    pub(super) fn new(polygons: &[Polygon<f64>], nominal_radius: f64) -> Self {
        Self {
            envelopes: envelope::EnvelopeSpatialIndex::new(
                polygons.iter().map(Polygon::conservative_bounds).collect(),
                nominal_radius,
            ),
        }
    }
    /// Count occupied cells for diagnostics, excluding the fallback list.
    pub(super) fn bucket_count(&self) -> usize {
        self.envelopes.bucket_count()
    }
    /// Search around a valid input index, excluding the query polygon itself.
    pub(super) fn candidates_near(&self, polygon_index: usize, radius: f64) -> Vec<usize> {
        self.envelopes
            .near_index(polygon_index, radius)
            .into_iter()
            .filter(|&index| index != polygon_index)
            .collect()
    }
    /// Exercise external queries against the enclosure grid, including
    /// the all-candidate fallback for a missing query box.
    #[cfg(test)]
    pub(super) fn candidates_near_polygon(
        &self,
        polygon: &Polygon<f64>,
        radius: f64,
    ) -> Vec<usize> {
        self.envelopes
            .near_enclosure(polygon.conservative_bounds(), radius)
    }
    /// Restrict the ordinary search to larger indices so each pair is scheduled once.
    pub(super) fn later_candidates_near(&self, polygon_index: usize, radius: f64) -> Vec<usize> {
        self.candidates_near(polygon_index, radius)
            .into_iter()
            .filter(|&index| index > polygon_index)
            .collect()
    }
}

/// Native point candidates with a default search radius. Coordinates and radius
/// use certified outward enclosures only; unavailable projections retain all
/// relevant pairs. No report coordinate can exclude a native point.
pub(super) struct NativePointSpatialIndex {
    /// Outward point boxes in source order, including unknown positions.
    envelopes: envelope::EnvelopeSpatialIndex,
    /// Default nonnegative upper distance, infinite when no finite bound is available.
    radius: f64,
}

/// Candidate regions scheduled by certified native shape enclosures. Authored
/// anchors can optionally enlarge the indexed shape boxes. A missing
/// enclosure keeps the candidate for the required geometric predicate.
pub(super) struct NativeRegionSpatialIndex {
    /// Grid keyed by the enclosures selected at construction.
    envelopes: envelope::EnvelopeSpatialIndex,
}

impl NativeRegionSpatialIndex {
    /// Index source profiles without creating a report or cloning the
    /// layer. A missing enclosure leaves the original position eligible.
    pub(super) fn from_profiles(
        parts: &[crate::projection::NativeProfile<'_>],
        name: &str,
        radius: &crate::Scalar,
    ) -> Self {
        Self::from_enclosures(
            parts.iter().map(|part| part.enclosure(name)).collect(),
            radius,
        )
    }

    /// Index validated native boxes in source order. The nominal radius
    /// sets cell size and does not restrict later query distances.
    pub(super) fn new<'a>(
        regions: impl IntoIterator<Item = &'a crate::PcbRegion>,
        radius: &crate::Scalar,
    ) -> Self {
        Self::from_enclosures(
            regions
                .into_iter()
                .map(crate::PcbRegion::conservative_bounds)
                .collect(),
            radius,
        )
    }

    /// Reuse outward native enclosures in the caller's chosen order. A missing
    /// box keeps its original position and remains eligible for every query.
    pub(super) fn from_enclosures(bounds: Vec<Option<Rect<f64>>>, radius: &crate::Scalar) -> Self {
        Self {
            envelopes: envelope::EnvelopeSpatialIndex::new(bounds, native_radius_upper(radius)),
        }
    }

    /// Also enclose authored feature anchors for rules that accept
    /// either an interior center or copper contact. A detached anchor
    /// can enlarge a shape box. Missing either enclosure keeps that
    /// feature eligible on every query.
    pub(super) fn including_anchors(features: &[&CopperFeature], radius: &crate::Scalar) -> Self {
        let bounds = features
            .iter()
            .map(|f| {
                let region = f.region.conservative_bounds()?;
                let anchor = native_point_enclosure(&f.location)?;
                Some(Rect::new(
                    crate::geometry::Coord {
                        x: region.min().x.min(anchor.min().x),
                        y: region.min().y.min(anchor.min().y),
                    },
                    crate::geometry::Coord {
                        x: region.max().x.max(anchor.max().x),
                        y: region.max().y.max(anchor.max().y),
                    },
                ))
            })
            .collect();
        Self::from_enclosures(bounds, radius)
    }

    /// Count occupied grid cells for diagnostic logging.
    pub(super) fn bucket_count(&self) -> usize {
        self.envelopes.bucket_count()
    }

    /// Schedule a native region query, retaining all candidates when
    /// no finite enclosure of the region or radius is available.
    pub(super) fn candidates_near(
        &self,
        region: &crate::PcbRegion,
        radius: &crate::Scalar,
    ) -> Vec<usize> {
        self.envelopes
            .near_enclosure(region.conservative_bounds(), native_radius_upper(radius))
    }

    /// Refine even an oversized grid query by testing closed axis
    /// intervals. Keep unknown bounds and exact contact for native review.
    pub(super) fn candidates_near_by_axis(
        &self,
        region: &crate::PcbRegion,
        radius: &crate::Scalar,
    ) -> Vec<usize> {
        self.envelopes
            .near_enclosure_by_axis(region.conservative_bounds(), native_radius_upper(radius))
    }

    /// Query native shape enclosures around an authored point without building
    /// or projecting a circle. Reject certified axis gaps even inside a
    /// shared grid cell. Exact region predicates decide membership.
    pub(super) fn candidates_near_point(
        &self,
        point: &[crate::Scalar; 2],
        radius: &crate::Scalar,
    ) -> Vec<usize> {
        self.envelopes
            .near_enclosure_by_axis(native_point_enclosure(point), native_radius_upper(radius))
    }

    /// Enclose one shared radius for the entire profile walk. Each
    /// neighborhood excludes its own index but retains coincident peers.
    pub(super) fn neighborhoods(
        &self,
        radius: &crate::Scalar,
    ) -> impl Iterator<Item = (usize, Vec<usize>)> {
        self.neighborhoods_where(radius, |_| true)
    }

    /// Restrict which sources initiate searches without restricting their
    /// neighbors. Both indexes refer to the original order. Unknown bounds
    /// keep candidates eligible and the source itself is always excluded.
    pub(super) fn neighborhoods_where(
        &self,
        radius: &crate::Scalar,
        select: impl Fn(usize) -> bool,
    ) -> impl Iterator<Item = (usize, Vec<usize>)> {
        self.envelopes
            .neighborhoods(native_radius_upper(radius), select)
    }

    /// Schedule each unordered pair once, using an outward radius and
    /// axis separation to reject disjoint closed neighborhoods.
    pub(super) fn later_candidates_near(&self, index: usize, radius: &crate::Scalar) -> Vec<usize> {
        self.envelopes
            .later_candidates_near(index, native_radius_upper(radius))
    }
}

impl NativePointSpatialIndex {
    /// Enclose native points once. Use the outward radius for grid sizing and default queries.
    pub(super) fn new<'a>(
        points: impl IntoIterator<Item = &'a [crate::Scalar; 2]>,
        radius: &crate::Scalar,
    ) -> Self {
        let radius = native_radius_upper(radius);
        let envelopes = envelope::EnvelopeSpatialIndex::new(
            points.into_iter().map(native_point_enclosure).collect(),
            radius,
        );
        Self { envelopes, radius }
    }
    /// Count occupied point cells, excluding unindexed entries.
    pub(super) fn bucket_count(&self) -> usize {
        self.envelopes.bucket_count()
    }
    /// Query the closed default neighborhood with possible false positives.
    pub(super) fn candidates_near(&self, point: &[crate::Scalar; 2]) -> Vec<usize> {
        self.envelopes
            .near_enclosure(native_point_enclosure(point), self.radius)
    }
    /// Override the query radius without rebuilding the point enclosures.
    /// The constructor radius affects cell sizing, not candidate completeness.
    pub(super) fn candidates_near_with_radius(
        &self,
        point: &[crate::Scalar; 2],
        radius: &crate::Scalar,
    ) -> Vec<usize> {
        self.envelopes
            .near_enclosure(native_point_enclosure(point), native_radius_upper(radius))
    }
    /// Keep larger source indices near a valid input position at the default radius.
    pub(super) fn later_candidates_near(&self, index: usize) -> Vec<usize> {
        self.envelopes
            .near_index(index, self.radius)
            .into_iter()
            .filter(|&other| other > index)
            .collect()
    }
}

/// Use a certified nonnegative scheduling radius, or infinity to disable
/// finite culling on an unresolved, oversized or denied conversion.
pub(super) fn native_radius_upper(radius: &crate::Scalar) -> f64 {
    crate::operations::evaluate("point-radius-enclosure", None, || {
        Ok(crate::projection::finite_enclosure(radius))
    })
    .ok()
    .flatten()
    .map_or(f64::INFINITY, |bounds| bounds[1].max(0.0))
}

/// Enclose both native coordinates outward under STRICT. A denied or
/// unrepresentable coordinate leaves the entire point unindexed.
fn native_point_enclosure(point: &[crate::Scalar; 2]) -> Option<Rect<f64>> {
    crate::operations::evaluate("point-bound-enclosure", None, || {
        Ok(crate::projection::finite_enclosure(&point[0])
            .zip(crate::projection::finite_enclosure(&point[1]))
            .map(|(x, y)| {
                Rect::new(
                    crate::geometry::Coord { x: x[0], y: y[0] },
                    crate::geometry::Coord { x: x[1], y: y[1] },
                )
            }))
    })
    .ok()
    .flatten()
}

/// Map the projected anchor to its two grid coordinates using a common stride.
fn center_bucket_key(location: [f64; 2], cell_size: f64) -> (i64, i64) {
    (
        bucket_coordinate(location[0], cell_size),
        bucket_coordinate(location[1], cell_size),
    )
}

/// Visit the inclusive bucket rectangle around a supplied center and radius.
/// For nonfinite input or more than 16 cells per occupied bucket, return
/// all bucketed indices. Sort and deduplicate in source order either way.
/// Callers must supply a nonnegative radius covering projection error.
fn candidate_centers_within(
    buckets: &HashMap<(i64, i64), Vec<usize>>,
    cell_size: f64,
    center: [f64; 2],
    radius: f64,
) -> Vec<usize> {
    let min_x = bucket_coordinate(center[0] - radius, cell_size);
    let max_x = bucket_coordinate(center[0] + radius, cell_size);
    let min_y = bucket_coordinate(center[1] - radius, cell_size);
    let max_y = bucket_coordinate(center[1] + radius, cell_size);
    let x_count = i128::from(max_x) - i128::from(min_x) + 1;
    let y_count = i128::from(max_y) - i128::from(min_y) + 1;
    if !radius.is_finite()
        || !center.into_iter().all(f64::is_finite)
        || x_count.saturating_mul(y_count) > (buckets.len().max(1) as i128) * 16
    {
        let mut all = buckets.values().flatten().copied().collect::<Vec<_>>();
        all.sort_unstable();
        all.dedup();
        return all;
    }
    let mut candidates = Vec::new();

    for x in min_x..=max_x {
        for y in min_y..=max_y {
            if let Some(bucket) = buckets.get(&(x, y)) {
                candidates.extend(bucket.iter().copied());
            }
        }
    }

    candidates.sort_unstable();
    candidates.dedup();
    candidates
}

/// Floor the scaled coordinate, saturating to the signed grid range on overflow.
fn bucket_coordinate(value: f64, cell_size: f64) -> i64 {
    (value / cell_size).floor() as i64
}

/// Estimate twice the farthest corner distance from the projected feature
/// anchor. Use outward steps on coordinate gaps and the finite hypotenuse.
/// Unavailable native bounds, anchor or span disable the grid shortcut.
pub(super) fn feature_span(feature: &CopperFeature) -> Option<f64> {
    let bounds = feature.region.conservative_bounds()?;
    let center = feature.location_f64_compatibility()?;
    // Cover the entire native envelope around the authored anchor, which need
    // not coincide with the geometric center (for example, custom artwork).
    let dx = (bounds.max().x - center[0])
        .abs()
        .max((bounds.min().x - center[0]).abs())
        .next_up();
    let dy = (bounds.max().y - center[1])
        .abs()
        .max((bounds.min().y - center[1]).abs())
        .next_up();
    let span = (2.0 * dx.hypot(dy).next_up()).next_up();
    span.is_finite().then_some(span)
}

/// Layer filtering, stable enumeration and native enclosure scheduling.
#[cfg(test)]
mod tests {
    use crate::LayerMetadata;
    use crate::geometry::{line_polygon, polygons_to_profile, rect_polygon};
    use crate::kicad::{CopperFeature, CopperKind, DrillFeature};

    use super::{
        CopperSpatialIndex, DrillSpatialIndex, LayerPolygonSpatialIndex, NativePointSpatialIndex,
    };

    /// Retain the near endpoint of a long trace but exclude back-layer copper.
    #[test]
    fn same_layer_near_feature_keeps_large_remote_centers_reachable() {
        let antenna = copper_line("ANT", "F.Cu", [-5.0, 0.0], [5.0, 0.0], 0.10);
        let nearby_large = copper_line("GPIO", "F.Cu", [5.45, 0.0], [15.45, 0.0], 0.10);
        let other_layer = copper_line("GPIO", "B.Cu", [5.45, 0.0], [15.45, 0.0], 0.10);
        let features = vec![&antenna, &nearby_large, &other_layer];
        let index = CopperSpatialIndex::new(&features, 0.25);

        let candidates = index.same_layer_near_feature(&antenna, 0.50);

        assert!(candidates.contains(&1));
        assert!(!candidates.contains(&2));
    }

    /// Keep the overlapping pad at zero clearance and cull the distant pad.
    #[test]
    fn zero_radius_copper_index_uses_feature_span_sized_cells() {
        let via = copper_line("GND", "F.Cu", [0.0, 0.0], [0.1, 0.0], 0.10);
        let pad = copper_line("GND", "F.Cu", [0.0, 0.0], [0.6, 0.0], 0.60);
        let far = copper_line("GND", "F.Cu", [100.0, 0.0], [100.6, 0.0], 0.60);
        let features = vec![&pad, &far];
        let index = CopperSpatialIndex::new(&features, 0.0);

        let candidates = index.same_layer_near_feature(&via, 0.0);

        assert_eq!(candidates, vec![0]);
    }

    /// Filter same-layer anchors by the finite test radius after bucket lookup.
    #[test]
    fn same_layer_centers_within_filters_by_center_distance() {
        let rf = copper_line("RF", "F.Cu", [0.0, 0.0], [1.0, 0.0], 0.10);
        let ground = copper_line("GND", "F.Cu", [0.3, 0.0], [0.4, 0.0], 0.10);
        let far_ground = copper_line("GND", "F.Cu", [2.0, 0.0], [2.1, 0.0], 0.10);
        let features = vec![&ground, &far_ground];
        let index = CopperSpatialIndex::new(&features, 0.50);

        let candidates =
            index.same_layer_centers_within(rf.try_location_f64().unwrap(), &rf.layer, 0.50);

        assert_eq!(candidates, vec![0]);
    }

    /// A hole search must reach local front and back traces.
    #[test]
    fn all_layers_near_circle_includes_candidates_without_layer_filtering() {
        let top = copper_line("HOT", "F.Cu", [0.0, 0.0], [1.0, 0.0], 0.10);
        let bottom = copper_line("HOT", "B.Cu", [0.0, 0.2], [1.0, 0.2], 0.10);
        let far = copper_line("HOT", "B.Cu", [5.0, 0.0], [6.0, 0.0], 0.10);
        let radius = crate::scalar::scalar("0.5");
        let index = super::NativeRegionSpatialIndex::new(
            [&top.region, &bottom.region, &far.region],
            &radius,
        );
        let candidates =
            index.candidates_near_point(&[radius.clone(), crate::Scalar::zero()], &radius);

        assert!(candidates.contains(&0));
        assert!(candidates.contains(&1));
        assert!(!candidates.contains(&2));
    }

    /// Keep the nearby inner reference while dropping an unrelated distant trace.
    #[test]
    fn all_layers_near_feature_covers_cross_layer_reference_candidates() {
        let signal = copper_line("USB_D+", "F.Cu", [0.0, 0.0], [1.0, 0.0], 0.10);
        let reference = copper_line("GND", "In1.Cu", [0.0, 0.1], [1.0, 0.1], 0.10);
        let far_reference = copper_line("GND", "In1.Cu", [8.0, 0.0], [9.0, 0.0], 0.10);
        let features = vec![&reference, &far_reference];
        let index = CopperSpatialIndex::new(&features, 0.0);

        let candidates = index.all_layers_near_feature(&signal, 0.0);

        assert_eq!(candidates, vec![0]);
    }

    /// Exclude self and the remote square from both ordinary and later-only queries.
    #[test]
    fn layer_polygon_index_culls_sparse_bounds_and_excludes_self() {
        let polygons = vec![
            rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0),
            rect_polygon([1.08, 0.0], [1.0, 1.0], 0.0),
            rect_polygon([100.0, 0.0], [1.0, 1.0], 0.0),
        ];
        let index = LayerPolygonSpatialIndex::new(&polygons, 0.10);

        assert_eq!(index.candidates_near(0, 0.10), vec![1]);
        assert_eq!(index.later_candidates_near(0, 0.10), vec![1]);
        assert!(index.candidates_near(2, 0.10).is_empty());
    }

    /// Rebuild randomized hash grids and require identical source ordering.
    #[test]
    fn hash_bucket_queries_keep_sorted_deterministic_candidate_order() {
        let polygons = vec![
            rect_polygon([2.0, 0.0], [0.2, 0.2], 0.0),
            rect_polygon([0.0, 0.0], [0.2, 0.2], 0.0),
            rect_polygon([1.0, 0.0], [0.2, 0.2], 0.0),
        ];

        for _ in 0..32 {
            let index = LayerPolygonSpatialIndex::new(&polygons, 0.2);
            assert_eq!(
                index.candidates_near_polygon(&polygons[1], 2.0),
                vec![0, 1, 2]
            );
        }
    }

    /// Use an independent query box and retain a nearby false positive.
    #[test]
    fn layer_polygon_index_accepts_external_query_polygons() {
        let polygons = vec![
            rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0),
            rect_polygon([50.0, 0.0], [1.0, 1.0], 0.0),
        ];
        let query = rect_polygon([0.8, 0.0], [0.2, 0.2], 0.0);
        let index = LayerPolygonSpatialIndex::new(&polygons, 0.0);

        assert_eq!(index.candidates_near_polygon(&query, 0.0), vec![0]);
    }

    /// Schedule the first two holes once and discard the distant third hole.
    #[test]
    fn drill_candidates_include_only_later_nearby_drills() {
        let drills = vec![
            drill([0.0, 0.0], 0.40),
            drill([0.55, 0.0], 0.40),
            drill([5.0, 0.0], 0.40),
        ];
        let index = DrillSpatialIndex::new(&drills, &crate::scalar::scalar("0.20"));

        let candidates = index.later_candidates_within_spacing(0, &crate::scalar::scalar("0.20"));

        assert_eq!(candidates, vec![1]);
        assert!(
            index
                .later_candidates_within_spacing(1, &crate::scalar::scalar("0.20"))
                .is_empty()
        );
    }

    /// Preserve original point indices for both drill and sidecar anchors.
    #[test]
    fn native_drill_and_point_centers_remain_candidates() {
        let drills = [
            drill([0.0, 0.0], 0.40),
            drill([0.05, 0.0], 0.40),
            drill([0.30, 0.0], 0.40),
        ];
        let drill_index = super::NativePointSpatialIndex::new(
            drills.iter().map(|drill| &drill.location),
            &crate::scalar::scalar("0.10"),
        );
        let points = [
            [crate::scalar::scalar("0.05"), 0.into()],
            [crate::scalar::scalar("0.30"), 0.into()],
        ];
        let point_index =
            NativePointSpatialIndex::new(points.iter(), &crate::scalar::scalar("0.10"));

        assert_eq!(
            drill_index.candidates_near(&[0.into(), 0.into()]),
            vec![0, 1]
        );
        assert_eq!(point_index.candidates_near(&[0.into(), 0.into()]), vec![0]);
    }

    /// Construct a finite round-ended copper trace anchored at its midpoint.
    fn copper_line(
        net: &str,
        layer: &str,
        start: [f64; 2],
        end: [f64; 2],
        width: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind: CopperKind::Segment,
            location: [
                crate::geometry::exact_real((start[0] + end[0]) / 2.0),
                crate::geometry::exact_real((start[1] + end[1]) / 2.0),
            ],
            region: polygons_to_profile(
                vec![line_polygon(start, end, width).expect("test line should be valid")],
                Some(LayerMetadata {
                    name: "test line".to_string(),
                }),
            ),
        }
    }

    /// Lift a plated drill with a finite center and diameter and no net restriction.
    fn drill(location: [f64; 2], diameter: f64) -> DrillFeature {
        DrillFeature {
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: crate::geometry::exact_real(diameter),
            net: None,
            plated: true,
        }
    }
}

/// Regression fixtures for missing bounds and displaced artwork anchors.
#[cfg(test)]
mod projection_index_regressions {
    use super::CopperSpatialIndex;
    use crate::geometry::{polygons_to_profile, rect_polygon};
    use crate::kicad::{CopperFeature, CopperKind};
    use crate::{PcbRegion, Scalar};

    /// Bind arbitrary native artwork to a separately chosen integer anchor.
    fn feature(region: PcbRegion, layer: &str, anchor_x: i32) -> CopperFeature {
        CopperFeature {
            layer: layer.into(),
            net: Some("test".into()),
            kind: CopperKind::Artwork,
            region,
            location: [Scalar::from(anchor_x), Scalar::zero()],
        }
    }

    /// A single search still sees earlier coincident and unknown entries,
    /// excludes its own index and rejects a separated box.
    #[test]
    fn selected_neighborhood_preserves_all_candidate_sources() {
        let shape = |x| polygons_to_profile(vec![rect_polygon([x, 0.0], [1.0, 1.0], 0.0)], None);
        let near = shape(0.);
        let far = shape(3.);
        let unknown = far.clone().with_exact_construction_error("unbounded query");
        let limit = Scalar::zero();
        let index =
            super::NativeRegionSpatialIndex::new([&near, &unknown, &near, &far, &near], &limit);
        let selected = index
            .neighborhoods_where(&limit, |i| i == 2)
            .collect::<Vec<_>>();
        assert_eq!(selected, [(2, vec![0, 1, 4])]);
        assert_eq!(index.neighborhoods(&limit).count(), 5);
    }

    /// Test fallback for an invalid query as well as an invalid indexed shape.
    #[test]
    fn missing_native_bounds_keep_all_same_layer_candidates() {
        let make = || polygons_to_profile(vec![rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0)], None);
        let known = feature(make(), "F.Cu", 0);
        let unknown = feature(
            make().with_exact_construction_error("retained native failure"),
            "F.Cu",
            1_000,
        );
        let other_layer = feature(make(), "B.Cu", 0);
        let features = [&unknown, &other_layer];
        let index = CopperSpatialIndex::new(&features, 0.0);
        assert_eq!(index.same_layer_near_feature(&known, 0.0), [0]);
        assert_eq!(index.all_layers_near_feature(&known, 0.0), [0, 1]);
        let known_features = [&known];
        let known_index = CopperSpatialIndex::new(&known_features, 0.0);
        assert_eq!(known_index.same_layer_near_feature(&unknown, 0.0), [0]);
    }

    /// Require the same shape to survive even when its anchor moves 100 units.
    #[test]
    fn native_extent_is_measured_about_the_authored_anchor() {
        let shape = || polygons_to_profile(vec![rect_polygon([100.0, 0.0], [1.0, 1.0], 0.0)], None);
        let query = feature(shape(), "F.Cu", 100);
        let displaced_anchor = feature(shape(), "F.Cu", 0);
        let features = [&displaced_anchor];
        let index = CopperSpatialIndex::new(&features, 0.0);
        assert_eq!(index.same_layer_near_feature(&query, 0.0), [0]);
    }
}
