//! Small spatial indexes shared by readiness checks.
//!
//! The indexes schedule candidates. Callers use exact CSG or distance
//! predicates for geometric decisions. Source order stays deterministic
//! across grid layouts so repeated checks can be compared.
//!
//! Building or querying a grid returns a reservation error if the
//! enclosure, grid or candidate buffers cannot grow. This is distinct
//! from missing bounds, which conservatively retain candidates. The
//! checks still allocate for native data and diagnostic output.

mod drill;
mod envelope;

pub(super) use drill::{DrillSpatialIndex, NativeCircleSpatialIndex};

use crate::PcbGeometryUncertainty;
#[cfg(test)]
use crate::geometry::Polygon;
use crate::geometry::Rect;
use crate::kicad::CopperFeature;
use crate::operations::collect_buffer;

/// Ordered source indexes or a failed reservation. A partial search
/// cannot establish absence of contact.
type Candidates = Result<Vec<usize>, PcbGeometryUncertainty>;

/// One selected source and its complete neighbor list, or the error
/// encountered gathering that list.
type Neighborhood = Result<(usize, Vec<usize>), PcbGeometryUncertainty>;

/// Stream candidate pairs in source order, retaining one neighborhood.
/// An early decision skips later searches. If a requested search fails,
/// discard any conclusion the consumer drew from the truncated sequence.
/// In particular, a partial minimum cannot certify the nearest pair.
pub(super) fn with_candidate_pairs<T>(
    count: usize,
    mut search: impl FnMut(usize) -> Candidates,
    consume: impl FnOnce(&mut dyn Iterator<Item = (usize, usize)>) -> Result<T, PcbGeometryUncertainty>,
) -> Result<T, PcbGeometryUncertainty> {
    let mut failure = None;
    let mut pairs = (0..count)
        .map_while(|i| match search(i) {
            Ok(hits) => Some(hits.into_iter().map(move |j| (i, j))),
            Err(error) => {
                failure = Some(error);
                None
            }
        })
        .fuse()
        .flatten();
    let result = consume(&mut pairs);
    failure.map_or(result, Err)
}

/// Merge complete searches over alternative conservative radii. An
/// unresolved ordering of these radii cannot exclude a candidate.
/// Return each position once or reject the entire union.
pub(super) fn combined_candidates(
    radii: &[crate::Scalar],
    mut search: impl FnMut(&crate::Scalar) -> Candidates,
) -> Candidates {
    let Some((first, rest)) = radii.split_first() else {
        return Ok(Vec::new());
    };
    let mut hits = search(first)?;
    for radius in rest {
        let mut part = search(radius)?;
        hits.try_reserve(part.len()).map_err(|e| {
            crate::operations::reservation_failure("spatial-candidates", None, part.len(), e)
        })?;
        hits.append(&mut part);
    }
    hits.sort_unstable();
    hits.dedup();
    Ok(hits)
}

/// Minimum positive grid stride. This affects scheduling only and never merges geometry.
const SPATIAL_GRID_EPSILON: f64 = 1.0e-9;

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
    ) -> Result<Self, PcbGeometryUncertainty> {
        Ok(Self {
            envelopes: NativeRegionSpatialIndex::from_profiles(
                profiles,
                name,
                &crate::Scalar::zero(),
            )?
            .envelopes,
        })
    }

    /// Build one entry per test polygon. Missing bounds never shift indices.
    #[cfg(test)]
    pub(super) fn new(
        polygons: &[Polygon<f64>],
        nominal_radius: f64,
    ) -> Result<Self, PcbGeometryUncertainty> {
        Ok(Self {
            envelopes: envelope::EnvelopeSpatialIndex::new(
                collect_buffer(
                    polygons.iter().map(Polygon::conservative_bounds),
                    "spatial-bounds",
                    None,
                )?,
                nominal_radius,
            )?,
        })
    }
    /// Count occupied cells for diagnostics, excluding the fallback list.
    pub(super) fn bucket_count(&self) -> usize {
        self.envelopes.bucket_count()
    }
    /// Search around a valid input index, excluding the query polygon itself.
    pub(super) fn candidates_near(&self, polygon_index: usize, radius: f64) -> Candidates {
        let mut hits = self.envelopes.near_index(polygon_index, radius)?;
        hits.retain(|&index| index != polygon_index);
        Ok(hits)
    }
    /// Exercise external queries against the enclosure grid, including
    /// the all-candidate fallback for a missing query box.
    #[cfg(test)]
    pub(super) fn candidates_near_polygon(
        &self,
        polygon: &Polygon<f64>,
        radius: f64,
    ) -> Candidates {
        self.envelopes
            .near_enclosure(polygon.conservative_bounds(), radius)
    }
    /// Restrict the ordinary search to larger indices so each pair is scheduled once.
    pub(super) fn later_candidates_near(&self, polygon_index: usize, radius: f64) -> Candidates {
        let mut hits = self.candidates_near(polygon_index, radius)?;
        hits.retain(|&index| index > polygon_index);
        Ok(hits)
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
    ) -> Result<Self, PcbGeometryUncertainty> {
        Self::from_enclosures(
            collect_buffer(
                parts.iter().map(|part| part.enclosure(name)),
                "spatial-bounds",
                None,
            )?,
            radius,
        )
    }

    /// Index validated native boxes in source order. The nominal radius
    /// sets cell size and does not restrict later query distances.
    pub(super) fn new<'a>(
        regions: impl IntoIterator<Item = &'a crate::PcbRegion>,
        radius: &crate::Scalar,
    ) -> Result<Self, PcbGeometryUncertainty> {
        Self::from_enclosures(
            collect_buffer(
                regions
                    .into_iter()
                    .map(crate::PcbRegion::conservative_bounds),
                "spatial-bounds",
                None,
            )?,
            radius,
        )
    }

    /// Reuse outward native enclosures in the caller's chosen order. A missing
    /// box keeps its original position and remains eligible for every query.
    pub(super) fn from_enclosures(
        bounds: Vec<Option<Rect<f64>>>,
        radius: &crate::Scalar,
    ) -> Result<Self, PcbGeometryUncertainty> {
        Ok(Self {
            envelopes: envelope::EnvelopeSpatialIndex::new(bounds, native_radius_upper(radius))?,
        })
    }

    /// Also enclose authored feature anchors for rules that accept
    /// either an interior center or copper contact. A detached anchor
    /// can enlarge a shape box. Missing either enclosure keeps that
    /// feature eligible on every query.
    pub(super) fn including_anchors(
        features: &[&CopperFeature],
        radius: &crate::Scalar,
    ) -> Result<Self, PcbGeometryUncertainty> {
        let bounds = collect_buffer(
            features.iter().map(|f| {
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
            }),
            "spatial-bounds",
            None,
        )?;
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
    ) -> Candidates {
        self.envelopes
            .near_enclosure(region.conservative_bounds(), native_radius_upper(radius))
    }

    /// Refine even an oversized grid query by testing closed axis
    /// intervals. Keep unknown bounds and exact contact for native review.
    pub(super) fn candidates_near_by_axis(
        &self,
        region: &crate::PcbRegion,
        radius: &crate::Scalar,
    ) -> Candidates {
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
    ) -> Candidates {
        self.envelopes
            .near_enclosure_by_axis(native_point_enclosure(point), native_radius_upper(radius))
    }

    /// Enclose one shared radius for the entire profile walk. Each
    /// neighborhood excludes its own index but retains coincident peers.
    pub(super) fn neighborhoods(
        &self,
        radius: &crate::Scalar,
    ) -> impl Iterator<Item = Neighborhood> {
        self.neighborhoods_where(radius, |_| true)
    }

    /// Restrict which sources initiate searches without restricting their
    /// neighbors. Both indexes refer to the original order. Unknown bounds
    /// keep candidates eligible and the source itself is always excluded.
    pub(super) fn neighborhoods_where(
        &self,
        radius: &crate::Scalar,
        select: impl Fn(usize) -> bool,
    ) -> impl Iterator<Item = Neighborhood> {
        self.envelopes
            .neighborhoods(native_radius_upper(radius), select)
    }

    /// Schedule each unordered pair once, using an outward radius and
    /// axis separation to reject disjoint closed neighborhoods.
    pub(super) fn later_candidates_near(&self, index: usize, radius: &crate::Scalar) -> Candidates {
        self.envelopes
            .later_candidates_near(index, native_radius_upper(radius))
    }
}

impl NativePointSpatialIndex {
    /// Enclose native points once. Use the outward radius for grid sizing and default queries.
    pub(super) fn new<'a>(
        points: impl IntoIterator<Item = &'a [crate::Scalar; 2]>,
        radius: &crate::Scalar,
    ) -> Result<Self, PcbGeometryUncertainty> {
        let radius = native_radius_upper(radius);
        let envelopes = envelope::EnvelopeSpatialIndex::new(
            collect_buffer(
                points.into_iter().map(native_point_enclosure),
                "spatial-bounds",
                None,
            )?,
            radius,
        )?;
        Ok(Self { envelopes, radius })
    }
    /// Count occupied point cells, excluding unindexed entries.
    pub(super) fn bucket_count(&self) -> usize {
        self.envelopes.bucket_count()
    }
    /// Query the closed default neighborhood with possible false positives.
    pub(super) fn candidates_near(&self, point: &[crate::Scalar; 2]) -> Candidates {
        self.envelopes
            .near_enclosure(native_point_enclosure(point), self.radius)
    }
    /// Override the query radius without rebuilding the point enclosures.
    /// The constructor radius affects cell sizing, not candidate completeness.
    pub(super) fn candidates_near_with_radius(
        &self,
        point: &[crate::Scalar; 2],
        radius: &crate::Scalar,
    ) -> Candidates {
        self.envelopes
            .near_enclosure(native_point_enclosure(point), native_radius_upper(radius))
    }
    /// Keep larger source indices near a valid input position at the default radius.
    pub(super) fn later_candidates_near(&self, index: usize) -> Candidates {
        let mut hits = self.envelopes.near_index(index, self.radius)?;
        hits.retain(|&other| other > index);
        Ok(hits)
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

/// Floor the scaled coordinate, saturating to the signed grid range on overflow.
fn bucket_coordinate(value: f64, cell_size: f64) -> i64 {
    (value / cell_size).floor() as i64
}

/// Layer filtering, stable enumeration and native enclosure scheduling.
#[cfg(test)]
mod tests {
    use crate::LayerMetadata;
    use crate::geometry::{line_polygon, polygons_to_profile, rect_polygon};
    use crate::kicad::{CopperFeature, CopperKind, DrillFeature};

    use super::{
        DrillSpatialIndex, LayerPolygonSpatialIndex, NativePointSpatialIndex,
        NativeRegionSpatialIndex,
    };

    /// A failure after a successful neighborhood overrides the prefix.
    /// A decisive consumer that never asks for that search still succeeds.
    #[test]
    fn pair_walk_distinguishes_early_exit_from_truncation() {
        let mut visited = Vec::new();
        let mut search = |i| {
            visited.push(i);
            if i == 0 {
                Ok(vec![2, 3])
            } else {
                crate::operations::collect_buffer(0..usize::MAX, "spatial-candidates", None)
            }
        };
        let first = super::with_candidate_pairs(3, &mut search, |pairs| Ok(pairs.next())).unwrap();
        assert_eq!(first, Some((0, 2)));
        let error = super::with_candidate_pairs(3, search, |pairs| {
            assert_eq!(pairs.next(), Some((0, 2)));
            assert_eq!(pairs.next(), Some((0, 3)));
            assert_eq!(pairs.next(), None);
            assert_eq!(pairs.next(), None);
            Ok(())
        })
        .unwrap_err();
        assert_eq!(visited, [0, 0, 1]);
        assert_eq!(error.operation, "spatial-candidates");
        assert!(matches!(
            error.cause,
            Some(crate::PcbGeometryCause::Reservation(_))
        ));
    }

    /// Merge alternative probe radii in original source order, and
    /// require all requested searches even after an exact hit.
    #[test]
    fn alternative_radii_require_complete_searches() {
        let radii = [crate::Scalar::zero(), 1.into()];
        let hits = super::combined_candidates(&radii, |radius| {
            Ok(if radius == &radii[0] {
                vec![1, 4]
            } else {
                vec![0, 1]
            })
        })
        .unwrap();
        assert_eq!(hits, [0, 1, 4]);
        let error = super::combined_candidates(&radii, |radius| {
            if radius == &radii[0] {
                Ok(vec![1, 4])
            } else {
                crate::operations::buffer(usize::MAX, "spatial-candidates", None)
            }
        })
        .unwrap_err();
        assert!(matches!(
            error.cause,
            Some(crate::PcbGeometryCause::Reservation(_))
        ));
    }

    /// Retain the near endpoint of a long trace but exclude back-layer copper.
    #[test]
    fn same_layer_near_feature_keeps_large_remote_centers_reachable() {
        let antenna = copper_line("ANT", "F.Cu", [-5.0, 0.0], [5.0, 0.0], 0.10);
        let nearby_large = copper_line("GPIO", "F.Cu", [5.45, 0.0], [15.45, 0.0], 0.10);
        let other_layer = copper_line("GPIO", "B.Cu", [5.45, 0.0], [15.45, 0.0], 0.10);
        let features = [&antenna, &nearby_large, &other_layer];
        let index = NativeRegionSpatialIndex::new(
            features.iter().map(|f| &f.region),
            &crate::scalar::scalar("0.25"),
        )
        .unwrap();

        let mut candidates = index
            .candidates_near_by_axis(&antenna.region, &crate::scalar::scalar("0.5"))
            .unwrap();
        assert!(candidates.contains(&2));
        candidates.retain(|&i| features[i].layer == antenna.layer);

        assert!(candidates.contains(&1));
        assert!(!candidates.contains(&2));
    }

    /// Keep the overlapping pad at zero clearance and cull the distant pad.
    #[test]
    fn zero_radius_copper_index_culls_separated_boxes() {
        let via = copper_line("GND", "F.Cu", [0.0, 0.0], [0.1, 0.0], 0.10);
        let pad = copper_line("GND", "F.Cu", [0.0, 0.0], [0.6, 0.0], 0.60);
        let far = copper_line("GND", "F.Cu", [100.0, 0.0], [100.6, 0.0], 0.60);
        let features = [&pad, &far];
        let index =
            NativeRegionSpatialIndex::new(features.iter().map(|f| &f.region), &0.into()).unwrap();

        let candidates = index
            .candidates_near_by_axis(&via.region, &0.into())
            .unwrap();

        assert_eq!(candidates, vec![0]);
    }

    /// Filter same-layer anchors by the finite test radius after bucket lookup.
    #[test]
    fn same_layer_centers_within_filters_by_center_distance() {
        let rf = copper_line("RF", "F.Cu", [0.0, 0.0], [1.0, 0.0], 0.10);
        let ground = copper_line("GND", "F.Cu", [0.3, 0.0], [0.4, 0.0], 0.10);
        let far_ground = copper_line("GND", "F.Cu", [2.0, 0.0], [2.1, 0.0], 0.10);
        let features = [&ground, &far_ground];
        let radius = crate::scalar::scalar("0.5");
        let index =
            NativePointSpatialIndex::new(features.iter().map(|f| &f.location), &radius).unwrap();
        let mut candidates = index.candidates_near(&rf.location).unwrap();
        candidates.retain(|&i| {
            features[i].layer == rf.layer
                && crate::checks::measurements::points_within_radius(
                    &rf.location,
                    &features[i].location,
                    &radius,
                )
                .unwrap()
        });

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
        )
        .unwrap();
        let candidates = index
            .candidates_near_point(&[radius.clone(), crate::Scalar::zero()], &radius)
            .unwrap();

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
        let features = [&reference, &far_reference];
        let index =
            NativeRegionSpatialIndex::new(features.iter().map(|f| &f.region), &0.into()).unwrap();

        let candidates = index
            .candidates_near_by_axis(&signal.region, &0.into())
            .unwrap();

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
        let index = LayerPolygonSpatialIndex::new(&polygons, 0.10).unwrap();

        assert_eq!(index.candidates_near(0, 0.10).unwrap(), vec![1]);
        assert_eq!(index.later_candidates_near(0, 0.10).unwrap(), vec![1]);
        assert!(index.candidates_near(2, 0.10).unwrap().is_empty());
    }

    /// Preserve the original oversized query and check source order on a bounded grid walk too.
    #[test]
    fn hash_bucket_queries_keep_sorted_deterministic_candidate_order() {
        let polygons = vec![
            rect_polygon([2.0, 0.0], [0.2, 0.2], 0.0),
            rect_polygon([0.0, 0.0], [0.2, 0.2], 0.0),
            rect_polygon([1.0, 0.0], [0.2, 0.2], 0.0),
        ];

        for _ in 0..32 {
            let index = LayerPolygonSpatialIndex::new(&polygons, 0.2).unwrap();
            assert_eq!(
                index.candidates_near_polygon(&polygons[1], 2.0).unwrap(),
                vec![0, 1, 2]
            );
        }

        // At a 0.2 nominal stride the expanded query exceeds 256 cells.
        // A distant fourth polygon distinguishes that fallback from a grid
        // walk. The fifth polygon spans too many cells to enter a bucket.
        let mut mixed = polygons;
        mixed.push(rect_polygon([50.0, 0.0], [0.2, 0.2], 0.0));
        mixed.push(rect_polygon([0.0, 0.0], [100.0, 100.0], 0.0));
        let fine = LayerPolygonSpatialIndex::new(&mixed, 0.2).unwrap();
        assert_eq!(
            fine.candidates_near_polygon(&mixed[1], 2.0).unwrap(),
            vec![0, 1, 2, 3, 4]
        );

        // With unit cells, source 4 comes from the fallback list first.
        // The grid then visits 1, 2 and 0, each in multiple buckets.
        for _ in 0..32 {
            let index = LayerPolygonSpatialIndex::new(&mixed, 1.0).unwrap();
            assert_eq!(
                index.candidates_near_polygon(&mixed[1], 2.0).unwrap(),
                vec![0, 1, 2, 4]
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
        let index = LayerPolygonSpatialIndex::new(&polygons, 0.0).unwrap();

        assert_eq!(index.candidates_near_polygon(&query, 0.0).unwrap(), vec![0]);
    }

    /// Schedule the first two holes once and discard the distant third hole.
    #[test]
    fn drill_candidates_include_only_later_nearby_drills() {
        let drills = vec![
            drill([0.0, 0.0], 0.40),
            drill([0.55, 0.0], 0.40),
            drill([5.0, 0.0], 0.40),
        ];
        let index = DrillSpatialIndex::new(&drills, &crate::scalar::scalar("0.20")).unwrap();

        let candidates = index
            .later_candidates_within_spacing(0, &crate::scalar::scalar("0.20"))
            .unwrap();

        assert_eq!(candidates, vec![1]);
        assert!(
            index
                .later_candidates_within_spacing(1, &crate::scalar::scalar("0.20"))
                .unwrap()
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
        )
        .unwrap();
        let points = [
            [crate::scalar::scalar("0.05"), 0.into()],
            [crate::scalar::scalar("0.30"), 0.into()],
        ];
        let point_index =
            NativePointSpatialIndex::new(points.iter(), &crate::scalar::scalar("0.10")).unwrap();

        assert_eq!(
            drill_index.candidates_near(&[0.into(), 0.into()]).unwrap(),
            vec![0, 1]
        );
        assert_eq!(
            point_index.candidates_near(&[0.into(), 0.into()]).unwrap(),
            vec![0]
        );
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
    use super::NativeRegionSpatialIndex;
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
            super::NativeRegionSpatialIndex::new([&near, &unknown, &near, &far, &near], &limit)
                .unwrap();
        let selected = index
            .neighborhoods_where(&limit, |i| i == 2)
            .collect::<Result<Vec<_>, _>>()
            .unwrap();
        assert_eq!(selected, [(2, vec![0, 1, 4])]);
        assert_eq!(index.neighborhoods(&limit).map(Result::unwrap).count(), 5);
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
        let index =
            NativeRegionSpatialIndex::new(features.iter().map(|f| &f.region), &0.into()).unwrap();
        let mut same_layer = index
            .candidates_near_by_axis(&known.region, &0.into())
            .unwrap();
        same_layer.retain(|&i| features[i].layer == known.layer);
        assert_eq!(same_layer, [0]);
        assert_eq!(
            index
                .candidates_near_by_axis(&known.region, &0.into())
                .unwrap(),
            [0, 1]
        );
        let known_features = [&known];
        let known_index =
            NativeRegionSpatialIndex::new(known_features.iter().map(|f| &f.region), &0.into())
                .unwrap();
        assert_eq!(
            known_index
                .candidates_near_by_axis(&unknown.region, &0.into())
                .unwrap(),
            [0]
        );
    }

    /// Require the same shape to survive even when its anchor moves 100 units.
    #[test]
    fn native_extent_is_independent_of_the_authored_anchor() {
        let shape = || polygons_to_profile(vec![rect_polygon([100.0, 0.0], [1.0, 1.0], 0.0)], None);
        let query = feature(shape(), "F.Cu", 100);
        let displaced_anchor = feature(shape(), "F.Cu", 0);
        let features = [&displaced_anchor];
        let index =
            NativeRegionSpatialIndex::new(features.iter().map(|f| &f.region), &0.into()).unwrap();
        assert_eq!(
            index
                .candidates_near_by_axis(&query.region, &0.into())
                .unwrap(),
            [0]
        );
    }
}
