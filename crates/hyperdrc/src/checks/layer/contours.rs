//! Inspect each outline traversal independently under STRICT.
//! Authored lines precede fill regularization. Generated regions supply
//! their native loops. Rigid placement preserves contacts and angles,
//! so only proved markers need to move into the board frame.
//!
//! Artwork occurrences retain their own loops. Intersections between
//! different rings, nesting, and cutter accessibility are separate rules.
//! Only layer sanity explicitly checks finite display rings as such.

use super::push_unique_location;
use super::sanity::subject;
use super::width::{Tangent, tangents};
use crate::checks::measurements::report_point;
use crate::checks::{geometry_uncertainty_violation, review_layers};
use crate::geometry::{Coord, LineString, MultiPolygon, SourceGridFacts};
use crate::operations::failure;
use crate::report::{Severity, Violation};
use crate::scalar::try_compare;
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};
use hypercurve::{
    Contour2, ContourIntersection, Curve2, CurvePoint2, CurveRegionBoundaryLoop2, Point2,
};
use std::cmp::Ordering;

/// One local measurement. An error prevents a clean verdict on that loop.
type Measurement<T> = Result<T, PcbGeometryUncertainty>;

/// Report crossings, tangencies, repeated vertices and overlapping
/// portions of the same contour as errors. For line input inspect the
/// original traversal before regularization. For generated geometry
/// inspect the native material and hole contours. Ordinary consecutive
/// joins, including closure, are permitted. Inspect holes separately.
/// This rule does not check contact between distinct rings.
///
/// A failed source or shared work denial blocks the batch. Failed
/// contour queries and unavailable markers produce geometry uncertainty.
/// See [`board_outline_self_intersection_readiness_with_grid`] for scope.
pub fn board_outline_self_intersection_readiness(
    layer_name: &str,
    outline: &PcbRegion,
) -> Vec<Violation> {
    board_outline_self_intersection_readiness_with_grid(
        layer_name,
        outline,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Run [`board_outline_self_intersection_readiness`] with the source
/// grid supplied by the caller. Native coordinates already carry the
/// input values. Grid metadata cannot recover discarded token digits
/// or change an incidence decision.
///
/// Disjoint boxes can clear dyadic line input. Source rings from
/// decimal tokens retain a native contour before regularization.
/// For these and the remaining dyadic cases use Hypercurve
/// contour events for lines and arcs. Other carriers
/// need both off-diagonal replay on each curve and pairwise replay.
/// Only matching endpoint parameters establish ordinary connectivity.
/// Incomplete replay is inconclusive. Pair counts can be quadratic.
/// Locations are finite markers, deduplicated after projection. For
/// overlaps use the native midpoint on lines and arcs, or a boundary
/// of the retained parameter range on other curves.
pub fn board_outline_self_intersection_readiness_with_grid(
    layer_name: &str,
    outline: &PcbRegion,
    _grid: SourceGridFacts,
) -> Vec<Violation> {
    Screen::Contacts.review(layer_name, outline)
}

/// Warn about native reflex corners with openings of at most 60°.
/// Also retain the historical screen for shallow recesses turning
/// through at most 60°. Both exclude straight continuations and
/// ordinary right angles. See [`board_outline_notch_readiness_with_grid`]
/// for winding, uncertainty and reporting limits.
pub fn board_outline_notch_readiness(layer_name: &str, outline: &PcbRegion) -> Vec<Violation> {
    board_outline_notch_readiness_with_grid(
        layer_name,
        outline,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Run [`board_outline_notch_readiness`] on the original line rings or
/// the native boundary of each generated profile.
/// A source grid describes provenance only. A finite rendering cannot
/// create a new corner or decide a tangent sign.
///
/// Define reflex relative to each ring's own signed traversal, including
/// holes. Inspect joins between boundary pieces. Smooth interiors and
/// features internal to a single piece are outside this screen. A zero
/// signed area, unavailable derivative, undecided comparison or missing
/// marker yields geometry uncertainty. Independent rings can still warn.
/// Source or shared work failure blocks the batch. The two angular bands
/// are screening criteria and give no guarantee about a specific router.
pub fn board_outline_notch_readiness_with_grid(
    layer_name: &str,
    outline: &PcbRegion,
    _grid: SourceGridFacts,
) -> Vec<Violation> {
    Screen::Corners.review(layer_name, outline)
}

/// Select the required evidence without evaluating the unrelated rule.
#[derive(Clone, Copy)]
enum Screen {
    /// All off-diagonal self contacts other than ordinary connections.
    Contacts,
    /// Reflex joins outside the open interval of turns from 60° to 120°.
    Corners,
}

/// Group finite markers in discovery order while keeping the two
/// corner criteria distinguishable even on a mixed outline.
#[derive(Default)]
struct Markers<'a> {
    /// Optional map for line inputs inspected in their authored frame.
    input: Option<&'a crate::geometry::Polygon<f64>>,
    /// Display locations, never inputs to geometric comparisons.
    locations: Vec<[f64; 2]>,
    /// Number of sharp openings before display deduplication.
    sharp: usize,
    /// Number of historical shallow turns before display deduplication.
    shallow: usize,
}

impl Screen {
    /// Walk each source profile before union. Share the outer budget
    /// and retain local failures with their zero-based source indices.
    fn review(self, name: &str, outline: &PcbRegion) -> Vec<Violation> {
        let (check, severity) = match self {
            Self::Contacts => ("board-outline-self-intersection-readiness", Severity::Error),
            Self::Corners => ("board-outline-notch-readiness", Severity::Warning),
        };
        review_layers(check, &[name], |findings| {
            let mut markers = Markers::default();
            for (index, profile) in outline.native_profiles()?.into_iter().enumerate() {
                let mut record = |ring: Option<usize>, error| {
                    let row = geometry_uncertainty_violation(check, vec![name.into()], error);
                    let mut subjects = vec![subject("profile", index)];
                    if let Some(ring) = ring {
                        subjects.push(subject("contour", ring));
                    }
                    findings.push(row.with_subjects(subjects));
                };
                if let crate::projection::NativeProfile::Retained(polygon) = profile
                    && let Some(contour) = polygon.source_contour()
                {
                    markers.input = Some(polygon);
                    let result = match self {
                        Self::Contacts => markers.contacts(contour),
                        Self::Corners => markers.corners(contour),
                    };
                    markers.input = None;
                    if let Err(error) = result {
                        record(Some(0), error);
                    }
                    continue;
                }
                if let crate::projection::NativeProfile::Retained(polygon) = profile
                    && let Some((outer, holes)) = polygon.outline_rings()
                {
                    markers.input = Some(polygon);
                    for (i, ring) in std::iter::once(outer).chain(holes).enumerate() {
                        let result = match self {
                            Self::Contacts => markers.line_contacts(ring),
                            Self::Corners => {
                                line_contour(ring).and_then(|contour| markers.corners(&contour))
                            }
                        };
                        if let Err(error) = result {
                            record(Some(i), error);
                        }
                    }
                    markers.input = None;
                    continue;
                }
                let region = profile.region(name);
                let result = region.evaluate_native(check, |native| {
                    if let Some(view) = native.native_contours_fast_path().map_err(query_error)? {
                        for (i, contour) in view
                            .material_contours()
                            .iter()
                            .chain(view.hole_contours())
                            .enumerate()
                        {
                            let result = match self {
                                Self::Contacts => markers.contacts(contour),
                                Self::Corners => markers.corners(contour),
                            };
                            if let Err(error) = result {
                                record(Some(i), error);
                            }
                        }
                    } else {
                        for (i, boundary) in native.boundary_loops().iter().enumerate() {
                            let result = match self {
                                Self::Contacts => markers.curve_contacts(boundary.curves()),
                                Self::Corners => markers.curve_corners(boundary),
                            };
                            if let Err(error) = result {
                                record(Some(i), error);
                            }
                        }
                    }
                    Ok(())
                });
                if let Err(error) = result {
                    record(None, error);
                }
            }
            if !markers.locations.is_empty() {
                let message = match self {
                    Self::Contacts => {
                        "board outline contains self-intersecting contour edges".to_owned()
                    }
                    Self::Corners => format!(
                        "board outline contains reflex corners ({} sharp openings, {} shallow turns)",
                        markers.sharp, markers.shallow
                    ),
                };
                findings.push(Violation::new(
                    check,
                    severity,
                    vec![name.into()],
                    None,
                    Vec::new(),
                    markers.locations,
                    Some(message),
                ));
            }
            Ok(())
        })
    }
}

/// Preserve the kernel's operation or blocker description at the check boundary.
fn query_error(error: impl std::fmt::Display) -> PcbGeometryUncertainty {
    failure("outline-contour", None, error)
}

impl Markers<'_> {
    /// Project a proved event once. Failed projection cannot erase other markers.
    fn point(&mut self, point: &Point2) -> Measurement<()> {
        let coordinates = match self.input {
            Some(polygon) => polygon.outline_marker(point),
            None => [point.x().clone(), point.y().clone()],
        };
        let location = report_point(&coordinates)?;
        push_unique_location(&mut self.locations, location);
        Ok(())
    }

    /// Require coordinates only for the final report of a retained event.
    fn selected(&mut self, point: &CurvePoint2) -> Measurement<()> {
        self.point(
            point
                .coordinates()
                .ok_or_else(|| query_error("selected point lacks report coordinates"))?,
        )
    }

    /// For four or more nonzero sides, an adjacent retrace places
    /// the shorter edge's far endpoint on the longer edge. The next
    /// incident edge then meets a nonadjacent edge. Strictly separated
    /// nonadjacent boxes therefore exclude even an adjacent overlap.
    /// Keep triangles, duplicate vertices and failed inputs on the
    /// checked path. Only original dyadics or display diagnostics enter.
    fn line_contacts(&mut self, ring: &LineString<f64>) -> Measurement<()> {
        let mut points = ring.0.as_slice();
        if points.len() > 1 && points.first() == points.last() {
            points = &points[..points.len() - 1];
        }
        let count = points.len();
        let clean = count >= 4
            && points
                .iter()
                .enumerate()
                .all(|(i, p)| p.x.is_finite() && p.y.is_finite() && p != &points[(i + 1) % count]);
        if clean
            && !(0..count).any(|i| {
                let end = if i == 0 { count - 1 } else { count };
                (i + 2..end).any(|j| {
                    segment_bounding_boxes_overlap(
                        points[i],
                        points[i + 1],
                        points[j],
                        points[(j + 1) % count],
                    )
                })
            })
        {
            return Ok(());
        }
        self.contacts(&line_contour(ring)?)
    }

    /// Hypercurve filters ordinary vertex connectivity and retains even
    /// adjacent overlaps. A midpoint must lie on the overlap itself.
    fn contacts(&mut self, contour: &Contour2) -> Measurement<()> {
        for event in contour.intersect_self().map_err(query_error)?.events() {
            match event {
                ContourIntersection::Point(hit) => self.point(&hit.point)?,
                ContourIntersection::Overlap(hit) => {
                    let mid = hit
                        .segment
                        .point_at(&crate::scalar::half(&Scalar::one()))
                        .map_err(query_error)?;
                    self.point(&mid)?;
                }
                ContourIntersection::Uncertain(hit) => {
                    return Err(query_error(format!(
                        "unresolved segment pair {} and {} ({:?})",
                        hit.a_segment_index, hit.b_segment_index, hit.reason
                    )));
                }
            }
        }
        Ok(())
    }

    /// Check self contacts within each retained curve and against each
    /// later curve. A closed single curve has one ordinary seam. A
    /// two-piece loop has both a forward join and a closing join.
    fn curve_contacts(&mut self, curves: &[Curve2]) -> Measurement<()> {
        for (i, a) in curves.iter().enumerate() {
            for (j, b) in curves.iter().enumerate().skip(i) {
                let hits = if i == j {
                    a.self_intersections()
                } else {
                    a.intersect_curve(b)
                }
                .map_err(query_error)?;
                for contact in hits.contacts() {
                    let first = contact.first().parameter().map_err(query_error)?;
                    let second = contact.second().parameter().map_err(query_error)?;
                    let (a_start, a_end) = a.parameter_endpoints();
                    let (b_start, b_end) = b.parameter_endpoints();
                    if (i + 1 == j || curves.len() == 1)
                        && first.compare(a_end).map_err(query_error)?.is_eq()
                        && second.compare(b_start).map_err(query_error)?.is_eq()
                    {
                        continue;
                    }
                    if i == 0
                        && j + 1 == curves.len()
                        && first.compare(a_start).map_err(query_error)?.is_eq()
                        && second.compare(b_end).map_err(query_error)?.is_eq()
                    {
                        continue;
                    }
                    self.selected(contact.point())?;
                }
                for overlap in hits.overlaps() {
                    let parameter = a
                        .parameter_from_span(
                            overlap.first_span_index(),
                            overlap.first_range().start(),
                        )
                        .map_err(query_error)?;
                    let point = a.point_at(&parameter).map_err(query_error)?;
                    self.selected(&point)?;
                }
                for component in hits.parameter_components() {
                    self.selected(component.point())?;
                }
                if let Some(blocker) = hits.blockers().first() {
                    return Err(query_error(format!(
                        "unresolved curve pair {i} and {j} ({blocker:?})"
                    )));
                }
            }
        }
        Ok(())
    }

    /// Use oriented radii for arcs and chords for lines. Carry the
    /// incoming tangent across closure as well as ordinary joins.
    fn corners(&mut self, contour: &Contour2) -> Measurement<()> {
        let winding = orientation(contour.signed_area().map_err(query_error)?)?;
        let edges = contour.segments();
        let mut incoming = tangents(edges.last().ok_or_else(|| query_error("empty contour"))?).1;
        for edge in edges {
            let (outgoing, end) = tangents(edge);
            if self.corner(&incoming, &outgoing, winding)? {
                self.point(edge.start())?;
            }
            incoming = end;
        }
        Ok(())
    }

    /// Use the public directed parameter boundaries of retained curves.
    /// Zero or unavailable first derivatives cannot certify a corner.
    fn curve_corners(&mut self, boundary: &CurveRegionBoundaryLoop2) -> Measurement<()> {
        let winding = orientation(boundary.signed_area().map_err(query_error)?)?;
        let curves = boundary.curves();
        for (i, curve) in curves.iter().enumerate() {
            let previous = &curves[(i + curves.len() - 1) % curves.len()];
            if self.corner(
                &direction(previous, false)?,
                &direction(curve, true)?,
                winding,
            )? {
                self.selected(&curve.start())?;
            }
        }
        Ok(())
    }

    /// For noncollinear tangents the cross product determines the turn
    /// relative to winding. At a reflex join, cross² ≤ 3 dot² selects
    /// turns up to 60° or at least 120°. A negative dot selects the
    /// sharp opening. No normalization, square root or inverse cosine
    /// is needed. A collinear reversal has no unique reflex side.
    fn corner(&mut self, a: &Tangent, b: &Tangent, winding: Ordering) -> Measurement<bool> {
        let cross = Scalar::diff_of_products(&a.0, &b.1, &a.1, &b.0);
        let turn = try_compare(&cross, &Scalar::zero())?;
        if turn == winding {
            return Ok(false);
        }
        let dot = Scalar::dot2_refs([&a.0, &a.1], [&b.0, &b.1]);
        if turn.is_eq() {
            if try_compare(&dot, &Scalar::zero())?.is_gt() {
                return Ok(false);
            }
            return Err(query_error("stationary or reversing contour join"));
        }
        if try_compare(&(&cross * &cross), &(&dot * &dot * Scalar::from(3)))?.is_gt() {
            return Ok(false);
        }
        if try_compare(&dot, &Scalar::zero())?.is_lt() {
            self.sharp += 1;
        } else {
            self.shallow += 1;
        }
        Ok(true)
    }
}

/// Require nonzero signed area for the traversal of this ring alone.
fn orientation(area: Option<Scalar>) -> Measurement<Ordering> {
    let area = area.ok_or_else(|| query_error("signed contour area unavailable"))?;
    let sign = try_compare(&area, &Scalar::zero())?;
    if sign.is_eq() {
        return Err(query_error("zero signed area has no contour orientation"));
    }
    Ok(sign)
}

/// Reverse a public-parameter derivative if the represented traversal
/// decreases the parameter. Selected derivatives require materialized
/// coordinates for the current angular predicate.
fn direction(curve: &Curve2, start: bool) -> Measurement<Tangent> {
    let (first, last) = curve.parameter_endpoints();
    let derivative = curve
        .derivative_at(if start { first } else { last })
        .map_err(query_error)?;
    let (x, y) = derivative
        .represented_coordinates()
        .ok_or_else(|| query_error("selected tangent lacks represented coordinates"))?;
    match first.compare(last).map_err(query_error)? {
        Ordering::Less => Ok((x.clone(), y.clone())),
        Ordering::Greater => Ok((-x, -y)),
        Ordering::Equal => Err(query_error("zero parameter interval")),
    }
}

/// Closed boxes of finite dyadic edges. Equality retains the pair.
fn segment_bounding_boxes_overlap(
    start_a: Coord<f64>,
    end_a: Coord<f64>,
    start_b: Coord<f64>,
    end_b: Coord<f64>,
) -> bool {
    let min_ax = start_a.x.min(end_a.x);
    let max_ax = start_a.x.max(end_a.x);
    let min_ay = start_a.y.min(end_a.y);
    let max_ay = start_a.y.max(end_a.y);
    let min_bx = start_b.x.min(end_b.x);
    let max_bx = start_b.x.max(end_b.x);
    let min_by = start_b.y.min(end_b.y);
    let max_by = start_b.y.max(end_b.y);

    max_ax >= min_bx && max_bx >= min_ax && max_ay >= min_by && max_by >= min_ay
}

/// Lift a closed or implicitly closed line ring into exact dyadic segments.
fn line_contour(ring: &LineString<f64>) -> Measurement<Contour2> {
    let points = ring.0.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>();
    Contour2::from_finite_ring(&points).map_err(query_error)
}

/// Check the displayed polyline as a separate artifact. Import its finite
/// coordinates as exact dyadics, including implicit closure. Keep defects
/// in other rings visible if one ring cannot be reconstructed or tested.
pub(super) fn display_contacts(
    report: &MultiPolygon<f64>,
    name: &str,
    findings: &mut Vec<Violation>,
) -> Vec<[f64; 2]> {
    let mut markers = Markers::default();
    for (index, ring) in report
        .0
        .iter()
        .flat_map(|p| std::iter::once(p.exterior()).chain(p.interiors()))
        .enumerate()
    {
        let result = markers.line_contacts(ring);
        super::sanity::source_result(
            result,
            &[name],
            || vec![subject("display-ring", index)],
            findings,
        );
    }
    markers.locations
}
