//! Width proofs, local round openings and legend size checks.
//!
//! Enumerate native source profiles before requesting any report coordinates.
//! A local failure stays with its original index. A failed enumeration or
//! shared work denial blocks the layer, including previously collected results.

use crate::checks::{
    geometry_uncertainty_violation,
    measurements::{bounds_center, report_point},
    review_layers,
};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation, ViolationPolygon};
use crate::scalar::{compare, try_compare};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};
use hypercurve::{CurveRegion2, Point2, Segment2};
use std::cmp::Ordering;

/// Require a positive minimum and one convex native material contour.
/// The proof is optional. Holes, unsupported curves or undecided predicates
/// leave the caller responsible for the opening and its error handling.
fn convex_width_at_least(region: &CurveRegion2, minimum: &Scalar) -> bool {
    let Ok(Some(native)) = region.native_contours_fast_path() else {
        return false;
    };
    let [contour] = native.material_contours() else {
        return false;
    };
    native.hole_contours().is_empty()
        && crate::scalar::gt(minimum, &Scalar::zero())
        && certify_width(contour.segments(), minimum).unwrap_or(false)
}

/// Test the same proof directly on a polygon outside a layer review.
/// Without a valid source and a STRICT receipt it must decline.
#[cfg(test)]
pub(super) fn convex_polygon_width_at_least(
    polygon: &crate::geometry::Polygon,
    minimum: &Scalar,
) -> bool {
    crate::operations::evaluate("convex-width", None, || {
        Ok(convex_width_at_least(polygon.try_exact_region()?, minimum))
    })
    .unwrap_or(false)
}

/// A closed material loop on one circle has width equal to its diameter.
/// Otherwise prove convexity before using a smooth curvature bound or the
/// inscribed polygon through span endpoints. Its support width is a lower
/// bound in every direction, including when an arc bulges beyond its chord.
fn certify_width(segments: &[Segment2], minimum: &Scalar) -> Option<bool> {
    let squared = minimum * minimum;
    if let Segment2::Arc(first) = segments.first()?
        && segments.iter().all(|edge| {
            matches!(edge, Segment2::Arc(arc)
            if arc.is_clockwise() == first.is_clockwise()
                && arc.center() == first.center()
                && arc.radius_squared_ref() == first.radius_squared_ref())
        })
    {
        return Some(compare(&(first.radius_squared_ref() * Scalar::from(4)), &squared)?.is_ge());
    }
    if segments.len() < 3 {
        return None;
    }
    let Traversal { ccw, smooth } = convex_traversal(segments)?;
    // Between opposite supports of a smooth convex loop the tangent
    // turns through pi with no jumps. An arc contributes r sin(theta)
    // d theta in the width direction, measured from the initial tangent.
    // Lines contribute nonnegative distances. Integrating from 0 to pi
    // gives a lower bound of twice the smallest arc radius.
    if smooth
        && segments.iter().all(|edge| match edge {
            Segment2::Line(_) => true,
            Segment2::Arc(arc) => {
                crate::scalar::ge(&(arc.radius_squared_ref() * Scalar::from(4)), &squared)
            }
        })
    {
        return Some(true);
    }
    calipers(segments, ccw, &squared)
}

/// Directed unnormalized XY tangent. A positive scale preserves angular order.
pub(super) type Tangent = (Scalar, Scalar);

/// Start and end tangents in traversal order. The radial vector rotates a
/// quarter turn toward the direction of motion on a circular span.
pub(super) fn tangents(edge: &Segment2) -> (Tangent, Tangent) {
    match edge {
        Segment2::Line(line) => {
            let direction = line.end().delta_from(line.start());
            (direction.clone(), direction)
        }
        Segment2::Arc(arc) => {
            let tangent = |point: &Point2| {
                let (x, y) = point.delta_from(arc.center());
                if arc.is_clockwise() { (y, -x) } else { (-y, x) }
            };
            (tangent(arc.start()), tangent(arc.end()))
        }
    }
}

/// Cut the direction circle at both horizontal rays. Assign opposite rays
/// to opposite halves so a semicircle changes half exactly once.
fn upper(direction: &Tangent) -> Option<bool> {
    let zero = Scalar::zero();
    match compare(&direction.1, &zero)? {
        Ordering::Greater => Some(true),
        Ordering::Less => Some(false),
        Ordering::Equal => match compare(&direction.0, &zero)? {
            Ordering::Greater => Some(true),
            Ordering::Less => Some(false),
            Ordering::Equal => None,
        },
    }
}

/// Properties established by walking one complete convex boundary.
struct Traversal {
    /// Positive turns place the bounded side on the left.
    ccw: bool,
    /// All adjoining spans have codirected tangents, including at closure.
    smooth: bool,
}

/// Require exactly one monotone revolution of the tangent, including the
/// closing join. Local turn signs alone also accept multiply wound stars.
/// An arc may span at most a half turn. At joins, allow straight continuation
/// but decline reversals. Track tangent continuity separately.
fn convex_traversal(edges: &[Segment2]) -> Option<Traversal> {
    let mut smooth = true;
    let mut direction = None;
    let mut crossings = 0;
    let mut previous = tangents(edges.last()?).1;
    let mut half = upper(&previous)?;
    for edge in edges {
        let (start, end) = tangents(edge);
        let arc = match edge {
            Segment2::Arc(arc) => Some(!arc.is_clockwise()),
            Segment2::Line(_) => None,
        };
        for (next, sweep) in
            std::iter::once((start, None)).chain(arc.map(|sense| (end, Some(sense))))
        {
            let cross = Scalar::diff_of_products(&previous.0, &next.1, &previous.1, &next.0);
            let turn = match compare(&cross, &Scalar::zero())? {
                Ordering::Greater => Some(true),
                Ordering::Less => Some(false),
                Ordering::Equal => {
                    let dot = Scalar::dot2_refs([&previous.0, &previous.1], [&next.0, &next.1]);
                    let required = if sweep.is_some() {
                        Ordering::Less
                    } else {
                        Ordering::Greater
                    };
                    if compare(&dot, &Scalar::zero())? != required {
                        return None;
                    }
                    sweep
                }
            };
            if let Some(ccw) = turn {
                if sweep.is_some_and(|sense| sense != ccw)
                    || direction.is_some_and(|sense| sense != ccw)
                {
                    return None;
                }
                smooth &= sweep.is_some();
                direction = Some(ccw);
            }
            let next_half = upper(&next)?;
            crossings += usize::from(next_half != half);
            if crossings > 2 {
                return None;
            }
            half = next_half;
            previous = next;
        }
    }
    direction
        .filter(|_| crossings == 2)
        .map(|ccw| Traversal { ccw, smooth })
}

/// For each chord of the inscribed convex polygon, advance the opposite
/// support while the oriented cross product increases. The first maximum
/// suffices on a parallel edge. Require a positive span and compare its
/// square against the squared limit times the squared chord length.
/// An early plateau can only underestimate the width and decline this proof.
fn calipers(edges: &[Segment2], ccw: bool, squared: &Scalar) -> Option<bool> {
    let mut opposite = 1;
    let mut advances = 0;
    for edge in edges {
        let a = edge.start();
        let (x, y) = edge.end().delta_from(a);
        let length_squared = Scalar::dot2_refs([&x, &y], [&x, &y]);
        let projection = |point: &Point2| {
            let (dx, dy) = point.delta_from(a);
            let cross = Scalar::diff_of_products(&x, &dy, &y, &dx);
            if ccw { cross } else { -cross }
        };
        let mut span = projection(edges[opposite].start());
        loop {
            let next = (opposite + 1) % edges.len();
            let value = projection(edges[next].start());
            if compare(&value, &span)?.is_le() {
                break;
            }
            advances += 1;
            if advances > 2 * edges.len() {
                return None;
            }
            opposite = next;
            span = value;
        }
        if compare(&span, &Scalar::zero())?.is_le()
            || compare(&(&span * &span), &(squared * length_squared))?.is_lt()
        {
            return Some(false);
        }
    }
    Some(true)
}

/// An opening can lose several independent components. Keep any failed
/// components alongside the shapes that were successfully measured.
#[derive(Default)]
struct IslandReview {
    /// Area-qualified losses or the original profile selected for review.
    shapes: Vec<ViolationPolygon>,
    /// Local failures to label with the source index after the review.
    failures: Vec<Violation>,
    /// True for a whole copper profile retained by the fragment cap.
    complex: bool,
}

/// Profile checks differ in which whole islands require review.
#[derive(Clone, Copy, PartialEq, Eq)]
enum WidthRule {
    /// Retain globally undersized copper and complex candidates before opening.
    Copper,
    /// Use the axis test only when opening yields no reportable loss.
    Legend,
}

impl WidthRule {
    /// Stable rule identifier used for warnings and attributed failures.
    fn check(self) -> &'static str {
        match self {
            Self::Copper => "minimum-copper-neck-width",
            Self::Legend => "silkscreen-min-width",
        }
    }

    /// Check native support width, then area and positive axis span. A
    /// residual is a subset of the original, so it cannot exceed the area
    /// threshold if the original is already at or below it.
    fn measure(
        self,
        profile: NativeProfile<'_>,
        name: &str,
        width: &Scalar,
        min_area: &Scalar,
        result: &mut IslandReview,
    ) -> Result<(), PcbGeometryUncertainty> {
        /// Count all exterior and hole fragments before a copper opening.
        const MAX_MORPHOLOGY_FRAGMENTS: usize = 256;

        let native = match profile {
            NativeProfile::Retained(polygon) => polygon.try_exact_region()?,
            NativeProfile::Component(component) => component.as_ref(),
        };
        if convex_width_at_least(native, width)
            || try_compare(&profile.area(name)?, min_area)?.is_le()
        {
            return Ok(());
        }
        let Some(bounds) = profile.bounds(name)? else {
            return Ok(());
        };
        let span = super::short_span(bounds)?;
        let narrow =
            try_compare(&span, &Scalar::zero())?.is_gt() && try_compare(&span, width)?.is_lt();
        if self == Self::Copper {
            // One undersized axis span already bounds the minimum width
            // from above. Excess complexity alone proves no width defect.
            result.complex = !narrow
                && native
                    .boundary_loops()
                    .iter()
                    .map(|boundary| boundary.len())
                    .sum::<usize>()
                    > MAX_MORPHOLOGY_FRAGMENTS;
            if narrow || result.complex {
                result.shapes = profile.shapes_above(name, min_area)?;
                return Ok(());
            }
        }

        let check = self.check();
        let island = profile.region(name);
        let loss = super::openings::opening_loss(&island, &crate::scalar::half(width), check, name);
        if let Some(lost) = crate::checks::record_result(&mut result.failures, loss) {
            super::append_material_shapes(
                &lost,
                name,
                min_area,
                check,
                &[name],
                &mut result.failures,
                &mut result.shapes,
            )?;
            if self == Self::Legend
                && narrow
                && result.shapes.is_empty()
                && result.failures.is_empty()
            {
                result.shapes = profile.shapes_above(name, min_area)?;
            }
        }
        Ok(())
    }

    /// Each worker establishes its own STRICT observation. Refusals are
    /// local unless a shared denial invalidates the enclosing layer review.
    fn island(
        self,
        profile: NativeProfile<'_>,
        name: &str,
        width: &Scalar,
        min_area: &Scalar,
    ) -> IslandReview {
        let check = self.check();
        crate::operations::evaluate(check, Some(name), || {
            let mut result = IslandReview::default();
            self.measure(profile, name, width, min_area, &mut result)?;
            Ok(result)
        })
        .unwrap_or_else(|error| IslandReview {
            failures: vec![geometry_uncertainty_violation(
                check,
                vec![name.into()],
                error,
            )],
            ..IslandReview::default()
        })
    }

    /// Collect independent failures in source order and group the reportable
    /// shapes in one warning. No successful geometry is inferred for a failure.
    fn review(
        self,
        name: &str,
        region: &PcbRegion,
        width: &Scalar,
        min_area: &Scalar,
    ) -> Vec<Violation> {
        let check = self.check();
        review_layers(check, &[name], |findings| {
            let profiles = region.native_profiles()?;
            let mut shapes = Vec::new();
            let mut retained = 0;
            let mut collect = |index, result: IslandReview| {
                findings.extend(
                    result
                        .failures
                        .into_iter()
                        .map(|error| error.with_island_index(index)),
                );
                shapes.extend(result.shapes);
                retained += usize::from(result.complex);
            };
            let screen = |profile| self.island(profile, name, width, min_area);
            let workers = self.workers(profiles.len());
            if workers > 1 {
                for (index, result) in screen_parallel(&profiles, workers, screen)
                    .into_iter()
                    .enumerate()
                {
                    collect(index, result);
                }
            } else {
                for (index, profile) in profiles.into_iter().enumerate() {
                    if hypersolve::work_budget::exhaustion().is_some() {
                        // The enclosing review will reject all partial output.
                        return Ok(());
                    }
                    collect(index, screen(profile));
                }
            }
            if !shapes.is_empty() {
                let message = match self {
                    Self::Legend => {
                        format!("silkscreen features are removed by opening with width {width}")
                    }
                    Self::Copper if retained == 0 => {
                        format!("copper features are removed by opening with width {width}")
                    }
                    Self::Copper => format!(
                        "review copper against width {width}. The complexity limit of 256 boundary fragments prevented opening on {retained} island(s)"
                    ),
                };
                findings.push(Violation::new(
                    check,
                    Severity::Warning,
                    vec![name.into()],
                    None,
                    shapes,
                    vec![],
                    Some(message),
                ));
            }
            Ok(())
        })
    }

    /// Keep small reviews and legend checks serial. Work limits, growth
    /// guards and cancellation frames belong to the calling thread. Never
    /// distribute a review while any such frame is active.
    fn workers(self, count: usize) -> usize {
        if self != Self::Copper || count < 64 || hypersolve::work_budget::is_active() {
            return 1;
        }
        std::thread::available_parallelism().map_or(1, |n| n.get().min(4))
    }
}

/// Assign one profile and its exclusive output slot at a time. The caller
/// participates, so a denied thread creation only reduces parallelism.
/// All spawned workers finish before any result is inspected. The queue
/// needs one slot per profile, with at most four live geometry operations.
fn screen_parallel<'a>(
    profiles: &[NativeProfile<'a>],
    workers: usize,
    screen: impl Fn(NativeProfile<'a>) -> IslandReview + Sync,
) -> Vec<IslandReview> {
    let mut results: Vec<_> = profiles.iter().map(|_| IslandReview::default()).collect();
    let tasks = std::sync::Mutex::new(profiles.iter().zip(&mut results));
    let work = || loop {
        let task = tasks
            .lock()
            .expect("only advancing a slice iterator")
            .next();
        let Some((&profile, output)) = task else {
            break;
        };
        *output = screen(profile);
    };
    std::thread::scope(|scope| {
        for _ in 1..workers {
            if std::thread::Builder::new()
                .spawn_scoped(scope, work)
                .is_err()
            {
                break;
            }
        }
        work();
    });
    results
}

/// Screen copper profiles individually. Authored profiles may overlap, so
/// this does not measure necks in the layer union. Skip certified wide convex
/// profiles and areas at or below `min_area`. Retain a whole profile if a
/// positive axis extent is too small or its native loops exceed 256 fragments.
/// That complexity flag alone cannot prove a narrow feature.
///
/// Otherwise report material lost by round opening at half `min_width`.
/// Negative widths reverse the offset order. Independent failures keep their
/// profile indices. Enumeration failure or shared work denial blocks the
/// layer. Unbudgeted layers with at least 64 profiles can use up to four
/// threads, preserving output order.
pub fn min_copper_neck_width(
    copper_name: &str,
    copper: &PcbRegion,
    min_width: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    WidthRule::Copper.review(copper_name, copper, min_width, min_area)
}

/// Screen each legend profile by round opening at half `min_width`.
/// Negative widths reverse the offset order. Skip convex profiles with a
/// certified sufficient width. When no reportable loss remains, a positive
/// undersized axis extent also qualifies. Only areas above `min_area` count.
/// Report failures stay local. Shared denial or failed enumeration blocks
/// the whole check.
pub fn silkscreen_min_width(
    silk_name: &str,
    silk: &PcbRegion,
    min_width: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    WidthRule::Legend.review(silk_name, silk, min_width, min_area)
}

/// Compare the larger native axis span of each legend profile above
/// `min_area` with `min_text_height`. Equality passes. A nonpositive
/// height disables the check. Long strokes can pass even when very thin.
///
/// This proxy cannot recover glyphs, font metrics or mirroring. Only a
/// finding needs a finite drawing and bounding-box midpoint, which can
/// lie outside concave material. A local failure keeps its profile index.
/// Shared work denial or a failed enumeration blocks the whole review.
pub fn silkscreen_text_height_readiness(
    silk_name: &str,
    silk: &PcbRegion,
    min_text_height: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    /// Stable report identifier shared by the proxy and its failures.
    const CHECK: &str = "silkscreen-text-height-readiness";
    review_layers(CHECK, &[silk_name], |findings| {
        if try_compare(min_text_height, &Scalar::zero())?.is_le() {
            return Ok(());
        }
        for (index, profile) in silk.native_profiles()?.into_iter().enumerate() {
            let inspect = || {
                if try_compare(&profile.area(silk_name)?, min_area)?.is_le() {
                    return Ok(None);
                }
                let Some(bounds) = profile.bounds(silk_name)? else {
                    return Ok(None);
                };
                let width = &bounds[2] - &bounds[0];
                let height = &bounds[3] - &bounds[1];
                let apparent_height = if try_compare(&width, &height)?.is_ge() {
                    width
                } else {
                    height
                };
                if try_compare(&apparent_height, min_text_height)?.is_ge() {
                    return Ok(None);
                }
                let location = report_point(&bounds_center(&bounds))?;
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![silk_name.into()],
                    Some(index),
                    multipolygon_to_shapes_scalar(&profile.report(silk_name)?, min_area)?,
                    vec![location],
                    Some(format!(
                        "silkscreen island apparent text height {apparent_height:#.6} is below minimum {min_text_height:#.6}; review legend, polarity, and pin-1 mark legibility",
                        apparent_height = apparent_height.diagnostic_decimal(-256),
                        min_text_height = min_text_height.diagnostic_decimal(-256),
                    )),
                )))
            };
            match inspect() {
                Ok(Some(warning)) => findings.push(warning),
                Ok(None) => {}
                Err(error) => findings.push(
                    geometry_uncertainty_violation(CHECK, vec![silk_name.into()], error)
                        .with_island_index(index),
                ),
            }
        }
        Ok(())
    })
}

/// A live thread-local budget must select the serial review even on a
/// large layer. Leaving the frame restores the host's worker allowance.
#[test]
fn width_workers_respect_the_enclosing_scope() {
    use hypersolve::work_budget::{WorkBudget, with_budget, with_coefficient_bit_limit};
    let rule = WidthRule::Copper;
    let ordinary = rule.workers(128);
    assert_eq!(
        ordinary,
        std::thread::available_parallelism().map_or(1, |n| n.get().min(4))
    );
    assert_eq!(rule.workers(63), 1);
    assert_eq!(WidthRule::Legend.workers(128), 1);
    let probe = || rule.workers(128);
    assert_eq!(with_budget(WorkBudget::UNLIMITED, probe).result.unwrap(), 1);
    assert_eq!(with_coefficient_bit_limit(16, probe).result.unwrap(), 1);
    assert_eq!(probe(), ordinary);
}

/// Exercise the scoped worker's Send and Sync requirements with borrowed
/// profiles. A wide island between two narrow ones must keep its own empty
/// slot even if the workers finish out of order or the caller runs alone.
#[test]
fn width_workers_preserve_borrowed_profile_order() {
    use super::tests::square;
    let polygons = [
        square(12.0, 0.0, 13.0, 1.0),
        square(4.0, 0.0, 7.0, 3.0),
        square(0.0, 0.0, 1.0, 1.0),
    ];
    let profiles = polygons.each_ref().map(NativeProfile::Retained);
    let width = Scalar::from(2);
    let min_area = Scalar::zero();
    for workers in [1, 4] {
        let results = screen_parallel(&profiles, workers, |profile| {
            WidthRule::Copper.island(profile, "top", &width, &min_area)
        });
        assert_eq!(results.len(), profiles.len());
        for (review, x) in results.iter().zip([Some(12.0), None, Some(0.0)]) {
            assert!(review.failures.is_empty());
            assert!(!review.complex);
            if let Some(x) = x {
                assert_eq!(review.shapes.len(), 1);
                assert_eq!(review.shapes[0].exterior[0], [x, 0.0]);
            } else {
                assert!(review.shapes.is_empty());
            }
        }
    }
}
