//! Direct raster-boundary construction for native filled curve topology.
//!
//! Every solid pixel is an exact unit cell on an integer lattice. The tracer
//! emits only cell edges adjacent to empty space, joins those directed edges
//! into closed loops, and hands the loops directly to Hypercurve. No SVG
//! string, parser, or floating-point coordinate conversion participates in the
//! topology decision.

use crate::context::GeometryDecisions;
use crate::errors::ValidationError;
use crate::solid::{reserve_additional, reserved};
use crate::{GeometryContext, GeometryOutcome};
use hypercurve::{Contour2, CurveRegion2, LineSeg2, Point2, Segment2};
use hyperreal::{Real, RealSign};
use image::GrayImage;

/// Report for direct integer-grid raster tracing.
///
/// Counts describe the input cells and emitted boundary work before native
/// admission. They are not final segment counts or resource budgets. Exactness
/// is relative to the thresholded cell model, not the scene represented by the
/// raster. Keep the [`GeometryOutcome`] from [`from_image`] when a later
/// operation must also account for admission certainty.
#[derive(Clone, Debug)]
pub struct RasterTraceReport {
    /// Native filled region after loop orientation and material/hole admission.
    region: CurveRegion2,
    /// Source width in pixels, including empty columns.
    width: u32,
    /// Source height in pixels, including empty rows.
    height: u32,
    /// Number of source pixels whose grayscale value met the inclusive threshold.
    solid_pixel_count: usize,
    /// Exposed unit edges before collinear runs are simplified.
    boundary_edge_count: usize,
    /// Number of traced loops submitted to native contour/region admission.
    contour_count: usize,
}

impl RasterTraceReport {
    /// Return the constructed exact-grid region.
    pub const fn region(&self) -> &CurveRegion2 {
        &self.region
    }

    /// Discard dimensions and counts. To retain certainty, use
    /// `outcome.map(RasterTraceReport::into_region)` before the next operation.
    pub fn into_region(self) -> CurveRegion2 {
        self.region
    }

    /// Return the source raster width.
    pub const fn width(&self) -> u32 {
        self.width
    }

    /// Return the source raster height.
    pub const fn height(&self) -> u32 {
        self.height
    }

    /// Return the number of pixels at or above the threshold.
    pub const fn solid_pixel_count(&self) -> usize {
        self.solid_pixel_count
    }

    /// Return exposed unit-edge count before collinear simplification.
    /// A long straight run contributes one count per pixel edge, not one per final segment.
    pub const fn boundary_edge_count(&self) -> usize {
        self.boundary_edge_count
    }

    /// Return the number of closed loops handed to Hypercurve.
    pub const fn contour_count(&self) -> usize {
        self.contour_count
    }
}

/// Integer pixel corner used for exact endpoint identity and outgoing-edge lookup.
/// Coordinates keep the raster's row direction; no Y reflection is applied.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct GridPoint {
    /// Horizontal cell-corner coordinate, possibly at the image's right edge.
    x: u32,
    /// Vertical cell-corner coordinate, possibly at the image's final row boundary.
    y: u32,
}

/// Directed exposed cell edge with selected material on its left in numeric XY coordinates.
/// The raster emitter supplies distinct axis-aligned unit endpoints.
#[derive(Clone, Copy, Debug)]
struct GridEdge {
    /// Traversal origin used as the outgoing index key.
    start: GridPoint,
    /// Traversal destination where the next unused edge is selected.
    end: GridPoint,
}

/// Trace pixels at or above `threshold` as exact closed unit cells.
///
/// Pixel `(x, y)` occupies `[x, x + 1] × [y, y + 1]`. Rows keep their numeric
/// direction. Adjacent selected cells share no internal boundary. At diagonal
/// contacts the walk turns toward the selected cell. A zero threshold selects
/// the entire raster. Empty images and empty selections give an empty region.
///
/// The receipt covers native line construction, orientation and filled-region
/// admission under `context`. It gives no accuracy guarantee for the scene that
/// produced the raster. The report counts exposed edges before simplification
/// and closed walks before regularization.
///
/// A failed trace, unresolved predicate, refused workspace or native rejection
/// returns a typed error without a partial region. Tracing uses storage
/// proportional to exposed edges. Native arrangements, scalar storage and
/// total work have no such bound.
pub fn from_image(
    img: &GrayImage,
    threshold: u8,
    context: GeometryContext,
) -> Result<GeometryOutcome<RasterTraceReport>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let mut edges = Vec::new();
    let mut solid_pixel_count = 0usize;

    let mut emit = |edge| -> Result<(), ValidationError> {
        reserve_additional(&mut edges, 1)?;
        edges.push(edge);
        Ok(())
    };
    for (x, y, pixel) in img.enumerate_pixels() {
        if pixel[0] < threshold {
            continue;
        }
        solid_pixel_count += 1;

        let x1 = x + 1;
        let y1 = y + 1;
        if y == 0 || !pixel_is_solid(img, x, y - 1, threshold) {
            emit(GridEdge::new(x, y, x1, y))?;
        }
        if x1 == img.width() || !pixel_is_solid(img, x1, y, threshold) {
            emit(GridEdge::new(x1, y, x1, y1))?;
        }
        if y1 == img.height() || !pixel_is_solid(img, x, y1, threshold) {
            emit(GridEdge::new(x1, y1, x, y1))?;
        }
        if x == 0 || !pixel_is_solid(img, x - 1, y, threshold) {
            emit(GridEdge::new(x, y1, x, y))?;
        }
    }

    let boundary_edge_count = edges.len();
    let (material, holes) =
        decisions.exact_curve(|| trace_boundary_loops(&edges, &decisions))?;
    drop(edges);
    let contour_count = material.len() + holes.len();
    let region =
        decisions.exact_curve(|| CurveRegion2::try_from_native_contours(material, holes))?;
    Ok(decisions.finish(RasterTraceReport {
        region,
        width: img.width(),
        height: img.height(),
        solid_pixel_count,
        boundary_edge_count,
        contour_count,
    }))
}

impl GridEdge {
    /// Stores endpoints without validating axis alignment, length or nondegeneracy.
    /// The exposed-cell emitter establishes those invariants before traversal.
    const fn new(start_x: u32, start_y: u32, end_x: u32, end_y: u32) -> Self {
        Self {
            start: GridPoint {
                x: start_x,
                y: start_y,
            },
            end: GridPoint { x: end_x, y: end_y },
        }
    }

    /// Encodes +X, +Y, -X, -Y as 0, 1, 2, 3 for turn selection.
    /// Accepts any nonzero axis-aligned length; diagonal or zero edges panic as
    /// violations of the emitter's invariant.
    fn direction(self) -> u8 {
        match (self.end.x.cmp(&self.start.x), self.end.y.cmp(&self.start.y)) {
            (std::cmp::Ordering::Greater, std::cmp::Ordering::Equal) => 0,
            (std::cmp::Ordering::Equal, std::cmp::Ordering::Greater) => 1,
            (std::cmp::Ordering::Less, std::cmp::Ordering::Equal) => 2,
            (std::cmp::Ordering::Equal, std::cmp::Ordering::Less) => 3,
            _ => unreachable!("raster boundary edges are axis-aligned unit segments"),
        }
    }
}

/// Inclusive grayscale threshold at a caller-validated in-bounds pixel.
/// All neighbors are bounds-checked by the emitter before this indexing call.
fn pixel_is_solid(img: &GrayImage, x: u32, y: u32, threshold: u8) -> bool {
    img.get_pixel(x, y)[0] >= threshold
}

/// Walk exposed unit edges in emitter order, returning material then holes.
///
/// A sorted permutation groups outgoing edges by start, with emitter index
/// breaking ties. A corner has at most two exits. Prefer the positive turn
/// at a diagonal contact. Only turns need vertices because cell boundaries
/// cannot backtrack. The closing turn decides whether to keep the seed.
///
/// Requires the emitter's oriented cell edges. An open walk, zero signed
/// area or failed native construction discards both bins. A contour can
/// touch itself at a corner. Native regularization decides the final loops.
fn trace_boundary_loops(
    edges: &[GridEdge],
    decisions: &GeometryDecisions,
) -> Result<(Vec<Contour2>, Vec<Contour2>), ValidationError> {
    let mut outgoing = reserved(edges.len())?;
    outgoing.extend(0..edges.len());
    outgoing.sort_unstable_by_key(|&index| (edges[index].start, index));
    let mut used = reserved(edges.len())?;
    used.resize(edges.len(), false);
    let mut material = Vec::new();
    let mut holes = Vec::new();
    let mut points = Vec::new();
    for (seed, first) in edges.iter().enumerate() {
        if used[seed] {
            continue;
        }
        points.clear();
        reserve_additional(&mut points, 1)?;
        points.push(first.start);
        let mut current = seed;
        loop {
            used[current] = true;
            let edge = edges[current];
            if edge.end == first.start {
                if edge.direction() == first.direction() {
                    points.remove(0);
                }
                break;
            }
            let start = outgoing.partition_point(|&index| edges[index].start < edge.end);
            current = outgoing[start..]
                .iter()
                .copied()
                .take_while(|&index| edges[index].start == edge.end)
                .filter(|&index| !used[index])
                .min_by_key(|&index| turn_priority(edge.direction(), edges[index].direction()))
                .ok_or(ValidationError::OpenRasterBoundary {
                    x: edge.end.x,
                    y: edge.end.y,
                })?;
            if edge.direction() != edges[current].direction() {
                reserve_additional(&mut points, 1)?;
                points.push(edge.end);
            }
        }

        let contour = grid_loop_to_contour(&points)?;
        let area = contour
            .signed_area()?
            .ok_or(ValidationError::UnsupportedPrimitive {
                reason: "signed area unavailable for raster lines",
            })?;
        let bin = match decisions.sign(&area, "raster contour orientation")? {
            RealSign::Positive => &mut material,
            RealSign::Negative => &mut holes,
            RealSign::Zero => return Err(ValidationError::DegenerateRasterContour),
        };
        reserve_additional(bin, 1)?;
        bin.push(contour);
    }
    Ok((material, holes))
}

/// Ranks a positive quarter turn, straight motion, negative quarter turn and reversal.
/// Inputs must be direction codes 0..=3 from [`GridEdge::direction`]; smaller
/// output wins. Positive turn refers to numeric XY orientation, not screen Y.
fn turn_priority(incoming: u8, outgoing: u8) -> u8 {
    match (outgoing + 4 - incoming) % 4 {
        1 => 0,
        0 => 1,
        3 => 2,
        2 => 3,
        _ => unreachable!(),
    }
}

/// Close the walk with exact lines. Preserve independent endpoint owners
/// in traversal order because native replay records their sharing pattern.
/// Propagate refused coordinate owners and native degeneracy or connection
/// errors before assigning any filled-region role.
fn grid_loop_to_contour(points: &[GridPoint]) -> Result<Contour2, ValidationError> {
    let mut segments = reserved(points.len())?;
    for index in 0..points.len() {
        let start = grid_point(points[index])?;
        let end = grid_point(points[(index + 1) % points.len()])?;
        segments.push(Segment2::Line(LineSeg2::try_new(start, end)?));
    }
    Ok(Contour2::try_new(segments)?)
}

/// Preserve unit scale and numeric Y. A refused coordinate owner retains its
/// native storage cause, distinct from a refused tracing table.
fn grid_point(point: GridPoint) -> Result<Point2, ValidationError> {
    Ok(Point2::try_from([Real::from(point.x), Real::from(point.y)])?)
}

/// Raster count/ownership witnesses for empty input, holes and diagonal contacts.
#[cfg(test)]
mod tests {
    use super::*;

    use image::Luma;

    /// Requires native material/hole loop counts, propagating classification failures.
    fn assert_role_counts(region: &CurveRegion2, expected: (usize, usize)) {
        let actual = region
            .loop_role_counts()
            .expect("raster topology should classify");
        assert_eq!(actual, expected);
    }

    /// A malformed emitter stream cannot publish a partial walk. Keep the
    /// destination coordinates and distinguish it from a storage failure.
    #[test]
    fn open_walk_names_the_missing_corner() {
        let decisions = GeometryDecisions::new(GeometryContext::STRICT);
        let error =
            trace_boundary_loops(&[GridEdge::new(3, 2, 4, 2)], &decisions).unwrap_err();
        assert_eq!(error, ValidationError::OpenRasterBoundary { x: 4, y: 2 });
        assert_eq!(error.kind(), crate::errors::ValidationErrorKind::Geometry);
    }

    /// A zero-by-zero raster produces empty geometry and no traced work.
    #[test]
    fn empty_image_returns_an_empty_report_without_panicking() {
        let report = from_image(&GrayImage::new(0, 0), 128, GeometryContext::STRICT)
            .unwrap()
            .require_certified()
            .unwrap();
        assert!(report.region().is_empty());
        assert_eq!(report.solid_pixel_count(), 0);
        assert_eq!(report.boundary_edge_count(), 0);
        assert_eq!(report.contour_count(), 0);
    }

    /// Six solid cells expose ten unit edges and one material loop without holes.
    /// The ten unit edges must simplify to four final straight segments.
    #[test]
    fn solid_rectangle_collapses_pixel_edges_to_four_exact_segments() {
        let image = GrayImage::from_pixel(3, 2, Luma([255]));
        let report = from_image(&image, 128, GeometryContext::STRICT)
            .unwrap()
            .require_certified()
            .unwrap();
        assert_eq!(report.solid_pixel_count(), 6);
        assert_eq!(report.boundary_edge_count(), 10);
        assert_eq!(report.contour_count(), 1);
        assert_role_counts(report.region(), (1, 0));
        assert_eq!(report.region().boundary_loops()[0].curves().unwrap().len(), 4);
    }

    /// Removing the center cell of a 3x3 block yields one material loop and one hole.
    #[test]
    fn ring_preserves_one_material_and_one_hole() {
        let image = GrayImage::from_fn(3, 3, |x, y| {
            if x == 1 && y == 1 {
                Luma([0])
            } else {
                Luma([255])
            }
        });
        let report = from_image(&image, 128, GeometryContext::STRICT)
            .unwrap()
            .require_certified()
            .unwrap();
        assert_eq!(report.contour_count(), 2);
        assert_role_counts(report.region(), (1, 1));
    }

    /// Two corner-touching cells remain separate material loops under the turn rule.
    #[test]
    fn diagonal_pixels_remain_two_four_connected_components() {
        let image =
            GrayImage::from_fn(2, 2, |x, y| if x == y { Luma([255]) } else { Luma([0]) });
        let report = from_image(&image, 128, GeometryContext::STRICT)
            .unwrap()
            .require_certified()
            .unwrap();
        assert_eq!(report.contour_count(), 2);
        assert_role_counts(report.region(), (2, 0));
    }
}
