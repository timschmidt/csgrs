//! Exact-backed planar profile types used at Hyperdrc's report boundary.
//!
//! [`Polygon`] and [`MultiPolygon`] deliberately resemble the small subset of
//! the former finite polygon API used by parsers and reports, but every
//! topology-bearing polygon owns a
//! [`hypercurve::CurveRegion2`](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve).
//! Area, bounds, containment, and Boolean consumers therefore remain in
//! Hypercurve. Ring input also retains its pre-regularization traversal.

use std::sync::{Arc, OnceLock};

use hypercurve::{Contour2, CurveRegion2};
use hyperlimit::{Sign, classify_real_sign};
use hyperreal::Real;

use crate::PREDICATE_POLICY;
/// One report coordinate pair. Construction alone does not enforce finiteness.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coord<T = f64> {
    /// Horizontal coordinate.
    pub x: T,
    /// Vertical coordinate.
    pub y: T,
}

/// Ordered polyline coordinates. Polygon import permits implicit closure.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LineString<T = f64>(
    /// Vertices in traversal order, possibly empty or explicitly closed.
    pub Vec<Coord<T>>,
);

impl<T> From<Vec<Coord<T>>> for LineString<T> {
    /// Take ownership of the vertices in order without closing or validating the line.
    fn from(points: Vec<Coord<T>>) -> Self {
        Self(points)
    }
}

impl LineString<f64> {
    /// Iterates over coordinates.
    pub fn coords(&self) -> impl Iterator<Item = Coord<f64>> + '_ {
        self.0.iter().copied()
    }

    /// Iterates over coordinate references.
    pub fn coords_iter(&self) -> impl Iterator<Item = &Coord<f64>> {
        self.0.iter()
    }

    /// Sum signed shoelace products of the stored vertices as exact
    /// dyadics under STRICT, closing the traversal implicitly. A finite
    /// point or segment gives zero. Empty input, nonfinite coordinates
    /// and shared work denial are errors.
    ///
    /// Repeated windings count repeatedly and opposite traversals cancel.
    /// A display ring measures only its chords. Use [`Polygon::try_area`]
    /// for the filled native area including holes.
    pub fn signed_area(&self) -> Result<Real, crate::PcbGeometryUncertainty> {
        let operation = "signed-ring-area";
        crate::operations::evaluate(operation, None, || {
            exact_ring_signed_area(self).ok_or_else(|| {
                crate::operations::failure(operation, None, "missing or non-finite report vertices")
            })
        })
    }
}

/// Traversal evidence distinct from the filled region. Regularization can
/// split a bow tie or erase a retrace before outline inspection.
#[derive(Clone, Debug)]
enum OutlineSource {
    /// The profile was built around an existing native region. Its rings
    /// are display geometry and cannot establish contour incidence.
    Native,
    /// Native curves are available but the requested drawing could not be stored.
    Unsampled(
        /// Preserve the failed reservation across clones and rigid placement.
        Arc<crate::PcbGeometryUncertainty>,
    ),
    /// The stored rings are the original dyadic line input.
    Input,
    /// Original lines with a map from the source frame to the board.
    Mapped(
        /// Clones share immutable input geometry and the map to board space.
        Arc<MappedOutline>,
    ),
}

/// Keep the traversal separate from the regularized fill. Only the
/// finite-input constructor can treat drawing positions as exact vertices.
#[derive(Clone, Debug)]
enum OriginalRings {
    /// Original exterior followed by each original hole, before placement.
    Dyadic(
        /// Share all input vertices across later transforms.
        Arc<[LineString<f64>]>,
    ),
    /// A single source ring with exact coordinates before regularization.
    Exact {
        /// Preserve subdivisions and self contacts for outline rules.
        contour: Arc<Contour2>,
        /// First failed source vertex projection, retained through placement
        /// independently of native material and traversal.
        report_failure: Option<Arc<crate::PcbGeometryUncertainty>>,
    },
}

/// Retain source edges through rigid placement without rounding any join.
/// Only the original line rings and the latest map need to survive.
#[derive(Debug)]
struct MappedOutline {
    /// Immutable input in the local frame.
    rings: OriginalRings,
    /// Real and imaginary parts of the unit rotation factor.
    rotation: [Real; 2],
    /// Board-space image of the input origin.
    origin: [Real; 2],
}

/// Independent successful measurements shared only by copies with the
/// same native geometry and drawing. A transformed drawing starts cold.
#[derive(Debug, Default)]
struct Measurements {
    /// Filled integral used for native decisions.
    native_area: OnceLock<Real>,
    /// Single-profile report after rounding. Never sum cached rounded values.
    drawing_area: OnceLock<f64>,
    /// Successful native extrema, including certified absence.
    bounds: OnceLock<Option<[Real; 4]>>,
}

/// An exact-backed material profile with optional finite report rings.
/// Outline review also retains the original traversal for line input.
/// Equality compares display rings only.
#[derive(Clone, Debug)]
pub struct Polygon<T = f64> {
    /// Exterior report ring, also the input if the source is unplaced lines.
    exterior: LineString<T>,
    /// Hole report rings in input or component order.
    interiors: Vec<LineString<T>>,
    /// Source of the traversal consumed by board outline rules.
    outline: OutlineSource,
    /// Authoritative regularized fill for material decisions.
    region: Arc<CurveRegion2>,
    /// Native construction failure retained even with an empty placeholder.
    exact_construction_error: Option<Arc<str>>,
    /// Shared native and drawing measurements, each initialized on demand.
    measurements: Arc<Measurements>,
}

impl PartialEq for Polygon<f64> {
    /// Compare the exterior and ordered hole vertices, ignoring source and native geometry.
    fn eq(&self, other: &Self) -> bool {
        self.exterior == other.exterior && self.interiors == other.interiors
    }
}

impl Polygon<f64> {
    /// Import each finite coordinate as its exact binary value and close
    /// each ring implicitly. Keep the original lines for outline checks
    /// even if regularization separates the material into several faces.
    /// A construction failure is retained for checked queries.
    pub fn new(exterior: LineString<f64>, interiors: Vec<LineString<f64>>) -> Self {
        let (region, exact_construction_error) = match region_from_rings(&exterior, &interiors) {
            Ok(region) => (region, None),
            Err(error) => (CurveRegion2::empty(), Some(Arc::<str>::from(error))),
        };
        Self {
            exterior,
            interiors,
            outline: OutlineSource::Input,
            region: Arc::new(region),
            exact_construction_error,
            measurements: Arc::default(),
        }
    }

    /// Fill a single exact line ring with nonzero winding under STRICT.
    /// Require at least three vertices after removing an optional closing
    /// copy. Preserve the original contour, including repeated visits.
    /// A denied or invalid construction stays failed. Projection is
    /// independent and can leave a positive native polygon without a drawing.
    pub(crate) fn from_source_ring(points: &[[Real; 2]]) -> Self {
        let op = "source-ring";
        let native = crate::operations::evaluate(op, None, || {
            let contour = Contour2::from_real_ring(points)
                .map_err(|error| crate::operations::failure(op, None, error))?;
            let fill = CurveRegion2::try_from_native_material_contours(vec![contour.clone()])
                .map_err(|error| crate::operations::failure(op, None, error))?;
            Ok((fill, contour))
        });
        let (fill, contour) = match native {
            Ok(pair) => pair,
            Err(error) => return Self::from_sampled_region(Err(error.clone()), Err(error)),
        };
        let report = points
            .iter()
            .enumerate()
            .map(|(index, p)| {
                crate::projection::report_point(p)
                    .map(|[x, y]| Coord { x, y })
                    .map_err(|mut error| {
                        error.detail = format!("source vertex {index}: {}", error.detail);
                        error
                    })
            })
            .collect::<Result<Vec<_>, _>>();
        let (mut vertices, report_failure) = match report {
            Ok(vertices) => (vertices, None),
            Err(error) => (Vec::new(), Some(Arc::new(error))),
        };
        if points.first() != points.last()
            && let Some(first) = vertices.first().copied()
        {
            vertices.push(first);
        }
        let mut polygon = Self::from_exact_region(fill, LineString(vertices), vec![]);
        polygon.outline = OutlineSource::Mapped(Arc::new(MappedOutline {
            rings: OriginalRings::Exact {
                contour: Arc::new(contour),
                report_failure,
            },
            rotation: [Real::one(), Real::zero()],
            origin: [Real::zero(), Real::zero()],
        }));
        polygon
    }

    /// Builds a finite report profile around an already-authoritative region.
    pub(crate) fn from_exact_region(
        region: CurveRegion2,
        exterior: LineString<f64>,
        interiors: Vec<LineString<f64>>,
    ) -> Self {
        Self {
            exterior,
            interiors,
            outline: OutlineSource::Native,
            region: Arc::new(region),
            exact_construction_error: None,
            measurements: Arc::default(),
        }
    }

    /// Keep construction and drawing failures independent. A failed
    /// drawing has no exterior samples, even for positive native area.
    pub(super) fn from_sampled_region(
        native: Result<CurveRegion2, crate::PcbGeometryUncertainty>,
        report: Result<LineString<f64>, crate::PcbGeometryUncertainty>,
    ) -> Self {
        let (view, failure) = match report {
            Ok(ring) => (ring, None),
            Err(error) => (LineString::default(), Some(error)),
        };
        let mut polygon = match native {
            Ok(region) => Self::from_exact_region(region, view, vec![]),
            Err(error) => Self::from_exact_region(CurveRegion2::empty(), view, vec![])
                .with_exact_construction_error(error.to_string()),
        };
        if let Some(error) = failure {
            polygon.outline = OutlineSource::Unsampled(Arc::new(error));
        }
        polygon
    }

    /// Test both coordinates of every displayed vertex, including holes.
    pub(crate) fn has_non_finite_coordinates(&self) -> bool {
        self.exterior
            .0
            .iter()
            .chain(self.interiors.iter().flat_map(|ring| &ring.0))
            .any(|p| !p.x.is_finite() || !p.y.is_finite())
    }

    /// Reject absent or nonfinite drawings before publishing a retained report. A
    /// native measurement can still succeed without exterior vertices.
    /// Relabel retained failures with the supplied layer while keeping
    /// the original operation, point index and typed cause.
    pub(crate) fn require_report(
        &self,
        source: Option<&str>,
    ) -> Result<(), crate::PcbGeometryUncertainty> {
        let failure = match &self.outline {
            OutlineSource::Unsampled(error) => Some(error),
            OutlineSource::Mapped(mapped) => match &mapped.rings {
                OriginalRings::Exact { report_failure, .. } => report_failure.as_ref(),
                OriginalRings::Dyadic(_) => None,
            },
            OutlineSource::Input | OutlineSource::Native => None,
        };
        if let Some(error) = failure {
            let mut error = error.as_ref().clone();
            if let Some(source) = source {
                error.source = Some(source.to_owned());
            }
            return Err(error);
        }
        if self.exterior.0.is_empty() {
            return Err(crate::operations::failure(
                "report-projection",
                source,
                "missing exterior report vertices",
            ));
        }
        if let Some(index) = self.interiors.iter().position(|ring| ring.0.is_empty()) {
            return Err(crate::operations::failure(
                "report-projection",
                source,
                format!("missing report vertices for hole {index}"),
            ));
        }
        if self.has_non_finite_coordinates() {
            return Err(crate::operations::failure(
                "report-projection",
                source,
                "non-finite report coordinates",
            ));
        }
        Ok(())
    }

    /// Attach report rings to an existing native component without
    /// attributing its sampled edges to the original source.
    pub(crate) fn from_shared_exact_region(
        region: Arc<CurveRegion2>,
        exterior: LineString<f64>,
        interiors: Vec<LineString<f64>>,
    ) -> Self {
        Self {
            exterior,
            interiors,
            outline: OutlineSource::Native,
            region,
            exact_construction_error: None,
            measurements: Arc::default(),
        }
    }

    /// Borrow the original exact contour before fill or placement.
    /// Report coordinates can coincide even for distinct source vertices.
    pub(crate) fn source_contour(&self) -> Option<&Contour2> {
        if let OutlineSource::Mapped(source) = &self.outline
            && let OriginalRings::Exact { contour, .. } = &source.rings
        {
            return Some(contour);
        }
        None
    }

    /// Return original dyadic rings only where the input defines them.
    /// Their contacts and angles survive all rigid placements.
    pub(crate) fn outline_rings(&self) -> Option<(&LineString<f64>, &[LineString<f64>])> {
        match &self.outline {
            OutlineSource::Native | OutlineSource::Unsampled(_) => None,
            OutlineSource::Input => Some((&self.exterior, &self.interiors)),
            OutlineSource::Mapped(source) => match &source.rings {
                OriginalRings::Dyadic(rings) => rings.split_first(),
                OriginalRings::Exact { .. } => None,
            },
        }
    }

    /// Map a proved source contact or corner into board coordinates.
    /// Native geometry and unplaced input already use the board frame.
    pub(crate) fn outline_marker(&self, point: &hypercurve::Point2) -> [Real; 2] {
        if let OutlineSource::Mapped(source) = &self.outline {
            place_point(&source.rotation, &source.origin, point.x(), point.y())
        } else {
            [point.x().clone(), point.y().clone()]
        }
    }

    /// Preserve input traversal after a successful rigid transform.
    /// Compose maps in application order and retain the original rings
    /// only once, irrespective of the number of subsequent placements.
    pub(super) fn with_outline_placement(
        mut self,
        source: &Self,
        rotation: [Real; 2],
        origin: [Real; 2],
    ) -> Self {
        let placed = match &source.outline {
            OutlineSource::Native => return self,
            OutlineSource::Unsampled(_) => {
                self.outline = source.outline.clone();
                return self;
            }
            OutlineSource::Input => MappedOutline {
                rings: OriginalRings::Dyadic(
                    std::iter::once(&source.exterior)
                        .chain(&source.interiors)
                        .cloned()
                        .collect(),
                ),
                rotation,
                origin,
            },
            OutlineSource::Mapped(previous) => MappedOutline {
                rings: previous.rings.clone(),
                rotation: place_point(
                    &rotation,
                    &[Real::zero(), Real::zero()],
                    &previous.rotation[0],
                    &previous.rotation[1],
                ),
                origin: place_point(&rotation, &origin, &previous.origin[0], &previous.origin[1]),
            },
        };
        self.outline = OutlineSource::Mapped(Arc::new(placed));
        self
    }

    /// Duplicate the ordered display rings after report validation. Reserve
    /// each variable-length buffer before copying. The native fill, original
    /// traversal, diagnostics and successful measurements remain shared.
    pub(crate) fn copy_for_report(
        &self,
        source: Option<&str>,
    ) -> Result<Self, crate::PcbGeometryUncertainty> {
        let copy = |ring: &LineString<f64>| {
            let mut points = crate::operations::buffer(ring.0.len(), "report-projection", source)?;
            points.extend_from_slice(&ring.0);
            Ok::<_, crate::PcbGeometryUncertainty>(LineString(points))
        };
        let exterior = copy(&self.exterior)?;
        let mut interiors =
            crate::operations::buffer(self.interiors.len(), "report-projection", source)?;
        for ring in &self.interiors {
            interiors.push(copy(ring)?);
        }
        Ok(Self {
            exterior,
            interiors,
            outline: self.outline.clone(),
            region: self.region.clone(),
            exact_construction_error: self.exact_construction_error.clone(),
            measurements: self.measurements.clone(),
        })
    }

    /// Borrow the exterior display vertices without validating finiteness.
    /// An unavailable drawing can
    /// leave this empty even for a positive native area. Use [`crate::PcbRegionExt::try_to_multipolygon`]
    /// on the assembled profile to require a complete report.
    pub const fn exterior(&self) -> &LineString<f64> {
        &self.exterior
    }

    /// Borrow hole boundaries in report order. Invalid source coordinates
    /// can remain visible here until a checked projection rejects them.
    pub fn interiors(&self) -> &[LineString<f64>] {
        &self.interiors
    }

    /// Borrow the native carrier after checking retained source failures and
    /// the shared work budget. Subsequent queries use the caller's policy.
    pub fn try_exact_region(&self) -> Result<&CurveRegion2, crate::PcbGeometryUncertainty> {
        crate::operations::evaluate("polygon-native-handoff", None, || {
            if let Some(detail) = self.exact_construction_error() {
                return Err(crate::operations::failure(
                    "polygon-native-handoff",
                    None,
                    format!("input exact-region construction failed: {detail}"),
                ));
            }
            Ok(self.region.as_ref())
        })
    }

    /// Clone the native owner after separate source validation.
    pub(crate) fn shared_exact_region(&self) -> Arc<CurveRegion2> {
        self.region.clone()
    }

    /// Inspect the retained failure without using the placeholder geometry.
    pub(crate) fn exact_construction_error(&self) -> Option<&str> {
        self.exact_construction_error.as_deref()
    }

    /// Attach a source failure that checked queries must report before using caches.
    pub(crate) fn with_exact_construction_error(mut self, detail: impl Into<Arc<str>>) -> Self {
        self.exact_construction_error = Some(detail.into());
        self
    }

    /// Return the authoritative filled area under STRICT. Source failures,
    /// unavailable integrals and exhausted budgets remain errors, including
    /// warm queries. Only completed measurements populate the shared cache.
    pub fn try_area(&self) -> Result<Real, crate::PcbGeometryUncertainty> {
        self.exact_area().cloned()
    }

    /// Borrow the first completed integral shared by clones. A failed attempt remains retryable.
    pub(crate) fn exact_area(&self) -> Result<&Real, crate::PcbGeometryUncertainty> {
        let operation = "polygon-area";
        crate::operations::evaluate(operation, None, || {
            if let Some(detail) = self.exact_construction_error() {
                return Err(crate::operations::failure(
                    operation,
                    None,
                    format!("input exact-region construction failed: {detail}"),
                ));
            }
            if let Some(area) = self.measurements.native_area.get() {
                return Ok(area);
            }
            // Check the completed query before installing a value. A denied
            // operation must not populate this success-only cache.
            let value = crate::operations::evaluate(operation, None, || {
                self.region
                    .filled_area()
                    .map_err(|error| crate::operations::failure(operation, None, error))?
                    .ok_or_else(|| {
                        crate::operations::failure(operation, None, "area integral unavailable")
                    })
            })?;
            let _ = self.measurements.native_area.set(value);
            Ok(self
                .measurements
                .native_area
                .get()
                .expect("a completed area initialized the cache"))
        })
    }

    /// Return the native boundary envelope as `[min_x, min_y, max_x, max_y]`
    /// under STRICT. Only certified empty geometry returns `None`; missing
    /// certificates, source failures and exhausted budgets return an error.
    pub fn try_bounds(&self) -> Result<Option<[Real; 4]>, crate::PcbGeometryUncertainty> {
        self.exact_bounds().map(|bounds| bounds.cloned())
    }

    /// Borrow cached native extrema under STRICT. Cache an empty result only after a successful query.
    pub(crate) fn exact_bounds(&self) -> Result<Option<&[Real; 4]>, crate::PcbGeometryUncertainty> {
        let operation = "polygon-bounds";
        crate::operations::evaluate(operation, None, || {
            if let Some(detail) = self.exact_construction_error() {
                return Err(crate::operations::failure(operation, None, detail));
            }
            if let Some(bounds) = self.measurements.bounds.get() {
                return Ok(bounds.as_ref());
            }
            let value = crate::operations::evaluate(operation, None, || {
                self.region
                    .bounds()
                    .map(|bounds| {
                        bounds.map(|bounds| {
                            [
                                bounds.min_x().clone(),
                                bounds.min_y().clone(),
                                bounds.max_x().clone(),
                                bounds.max_y().clone(),
                            ]
                        })
                    })
                    .map_err(|error| crate::operations::failure(operation, None, error))
            })?;
            let _ = self.measurements.bounds.set(value);
            Ok(self
                .measurements
                .bounds
                .get()
                .expect("completed bounds initialized the cache")
                .as_ref())
        })
    }

    /// Optional certified enclosure for candidate scheduling. Unknown or
    /// unrepresentable bounds must retain candidates for required predicates.
    pub(crate) fn conservative_bounds(&self) -> Option<Rect<f64>> {
        crate::operations::evaluate("polygon-bound-enclosure", None, || {
            Ok(self.exact_bounds()?.and_then(|bounds| {
                use crate::projection::finite_enclosure;
                Some(Rect::new(
                    Coord {
                        x: finite_enclosure(&bounds[0])?[0],
                        y: finite_enclosure(&bounds[1])?[0],
                    },
                    Coord {
                        x: finite_enclosure(&bounds[2])?[1],
                        y: finite_enclosure(&bounds[3])?[1],
                    },
                ))
            }))
        })
        .ok()
        .flatten()
    }

    /// Measure the stored drawing, subtracting each absolute hole area
    /// from the absolute exterior area regardless of traversal. Sum exact
    /// dyadics with implicit closure and round once to nearest binary64
    /// (ties to even). Tiny areas can round to zero.
    ///
    /// Missing rings, nonfinite coordinates, retained projection failures,
    /// work denial and final overflow are errors. This does not validate
    /// topology. Invalid holes can give a negative result. Use
    /// [`LineString::signed_area`] for orientation and [`Self::try_area`]
    /// for decisions about the filled native region.
    pub fn report_area(&self) -> Result<f64, crate::PcbGeometryUncertainty> {
        rounded_report_area(std::slice::from_ref(self), None)
    }

    /// Return a finite report rectangle, using diagnostic ring bounds when a
    /// native envelope is unavailable. This view cannot reject geometry or
    /// replace the required measurement returned by [`Self::try_bounds`].
    pub fn bounding_rect(&self) -> Option<Rect<f64>> {
        self.exact_bounds()
            .ok()
            .flatten()
            .and_then(exact_bounds_rect)
            .or_else(|| finite_diagnostic_rect(&self.exterior, &self.interiors))
    }
}

/// Report profiles in source or projection order. Equality compares
/// corresponding display rings. Profiles can overlap or repeat.
#[derive(Clone, Debug, Default)]
pub struct MultiPolygon<T = f64>(
    /// One entry per supplied profile without deduplication.
    pub Vec<Polygon<T>>,
);

impl PartialEq for MultiPolygon<f64> {
    /// Compare the displayed profiles in order, including repeated occurrences.
    fn eq(&self, other: &Self) -> bool {
        self.0 == other.0
    }
}

impl MultiPolygon<f64> {
    /// Sum the same drawing contributions as [`Polygon::report_area`]
    /// before rounding once. Overlaps and repeats count repeatedly. An
    /// empty list gives zero. Any missing or invalid drawing, work denial
    /// or final overflow fails the entire query. Use [`crate::PcbRegion::try_area`]
    /// for the regularized native fill.
    pub fn report_area(&self) -> Result<f64, crate::PcbGeometryUncertainty> {
        rounded_report_area(&self.0, None)
    }

    /// Return the union of available finite report rectangles. Diagnostic
    /// fallbacks and missing components make this unsuitable for predicates.
    pub fn bounding_rect(&self) -> Option<Rect<f64>> {
        let mut rectangles = self.0.iter().filter_map(Polygon::bounding_rect);
        let first = rectangles.next()?;
        Some(rectangles.fold(first, |bounds, next| {
            Rect::new(
                Coord {
                    x: bounds.min.x.min(next.min.x),
                    y: bounds.min.y.min(next.min.y),
                },
                Coord {
                    x: bounds.max.x.max(next.max.x),
                    y: bounds.max.y.max(next.max.y),
                },
            )
        }))
    }
}

/// Axis-aligned limits for display or scheduling. The producer decides
/// whether these are rounded extrema, diagnostic bounds or a certified
/// enclosure. The type itself carries no such proof.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rect<T = f64> {
    /// Supplied lower corner.
    min: Coord<T>,
    /// Supplied upper corner.
    max: Coord<T>,
}

impl Rect<f64> {
    /// Store corners as supplied without ordering or finiteness checks.
    pub const fn new(min: Coord<f64>, max: Coord<f64>) -> Self {
        Self { min, max }
    }

    /// Returns the minimum corner.
    pub const fn min(&self) -> Coord<f64> {
        self.min
    }

    /// Returns the maximum corner.
    pub const fn max(&self) -> Coord<f64> {
        self.max
    }

    /// Subtract the supplied X limits. The result can be negative or overflow.
    pub fn width(&self) -> f64 {
        self.max.x - self.min.x
    }

    /// Subtract the supplied Y limits. The result can be negative or overflow.
    pub fn height(&self) -> f64 {
        self.max.y - self.min.y
    }
}

/// Round all four extrema for display. Return no rectangle on a nonfinite or missing conversion.
fn exact_bounds_rect(bounds: &[Real; 4]) -> Option<Rect<f64>> {
    let finite = |value: &Real| value.to_f64_lossy().filter(|value| value.is_finite());
    Some(Rect::new(
        Coord {
            x: finite(&bounds[0])?,
            y: finite(&bounds[1])?,
        },
        Coord {
            x: finite(&bounds[2])?,
            y: finite(&bounds[3])?,
        },
    ))
}

/// Enclose the displayed exterior and holes together. Require at least one vertex and all finite coordinates.
fn finite_diagnostic_rect(
    exterior: &LineString<f64>,
    interiors: &[LineString<f64>],
) -> Option<Rect<f64>> {
    let mut coordinates = exterior
        .0
        .iter()
        .chain(interiors.iter().flat_map(|ring| ring.0.iter()));
    let first = coordinates.next()?;
    if !first.x.is_finite() || !first.y.is_finite() {
        return None;
    }
    let mut min = *first;
    let mut max = *first;
    for coordinate in coordinates {
        if !coordinate.x.is_finite() || !coordinate.y.is_finite() {
            return None;
        }
        min.x = min.x.min(coordinate.x);
        min.y = min.y.min(coordinate.y);
        max.x = max.x.max(coordinate.x);
        max.y = max.y.max(coordinate.y);
    }
    Some(Rect::new(min, max))
}

/// Apply the same rotation and translation as the native polygon map.
fn place_point([c, s]: &[Real; 2], [dx, dy]: &[Real; 2], x: &Real, y: &Real) -> [Real; 2] {
    [
        Real::diff_of_products(c, x, s, y) + dx,
        Real::dot2_refs([s, c], [x, y]) + dy,
    ]
}

/// Construct the regularized material from its outer loop and holes.
fn region_from_rings(
    exterior: &LineString<f64>,
    interiors: &[LineString<f64>],
) -> Result<CurveRegion2, String> {
    let material = ring_to_contour(exterior, false)?;
    let holes = interiors
        .iter()
        .map(|ring| ring_to_contour(ring, true))
        .collect::<Result<Vec<_>, _>>()?;
    CurveRegion2::try_from_native_contours(vec![material], holes)
        .map_err(|error| format!("exact polygon region construction failed: {error}"))
}

/// Normalize the traversal for its material or hole role. Reject invalid vertices, unresolved winding and failed dyadic line construction.
fn ring_to_contour(ring: &LineString<f64>, hole: bool) -> Result<Contour2, String> {
    let mut points = ring
        .0
        .iter()
        .map(|point| [point.x, point.y])
        .collect::<Vec<_>>();
    if points.len() > 1 && points.first() == points.last() {
        points.pop();
    }
    if points.len() < 3 {
        return Err("exact polygon contour has fewer than three vertices".to_string());
    }
    if points.iter().flatten().any(|value| !value.is_finite()) {
        return Err("exact polygon contour contains a non-finite coordinate".to_string());
    }
    let signed_area = exact_ring_signed_area(ring)
        .ok_or_else(|| "exact polygon contour area could not be constructed".to_string())?;
    let orientation = classify_real_sign(&signed_area, PREDICATE_POLICY)
        .value()
        .ok_or_else(|| "exact polygon contour orientation is unresolved".to_string())?;
    if (!hole && orientation == Sign::Negative) || (hole && orientation == Sign::Positive) {
        points.reverse();
    }
    Contour2::from_finite_ring(&points)
        .map_err(|error| format!("exact polygon contour construction failed: {error}"))
}

/// Measure complete report rings under STRICT, retaining the layer for
/// violation diagnostics. All coordinates are dyadic, so conversion of
/// the exact total needs no refinement budget.
pub(super) fn rounded_report_area(
    polygons: &[Polygon<f64>],
    source: Option<&str>,
) -> Result<f64, crate::PcbGeometryUncertainty> {
    let operation = "report-area-filter";
    let cache = match polygons {
        [polygon] => Some(&polygon.measurements.drawing_area),
        _ => None,
    };
    let rounded = crate::operations::evaluate(operation, source, || {
        let mut total = Real::zero();
        for polygon in polygons {
            polygon.require_report(source)?;
            if let Some(&area) = cache.and_then(OnceLock::get) {
                return Ok(area);
            }
            let magnitude = |ring: &LineString<f64>| {
                exact_ring_signed_area(ring)
                    .expect("validated nonempty finite ring")
                    .abs()
            };
            total += magnitude(&polygon.exterior);
            for hole in &polygon.interiors {
                total -= magnitude(hole);
            }
        }
        total
            .to_f64_rounded(0)
            .map_err(|problem| crate::PcbGeometryUncertainty {
                cause: Some(crate::PcbGeometryCause::ReportArea(problem)),
                ..crate::operations::failure(operation, source, "report area is not finite")
            })
    })?;
    if let Some(cache) = cache {
        let _ = cache.set(rounded);
    }
    Ok(rounded)
}

/// Sum dyadic cross products with implicit closure. Missing or unrepresentable vertices have no signed area here.
fn exact_ring_signed_area(ring: &LineString<f64>) -> Option<Real> {
    let mut points = ring.0.iter();
    let first = points.next()?;
    if !first.x.is_finite() || !first.y.is_finite() {
        return None;
    }
    let mut previous = first;
    let mut doubled = Real::zero();
    for point in points {
        if !point.x.is_finite() || !point.y.is_finite() {
            return None;
        }
        doubled += Real::try_from(previous.x).ok()? * Real::try_from(point.y).ok()?
            - Real::try_from(point.x).ok()? * Real::try_from(previous.y).ok()?;
        previous = point;
    }
    if previous != first {
        doubled += Real::try_from(previous.x).ok()? * Real::try_from(first.y).ok()?
            - Real::try_from(first.x).ok()? * Real::try_from(previous.y).ok()?;
    }
    Some(crate::scalar::half(&doubled))
}

/// Applies an exact affine transformation under STRICT, retaining source and
/// shared-budget failures even for an identity or empty-region fast path.
pub(crate) fn transform_exact_region(
    polygon: &Polygon<f64>,
    cosine: Real,
    sine: Real,
    translate_x: Real,
    translate_y: Real,
) -> Result<CurveRegion2, crate::PcbGeometryUncertainty> {
    let operation = "polygon-affine-transform";
    crate::operations::evaluate(operation, None, || {
        if let Some(detail) = polygon.exact_construction_error() {
            return Err(crate::operations::failure(operation, None, detail));
        }
        polygon
            .region
            .transform_affine(
                &cosine,
                &(-sine.clone()),
                &sine,
                &cosine,
                &translate_x,
                &translate_y,
            )
            .map_err(|error| crate::operations::failure(operation, None, error))
    })
}

#[cfg(test)]
mod tests;
