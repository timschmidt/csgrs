//! Untrusted selected-root and source graphs. No serialized proof flags.

use std::collections::HashMap;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval, BezierParameterPolynomial,
};

use super::*;
use crate::reservation::{geometry_entry, push_geometry, reserved_geometry_buffer};
use crate::{GeometricPoint3, Parameter};

/// Parameter payload whose graph references acquire meaning only during replay.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) enum RawParameter {
    /// A represented value in the carrier’s parameter chart.
    Scalar(
        /// Exact scalar as decoded from the archive.
        Real,
    ),
    /// A definition that must reconstruct a parameter, even though points and chords share
    /// its table.
    Selected(
        /// Zero-based selection index.
        usize,
    ),
}

/// Vertex recipe. Image variants retain both the carrier and its input for fresh evaluation.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) enum RawVertex {
    /// Represented world coordinates.
    Coordinates(
        /// Exact x, y and z in order.
        [Real; 3],
    ),
    /// Evaluate a surface at a joint planar selection.
    SurfaceImage(
        /// Inline surface and parameter point.
        Box<RawSurfacePoint>,
    ),
    /// Evaluate a spatial curve after resolving its source table and parameter.
    CurveImage {
        /// Model curve or separately stored generating curve.
        source: RawPointSource,
        /// Evaluation input in the referenced curve’s chart.
        parameter: RawParameter,
    },
}

/// Choose the curve table for an archived spatial point. Indices are local to that table.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) enum RawPointSource {
    /// Reuse a carrier registered in the model.
    Model(
        /// Position in the model curve array.
        usize,
    ),
    /// Resolve a generating curve stored outside the model arena.
    Detached(
        /// Position in the selection graph’s point sources.
        usize,
    ),
}

/// One ordered graph definition. Replay resolves typed references against earlier entries and
/// reconstructs the defining relation without trusting cached proofs.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) enum RawSelection {
    /// Share one joint planar construction between later queries.
    PlanarPoint(
        /// Recipe for both coordinates.
        Box<RawPlanarPoint>,
    ),
    /// Construct a straight segment from two selected points.
    Chord(
        /// Start and end in traversal order.
        Box<[RawPlanarPoint; 2]>,
    ),
    /// Recover a parameter by requiring one location of the given point on the chord.
    PointOnChord {
        /// Earlier chord definition in this table.
        chord: usize,
        /// Point whose incidence must be re-established.
        point: Box<RawPlanarPoint>,
    },
    /// Evaluate a quotient over one retained planar point.
    RationalForm {
        /// Common source for the numerator and denominator.
        point: Box<RawPlanarPoint>,
        /// Power coefficients indexed by x degree then y degree.
        numerator: Vec<Vec<Real>>,
        /// Original divisor table whose nonzero guard must hold at the source.
        denominator: Vec<Vec<Real>>,
    },
    /// Recover an affine query without requiring independent Cartesian scalars.
    AffineForm {
        /// Point supplying both coordinates.
        point: Box<RawPlanarPoint>,
        /// Coefficients `[a, b, c]` of `a*x + b*y + c`.
        coefficients: [Real; 3],
    },
    /// Isolate one distinct real zero strictly between the supplied bounds.
    Root {
        /// Power coefficients in ascending order.
        polynomial: Vec<Real>,
        /// Lower and upper isolating bounds. Neither may be a root.
        interval: [Real; 2],
    },
    /// Apply a linear fractional map to an earlier algebraic root.
    Image {
        /// Direct root index. References to other images are invalid.
        root: usize,
        /// Constant and linear terms of the numerator.
        numerator: [Real; 2],
        /// Constant and linear terms of the divisor, checked at the selected root.
        denominator: [Real; 2],
    },
}

/// Untrusted tables shared by vertex, edge and pcurve recipes in one archive.
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub(super) struct RawSelectionGraph {
    /// Interleaved parameter, planar-point and chord definitions in dependency order.
    parameters: Vec<RawSelection>,
    /// Detached spatial curves for vertices whose carriers lie outside the arena.
    point_sources: Vec<RawCurve3>,
    /// Planar source supports for trims. A source cannot itself be a source range.
    pcurve_sources: Vec<RawPcurve>,
    /// Equations, rectangles and solver controls used to reconstruct branch families.
    pub(super) polynomial_sources: Vec<RawPolynomialSource>,
}

/// Assign indices on first traversal. Lookups reuse previously encoded dependencies without
/// relying on hash iteration order for archive bytes.
#[derive(Default)]
pub(super) struct GraphEncoder {
    /// Accumulated tables, published together when traversal finishes.
    pub(super) raw: RawSelectionGraph,
    /// Serialized selection definitions mapped to their first slot.
    selections: HashMap<String, usize>,
    /// Live curve identities mapped to model or detached references for this traversal.
    point_sources: HashMap<usize, RawPointSource>,
    /// Serialized native planar supports mapped to the source slots shared by their trims.
    pcurve_sources: HashMap<String, usize>,
    /// Serialized polynomial definitions mapped to the slots shared by their branches.
    pub(super) polynomial_sources: HashMap<String, usize>,
    /// Previously encoded points and indices, searched from the most recent entry.
    pub(super) planar_points: Vec<(hypercurve::CurvePoint2, usize)>,
}

/// Intern one selection or source by its complete JSON definition.
/// A hit reuses the first index. On a miss, secure the map slot before
/// growing the ordered table and publish the index only after the append.
/// The serializer allocates its key independently of the checked tables.
pub(super) fn intern_definition<T: Serialize>(
    indices: &mut HashMap<String, usize>,
    records: &mut Vec<T>,
    raw: T,
) -> Result<usize, PersistenceError> {
    let key =
        serde_json::to_string(&raw).map_err(|error| PersistenceError::Json(error.to_string()))?;
    match geometry_entry(indices, key)? {
        std::collections::hash_map::Entry::Occupied(entry) => Ok(*entry.get()),
        std::collections::hash_map::Entry::Vacant(entry) => {
            let index = records.len();
            push_geometry(records, raw)?;
            entry.insert(index);
            Ok(index)
        }
    }
}

impl GraphEncoder {
    /// Seed curve identities before visiting image vertices. Reserve for
    /// the entire arena up front, preserving the last index of each alias.
    pub(super) fn new(model: &ArenaModel) -> crate::GeometryResult<Self> {
        let mut point_sources = crate::reservation::reserved_geometry_map(model.curves().len())?;
        for (id, curve) in model.curves() {
            point_sources.insert(curve.identity_address(), RawPointSource::Model(id.index()));
        }
        Ok(Self {
            point_sources,
            ..Self::default()
        })
    }

    /// Consume the encoder and return the ordered definitions without the live lookup tables.
    pub(super) fn finish(self) -> RawSelectionGraph {
        self.raw
    }

    /// Encode a spatial parameter through its underlying planar parameter representation.
    pub(super) fn parameter(
        &mut self,
        parameter: &Parameter,
    ) -> Result<RawParameter, PersistenceError> {
        self.curve_parameter(parameter.curve_parameter())
    }

    /// Enter the stack-growth adapter before recursively encoding a parameter’s sources.
    pub(super) fn curve_parameter(
        &mut self,
        parameter: &hypercurve::CurveParameter2,
    ) -> Result<RawParameter, PersistenceError> {
        super::grow_stack(|| self.curve_parameter_unbounded(parameter))
    }

    /// Emit point-ordered chord, rational and affine queries before considering Bézier
    /// parameters. For algebraic parameters store the root first and omit a provably identity
    /// source chart. Reject unsupported forms. The caller supplies stack growth.
    fn curve_parameter_unbounded(
        &mut self,
        parameter: &hypercurve::CurveParameter2,
    ) -> Result<RawParameter, PersistenceError> {
        if let Some((curve, point)) = parameter
            .point_ordered_line_definition()
            .map_err(GeometryError::from)?
        {
            let RawPcurve::ChordReference(chord) = self.pcurve(&curve)? else {
                return Err(GeometryError::UnsupportedPcurveContour.into());
            };
            let point = Box::new(self.planar_point(&point)?);
            return Ok(RawParameter::Selected(
                self.selection(RawSelection::PointOnChord { chord, point })?,
            ));
        }
        if let Some(form) = parameter
            .retained_rational_form()
            .map_err(GeometryError::from)?
        {
            let (source, numerator, denominator) = form.into_recipe();
            let point = Box::new(self.planar_point(&source)?);
            return Ok(RawParameter::Selected(self.selection(
                RawSelection::RationalForm {
                    point,
                    numerator: numerator.coefficients,
                    denominator: denominator.coefficients,
                },
            )?));
        }
        if let Some(form) = parameter.affine_form_source() {
            let point = Box::new(self.planar_point(form.source())?);
            return Ok(RawParameter::Selected(self.selection(
                RawSelection::AffineForm {
                    point,
                    coefficients: form.coefficients().clone(),
                },
            )?));
        }
        match parameter
            .as_bezier_parameter()
            .ok_or(GeometryError::UnsupportedPcurveContour)?
        {
            BezierParameter2::Exact(value) => Ok(RawParameter::Scalar(value.clone())),
            BezierParameter2::Algebraic(root) => {
                let selected = match root.source_chart() {
                    None => self.root(root)?,
                    Some((source, numerator, denominator)) => {
                        let root = self.root(source)?;
                        // Inverse affine transports can retain an identity chart
                        // in memory. Its canonical archive reference is the root
                        // itself, just as checked replay will reconstruct it.
                        if numerator[0].zero_status() == hyperreal::ZeroKnowledge::Zero
                            && denominator[1].zero_status() == hyperreal::ZeroKnowledge::Zero
                            && (&numerator[1] - &denominator[0]).zero_status()
                                == hyperreal::ZeroKnowledge::Zero
                        {
                            root
                        } else {
                            self.selection(RawSelection::Image {
                                root,
                                numerator: numerator.clone(),
                                denominator: denominator.clone(),
                            })?
                        }
                    }
                };
                Ok(RawParameter::Selected(selected))
            }
        }
    }

    /// Check storage for the ascending coefficients before interning them
    /// with the two bounds selecting this root.
    fn root(&mut self, root: &BezierAlgebraicParameter2) -> Result<usize, PersistenceError> {
        self.selection(RawSelection::Root {
            polynomial: copy_slice(root.polynomial().coefficients())?,
            interval: [
                root.interval().start().clone(),
                root.interval().end().clone(),
            ],
        })
    }

    /// Reuse a byte-identical JSON definition or append it at the next slot. Propagate
    /// encoding errors or refused table growth before assigning a new index.
    /// The JSON key and boxed dependencies have separate allocation costs.
    pub(super) fn selection(&mut self, raw: RawSelection) -> Result<usize, PersistenceError> {
        intern_definition(&mut self.selections, &mut self.raw.parameters, raw)
    }

    /// Prefer represented coordinates, then a surface evaluation. For a curve image reuse a
    /// known carrier or register a detached source. Reject a point lacking all three
    /// representations. Reserve a detached curve's lookup entry before
    /// appending its definition. A refused append leaves no index to it.
    pub(super) fn point(&mut self, point: &GeometricPoint3) -> Result<RawVertex, PersistenceError> {
        if let Some(point) = point.try_coordinates() {
            return Ok(RawVertex::Coordinates(point_array(point)));
        }
        if let Some((source, parameter)) = point.surface_source() {
            return Ok(RawVertex::SurfaceImage(Box::new(
                self.surface_point(source, parameter)?,
            )));
        }
        let (curve, parameter) = point
            .curve_source()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        let source = if let Some(source) = self.point_sources.get(&curve.identity_address()) {
            source.clone()
        } else {
            let raw = raw_curve3(curve, self)?;
            match geometry_entry(&mut self.point_sources, curve.identity_address())? {
                std::collections::hash_map::Entry::Occupied(entry) => entry.get().clone(),
                std::collections::hash_map::Entry::Vacant(entry) => {
                    let source = RawPointSource::Detached(self.raw.point_sources.len());
                    push_geometry(&mut self.raw.point_sources, raw)?;
                    entry.insert(source.clone());
                    source
                }
            }
        };
        Ok(RawVertex::CurveImage {
            source,
            parameter: self.parameter(parameter)?,
        })
    }

    /// Retain polynomial branches, selected chords and analytic parallels explicitly. Share
    /// native supports between restrictions, preserving range and reversal. Propagate
    /// unsupported native encodings and refused source, control or knot reservations.
    pub(super) fn pcurve(&mut self, curve: &Curve2) -> Result<RawPcurve, PersistenceError> {
        if let Some(branch) = curve.polynomial_branch() {
            return self.polynomial_branch(curve, branch);
        }
        if curve.family() == CurveFamily2::Line
            && curve.geometry().is_none()
            && curve.source_restriction().is_none()
        {
            let endpoints = [
                self.planar_point(&curve.start())?,
                self.planar_point(&curve.end())?,
            ];
            return Ok(RawPcurve::ChordReference(
                self.selection(RawSelection::Chord(Box::new(endpoints)))?,
            ));
        }
        if let Some(view) = curve.analytic_parallel() {
            return Ok(RawPcurve::AnalyticParallel(Box::new(RawParallelPcurve {
                source: raw_parallel_source(view.parallel().source())?,
                distance: view.parallel().distance().clone(),
                range: [
                    self.curve_parameter(view.range().start())?,
                    self.curve_parameter(view.range().end())?,
                ],
                reversed: view.is_reversed(),
            })));
        }
        if let Some((source, range, reversed)) = curve.source_restriction() {
            let raw = raw_native_pcurve(source)?;
            let source =
                intern_definition(&mut self.pcurve_sources, &mut self.raw.pcurve_sources, raw)?;
            Ok(RawPcurve::SourceRange {
                source,
                range: [
                    self.curve_parameter(range.start())?,
                    self.curve_parameter(range.end())?,
                ],
                reversed,
            })
        } else {
            raw_native_pcurve(curve)
        }
    }
}

/// Typed value reconstructed for one position of the shared definition table.
enum SelectedGeometry {
    /// Parameter available for curve evaluation or a later query.
    Parameter(
        /// Reconstructed scalar, root or retained parameter relation.
        hypercurve::CurveParameter2,
    ),
    /// Joint point available to later constructions.
    Point(
        /// Planar point with its reconstructed dependencies.
        hypercurve::CurvePoint2,
    ),
    /// Straight support used for point ordering and chord references.
    Chord(
        /// Validated line segment between the decoded endpoints.
        Curve2,
    ),
}

/// Reconstructed values available to subsequent archive records. Building this graph precedes
/// whole-model topology validation.
pub(super) struct SelectionGraph {
    /// Typed values in the order of the raw selection entries.
    definitions: Vec<SelectedGeometry>,
    /// Detached spatial carriers for curve-image vertices.
    point_sources: Vec<Curve3>,
    /// Planar carriers available for checked source restriction.
    pub(super) pcurve_sources: Vec<Curve2>,
    /// Reconstructed topology and branches for each shared polynomial definition.
    pub(super) polynomial_sources: Vec<hypercurve::PolynomialCurveSet2>,
}

impl SelectionGraph {
    /// Rebuild polynomial sources, then ordered definitions, planar sources and detached
    /// curves. Check every entry, including unused definitions. Reject forward or mistyped
    /// references, chart chains, ambiguous chord locations and nested source ranges.
    /// Refused table storage drops the partial graph and propagates numeric exhaustion.
    pub(super) fn validate(raw: RawSelectionGraph) -> Result<Self, PersistenceError> {
        let mut graph = Self {
            definitions: reserved_geometry_buffer(raw.parameters.len())?,
            point_sources: Vec::new(),
            pcurve_sources: Vec::new(),
            polynomial_sources: collect_geometry(
                raw.polynomial_sources
                    .into_iter()
                    .map(RawPolynomialSource::into_curves),
            )?,
        };
        let mut roots = reserved_geometry_buffer(raw.parameters.len())?;
        for selection in raw.parameters {
            let is_root = matches!(&selection, RawSelection::Root { .. });
            let value = match selection {
                RawSelection::PlanarPoint(point) => {
                    let point = graph.planar_point(*point)?;
                    graph.definitions.push(SelectedGeometry::Point(point));
                    roots.push(false);
                    continue;
                }
                RawSelection::Chord(points) => {
                    let [start, end] = *points;
                    let chord =
                        Curve2::try_line(graph.planar_point(start)?, graph.planar_point(end)?)
                            .map_err(GeometryError::from)?;
                    graph.definitions.push(SelectedGeometry::Chord(chord));
                    roots.push(false);
                    continue;
                }
                RawSelection::PointOnChord { chord, point } => {
                    let curve = graph.chord_reference(chord)?;
                    let point = graph.planar_point(*point)?;
                    let hypercurve::CurvePointLocations2::Locations(locations) =
                        curve.point_locations(&point).map_err(GeometryError::from)?
                    else {
                        return Err(GeometryError::PointNotOnCurve.into());
                    };
                    if locations.len() != 1 {
                        return Err(GeometryError::PointNotOnCurve.into());
                    }
                    locations[0].parameter().map_err(GeometryError::from)?
                }
                RawSelection::Root {
                    polynomial,
                    interval: [start, end],
                } => {
                    let polynomial = BezierParameterPolynomial::try_new_power_basis(polynomial)
                        .map_err(GeometryError::from)?;
                    let interval = BezierParameterInterval::try_new(start, end)
                        .map_err(GeometryError::from)?;
                    hypercurve::CurveParameter2::from(BezierParameter2::Algebraic(
                        BezierAlgebraicParameter2::try_isolate(polynomial, interval)
                            .map_err(GeometryError::from)?,
                    ))
                }
                RawSelection::Image {
                    root,
                    numerator,
                    denominator,
                } => {
                    // Flat source graph: forward references, cycles and chart chains are invalid.
                    if roots.get(root) != Some(&true) {
                        return Err(PersistenceError::InvalidReference {
                            kind: "selected root",
                            index: root,
                        });
                    }
                    graph
                        .curve_parameter(RawParameter::Selected(root))?
                        .as_bezier_parameter()
                        .ok_or(GeometryError::UnrepresentableParameter)?
                        .projective_image(&numerator, &denominator)
                        .map_err(GeometryError::from)?
                        .into()
                }
                RawSelection::RationalForm {
                    point,
                    numerator,
                    denominator,
                } => graph
                    .planar_point(*point)?
                    .rational_form(
                        hypersolve::BivariatePolynomial::new(numerator),
                        hypersolve::BivariatePolynomial::new(denominator),
                    )
                    .map_err(GeometryError::from)?
                    .parameter()
                    .map_err(GeometryError::from)?,
                RawSelection::AffineForm {
                    point,
                    coefficients: [a, b, c],
                } => graph
                    .planar_point(*point)?
                    .affine_form(a, b, c)
                    .parameter()
                    .map_err(GeometryError::from)?,
            };
            graph.definitions.push(SelectedGeometry::Parameter(value));
            roots.push(is_root);
        }
        graph.pcurve_sources = reserved_geometry_buffer(raw.pcurve_sources.len())?;
        for raw in raw.pcurve_sources {
            // Source records cannot be nested restrictions.
            if let RawPcurve::SourceRange { source, .. } = raw {
                return Err(PersistenceError::InvalidReference {
                    kind: "authored pcurve source",
                    index: source,
                });
            }
            graph.pcurve_sources.push(pcurve(raw, &graph)?);
        }
        // Planar definitions depend only on the already validated parameter
        // graph. Spatial point sources can then depend on those definitions;
        // neither layer may refer back to the point-source graph.
        graph.point_sources =
            collect_geometry(raw.point_sources.into_iter().map(|raw| curve3(raw, &graph)))?;
        Ok(graph)
    }

    /// Clone a previously reconstructed planar point. Missing or differently typed entries
    /// report the requested point index.
    pub(super) fn point_reference(
        &self,
        index: usize,
    ) -> Result<hypercurve::CurvePoint2, PersistenceError> {
        match self.definitions.get(index) {
            Some(SelectedGeometry::Point(point)) => Ok(point.clone()),
            _ => Err(PersistenceError::InvalidReference {
                kind: "planar point",
                index,
            }),
        }
    }

    /// Resolve a previously built chord, rejecting missing entries and other definition
    /// kinds.
    pub(super) fn chord_reference(&self, index: usize) -> Result<Curve2, PersistenceError> {
        match self.definitions.get(index) {
            Some(SelectedGeometry::Chord(curve)) => Ok(curve.clone()),
            _ => Err(PersistenceError::InvalidReference {
                kind: "chord",
                index,
            }),
        }
    }

    /// Resolve a scalar or selected index and move its chart into the spatial
    /// parameter. A missing or wrong-kind reference fails during lookup.
    pub(super) fn parameter(&self, raw: RawParameter) -> Result<Parameter, PersistenceError> {
        self.curve_parameter(raw).map(Parameter::from)
    }

    /// Resolve the archived parameter inside the same stack-growth adapter used for selected
    /// point replay.
    pub(super) fn curve_parameter(
        &self,
        raw: RawParameter,
    ) -> Result<hypercurve::CurveParameter2, PersistenceError> {
        super::grow_stack(|| self.curve_parameter_unbounded(raw))
    }

    /// Wrap a scalar directly or require the selected index to hold a parameter. An invalid
    /// index or a point or chord in its slot produces an invalid-reference error.
    fn curve_parameter_unbounded(
        &self,
        raw: RawParameter,
    ) -> Result<hypercurve::CurveParameter2, PersistenceError> {
        match raw {
            RawParameter::Scalar(value) => Ok(value.into()),
            RawParameter::Selected(index) => self
                .definitions
                .get(index)
                .and_then(|value| match value {
                    SelectedGeometry::Parameter(value) => Some(value.clone()),
                    _ => None,
                })
                .ok_or(PersistenceError::InvalidReference {
                    kind: "selected parameter",
                    index,
                }),
        }
    }

    /// Require a represented or algebraic Bézier parameter after lookup. Other retained query
    /// forms return `UnrepresentableParameter`.
    pub(super) fn bezier_parameter(
        &self,
        raw: RawParameter,
    ) -> Result<BezierParameter2, PersistenceError> {
        self.curve_parameter(raw)?
            .as_bezier_parameter()
            .cloned()
            .ok_or_else(|| GeometryError::UnrepresentableParameter.into())
    }

    /// Rebuild a vertex from coordinates or by evaluating its surface or curve. Check curve
    /// indices in the indicated table before resolving the parameter.
    pub(super) fn point(
        &self,
        raw: RawVertex,
        curves: &[Curve3],
    ) -> Result<GeometricPoint3, PersistenceError> {
        match raw {
            RawVertex::Coordinates(point) => Ok(point3(point).into()),
            RawVertex::SurfaceImage(point) => self.surface_point(*point),
            RawVertex::CurveImage { source, parameter } => {
                let (sources, index) = match source {
                    RawPointSource::Model(index) => (curves, index),
                    RawPointSource::Detached(index) => (self.point_sources.as_slice(), index),
                };
                let curve = sources
                    .get(index)
                    .ok_or(PersistenceError::InvalidReference {
                        kind: "point source",
                        index,
                    })?;
                Ok(curve.point_at(&self.parameter(parameter)?)?)
            }
        }
    }
}

/// Select the unique root of 32t⁵ − 2t − 1 between zero and one.
#[cfg(test)]
pub(super) fn quintic_root() -> BezierParameter2 {
    BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(
                [-1, -2, 0, 0, 0, 32].map(Real::from).to_vec(),
            )
            .unwrap(),
            BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap(),
    )
}

/// Exercise root sharing and projective chart reconstruction in isolation.
#[cfg(test)]
mod tests {
    use super::*;

    /// A detached spline image must publish both the source and its
    /// lookup entry or neither. Retry the same encoder after each denial.
    #[test]
    fn detached_archive_storage_retry() {
        use crate::reservation::with_refused_reservation as deny;
        let curve = Curve3::rational_bezier(
            vec![Point3::origin(), Point3::new(1.into(), 2.into(), 3.into())],
            vec![Real::one(); 2],
        )
        .unwrap();
        let point = curve.point_at(&Parameter::from(quintic_root())).unwrap();
        assert!(point.try_coordinates().is_none());
        let exhausted =
            PersistenceError::from(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        let mut encoder = GraphEncoder::default();
        for result in [
            deny::<(usize, RawPointSource), _>(0, || encoder.point(&point)),
            deny::<RawCurve3, _>(0, || encoder.point(&point)),
        ] {
            assert_eq!(result.unwrap_err(), exhausted);
            assert!(encoder.raw.point_sources.is_empty());
            assert!(encoder.point_sources.is_empty());
        }
        let first = encoder.point(&point).unwrap();
        let second = encoder.point(&point).unwrap();
        assert_eq!(encoder.raw.point_sources.len(), 1);
        let raw = encoder.finish();
        assert_eq!(
            deny::<Curve3, _>(0, || SelectionGraph::validate(raw.clone()).err()),
            Some(exhausted.clone())
        );
        let graph = SelectionGraph::validate(raw).unwrap();
        for vertex in [first, second] {
            let decoded = graph.point(vertex, &[]).unwrap();
            assert!(decoded.coincides_with(&point).unwrap());
        }
        let mut model = ArenaModelBuilder::new();
        model.curve(curve).unwrap();
        let arena = model.finish().unwrap();
        assert_eq!(
            deny::<(usize, RawPointSource), _>(0, || arena.to_raw()).unwrap_err(),
            exhausted
        );
        arena.to_raw().unwrap().validate().unwrap();
    }

    /// Refuse the JSON index and the source row independently. Neither
    /// attempt can consume an index. Check successful sharing and enforce
    /// the same storage contract while rebuilding the source table.
    fn source_retry<R, T>(curve: &Curve2) {
        use crate::reservation::with_refused_reservation as deny;
        let mut encoder = GraphEncoder::default();
        let exhausted =
            PersistenceError::from(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        for error in [
            deny::<(String, usize), _>(0, || encoder.pcurve(curve).unwrap_err()),
            deny::<R, _>(0, || encoder.pcurve(curve).unwrap_err()),
        ] {
            assert_eq!(error, exhausted);
        }
        assert!(encoder.raw.pcurve_sources.is_empty());
        assert!(encoder.pcurve_sources.is_empty());
        assert!(encoder.raw.polynomial_sources.is_empty());
        assert!(encoder.polynomial_sources.is_empty());
        let first = encoder.pcurve(curve).unwrap();
        let second = encoder.pcurve(curve).unwrap();
        let raw = encoder.finish();
        assert_eq!(raw.pcurve_sources.len() + raw.polynomial_sources.len(), 1);
        assert_eq!(
            deny::<T, _>(0, || SelectionGraph::validate(raw.clone()).err()),
            Some(exhausted)
        );
        let graph = SelectionGraph::validate(raw).unwrap();
        for record in [first, second] {
            let restored = pcurve(record, &graph).unwrap();
            assert_eq!(restored.parameter_domain(), curve.parameter_domain());
            assert!(restored.start().coincides_with(&curve.start()).unwrap());
            assert!(restored.end().coincides_with(&curve.end()).unwrap());
        }
    }

    /// Keep the original line chart and the reversed half-interval on retry.
    #[test]
    fn restricted_source_storage_retry() {
        let line = Curve2::try_from(
            LineSeg2::try_new(
                CurvePoint2::from_values(0, 0),
                CurvePoint2::from_values(4, 2),
            )
            .unwrap(),
        )
        .unwrap();
        let range = hypercurve::CurveParameterRange2::try_new(
            (Real::one() / Real::from(2)).unwrap().into(),
            Real::one().into(),
        )
        .unwrap();
        let curve = line.restrict_source(range).unwrap().reversed().unwrap();
        assert!(curve.source_restriction().is_some());
        source_retry::<RawPcurve, Curve2>(&curve);
    }

    /// Refuse the coefficient table and its row before interning the
    /// graph of 2y − 1 on the unit square. Retry through branch replay.
    #[test]
    fn polynomial_source_storage_retry() {
        use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};
        let topology = decompose_bivariate_curve(
            &hypersolve::BivariatePolynomial::new(vec![vec![(-1).into(), 2.into()]]),
            &BivariateCurveDomain {
                first: [0.into(), 1.into()],
                second: [0.into(), 1.into()],
            },
            Default::default(),
        )
        .unwrap();
        let set =
            hypercurve::PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
        assert_eq!(set.curves().len(), 1);
        let curve = &set.curves()[0];
        let mut encoder = GraphEncoder::default();
        for error in [
            crate::reservation::with_refused_layout::<Vec<Real>, _>(Some(1), 0, || {
                encoder.pcurve(curve).err()
            }),
            crate::reservation::with_refused_layout::<Real, _>(Some(2), 0, || {
                encoder.pcurve(curve).err()
            }),
        ] {
            assert_eq!(
                error,
                Some(PersistenceError::from(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                )))
            );
        }
        assert!(encoder.raw.polynomial_sources.is_empty());
        assert!(encoder.polynomial_sources.is_empty());
        encoder.pcurve(curve).unwrap();
        assert_eq!(encoder.raw.polynomial_sources.len(), 1);
        source_retry::<RawPolynomialSource, hypercurve::PolynomialCurveSet2>(curve);
        // Map (x, 1/2) to (x, 1/2 + x²). Both numerator grids
        // have empty rows, and the denominator still needs a guard.
        let grid = |rows: &[&[i32]]| {
            hypersolve::BivariatePolynomial::new(
                rows.iter()
                    .map(|row| row.iter().copied().map(Real::from).collect())
                    .collect(),
            )
        };
        let map = hypercurve::RationalMap2::new(
            [grid(&[&[], &[1]]), grid(&[&[0, 1], &[], &[1]])],
            grid(&[&[1]]),
        );
        let image = curve.rational_image(&map).unwrap();
        let mut builder = ArenaModelBuilder::new();
        let id = builder.pcurve(Pcurve::new(image)).unwrap();
        let model = builder.finish().unwrap();
        use super::super::{planar_points::RawRationalMap, tests as archive};
        archive::refuse_archive_array::<RawRationalMap>(&model, 1, 0);
        for (length, skip) in [(2, 0), (3, 0), (1, 1)] {
            archive::refuse_archive_array::<Vec<Real>>(&model, length, skip);
        }
        for (length, skip) in [(1, 0), (2, 1), (1, 1), (1, 2)] {
            archive::refuse_archive_array::<Real>(&model, length, skip);
        }
        #[cfg(feature = "dispatch-trace")]
        archive::check_archive_dispatch(&model, 0, 0, 0);
        let json = model.to_json().unwrap();
        let reloaded = model.to_raw().unwrap().validate().unwrap();
        let image = reloaded.pcurve(id).unwrap().curve();
        assert_eq!(image.polynomial_branch().unwrap().rational_maps(), &[map]);
        let half = (Real::one() / Real::from(2)).unwrap();
        let end = CurvePoint2::new(Real::one(), Real::one() + &half);
        assert!(
            image
                .start()
                .coincides_with(&CurvePoint2::new(Real::zero(), half).into())
                .unwrap()
        );
        assert!(image.end().coincides_with(&end.into()).unwrap());
        assert_eq!(reloaded.to_json().unwrap(), json);
    }

    /// Refuse the coefficient row before a root can be interned.
    /// A subsequent attempt must take the first slot.
    #[test]
    fn root_coefficients_retry() {
        let parameter = Parameter::from(quintic_root());
        let mut encoder = GraphEncoder::default();
        let error = crate::reservation::with_refused_layout::<Real, _>(Some(6), 0, || {
            encoder.parameter(&parameter).err()
        });
        assert_eq!(
            error,
            Some(PersistenceError::from(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
        assert!(encoder.raw.parameters.is_empty());
        assert!(encoder.selections.is_empty());
        assert!(matches!(
            encoder.parameter(&parameter).unwrap(),
            RawParameter::Selected(0)
        ));
    }

    /// Encode a quintic root and two uses of `(1+t)/(2+t)`. Require only two definitions,
    /// rejection of the first absent index, exact comparison after replay,
    /// a retained selector and stable graph bytes.
    #[test]
    fn graph_replays_projective_images_and_interns_one_source_root() {
        let root = quintic_root();
        let mapped = root
            .projective_image(&[Real::one(), Real::one()], &[Real::from(2), Real::one()])
            .unwrap();
        let original = Parameter::from(root);
        let mapped = Parameter::from(mapped);
        let mut encoder = GraphEncoder::default();
        let original_raw = encoder.parameter(&original).unwrap();
        let mapped_raw = encoder.parameter(&mapped).unwrap();
        let duplicate_raw = encoder.parameter(&mapped).unwrap();
        assert_eq!(encoder.raw.parameters.len(), 2);
        let json = serde_json::to_string(&encoder.raw).unwrap();
        let graph = SelectionGraph::validate(serde_json::from_str(&json).unwrap()).unwrap();
        assert!(matches!(
            graph.parameter(RawParameter::Selected(2)),
            Err(PersistenceError::InvalidReference {
                kind: "selected parameter",
                index: 2
            })
        ));
        let original_replay = graph.parameter(original_raw).unwrap();
        let mapped_replay = graph.parameter(mapped_raw).unwrap();
        assert_eq!(
            original.compare(&original_replay).unwrap(),
            std::cmp::Ordering::Equal
        );
        assert_eq!(
            mapped.compare(&mapped_replay).unwrap(),
            std::cmp::Ordering::Equal
        );
        assert_eq!(
            mapped_replay
                .compare(&graph.parameter(duplicate_raw).unwrap())
                .unwrap(),
            std::cmp::Ordering::Equal
        );
        assert!(mapped_replay.try_real().is_none());
        let mut replay_encoder = GraphEncoder::default();
        replay_encoder.parameter(&original_replay).unwrap();
        replay_encoder.parameter(&mapped_replay).unwrap();
        assert_eq!(serde_json::to_string(&replay_encoder.raw).unwrap(), json);
    }

    /// A failed save must leave no dangling parameter reference. Retry
    /// (1+x⁶)/(4−4x) at x=0, preserving the excluded point x=1 and bytes.
    #[test]
    fn retained_recipe_archive() {
        use crate::reservation::with_refused_reservation as deny;
        use hypercurve::{CurvePoint2 as Point, ExactCurveError, UncertaintyReason};
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let source = Point::from(CurvePoint2::from_values(0, 1));
        let mut rows = vec![vec![]; 7];
        rows[0] = vec![Real::one()];
        rows[6] = vec![Real::one()];
        let form = source
            .rational_form(
                hypersolve::BivariatePolynomial::new(rows),
                hypersolve::BivariatePolynomial::new(vec![vec![4.into()], vec![(-4).into()]]),
            )
            .unwrap();
        let parameter = form.parameter().unwrap();
        let mut encoder = GraphEncoder::default();
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(encoder.curve_parameter(&parameter),
                Err(PersistenceError::Build(BuildError::Geometry(GeometryError::PlanarCurve(ExactCurveError::Blocked(b)))))
                if b.reason()==UncertaintyReason::BudgetExhausted && b.operation()==hypercurve::CurveOperation2::Construction));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert!(encoder.raw.parameters.is_empty());
        let exhausted =
            PersistenceError::from(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        let mut write = || encoder.curve_parameter(&parameter);
        for result in [
            deny::<(String, usize), _>(0, &mut write),
            deny::<RawSelection, _>(0, &mut write),
            deny::<(Point, usize), _>(0, &mut write),
        ] {
            assert_eq!(result.unwrap_err(), exhausted);
        }
        let reference = write().unwrap();
        assert_eq!(encoder.raw.parameters.len(), 2);
        let json = serde_json::to_string(&encoder.raw).unwrap();
        let read = || SelectionGraph::validate(serde_json::from_str(&json).unwrap());
        for result in [
            deny::<SelectedGeometry, _>(0, read),
            deny::<bool, _>(0, read),
        ] {
            assert_eq!(result.err(), Some(exhausted.clone()));
        }
        let replay = read().unwrap().curve_parameter(reference).unwrap();
        assert_eq!(
            parameter.compare(&replay).unwrap(),
            std::cmp::Ordering::Equal
        );
        let mut second = GraphEncoder::default();
        second.curve_parameter(&replay).unwrap();
        assert_eq!(serde_json::to_string(&second.raw).unwrap(), json);
        let recovered = replay.retained_rational_form().unwrap().unwrap();
        assert_eq!(recovered.numerator(), form.numerator());
        assert_eq!(recovered.denominator(), form.denominator());
        let (_, n, d) = recovered.into_recipe();
        assert!(matches!(
            Point::from(CurvePoint2::from_values(1, 1)).rational_form(n, d),
            Err(ExactCurveError::Invalid {
                cause: hypercurve::CurveError::ZeroRationalPointDenominator,
                ..
            })
        ));
    }

    /// The selected root of t−1 uses two query references in order.
    /// Refusing either coefficient list leaves the definition available for replay.
    #[test]
    fn retained_coefficient_archive() {
        use crate::reservation::with_refused_layout as deny;
        use hypercurve::{CurvePoint2 as Point, CurvePointDefinition2, CurvePointRationalForm2};
        let source = Point::from(CurvePoint2::from_values(0, 1));
        let constant = |n: i32| hypersolve::BivariatePolynomial::new(vec![vec![n.into()]]);
        let root = CurvePointDefinition2::SelectedPolynomialRoot {
            coefficients: [-1, 1]
                .map(|n| source.rational_form(constant(n), constant(1)).unwrap())
                .into(),
            root: hypersolve::IsolatedRootInterval {
                lower: Real::one(),
                upper: Real::one(),
                exact_root: Some(Real::one()),
                distinct_root_count: 1,
            },
        }
        .into_point()
        .unwrap();
        let exhausted =
            PersistenceError::from(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        let mut encoder = GraphEncoder::default();
        assert_eq!(
            deny::<RawParameter, _>(Some(2), 0, || encoder.planar_point(&root)).unwrap_err(),
            exhausted
        );
        let reference = encoder.planar_point(&root).unwrap();
        let raw = encoder.finish();
        assert_eq!(
            deny::<CurvePointRationalForm2, _>(Some(2), 0, || SelectionGraph::validate(
                raw.clone()
            ))
            .err(),
            Some(exhausted)
        );
        let replay = SelectionGraph::validate(raw)
            .unwrap()
            .planar_point(reference)
            .unwrap();
        let CurvePointDefinition2::SelectedPolynomialRoot { coefficients, root } =
            replay.definition().unwrap()
        else {
            panic!("lost coefficient references")
        };
        assert_eq!(root.exact_root, Some(Real::one()));
        assert_eq!(coefficients.len(), 2);
        for (c, value) in coefficients.iter().zip([-1, 1]) {
            assert_eq!(
                c.compare_to_real(&value.into()).unwrap(),
                std::cmp::Ordering::Equal
            );
        }
    }
}
