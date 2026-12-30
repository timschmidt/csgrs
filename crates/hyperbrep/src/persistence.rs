//! Deterministic exact persistence through an untrusted raw model.

use std::fmt;

use hypercurve::{
    CircularArc2, Curve2, CurveFamily2, CurveGeometry2, LineSeg2, Point2 as CurvePoint2,
    RationalBezier2, RationalQuadraticBezier2,
};
use hyperlattice::{Point3, Real, Vector3};
use serde::{Deserialize, Serialize};

use crate::geometry::{
    Curve3ExactData, CurveGeometry3, EllipseArcExactData, Line3ExactData, SurfaceExactData,
    SurfaceGeometry,
};
use crate::reservation::{collect_geometry, copy_slice, geometry_table};
use crate::{
    ArenaModel, ArenaModelBuilder, BuildError, Curve3, Curve3Id, Curve3Kind, Direction, EdgeId,
    EdgeUseId, FaceId, GeometryError, Orientation, ParameterCorrespondence, ParameterRange, Pcurve,
    PcurveId, ShellId, Surface, SurfaceId, SurfaceKind, ValidationReport, VertexId, WireId,
};

mod admission;
mod limits;
/// The observed amount can exceed the allowance by more than one for aggregate charges.
pub use limits::ArchiveLimitExceeded;
/// Each limit is inclusive. Raising it permits another attempt with the same archive.
pub use limits::ArchiveLimits;
/// The reported amount counts the resource in the same units as the corresponding limit.
pub use limits::ArchiveResource;
mod parallel;
use parallel::{RawParallelPcurve, raw_parallel_source};
mod planar_points;
mod polynomial;
use polynomial::{RawPolynomialBranch, RawPolynomialSource};
mod selection;
mod spatial_points;

/// Run one recursive selection step with a 64 KiB stack margin and a 1 MiB growth segment
/// where the platform supports stack switching. This adapter does not enforce the archive
/// depth limit.
fn grow_stack<T>(walk: impl FnOnce() -> T) -> T {
    stacker::maybe_grow(64 * 1024, 1024 * 1024, walk)
}
use planar_points::RawPlanarPoint;
use selection::{GraphEncoder, RawParameter, RawSelectionGraph, RawVertex, SelectionGraph};
use spatial_points::{RawSpatialPoint, RawSurfacePoint};

/// Schema written by the encoder and accepted by structural record admission.
const FORMAT_VERSION: u32 = 17;

/// Failure while encoding, decoding, or validating an exact model.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PersistenceError {
    /// Input exceeds an explicit archive admission limit.
    ResourceLimit(
        /// Exceeded input resource, allowance and observed count.
        ArchiveLimitExceeded,
    ),
    /// JSON syntax, archive structure, exact-scalar decoding or encoding failed.
    Json(
        /// Deserializer or encoder diagnostic, including rejected exact scalars.
        String,
    ),
    /// Encoding, structural inspection or strict proof replay of a native
    /// planar fidelity definition failed. The source retains the distinction
    /// between unsupported definitions, malformed bytes and resource failures.
    NativeCurve(
        /// Underlying native definition or verification error.
        hypercurve::SvgError,
    ),
    /// A complete archive object declares a version this reader cannot decode.
    /// The reader checks the envelope without validating that version's records.
    UnsupportedVersion(
        /// Schema number read from the archive envelope.
        u32,
    ),
    /// This persistence version does not support a spatial curve family.
    UnsupportedCurve(
        /// Spatial family requested for serialization.
        Curve3Kind,
    ),
    /// This persistence version does not support a pcurve family.
    UnsupportedPcurve(
        /// Planar family lacking a supported native encoding.
        CurveFamily2,
    ),
    /// This persistence version does not support a surface family.
    UnsupportedSurface(
        /// Surface family requested for serialization.
        SurfaceKind,
    ),
    /// An archive graph reference is absent, forward, or of the wrong kind.
    InvalidReference {
        /// Referenced graph node kind.
        kind: &'static str,
        /// Invalid zero-based index.
        index: usize,
    },
    /// Staged raw data failed a local model invariant.
    Build(
        /// Builder error, including wrapped geometric failures.
        BuildError,
    ),
    /// Staged raw data failed whole-model validation.
    Validation(
        /// Full validation report from finalizing the replayed arena.
        ValidationReport,
    ),
}

impl fmt::Display for PersistenceError {
    /// Report the failing stage and retain the specific limit, family, index or underlying
    /// diagnostic when present.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ResourceLimit(error) => error.fmt(formatter),
            Self::Json(error) => write!(formatter, "model JSON failed: {error}"),
            Self::NativeCurve(error) => error.fmt(formatter),
            Self::UnsupportedVersion(version) => {
                write!(formatter, "unsupported model format version {version}")
            }
            Self::UnsupportedCurve(kind) => {
                write!(formatter, "model persistence does not support {kind:?}")
            }
            Self::UnsupportedPcurve(kind) => {
                write!(formatter, "model persistence does not support {kind:?}")
            }
            Self::UnsupportedSurface(kind) => {
                write!(formatter, "model persistence does not support {kind:?}")
            }
            Self::InvalidReference { kind, index } => {
                write!(formatter, "invalid {kind} archive reference {index}")
            }
            Self::Build(error) => write!(formatter, "raw model is invalid: {error}"),
            Self::Validation(report) => write!(formatter, "raw model is invalid: {report}"),
        }
    }
}

impl std::error::Error for PersistenceError {
    /// Expose typed resource, native curve, construction and validation causes. JSON errors
    /// retain a message only.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::ResourceLimit(error) => Some(error),
            Self::NativeCurve(error) => Some(error),
            Self::Build(error) => Some(error),
            Self::Validation(report) => Some(report),
            _ => None,
        }
    }
}

impl From<BuildError> for PersistenceError {
    /// Preserve the builder’s typed cause during archive reconstruction.
    fn from(value: BuildError) -> Self {
        Self::Build(value)
    }
}

impl From<GeometryError> for PersistenceError {
    /// Route exact geometry failures through the same build error used during model
    /// construction.
    fn from(value: GeometryError) -> Self {
        Self::Build(BuildError::Geometry(value))
    }
}

impl From<ValidationReport> for PersistenceError {
    /// Retain all issues found when finalizing the staged model.
    fn from(value: ValidationReport) -> Self {
        Self::Validation(value)
    }
}

/// Untrusted serialized-model carrier.
///
/// The raw carrier can be inspected through its encoding. Geometry and measurement
/// operations require a validated model.
/// [`ImportedModel::validate`] replays all records through [`ArenaModelBuilder`] before
/// returning a trusted [`ArenaModel`].
#[derive(Clone, Debug)]
pub struct ImportedModel {
    /// Decoded arena and graph records whose references and geometry still require
    /// validation.
    data: RawModelData,
}

impl ImportedModel {
    /// Check syntax limits and record metadata before decoding exact scalars.
    /// Forward native inspector failures through [`PersistenceError::NativeCurve`].
    /// Version diagnosis requires a single object with no trailing value.
    /// Even successful decoding leaves selected references and geometry untrusted.
    pub fn from_json(json: &str, limits: &ArchiveLimits) -> Result<Self, PersistenceError> {
        limits.admit_json(json)?;
        crate::context::strict(|| {
            admission::check_records(json, limits)?;
            let mut deserializer = serde_json::Deserializer::from_str(json);
            deserializer.disable_recursion_limit();
            let data =
                RawModelData::deserialize(serde_stacker::Deserializer::new(&mut deserializer))
                    .map_err(|error| PersistenceError::Json(error.to_string()))?;
            deserializer
                .end()
                .map_err(|error| PersistenceError::Json(error.to_string()))?;
            Ok(Self { data })
        })
    }

    /// Encodes this raw carrier deterministically as compact JSON.
    pub fn to_json(&self) -> Result<String, PersistenceError> {
        crate::context::strict(|| {
            serde_json::to_string(&self.data)
                .map_err(|error| PersistenceError::Json(error.to_string()))
        })
    }

    /// Rebuild selected definitions and geometry under strict decisions, insert topology in
    /// dependency order and run final arena validation. Reject references outside their typed
    /// arenas, invalid parameter relations and inner wires on a whole-surface face. No
    /// partial model is published. Refused source or curve tables, topology
    /// index lists, sweep connector chains and wall tilings report numeric
    /// exhaustion through the build error. Retry requires another raw model.
    pub fn validate(self) -> Result<ArenaModel, PersistenceError> {
        crate::context::strict(|| {
            if self.data.version != FORMAT_VERSION {
                return Err(PersistenceError::UnsupportedVersion(self.data.version));
            }
            let mut builder = ArenaModelBuilder::new();
            let graph = SelectionGraph::validate(self.data.selection)?;
            let curves =
                collect_geometry(self.data.curves.into_iter().map(|raw| curve3(raw, &graph)))?;
            for point in self.data.vertices {
                builder.vertex(graph.point(point, &curves)?)?;
            }
            builder.append_curves(curves)?;
            for raw in self.data.pcurves {
                builder.pcurve(Pcurve::new(pcurve(raw, &graph)?))?;
            }
            for surface in self.data.surfaces {
                builder.surface(surface3(surface, &graph)?)?;
            }
            for edge in self.data.edges {
                let [start, end] = edge.domain;
                let domain = ParameterRange::new(graph.parameter(start)?, graph.parameter(end)?)?;
                builder.edge(
                    vertex_id(edge.start)?,
                    vertex_id(edge.end)?,
                    curve_id(edge.curve)?,
                    domain,
                )?;
            }
            for edge_use in self.data.edge_uses {
                builder.edge_use(
                    edge_id(edge_use.edge)?,
                    edge_use.direction.into(),
                    pcurve_id(edge_use.pcurve)?,
                    match edge_use.parameter_correspondence {
                        RawParameterCorrespondence::Affine { scale, offset } => {
                            ParameterCorrespondence::affine(scale, offset)?
                        }
                        RawParameterCorrespondence::Coordinate {
                            axis,
                            scale,
                            offset,
                        } => ParameterCorrespondence::coordinate(
                            match axis {
                                RawCoordinateAxis::U => hypercurve::Axis2::X,
                                RawCoordinateAxis::V => hypercurve::Axis2::Y,
                            },
                            scale,
                            offset,
                        )?,
                        RawParameterCorrespondence::AngularSweep => {
                            ParameterCorrespondence::angular_sweep()
                        }
                    },
                )?;
            }
            for wire in self.data.wires {
                builder.wire(archive_ids(wire.edge_uses, edge_use_id)?)?;
            }
            for face in self.data.faces {
                match face.outer {
                    Some(outer) => {
                        builder.face(
                            surface_id(face.surface)?,
                            face.orientation.into(),
                            wire_id(outer)?,
                            archive_ids(face.inner, wire_id)?,
                        )?;
                    }
                    None => {
                        if !face.inner.is_empty() {
                            return Err(BuildError::WholeSurfaceHasInnerBoundaries.into());
                        }
                        builder.whole_face(surface_id(face.surface)?, face.orientation.into())?;
                    }
                }
            }
            for shell in self.data.shells {
                builder.shell(archive_ids(shell, face_id)?)?;
            }
            for solid in self.data.solids {
                builder.solid(shell_id(solid.outer)?, archive_ids(solid.voids, shell_id)?)?;
            }
            Ok(builder.finish()?)
        })
    }
}

impl ArenaModel {
    /// Converts this trusted model into an untrusted persistence carrier.
    ///
    /// Encode selected dependencies before their uses and preserve spatial and surface
    /// charts. Planar records include native spans, source restrictions, selected chords,
    /// polynomial branches, analytic parallels and native parallel fidelity definitions.
    /// Canonicalize analytic arc endpoints and eligible planar endpoints from their certified
    /// incidence. Full-domain rational Bézier edges and matching extrusion profiles use the
    /// corresponding vertex coordinates. Missing scalar representations, blocked comparisons
    /// and unsupported carriers propagate as errors. Replay must still validate the encoded
    /// model. A refused arena table, incidence list, vertex flag array
    /// or pcurve use counter array returns numeric exhaustion through the
    /// build error. Spatial control rows, weights and knots also use
    /// checked reservations, as do planar homogeneous controls and NURBS
    /// knots in native spans, restrictions, analytic parallels and selected
    /// points. Branch map grids use checked copies. Owned point definitions
    /// transfer their coefficient rows directly. Separate costs include
    /// fidelity definitions, boxes, scalar internals and JSON allocations.
    pub fn to_raw(&self) -> Result<ImportedModel, PersistenceError> {
        crate::context::strict(|| {
            let mut graph = GraphEncoder::new(self)?;
            let mut vertices = collect_geometry(
                self.vertices()
                    .map(|(_, vertex)| graph.point(vertex.point())),
            )?;
            let mut curves = collect_geometry(
                self.curves()
                    .map(|(_, curve)| raw_curve3(curve, &mut graph)),
            )?;
            let mut canonicalized_vertices =
                geometry_table(std::iter::repeat_n(false, vertices.len()))?;
            // Split analytic arcs may retain an exact endpoint-incidence proof
            // whose two independently serialized expressions do not replay as a
            // scalar equality. Publish the trusted curve evaluation as the
            // canonical vertex representation; raw import still reconstructs the
            // curve independently and verifies every endpoint.
            for (_, edge) in self.edges() {
                let curve = self
                    .curve(edge.curve())
                    .expect("trusted edge references a validated curve");
                if !matches!(curve.kind(), Curve3Kind::CircleArc | Curve3Kind::EllipseArc) {
                    continue;
                }
                vertices[edge.start().index()] = RawVertex::Coordinates(point_array(
                    &curve.evaluate_real(
                        (edge.domain().start())
                            .try_real()
                            .ok_or(crate::GeometryError::UnrepresentableParameter)?,
                    )?,
                ));
                vertices[edge.end().index()] = RawVertex::Coordinates(point_array(
                    &curve.evaluate_real(
                        (edge.domain().end())
                            .try_real()
                            .ok_or(crate::GeometryError::UnrepresentableParameter)?,
                    )?,
                ));
                canonicalized_vertices[edge.start().index()] = true;
                canonicalized_vertices[edge.end().index()] = true;
            }
            let mut pcurves = collect_geometry(
                self.pcurves()
                    .map(|(_, pcurve)| graph.pcurve(pcurve.curve())),
            )?;
            let mut pcurve_use_counts =
                geometry_table(std::iter::repeat_n(0_usize, pcurves.len()))?;
            for (_, edge_use) in self.edge_uses() {
                pcurve_use_counts[edge_use.pcurve().index()] += 1;
            }
            for (edge_use_id, edge_use) in self.edge_uses() {
                let pcurve_index = edge_use.pcurve().index();
                if pcurve_use_counts[pcurve_index] != 1 {
                    continue;
                }
                let wire = self
                    .wire_of_edge_use(edge_use_id)
                    .expect("trusted edge use belongs to a validated wire");
                let face = self
                    .face_of_wire(wire)
                    .and_then(|face| self.face(face))
                    .expect("trusted wire belongs to a validated face");
                let surface = self
                    .surface(face.surface())
                    .expect("trusted face references a validated surface");
                let (Some(origin), Some((u, v))) =
                    (surface.plane_origin(), surface.plane_directions())
                else {
                    continue;
                };
                let edge = self
                    .edge(edge_use.edge())
                    .expect("trusted edge use references a validated edge");
                let (start_id, end_id) = match edge_use.direction() {
                    Direction::Forward => (edge.start(), edge.end()),
                    Direction::Reversed => (edge.end(), edge.start()),
                };
                // Only changed analytic endpoints need a new planar image.
                // Preserve every other pcurve's exact definition: projecting
                // its unchanged spatial vertex reconstructs an equal scalar
                // expression whose form can depend on warm proof caches.
                // Repeating that reconstruction after import can grow the
                // archive despite unchanged geometry and topology.
                if !canonicalized_vertices[start_id.index()]
                    && !canonicalized_vertices[end_id.index()]
                {
                    continue;
                }
                let (RawVertex::Coordinates(start), RawVertex::Coordinates(end)) =
                    (&vertices[start_id.index()], &vertices[end_id.index()])
                else {
                    continue;
                };
                if canonicalized_vertices[start_id.index()] {
                    let start = project_raw_plane_point(start, origin, u, v)?;
                    set_raw_pcurve_start(&mut pcurves[pcurve_index], start);
                }
                if canonicalized_vertices[end_id.index()] {
                    let end = project_raw_plane_point(end, origin, u, v)?;
                    set_raw_pcurve_end(&mut pcurves[pcurve_index], end);
                }
            }
            let mut surfaces = collect_geometry(
                self.surfaces()
                    .map(|(_, surface)| raw_surface(surface, &mut graph)),
            )?;
            let edges = collect_geometry::<_, PersistenceError>(self.edges().map(|(_, edge)| {
                Ok(RawEdge {
                    start: edge.start().index(),
                    end: edge.end().index(),
                    curve: edge.curve().index(),
                    domain: [
                        graph.parameter(edge.domain().start())?,
                        graph.parameter(edge.domain().end())?,
                    ],
                })
            }))?;
            // A trusted model may retain a stronger endpoint-connectivity proof
            // than two independently represented algebraic coordinates can replay
            // after JSON decoding. Canonicalize full-domain rational endpoints to
            // their already-certified topological vertices before crossing the
            // untrusted persistence boundary. Raw validation still checks those
            // explicit coordinates normally; no certificate is accepted from JSON.
            for (_, edge) in self.edges() {
                let curve = self
                    .curve(edge.curve())
                    .expect("trusted edge references a validated curve");
                if edge.domain().start().compare(curve.domain().start())?
                    != std::cmp::Ordering::Equal
                    || edge.domain().end().compare(curve.domain().end())?
                        != std::cmp::Ordering::Equal
                {
                    continue;
                }
                let RawCurve3::RationalBezier { control_points, .. } =
                    &mut curves[edge.curve().index()]
                else {
                    continue;
                };
                control_points[0] =
                    raw_vertex_coordinates(&vertices[edge.start().index()])?.clone();
                *control_points
                    .last_mut()
                    .expect("validated rational Bezier has controls") =
                    raw_vertex_coordinates(&vertices[edge.end().index()])?.clone();
            }
            // Extrusion surfaces clone their profile curve rather than referring
            // to the edge arena. Canonicalize a full-profile rational carrier to
            // the same already-certified bottom vertices as its matching edge so
            // independent JSON expression trees replay endpoint incidence.
            for (surface_id, surface) in self.surfaces() {
                let Some((profile, _)) = surface.extrusion_profile_and_direction() else {
                    continue;
                };
                let RawSurface::Extrusion {
                    profile: raw_profile,
                    ..
                } = &mut surfaces[surface_id.index()]
                else {
                    unreachable!("extrusion surface maps to extrusion persistence data");
                };
                let RawCurve3::RationalBezier { control_points, .. } = raw_profile.as_mut() else {
                    continue;
                };
                let Some((edge_use, line)) = self
                    .faces()
                    .filter(|(_, face)| face.surface() == surface_id)
                    .filter_map(|(_, face)| face.outer())
                    .filter_map(|wire| self.wire(wire))
                    .flat_map(|wire| wire.edge_uses())
                    .filter_map(|edge_use| {
                        let edge_use_record = self.edge_use(*edge_use)?;
                        let pcurve = self.pcurve(edge_use_record.pcurve())?;
                        let line = pcurve.line_segment()?;
                        ((line.start().y() - Real::zero()).zero_status()
                            == hyperreal::ZeroKnowledge::Zero
                            && (line.end().y() - Real::zero()).zero_status()
                                == hyperreal::ZeroKnowledge::Zero)
                            .then_some((edge_use_record, line))
                    })
                    .find(|(_, line)| {
                        let Some((start, end)) = profile.domain().try_real_endpoints() else {
                            return false;
                        };
                        ((line.start().x() - start).zero_status() == hyperreal::ZeroKnowledge::Zero
                            && (line.end().x() - end).zero_status()
                                == hyperreal::ZeroKnowledge::Zero)
                            || ((line.start().x() - end).zero_status()
                                == hyperreal::ZeroKnowledge::Zero
                                && (line.end().x() - start).zero_status()
                                    == hyperreal::ZeroKnowledge::Zero)
                    })
                else {
                    continue;
                };
                let edge = self
                    .edge(edge_use.edge())
                    .expect("trusted edge use references a validated edge");
                let (directed_start, directed_end) = match edge_use.direction() {
                    Direction::Forward => (edge.start(), edge.end()),
                    Direction::Reversed => (edge.end(), edge.start()),
                };
                let starts_at_profile_start =
                    (line.start().x() - profile.domain().represented_start()?).zero_status()
                        == hyperreal::ZeroKnowledge::Zero;
                let (profile_start, profile_end) = if starts_at_profile_start {
                    (directed_start, directed_end)
                } else {
                    (directed_end, directed_start)
                };
                control_points[0] =
                    raw_vertex_coordinates(&vertices[profile_start.index()])?.clone();
                *control_points
                    .last_mut()
                    .expect("validated rational Bezier profile has controls") =
                    raw_vertex_coordinates(&vertices[profile_end.index()])?.clone();
            }
            let edge_uses = geometry_table(self.edge_uses().map(|(_, edge_use)| RawEdgeUse {
                edge: edge_use.edge().index(),
                direction: edge_use.direction().into(),
                pcurve: edge_use.pcurve().index(),
                parameter_correspondence: match edge_use.parameter_correspondence() {
                    ParameterCorrespondence::Affine { scale, offset, .. } => {
                        RawParameterCorrespondence::Affine {
                            scale: scale.clone(),
                            offset: offset.clone(),
                        }
                    }
                    ParameterCorrespondence::Coordinate {
                        axis,
                        scale,
                        offset,
                    } => RawParameterCorrespondence::Coordinate {
                        axis: match axis {
                            hypercurve::Axis2::X => RawCoordinateAxis::U,
                            hypercurve::Axis2::Y => RawCoordinateAxis::V,
                        },
                        scale: scale.clone(),
                        offset: offset.clone(),
                    },
                    ParameterCorrespondence::AngularSweep => {
                        RawParameterCorrespondence::AngularSweep
                    }
                },
            }))?;
            let wires = collect_geometry::<_, GeometryError>(self.wires().map(|(_, wire)| {
                Ok(RawWire {
                    edge_uses: geometry_table(wire.edge_uses().iter().map(|id| id.index()))?,
                })
            }))?;
            let faces = collect_geometry::<_, GeometryError>(self.faces().map(|(_, face)| {
                Ok(RawFace {
                    surface: face.surface().index(),
                    orientation: face.orientation().into(),
                    outer: face.outer().map(WireId::index),
                    inner: geometry_table(face.inner().iter().map(|id| id.index()))?,
                })
            }))?;
            let shells = collect_geometry(
                self.shells()
                    .map(|(_, shell)| geometry_table(shell.faces().iter().map(|id| id.index()))),
            )?;
            let solids = collect_geometry::<_, GeometryError>(self.solids().map(|(_, solid)| {
                Ok(RawSolid {
                    outer: solid.outer().index(),
                    voids: geometry_table(solid.voids().iter().map(|id| id.index()))?,
                })
            }))?;
            Ok(ImportedModel {
                data: RawModelData {
                    version: FORMAT_VERSION,
                    selection: graph.finish(),
                    vertices,
                    curves,
                    pcurves,
                    surfaces,
                    edges,
                    edge_uses,
                    wires,
                    faces,
                    shells,
                    solids,
                },
            })
        })
    }

    /// Encodes the trusted model as deterministic exact JSON.
    pub fn to_json(&self) -> Result<String, PersistenceError> {
        crate::context::strict(|| self.to_raw()?.to_json())
    }
}

/// Versioned archive tables in encoder traversal order. A position in one table cannot
/// identify an entity in another.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawModelData {
    /// Schema number required by the record inspector and replay.
    version: u32,
    /// Shared root, point, chord and carrier definitions for this model.
    selection: RawSelectionGraph,
    /// Represented coordinates or recipes for reconstructing spatial vertices.
    vertices: Vec<RawVertex>,
    /// Spatial supports in the order used by edge and point references.
    curves: Vec<RawCurve3>,
    /// Planar curves in face parameter spaces.
    pcurves: Vec<RawPcurve>,
    /// Surface supports referenced by faces.
    surfaces: Vec<RawSurface>,
    /// Vertex incidences and trims of spatial curves.
    edges: Vec<RawEdge>,
    /// Directed edge occurrences and their local parameter relations.
    edge_uses: Vec<RawEdgeUse>,
    /// Ordered cycles of edge-use references.
    wires: Vec<RawWire>,
    /// Surface orientations and optional outer and inner boundaries.
    faces: Vec<RawFace>,
    /// Face indices grouped into shells, one list per shell.
    shells: Vec<Vec<usize>>,
    /// Outer and cavity shell references for each solid.
    solids: Vec<RawSolid>,
}

/// Archive recipes for spatial carriers. Reconstruction checks the native constructor
/// invariants before edges consume their domains.
#[derive(Clone, Debug, Deserialize, Serialize)]
enum RawCurve3 {
    /// Apply a retained spatial affine map.
    AffineImage(
        /// Original carrier and transform.
        Box<RawAffineCurve3>,
    ),
    /// Orbit a point about a fixed axis.
    Rotation(
        /// Axis, origin and signed angular chart.
        Box<RawRotationCurve3>,
    ),
    /// Move a point along a straight displacement.
    Translation(
        /// Source point and displacement on the unit interval.
        Box<RawTranslationCurve3>,
    ),
    /// Lift a planar source into an affine frame.
    PlanarImage(
        /// Retained source and parameter chart in the embedding plane.
        Box<RawPlanarCurve3>,
    ),
    /// Lift a UV curve through a tensor patch.
    TensorImage(
        /// Retained UV chart and embedded rational surface.
        Box<RawTensorCurve3>,
    ),
    /// Spatial segment in its unit chart.
    Line(
        /// Endpoints in parameter order.
        Box<RawLine3>,
    ),
    /// A positive-weight rational Bézier span.
    RationalBezier {
        /// Spatial affine controls in Bernstein order.
        control_points: Vec<[Real; 3]>,
        /// One weight per control, checked for positivity during reconstruction.
        weights: Vec<Real>,
    },
    /// A spatial rational spline on its native knot interval.
    Nurbs {
        /// Polynomial degree on each knot span.
        degree: usize,
        /// Spatial affine controls in spline order.
        control_points: Vec<[Real; 3]>,
        /// Per-control weights validated with the knot data.
        weights: Vec<Real>,
        /// Full knot sequence including repeated endpoints.
        knots: Vec<Real>,
    },
    /// Circular or elliptic support with an explicit angular traversal.
    EllipseArc(
        /// Frame, radii, parameter limits and directed angle map.
        Box<RawEllipseArc3>,
    ),
}

/// Spatial image retaining the source chart and transformation for replay.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawAffineCurve3 {
    /// Embedded carrier evaluated before the transform.
    source: RawCurve3,
    /// Rows of the homogeneous spatial map.
    transform: [[Real; 4]; 4],
}

/// Orbit definition retaining the angular parameterization across reversal and trimming.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawRotationCurve3 {
    /// Point at zero geometric angle, possibly a selected image.
    origin: RawSpatialPoint,
    /// A point on the axis in model coordinates.
    axis_origin: [Real; 3],
    /// Unit vector orienting positive angular motion.
    axis: [Real; 3],
    /// Increasing lower and upper parameter limits.
    domain: [Real; 2],
    /// Sign multiplying the parameter in the angle map.
    angle_direction: i8,
    /// Additive angle in radians after applying the sign.
    angle_offset: Real,
}

/// Straight sweep of a retained point. A represented origin can replay as an ordinary line.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawTranslationCurve3 {
    /// Point at parameter zero.
    origin: RawSpatialPoint,
    /// Vector added at parameter one, required to be nonzero.
    displacement: [Real; 3],
}

/// Lift planar coordinates through two independent spatial directions, allowing skew and
/// unequal lengths.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawPlanarCurve3 {
    /// Planar curve with its exact restrictions.
    source: Box<RawPcurve>,
    /// Spatial image of the chart origin.
    origin: [Real; 3],
    /// Image of the planar unit x direction.
    u: [Real; 3],
    /// Image of the planar unit y direction.
    v: [Real; 3],
    /// Scale and offset mapping spatial parameters to source parameters.
    source_chart: [Real; 2],
}

/// A UV source on a positive-weight rational Bézier tensor. Curves decode before surfaces, so
/// replay rebuilds the embedded patch and checks the source bounds.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawTensorCurve3 {
    /// Planar path in the tensor chart.
    source: Box<RawPcurve>,
    /// Rectangular grid of spatial controls.
    control_points: Vec<Vec<[Real; 3]>>,
    /// Positive weight for each grid point.
    weights: Vec<Vec<Real>>,
    /// Scale and offset mapping spatial parameters to UV curve parameters.
    source_chart: [Real; 2],
}

/// Spatial endpoints used to rebuild a nondegenerate segment.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawLine3 {
    /// Position at parameter zero.
    start: [Real; 3],
    /// Position at parameter one.
    end: [Real; 3],
}

/// Spatial conic arc carrying its original chart and traversal separately from the frame.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawEllipseArc3 {
    /// Whether reconstruction requires a circular carrier.
    circle: bool,
    /// Common origin of the in-plane frame.
    center: [Real; 3],
    /// Unit direction at geometric angle zero.
    x: [Real; 3],
    /// Unit direction at the positive quarter turn.
    y: [Real; 3],
    /// Radius along the cosine direction.
    x_radius: Real,
    /// Radius along the sine direction.
    y_radius: Real,
    /// Increasing parameter bounds in the retained chart.
    domain: [Real; 2],
    /// Geometric angle at the lower bound.
    angle_at_start: Real,
    /// Sign of the angular change with increasing parameter.
    direction: i8,
}

/// Planar carriers, source restrictions and selected constructions used by directed edge
/// occurrences.
#[derive(Clone, Debug, Deserialize, Serialize)]
enum RawPcurve {
    /// A native definition whose geometric evidence must be replayed.
    ParallelFidelity {
        /// Encoded source, selected dependencies and claimed correspondence.
        definition: String,
        /// Declared verification depth checked against the caller’s solver limit.
        verification_depth: usize,
    },
    /// Resolve a selected chord without repeating its endpoints.
    ChordReference(
        /// Selection table index of a chord.
        usize,
    ),
    /// Select a graph arc and replay its maps and traversal.
    PolynomialBranch(
        /// Shared source reference and branch recipe.
        Box<RawPolynomialBranch>,
    ),
    /// A straight segment between two reconstructed planar points.
    Chord {
        /// First joint planar endpoint.
        start: Box<RawPlanarPoint>,
        /// Last joint planar endpoint.
        end: Box<RawPlanarPoint>,
    },
    /// Polynomial span of degree at most two.
    QuadraticBezier(
        /// Three planar controls in Bernstein order.
        [[Real; 2]; 3],
    ),
    /// Polynomial span of degree at most three.
    CubicBezier(
        /// Four planar controls in Bernstein order.
        [[Real; 2]; 4],
    ),
    /// Retain an exact signed normal offset.
    AnalyticParallel(
        /// Source controls, distance, active range and traversal.
        Box<RawParallelPcurve>,
    ),
    /// Restrict a shared native source before optional reversal.
    SourceRange {
        /// Index in the selection graph’s planar carrier table.
        source: usize,
        /// Increasing lower and upper parameters in the source chart.
        range: [RawParameter; 2],
        /// Traverse the retained range from upper to lower when true.
        reversed: bool,
    },
    /// A straight segment with represented endpoints.
    Line {
        /// Planar position at the start of traversal.
        start: [Real; 2],
        /// Planar position at the end of traversal.
        end: [Real; 2],
    },
    /// Directed circular arc, potentially a full turn.
    CircularArc {
        /// Initial planar position.
        start: [Real; 2],
        /// Final planar position.
        end: [Real; 2],
        /// Center of the supporting circle.
        center: [Real; 2],
        /// Choose clockwise traversal in the UV plane.
        clockwise: bool,
    },
    /// Rational span retaining interior controls at infinity.
    RationalBezier {
        /// Weighted x, weighted y and weight in Bernstein order.
        homogeneous_controls: Vec<[Real; 3]>,
    },
    /// Native rational quadratic with explicit affine controls.
    RationalQuadraticBezier {
        /// Start, intermediate control and end.
        control_points: [[Real; 2]; 3],
        /// Weights in the same order as the three controls.
        weights: [Real; 3],
    },
    /// Rational spline retaining homogeneous controls and periodicity.
    Nurbs {
        /// Degree on each active knot span.
        degree: usize,
        /// Weighted coordinates and weight in spline order.
        homogeneous_controls: Vec<[Real; 3]>,
        /// Knot sequence including multiplicities.
        knots: Vec<Real>,
        /// Native wrap interval length for a periodic spline, absent for a nonperiodic one.
        period: Option<Real>,
    },
}

/// Replace the initial endpoint of a singly used planar line, arc or Bézier after analytic
/// vertex canonicalization. Preserve the homogeneous weight and leave other supports intact.
fn set_raw_pcurve_start(curve: &mut RawPcurve, start: [Real; 2]) {
    match curve {
        RawPcurve::Line {
            start: curve_start, ..
        }
        | RawPcurve::CircularArc {
            start: curve_start, ..
        } => *curve_start = start,
        RawPcurve::RationalBezier {
            homogeneous_controls,
        } => {
            let weight = homogeneous_controls[0][2].clone();
            homogeneous_controls[0] = [&start[0] * &weight, &start[1] * &weight, weight];
        }
        RawPcurve::RationalQuadraticBezier { control_points, .. } => {
            control_points[0] = start;
        }
        RawPcurve::QuadraticBezier(points) => points[0] = start,
        RawPcurve::CubicBezier(points) => points[0] = start,
        RawPcurve::ChordReference(_)
        | RawPcurve::PolynomialBranch(_)
        | RawPcurve::Nurbs { .. }
        | RawPcurve::Chord { .. }
        | RawPcurve::SourceRange { .. }
        | RawPcurve::AnalyticParallel(_)
        | RawPcurve::ParallelFidelity { .. } => {}
    }
}

/// Update the final endpoint of an eligible planar carrier, preserving the last weight for a
/// rational span. Leave shared-source and spline definitions intact.
fn set_raw_pcurve_end(curve: &mut RawPcurve, end: [Real; 2]) {
    match curve {
        RawPcurve::Line { end: curve_end, .. } | RawPcurve::CircularArc { end: curve_end, .. } => {
            *curve_end = end
        }
        RawPcurve::RationalBezier {
            homogeneous_controls,
        } => {
            let control = homogeneous_controls
                .last_mut()
                .expect("validated rational Bezier pcurve has controls");
            let weight = control[2].clone();
            *control = [&end[0] * &weight, &end[1] * &weight, weight];
        }
        RawPcurve::RationalQuadraticBezier { control_points, .. } => {
            control_points[2] = end;
        }
        RawPcurve::QuadraticBezier(points) => points[2] = end,
        RawPcurve::CubicBezier(points) => points[3] = end,
        RawPcurve::ChordReference(_)
        | RawPcurve::PolynomialBranch(_)
        | RawPcurve::Nurbs { .. }
        | RawPcurve::Chord { .. }
        | RawPcurve::SourceRange { .. }
        | RawPcurve::AnalyticParallel(_)
        | RawPcurve::ParallelFidelity { .. } => {}
    }
}

/// Recover the two frame coordinates of an analytic endpoint, propagating failures of the
/// exact plane projection.
fn project_raw_plane_point(
    point: &[Real; 3],
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
) -> Result<[Real; 2], PersistenceError> {
    let point = Point3::new(point[0].clone(), point[1].clone(), point[2].clone());
    let projected = crate::geometry::project_point_to_plane_frame(origin, u, v, &point)?;
    Ok([projected.x, projected.y])
}

/// Untrusted surface supports. Charts, profiles, weights and knot intervals must pass the
/// same constructor checks as authored geometry.
#[derive(Clone, Debug, Deserialize, Serialize)]
enum RawSurface {
    /// Affine plane parameterized by two independent directions.
    Plane {
        /// Spatial position at zero chart coordinates.
        origin: [Real; 3],
        /// Direction multiplying the first coordinate.
        u: [Real; 3],
        /// Direction multiplying the second coordinate.
        v: [Real; 3],
    },
    /// Circular cylinder in a right-handed frame.
    Cylinder {
        /// Point on the axis at zero height.
        origin: [Real; 3],
        /// Radial unit vector at zero angle.
        x: [Real; 3],
        /// Radial unit vector at a positive quarter turn.
        y: [Real; 3],
        /// Unit vector of increasing height.
        axis: [Real; 3],
        /// Positive distance from the axis.
        radius: Real,
    },
    /// Spherical support with a longitude frame and polar axis.
    Sphere {
        /// Center in model coordinates.
        center: [Real; 3],
        /// Equatorial unit vector at zero longitude.
        x: [Real; 3],
        /// Equatorial unit vector at a positive quarter turn.
        y: [Real; 3],
        /// Unit vector toward the positive pole.
        axis: [Real; 3],
        /// Positive distance from the center.
        radius: Real,
    },
    /// One conical support with an explicit apex and axis.
    Cone {
        /// Spatial origin of the generators.
        apex: [Real; 3],
        /// Radial direction of the zero-angle generator.
        x: [Real; 3],
        /// Radial direction a positive quarter turn later.
        y: [Real; 3],
        /// Unit direction toward increasing axial distance.
        axis: [Real; 3],
        /// Angle in radians between the axis and a generator.
        semi_angle: Real,
    },
    /// Ring torus requiring major radius greater than positive minor radius.
    Torus {
        /// Center of the circular spine.
        center: [Real; 3],
        /// Unit direction of the spine at zero angle.
        x: [Real; 3],
        /// Unit direction of the spine at a positive quarter turn.
        y: [Real; 3],
        /// Normal orienting the spine and positive tube angle.
        axis: [Real; 3],
        /// Distance from the axis to the spine.
        major_radius: Real,
        /// Tube radius about the spine.
        minor_radius: Real,
    },
    /// A spatial profile swept along a fixed direction.
    Extrusion {
        /// Inline curve retaining the first parameter chart.
        profile: Box<RawCurve3>,
        /// Vector multiplying the sweep parameter.
        direction: [Real; 3],
    },
    /// A profile rotated about an oriented spatial axis.
    Revolution {
        /// Inline meridian curve before rotation.
        profile: Box<RawCurve3>,
        /// Point on the axis.
        axis_origin: [Real; 3],
        /// Unit direction orienting the angular parameter.
        axis: [Real; 3],
    },
    /// Rational tensor patch with degrees determined by the grid dimensions.
    RationalBezier {
        /// Rectangular net of spatial controls in chart order.
        control_points: Vec<Vec<[Real; 3]>>,
        /// Corresponding positive weight grid.
        weights: Vec<Vec<Real>>,
    },
    /// Tensor spline retaining independent knot charts.
    Nurbs {
        /// Degree on each first-axis span.
        u_degree: usize,
        /// Degree on each second-axis span.
        v_degree: usize,
        /// Rectangular spatial control net.
        control_points: Vec<Vec<[Real; 3]>>,
        /// Positive weights aligned to the control net.
        weights: Vec<Vec<Real>>,
        /// First chart knot sequence including multiplicity.
        u_knots: Vec<Real>,
        /// Second chart knot sequence including multiplicity.
        v_knots: Vec<Real>,
    },
}

/// Spatial curve restriction with its two incident vertex indices.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawEdge {
    /// Vertex at the lower parameter limit.
    start: usize,
    /// Vertex at the upper parameter limit, possibly the same on a closed edge.
    end: usize,
    /// Carrier in the model curve table.
    curve: usize,
    /// Increasing trim endpoints evaluated on the carrier.
    domain: [RawParameter; 2],
}

/// One occurrence of an edge on a face boundary. The enclosing face supplies the surface for
/// image checks.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawEdgeUse {
    /// Shared spatial edge index.
    edge: usize,
    /// Traversal relative to increasing edge parameter.
    direction: RawDirection,
    /// Local UV curve index.
    pcurve: usize,
    /// Claimed map from the pcurve to the spatial chart, rechecked on replay.
    parameter_correspondence: RawParameterCorrespondence,
}

/// A directed cycle to reconstruct from the model’s edge-use table.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawWire {
    /// Ordered occurrence indices around the boundary.
    edge_uses: Vec<usize>,
}

/// Select one chart component for a coordinate-based parameter map.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
enum RawCoordinateAxis {
    /// First planar coordinate.
    U,
    /// Second planar coordinate.
    V,
}

/// Recipe relating one directed pcurve to its spatial edge without serializing any image
/// certificate.
#[derive(Clone, Debug, Deserialize, Serialize)]
enum RawParameterCorrespondence {
    /// Use a scaled UV coordinate plus an offset as the edge parameter.
    Coordinate {
        /// Coordinate extracted from the planar point.
        axis: RawCoordinateAxis,
        /// Nonzero factor multiplying that coordinate.
        scale: Real,
        /// Constant added to the scaled coordinate.
        offset: Real,
    },
    /// Use a scaled pcurve parameter plus an offset as the edge parameter.
    Affine {
        /// Nonzero factor multiplying the local parameter.
        scale: Real,
        /// Constant added after scaling.
        offset: Real,
    },
    /// Map the directed sweep fraction of a circular pcurve across the directed circular edge
    /// domain.
    AngularSweep,
}

/// An oriented surface with boundary wire references or a request for the whole surface.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawFace {
    /// Carrier in the model surface table.
    surface: usize,
    /// Face normal relative to the surface orientation.
    orientation: RawOrientation,
    /// Outer wire index, absent for a whole-surface face.
    outer: Option<usize>,
    /// Hole wire indices. Whole-surface faces require this list to be empty.
    inner: Vec<usize>,
}

/// Shell references for one volume with optional internal cavities.
#[derive(Clone, Debug, Deserialize, Serialize)]
struct RawSolid {
    /// Shell enclosing the exterior boundary.
    outer: usize,
    /// Shell indices delimiting excluded volumes.
    voids: Vec<usize>,
}

/// Traversal encoded independently for each occurrence of a spatial edge.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
enum RawDirection {
    /// Follow the edge from its lower to upper parameter.
    Forward,
    /// Follow the edge from its upper to lower parameter.
    Reversed,
}

impl From<RawDirection> for Direction {
    /// Restore the encoded edge traversal without changing the spatial carrier.
    fn from(value: RawDirection) -> Self {
        match value {
            RawDirection::Forward => Self::Forward,
            RawDirection::Reversed => Self::Reversed,
        }
    }
}

impl From<Direction> for RawDirection {
    /// Preserve the edge-use traversal in the archive.
    fn from(value: Direction) -> Self {
        match value {
            Direction::Forward => Self::Forward,
            Direction::Reversed => Self::Reversed,
        }
    }
}

/// Direction of a face normal relative to its supporting surface.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
enum RawOrientation {
    /// Use the surface orientation.
    Forward,
    /// Negate the surface orientation.
    Reversed,
}

impl From<RawOrientation> for Orientation {
    /// Restore the face normal’s alignment with its surface.
    fn from(value: RawOrientation) -> Self {
        match value {
            RawOrientation::Forward => Self::Forward,
            RawOrientation::Reversed => Self::Reversed,
        }
    }
}

impl From<Orientation> for RawOrientation {
    /// Record the face orientation independently of its boundary wires.
    fn from(value: Orientation) -> Self {
        match value {
            Orientation::Forward => Self::Forward,
            Orientation::Reversed => Self::Reversed,
        }
    }
}

/// Reserve the entire planar row before copying its projective triples.
/// Keep the original scale and zero interior weights. A failed reservation
/// returns numeric exhaustion before any scalar is cloned.
fn raw_planar_controls(
    controls: &[hypercurve::HomogeneousControl2],
) -> crate::GeometryResult<Vec<[Real; 3]>> {
    geometry_table(
        controls
            .iter()
            .map(|c| [c.x().clone(), c.y().clone(), c.weight().clone()]),
    )
}

/// Copy one affine control row in basis order. Reject a failed
/// reservation before cloning any of its coordinates.
fn raw_controls(points: &[Point3]) -> crate::GeometryResult<Vec<[Real; 3]>> {
    geometry_table(points.iter().map(point_array))
}

/// Copy the v rows and u columns without evaluating a tensor patch.
/// A failed outer or inner reservation drops the completed prefix.
fn raw_control_rows(rows: &[Vec<Point3>]) -> crate::GeometryResult<Vec<Vec<[Real; 3]>>> {
    collect_geometry(rows.iter().map(|row| raw_controls(row)))
}

/// Write the defining data directly from a borrowed spatial curve.
/// Recurse through affine sources and route selected origins and charts
/// through the same graph. Conics retain phase and domain separately.
fn raw_curve3(curve: &Curve3, graph: &mut GraphEncoder) -> Result<RawCurve3, PersistenceError> {
    Ok(match curve.geometry() {
        CurveGeometry3::AffineImage(image) => RawCurve3::AffineImage(Box::new(RawAffineCurve3 {
            source: raw_curve3(&image.source, graph)?,
            transform: image.transform.0.clone(),
        })),
        CurveGeometry3::Rotation(rotation) => RawCurve3::Rotation(Box::new(RawRotationCurve3 {
            origin: graph.spatial_point(&rotation.origin)?,
            axis_origin: point_array(&rotation.axis_origin),
            axis: vector_array(&rotation.axis),
            domain: [
                rotation.domain.start().clone(),
                rotation.domain.end().clone(),
            ],
            angle_direction: rotation.angle_direction,
            angle_offset: rotation.angle_offset.clone(),
        })),
        CurveGeometry3::Translation(line) => {
            RawCurve3::Translation(Box::new(RawTranslationCurve3 {
                origin: graph.spatial_point(&line.origin)?,
                displacement: vector_array(&line.displacement),
            }))
        }
        CurveGeometry3::PlanarImage(image) => RawCurve3::PlanarImage(Box::new(RawPlanarCurve3 {
            source: Box::new(graph.pcurve(&image.source)?),
            origin: point_array(&image.origin),
            u: vector_array(&image.u),
            v: vector_array(&image.v),
            source_chart: [image.source_scale.clone(), image.source_offset.clone()],
        })),
        CurveGeometry3::TensorImage(image) => {
            let patch = image
                .surface
                .bezier_surface_net()
                .ok_or(GeometryError::UnsupportedImageSurface)?;
            RawCurve3::TensorImage(Box::new(RawTensorCurve3 {
                source: Box::new(graph.pcurve(&image.source)?),
                control_points: raw_control_rows(patch.controls)?,
                weights: crate::geometry::copy_net(patch.weights)?,
                source_chart: [image.source_scale.clone(), image.source_offset.clone()],
            }))
        }
        CurveGeometry3::Line(data) => RawCurve3::Line(Box::new(RawLine3 {
            start: point_array(&data.start),
            end: point_array(&data.end),
        })),
        CurveGeometry3::RationalBezier(net) => RawCurve3::RationalBezier {
            control_points: raw_controls(&net.control_points)?,
            weights: copy_slice(&net.weights)?,
        },
        CurveGeometry3::Nurbs(net) => RawCurve3::Nurbs {
            degree: net.degree,
            control_points: raw_controls(&net.control_points)?,
            weights: copy_slice(&net.weights)?,
            knots: copy_slice(&net.knots)?,
        },
        CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
            RawCurve3::EllipseArc(Box::new(RawEllipseArc3 {
                circle: matches!(curve.geometry(), CurveGeometry3::CircleArc(_)),
                center: point_array(&arc.center),
                x: vector_array(&arc.x),
                y: vector_array(&arc.y),
                x_radius: arc.x_radius.clone(),
                y_radius: arc.y_radius.clone(),
                domain: [
                    curve.domain().represented_start()?.clone(),
                    curve.domain().represented_end()?.clone(),
                ],
                angle_at_start: arc.angle_at_start.clone(),
                direction: arc.direction,
            }))
        }
    })
}

/// Resolve nested sources and selectors and pass the exact definition through spatial
/// construction checks. Reject invalid charts, directions, frames or controls before
/// attaching topology.
fn curve3(curve: RawCurve3, graph: &SelectionGraph) -> Result<Curve3, PersistenceError> {
    let data = match curve {
        RawCurve3::AffineImage(image) => {
            let RawAffineCurve3 { source, transform } = *image;
            return Ok(Curve3::affine_image(
                curve3(source, graph)?,
                crate::Matrix4::new(transform),
            )?);
        }
        RawCurve3::Rotation(rotation) => {
            let origin = graph.spatial_point(rotation.origin)?;
            let [start, end] = rotation.domain;
            Curve3ExactData::Rotation(Box::new(crate::geometry::RotationCurve3 {
                origin,
                axis_origin: point3(rotation.axis_origin),
                axis: vector3(rotation.axis),
                domain: crate::ParameterDomain::new(start, end)?,
                angle_direction: rotation.angle_direction,
                angle_offset: rotation.angle_offset,
            }))
        }
        RawCurve3::Translation(line) => {
            let RawTranslationCurve3 {
                origin,
                displacement,
            } = *line;
            return Ok(Curve3::translation(
                graph.spatial_point(origin)?,
                Vector3::new(displacement),
            )?);
        }
        RawCurve3::PlanarImage(image) => {
            let RawPlanarCurve3 {
                source,
                origin,
                u,
                v,
                source_chart: [source_scale, source_offset],
            } = *image;
            Curve3ExactData::PlanarImage(Box::new(crate::geometry::PlanarCurve3 {
                source: pcurve(*source, graph)?,
                origin: point3(origin),
                u: vector3(u),
                v: vector3(v),
                source_scale,
                source_offset,
            }))
        }
        RawCurve3::TensorImage(image) => {
            let RawTensorCurve3 {
                source,
                control_points,
                weights,
                source_chart: [source_scale, source_offset],
            } = *image;
            Curve3ExactData::TensorImage(Box::new(crate::geometry::TensorCurve3 {
                surface: Surface::rational_bezier(
                    control_points
                        .into_iter()
                        .map(|row| row.into_iter().map(point3).collect())
                        .collect(),
                    weights,
                )?,
                source: pcurve(*source, graph)?,
                source_scale,
                source_offset,
            }))
        }
        RawCurve3::Line(data) => Curve3ExactData::Line(Box::new(Line3ExactData {
            start: point3(data.start),
            end: point3(data.end),
        })),
        RawCurve3::RationalBezier {
            control_points,
            weights,
        } => Curve3ExactData::RationalBezier {
            control_points: control_points.into_iter().map(point3).collect(),
            weights,
        },
        RawCurve3::Nurbs {
            degree,
            control_points,
            weights,
            knots,
        } => Curve3ExactData::Nurbs {
            degree,
            control_points: control_points.into_iter().map(point3).collect(),
            weights,
            knots,
        },
        RawCurve3::EllipseArc(data) => {
            let RawEllipseArc3 {
                circle,
                center,
                x,
                y,
                x_radius,
                y_radius,
                domain,
                angle_at_start,
                direction,
            } = *data;
            let [domain_start, domain_end] = domain;
            Curve3ExactData::EllipseArc(Box::new(EllipseArcExactData {
                circle,
                center: point3(center),
                x: vector3(x),
                y: vector3(y),
                x_radius,
                y_radius,
                domain_start,
                domain_end,
                angle_at_start,
                direction,
            }))
        }
    };
    Ok(Curve3::from_exact_data(data)?)
}

/// Traverse the stored chart, borrowing sweep profiles and copying
/// each tensor row directly into its final archive array. Preserve
/// basis order, axis orientation, knot multiplicity and parameter scale.
fn raw_surface(
    surface: &Surface,
    graph: &mut GraphEncoder,
) -> Result<RawSurface, PersistenceError> {
    Ok(match surface.geometry() {
        SurfaceGeometry::Plane(plane) => RawSurface::Plane {
            origin: point_array(&plane.origin),
            u: vector_array(&plane.u),
            v: vector_array(&plane.v),
        },
        SurfaceGeometry::Cylinder(cylinder) => RawSurface::Cylinder {
            origin: point_array(&cylinder.origin),
            x: vector_array(&cylinder.frame.x),
            y: vector_array(&cylinder.frame.y),
            axis: vector_array(&cylinder.frame.z),
            radius: cylinder.radius.clone(),
        },
        SurfaceGeometry::Sphere(sphere) => RawSurface::Sphere {
            center: point_array(&sphere.center),
            x: vector_array(&sphere.frame.x),
            y: vector_array(&sphere.frame.y),
            axis: vector_array(&sphere.frame.z),
            radius: sphere.radius.clone(),
        },
        SurfaceGeometry::Cone(cone) => RawSurface::Cone {
            apex: point_array(&cone.apex),
            x: vector_array(&cone.frame.x),
            y: vector_array(&cone.frame.y),
            axis: vector_array(&cone.frame.z),
            semi_angle: cone.semi_angle.clone(),
        },
        SurfaceGeometry::Torus(torus) => RawSurface::Torus {
            center: point_array(&torus.center),
            x: vector_array(&torus.frame.x),
            y: vector_array(&torus.frame.y),
            axis: vector_array(&torus.frame.z),
            major_radius: torus.major_radius.clone(),
            minor_radius: torus.minor_radius.clone(),
        },
        SurfaceGeometry::Extrusion(sweep) => RawSurface::Extrusion {
            profile: Box::new(raw_curve3(&sweep.profile, graph)?),
            direction: vector_array(&sweep.direction),
        },
        SurfaceGeometry::Revolution(sweep) => RawSurface::Revolution {
            profile: Box::new(raw_curve3(&sweep.profile, graph)?),
            axis_origin: point_array(&sweep.axis_origin),
            axis: vector_array(&sweep.axis),
        },
        SurfaceGeometry::RationalBezier(patch) => RawSurface::RationalBezier {
            control_points: raw_control_rows(&patch.control_points)?,
            weights: crate::geometry::copy_net(&patch.weights)?,
        },
        SurfaceGeometry::Nurbs(patch) => RawSurface::Nurbs {
            u_degree: patch.u_degree,
            v_degree: patch.v_degree,
            control_points: raw_control_rows(&patch.control_points)?,
            weights: crate::geometry::copy_net(&patch.weights)?,
            u_knots: copy_slice(&patch.u_knots)?,
            v_knots: copy_slice(&patch.v_knots)?,
        },
    })
}

/// Reconstruct each inline profile, then revalidate it as part of the
/// surface before admitting faces. Reuse full spline buffers and check
/// any reservations needed to discard spare capacity from decoding.
fn surface3(surface: RawSurface, graph: &SelectionGraph) -> Result<Surface, PersistenceError> {
    let data = match surface {
        RawSurface::Plane { origin, u, v } => SurfaceExactData::Plane {
            origin: point3(origin),
            u: vector3(u),
            v: vector3(v),
        },
        RawSurface::Cylinder {
            origin,
            x,
            y,
            axis,
            radius,
        } => SurfaceExactData::Cylinder {
            origin: point3(origin),
            x: vector3(x),
            y: vector3(y),
            axis: vector3(axis),
            radius,
        },
        RawSurface::Sphere {
            center,
            x,
            y,
            axis,
            radius,
        } => SurfaceExactData::Sphere {
            center: point3(center),
            x: vector3(x),
            y: vector3(y),
            axis: vector3(axis),
            radius,
        },
        RawSurface::Cone {
            apex,
            x,
            y,
            axis,
            semi_angle,
        } => SurfaceExactData::Cone {
            apex: point3(apex),
            x: vector3(x),
            y: vector3(y),
            axis: vector3(axis),
            semi_angle,
        },
        RawSurface::Torus {
            center,
            x,
            y,
            axis,
            major_radius,
            minor_radius,
        } => SurfaceExactData::Torus {
            center: point3(center),
            x: vector3(x),
            y: vector3(y),
            axis: vector3(axis),
            major_radius,
            minor_radius,
        },
        RawSurface::Extrusion { profile, direction } => SurfaceExactData::Extrusion {
            profile: Box::new(curve3(*profile, graph)?.into_exact_data()?),
            direction: vector3(direction),
        },
        RawSurface::Revolution {
            profile,
            axis_origin,
            axis,
        } => SurfaceExactData::Revolution {
            profile: Box::new(curve3(*profile, graph)?.into_exact_data()?),
            axis_origin: point3(axis_origin),
            axis: vector3(axis),
        },
        RawSurface::RationalBezier {
            control_points,
            weights,
        } => SurfaceExactData::RationalBezier {
            control_points: control_points
                .into_iter()
                .map(|row| row.into_iter().map(point3).collect())
                .collect(),
            weights,
        },
        RawSurface::Nurbs {
            u_degree,
            v_degree,
            control_points,
            weights,
            u_knots,
            v_knots,
        } => SurfaceExactData::Nurbs {
            u_degree,
            v_degree,
            control_points: control_points
                .into_iter()
                .map(|row| row.into_iter().map(point3).collect())
                .collect(),
            weights,
            u_knots,
            v_knots,
        },
    };
    Ok(Surface::from_exact_data(data)?)
}

/// Borrow stored coordinates for endpoint canonicalization. An image recipe alone yields
/// `UnrepresentablePoint`.
fn raw_vertex_coordinates(vertex: &RawVertex) -> Result<&[Real; 3], GeometryError> {
    match vertex {
        RawVertex::Coordinates(coordinates) => Ok(coordinates),
        _ => Err(GeometryError::UnrepresentablePoint),
    }
}

/// Copy the exact x, y and z coordinates of a spatial point in archive order.
fn point_array(point: &Point3) -> [Real; 3] {
    [point.x.clone(), point.y.clone(), point.z.clone()]
}

/// Copy represented planar coordinates in UV order.
fn curve_point_array(point: &CurvePoint2) -> [Real; 2] {
    [point.x().clone(), point.y().clone()]
}

/// Copy spatial vector components in basis order without normalizing the vector.
fn vector_array(vector: &Vector3) -> [Real; 3] {
    [
        vector.0[0].clone(),
        vector.0[1].clone(),
        vector.0[2].clone(),
    ]
}

/// Restore the ordered spatial coordinates without changing their scalar representation.
fn point3(point: [Real; 3]) -> Point3 {
    let [x, y, z] = point;
    Point3::new(x, y, z)
}

/// Restore a direction or displacement, leaving length checks to the consuming geometry.
fn vector3(vector: [Real; 3]) -> Vector3 {
    Vector3::new(vector)
}

/// Rebuild homogeneous Bézier controls through the native constructor. Its
/// finite-endpoint checks retain the operation, family and cause on failure.
/// Interior weights may be zero. Each consumer validates its own parameter range.
fn decode_rational_source(controls: Vec<[Real; 3]>) -> Result<RationalBezier2, GeometryError> {
    RationalBezier2::from_homogeneous_controls(
        controls
            .into_iter()
            .map(|[x, y, w]| hypercurve::HomogeneousControl2::new(x, y, w))
            .collect(),
    )
    .map_err(GeometryError::from)
}

/// Construct a planar point from two represented archive scalars.
fn curve_point2(point: [Real; 2]) -> CurvePoint2 {
    let [x, y] = point;
    CurvePoint2::new(x, y)
}

/// Convert an archive index without aliasing an oversized input to a valid compact slot.
/// The builder checks arena membership for indices that fit the ID representation.
macro_rules! archive_id {
    ($decode:ident, $id:ident, $kind:ident) => {
        #[doc = concat!("Decode the `", stringify!($kind), "` slot or report the original out-of-range index.")]
        fn $decode(index: usize) -> Result<$id, BuildError> {
            $id::from_index(index).ok_or(BuildError::InvalidReference {
                kind: crate::EntityKind::$kind,
                index,
            })
        }
    };
}

archive_id!(vertex_id, VertexId, Vertex);
archive_id!(curve_id, Curve3Id, Curve3);
archive_id!(pcurve_id, PcurveId, Pcurve);
archive_id!(surface_id, SurfaceId, Surface);
archive_id!(edge_id, EdgeId, Edge);
archive_id!(edge_use_id, EdgeUseId, EdgeUse);
archive_id!(wire_id, WireId, Wire);
archive_id!(face_id, FaceId, Face);
archive_id!(shell_id, ShellId, Shell);

/// Check storage for the full topology list before decoding in archive
/// order. Propagate exhaustion or the first invalid index without a partial list.
fn archive_ids<T>(
    indices: Vec<usize>,
    decode: impl Fn(usize) -> Result<T, BuildError>,
) -> Result<Vec<T>, BuildError> {
    let mut ids = crate::reservation::reserved_geometry_buffer(indices.len())?;
    for index in indices {
        ids.push(decode(index)?);
    }
    Ok(ids)
}

/// Rebuild a planar carrier in the validated selection graph. Recheck native fidelity under
/// the declared verification depth. Resolve source ranges before applying traversal reversal
/// and propagate domain and geometric failures.
fn pcurve(raw: RawPcurve, graph: &SelectionGraph) -> Result<Curve2, PersistenceError> {
    match raw {
        RawPcurve::ParallelFidelity {
            definition,
            verification_depth,
        } => {
            // Input admission has already bounded actual graph sizes/depth and
            // this declared verifier control. Recompute syntax, never trust a
            // serialized summary or proof flag. Byte/depth limits here match
            // the admitted payload; the independent verifier limit stays explicit.
            let shape =
                Curve2::inspect_native_parallel_fidelity_definition(&definition, definition.len())
                    .map_err(PersistenceError::NativeCurve)?;
            Curve2::from_native_parallel_fidelity_definition(
                &definition,
                hypercurve::SvgOptions {
                    max_extension_bytes: definition.len(),
                    max_point_definition_depth: shape.dependency_depth,
                    max_parallel_verification_depth: verification_depth,
                    ..Default::default()
                },
            )
            .map_err(PersistenceError::NativeCurve)
        }
        RawPcurve::ChordReference(index) => graph.chord_reference(index),
        RawPcurve::PolynomialBranch(branch) => branch.into_curve(graph),
        RawPcurve::Chord { start, end } => Ok(Curve2::try_line(
            graph.planar_point(*start)?,
            graph.planar_point(*end)?,
        )
        .map_err(GeometryError::from)?),
        RawPcurve::QuadraticBezier(points) => {
            let [a, b, c] = points.map(curve_point2);
            Ok(Curve2::try_from(hypercurve::QuadraticBezier2::new(a, b, c))
                .map_err(crate::GeometryError::from)?)
        }
        RawPcurve::CubicBezier(points) => {
            let [a, b, c, d] = points.map(curve_point2);
            Ok(Curve2::try_from(hypercurve::CubicBezier2::new(a, b, c, d))
                .map_err(crate::GeometryError::from)?)
        }
        RawPcurve::AnalyticParallel(raw) => raw.into_curve(graph),
        RawPcurve::Line { start, end } => {
            let line = LineSeg2::try_new(curve_point2(start), curve_point2(end))
                .map_err(GeometryError::from)
                .map_err(BuildError::from)?;
            Ok(Curve2::try_from(line).map_err(crate::GeometryError::from)?)
        }
        RawPcurve::CircularArc {
            start,
            end,
            center,
            clockwise,
        } => {
            let arc = CircularArc2::try_from_center(
                curve_point2(start),
                curve_point2(end),
                curve_point2(center),
                clockwise,
            )
            .map_err(GeometryError::from)
            .map_err(BuildError::from)?;
            Ok(Curve2::try_from(arc).map_err(crate::GeometryError::from)?)
        }
        RawPcurve::RationalBezier {
            homogeneous_controls,
        } => Ok(
            Curve2::try_from(decode_rational_source(homogeneous_controls)?)
                .map_err(crate::GeometryError::from)?,
        ),
        RawPcurve::RationalQuadraticBezier {
            control_points,
            weights,
        } => {
            let [start, control, end] = control_points.map(curve_point2);
            let [start_weight, control_weight, end_weight] = weights;
            let curve = RationalQuadraticBezier2::try_new(
                start,
                control,
                end,
                start_weight,
                control_weight,
                end_weight,
            )
            .map_err(GeometryError::from)
            .map_err(BuildError::from)?;
            Ok(Curve2::try_from(curve).map_err(crate::GeometryError::from)?)
        }
        RawPcurve::Nurbs {
            degree,
            homogeneous_controls,
            knots,
            period,
        } => {
            let curve = hypercurve::NurbsCurve2::from_homogeneous_controls(
                degree,
                homogeneous_controls
                    .into_iter()
                    .map(|[x, y, weight]| hypercurve::HomogeneousControl2::new(x, y, weight))
                    .collect(),
                knots,
                match period {
                    Some(period) => hypercurve::SplinePeriodicity2::Periodic { period },
                    None => hypercurve::SplinePeriodicity2::NonPeriodic,
                },
            )
            .map_err(GeometryError::from)
            .map_err(BuildError::from)?;
            Ok(Curve2::try_from(curve).map_err(crate::GeometryError::from)?)
        }
        RawPcurve::SourceRange {
            source,
            range,
            reversed,
        } => {
            let source =
                graph
                    .pcurve_sources
                    .get(source)
                    .ok_or(PersistenceError::InvalidReference {
                        kind: "pcurve source",
                        index: source,
                    })?;
            let [start, end] = range;
            let range = hypercurve::CurveParameterRange2::try_new(
                graph.curve_parameter(start)?,
                graph.curve_parameter(end)?,
            )
            .map_err(GeometryError::from)?;
            let curve = source.restrict_source(range).map_err(GeometryError::from)?;
            if reversed {
                Ok(curve.reversed().map_err(GeometryError::from)?)
            } else {
                Ok(curve)
            }
        }
    }
}

/// Prefer the native parallel fidelity definition where present. Otherwise copy the supported
/// span, retaining homogeneous weights and spline periodicity. Propagate a refused
/// control or knot array reservation and identify unsupported representations.
fn raw_native_pcurve(curve: &Curve2) -> Result<RawPcurve, PersistenceError> {
    if curve.parallel_fidelity().is_some() {
        return Ok(RawPcurve::ParallelFidelity {
            definition: curve
                .to_native_parallel_fidelity_definition()
                .map_err(PersistenceError::NativeCurve)?,
            verification_depth: hypercurve::SvgOptions::default().max_parallel_verification_depth,
        });
    }
    match curve.geometry() {
        Some(CurveGeometry2::QuadraticBezier(curve)) => Ok(RawPcurve::QuadraticBezier(
            curve.control_points().map(curve_point_array),
        )),
        Some(CurveGeometry2::CubicBezier(curve)) => Ok(RawPcurve::CubicBezier(
            curve.control_points().map(curve_point_array),
        )),
        Some(CurveGeometry2::Line(_)) => {
            let (start, end) = Pcurve::new(curve.clone())
                .endpoints()
                .map_err(BuildError::from)?;
            Ok(RawPcurve::Line {
                start: [start.x, start.y],
                end: [end.x, end.y],
            })
        }
        Some(CurveGeometry2::CircularArc(arc)) => Ok(RawPcurve::CircularArc {
            start: curve_point_array(arc.start()),
            end: curve_point_array(arc.end()),
            center: curve_point_array(arc.center()),
            clockwise: arc.is_clockwise(),
        }),
        Some(CurveGeometry2::RationalBezier(curve)) => Ok(RawPcurve::RationalBezier {
            homogeneous_controls: raw_planar_controls(curve.homogeneous_controls())?,
        }),
        Some(CurveGeometry2::RationalQuadraticBezier(curve)) => {
            Ok(RawPcurve::RationalQuadraticBezier {
                control_points: curve.control_points().map(curve_point_array),
                weights: curve.weights().map(Clone::clone),
            })
        }
        Some(CurveGeometry2::Nurbs(curve)) => Ok(RawPcurve::Nurbs {
            degree: curve.degree(),
            homogeneous_controls: raw_planar_controls(curve.homogeneous_controls())?,
            knots: copy_slice(curve.knots())?,
            period: curve.periodicity().period().cloned(),
        }),
        _ => Err(PersistenceError::UnsupportedPcurve(curve.family())),
    }
}

/// White-box checks of the untrusted archive boundary and native geometry reconstruction.
#[cfg(test)]
mod tests;
