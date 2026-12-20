//! Explicit STEP topology, with exact curve evidence admitted before publication.
mod circles;
mod cone;
/// Cone branch, source chart and cache regressions exercised in the native import builder.
#[cfg(test)]
mod cone_tests;
mod curves;
mod faces;
mod pcurves;
mod spline;
mod surfaces;
mod torus;

use super::{
    ContextUnits, Error, ErrorKind,
    decode::{Args, Resolver, Site, reference},
    error::{insert, push},
    geometry::Plane,
    imported::{
        EdgeSource, EdgeUseSource, FaceSource, ImportedBody, SourceCurveParameters,
        SourceSurfaceParameters, UseSource, VertexSource,
    },
};
use crate::part21::ReferenceToken;
use hyperbrep::{
    ConeBranch, ConicalRevolution, Curve3, Direction, EdgeKey, GeometryError, ModelBuilder,
    Orientation, ParameterCorrespondence, ParameterDomain, Pcurve, Point3, Real, STRICT_PREDICATES,
    SurfaceKey, Vector3, VertexKey, WireKey,
};
use hypercurve::{Contour2, Curve2, LineSeg2, Point2, Segment2};
use hyperlimit::{PredicateOutcome, compare_reals};
use std::{
    cmp::Ordering,
    collections::{HashMap, HashSet},
};

/// Compare under strict predicates and retain the unresolved stage and needed precision in a geometry error.
fn order(site: Site, a: &Real, b: &Real) -> Result<Ordering, Error> {
    match compare_reals(a, b, STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(site.error(ErrorKind::Geometry(
            GeometryError::PredicateUnresolved { needed, stage },
        ))),
    }
}
/// Compare coordinates strictly in axis order, stopping on the first difference or unresolved predicate.
fn same_vector(site: Site, a: &Vector3, b: &Vector3) -> Result<bool, Error> {
    for i in 0..3 {
        if order(site, &a[i], &b[i])? != Ordering::Equal {
            return Ok(false);
        }
    }
    Ok(true)
}
/// Reserve a body-local cache slot before publishing a source-to-native mapping.
fn cache<K: Eq + std::hash::Hash, V>(
    map: &mut HashMap<K, V>,
    key: K,
    value: V,
    site: Site,
) -> Result<(), Error> {
    map.try_reserve(1)
        .map_err(|_| site.error(ErrorKind::Allocation))?;
    map.insert(key, value);
    Ok(())
}
/// Native vertex and metric point for an explicit VERTEX_POINT.
#[derive(Clone)]
struct Vertex {
    /// Vertex key owned by the body under construction.
    key: VertexKey,
    /// Exact point in metres used for incidence checks.
    point: Point3,
}
/// Shared native edge with its source endpoints and curve evidence used by face-local projections.
#[derive(Clone)]
struct Edge {
    /// Shared edge key owned by the body.
    key: EdgeKey,
    /// Source start vertex ID in EDGE_CURVE order.
    start: u64,
    /// Source end vertex ID before any bound reversal.
    end: u64,
    /// Circle frame and sweep evidence for circular edges.
    circle: Option<circles::CircleEdge>,
    /// Directed, trimmed native spline; never treated as a line from endpoints.
    spline: Option<Curve3>,
}
/// One admitted surface chart and the map back to its authored parameters.
#[derive(Clone)]
struct FaceSurface {
    /// STEP AXIS2 frame for elementary supports; a revolution owns its chart.
    geometry: Option<Plane>,
    /// Native surface supporting the mapped face.
    key: SurfaceKey,
    /// Chart-specific operations for constructing and validating boundary curves.
    support: surfaces::Support,
    /// Exact affine native-to-source chart map.
    parameters: SourceSurfaceParameters,
}
/// Build a single advanced body, keeping source identities and geometric evidence available across its faces.
struct Builder {
    /// Native topology under construction.
    model: ModelBuilder,
    /// Explicit topology keyed by vertex instance.
    by_vertex: HashMap<u64, Vertex>,
    /// Checked edge carriers keyed by EDGE_CURVE instance.
    by_edge: HashMap<u64, Edge>,
    /// Admitted surface keyed by source and, for a cone, selected branch.
    by_surface: HashMap<(u64, Option<ConeBranch>), FaceSurface>,
    /// Completed conical-revolution proofs reusable within this body.
    by_revolution: HashMap<u64, ConicalRevolution>,
    /// Radians per source plane-angle unit, if the context supplied one.
    angle_scale: Option<Real>,
    /// First-use source vertex identities and model keys.
    vertices: Vec<(VertexSource, VertexKey)>,
    /// Source maps for distinct explicit edges in first-use order.
    edges: Vec<EdgeSource>,
    /// Face and support provenance in shell order.
    faces: Vec<FaceSource>,
    /// Bound and loop IDs for each native wire.
    loops: Vec<(u64, u64, WireKey)>,
    /// Source endpoints and identities for each directed occurrence.
    edge_uses: Vec<UseSource>,
}
/// Build a solid from one nonempty closed shell of distinct faces. Publish model and source maps after native validation.
pub(super) fn body(
    resolver: &mut Resolver<'_, '_, '_>,
    id: ReferenceToken<'_>,
    units: &ContextUnits,
) -> Result<ImportedBody, Error> {
    let scale = &units.length.scale_to_si;
    let mut args = resolver.simple(id, "MANIFOLD_SOLID_BREP")?;
    let body_site = args.site;
    let name = resolver.text(args.next()?, body_site)?;
    let shell_id = args.reference()?;
    args.finish()?;
    let mut args = resolver.simple(shell_id, "CLOSED_SHELL")?;
    let site = args.site;
    resolver.text(args.next()?, site)?;
    let face_values = args.list()?;
    args.finish()?;
    let mut builder = Builder {
        model: ModelBuilder::new(),
        by_vertex: HashMap::new(),
        by_edge: HashMap::new(),
        by_surface: HashMap::new(),
        by_revolution: HashMap::new(),
        angle_scale: units
            .plane_angle
            .as_ref()
            .map(|unit| unit.scale_to_si.clone()),
        vertices: Vec::new(),
        edges: Vec::new(),
        faces: Vec::new(),
        loops: Vec::new(),
        edge_uses: Vec::new(),
    };
    let mut faces = Vec::new();
    let mut face_ids = HashSet::new();
    for value in face_values {
        let face_id = reference(value, site)?;
        if !insert(&mut face_ids, face_id.id()).map_err(|kind| site.error(kind))? {
            return Err(site.invalid("duplicate shell face"));
        }
        let face = builder.face(resolver, face_id, scale)?;
        push(&mut faces, face.key.clone()).map_err(|kind| site.error(kind))?;
        push(&mut builder.faces, face).map_err(|kind| site.error(kind))?;
    }
    if faces.is_empty() {
        return Err(site.invalid("empty closed shell"));
    }
    let shell = builder
        .model
        .shell(&faces)
        .map_err(|e| site.error(ErrorKind::Build(e)))?;
    let solid = builder
        .model
        .solid(&shell, &[])
        .map_err(|e| body_site.error(ErrorKind::Build(e)))?;
    let model = builder
        .model
        .finish()
        .map_err(|e| body_site.error(ErrorKind::Validation(e)))?;
    Ok(ImportedBody {
        source: id.id(),
        name,
        model,
        solid,
        vertices: builder.vertices,
        edges: builder.edges,
        faces: builder.faces,
        loops: builder.loops,
        edge_uses: builder.edge_uses,
    })
}
impl Builder {
    /// Reuse a vertex by VERTEX_POINT identity. Scale its point to metres and retain both source IDs on first use.
    fn vertex(
        &mut self,
        resolver: &mut Resolver<'_, '_, '_>,
        target: ReferenceToken<'_>,
        scale: &Real,
    ) -> Result<Vertex, Error> {
        let mut args = resolver.simple(target, "VERTEX_POINT")?;
        let id = target.id();
        if let Some(vertex) = self.by_vertex.get(&id) {
            return Ok(vertex.clone());
        }
        let site = args.site;
        resolver.text(args.next()?, site)?;
        let point_id = args.reference()?;
        args.finish()?;
        let point = resolver.point(point_id)?;
        let point = Point3::new(&point.x * scale, &point.y * scale, &point.z * scale);
        let key = self
            .model
            .vertex(point.clone().into())
            .map_err(|e| site.error(ErrorKind::Build(e)))?;
        let vertex = Vertex {
            key: key.clone(),
            point,
        };
        cache(&mut self.by_vertex, id, vertex.clone(), site)?;
        push(
            &mut self.vertices,
            (
                VertexSource::VertexPoint {
                    vertex: id,
                    point: point_id.id(),
                },
                key,
            ),
        )
        .map_err(|kind| site.error(kind))?;
        Ok(vertex)
    }
}
