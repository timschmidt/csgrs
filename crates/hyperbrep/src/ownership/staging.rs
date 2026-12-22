//! Construction keys are scoped to one builder and its published revision.

use super::*;

/// Evidence required to resolve a typed arena position in the builder that issued it.
trait ConstructionKey {
    /// Arena index type for this family of records.
    type Id: Copy;
    /// Family named in a foreign-builder diagnostic.
    const KIND: EntityKind;
    /// Borrow the token shared with the issuing builder.
    fn scope(&self) -> &Arc<ConstructionScope>;
    /// Return the slot for use after checking scope identity.
    fn id(&self) -> Self::Id;
}

/// Generate a distinct scoped key type for one topology or geometry arena.
macro_rules! construction_key {
    ($key:ident, $id:ident, $kind:ident) => {
        /// A typed key issued by one model builder.
        ///
        /// A key can be reused within its builder and resolved in the model
        /// published by that builder. It cannot reference another revision.
        #[derive(Clone, Debug)]
        pub struct $key {
            /// Keeps the issuing scope alive even after its builder has been consumed.
            pub(super) scope: Arc<ConstructionScope>,
            /// Slot in the corresponding arena of that scope.
            pub(super) id: $id,
        }
        impl ConstructionKey for $key {
            /// Slot type for this key’s arena.
            type Id = $id;
            /// Family reported if scope resolution fails.
            const KIND: EntityKind = EntityKind::$kind;
            /// Borrow the allocation shared with this key’s issuer.
            fn scope(&self) -> &Arc<ConstructionScope> {
                &self.scope
            }
            /// Read the stored typed slot.
            fn id(&self) -> Self::Id {
                self.id
            }
        }
    };
}

construction_key!(VertexKey, VertexId, Vertex);
construction_key!(Curve3Key, Curve3Id, Curve3);
construction_key!(PcurveKey, PcurveId, Pcurve);
construction_key!(SurfaceKey, SurfaceId, Surface);
construction_key!(EdgeKey, EdgeId, Edge);
construction_key!(EdgeUseKey, EdgeUseId, EdgeUse);
construction_key!(WireKey, WireId, Wire);
construction_key!(FaceKey, FaceId, Face);
construction_key!(ShellKey, ShellId, Shell);
construction_key!(SolidKey, SolidId, Solid);

/// Stages exact topology with keys that cannot cross builder boundaries.
///
/// Foreign keys are rejected before any staging mutation. Finishing consumes
/// the builder and publishes an immutable model after complete validation.
/// Staging checks room for new records, reverse links, resolved keys
/// and solid proofs before changing incidence or ownership. A refused
/// reservation reports numeric exhaustion through [`BuildError::Geometry`].
/// Earlier keys remain valid. A retry can reuse any capacity already
/// reserved. These checks do not bound memory used by geometry or validation.
#[derive(Debug)]
pub struct ModelBuilder {
    /// Mutable arenas and validation state used to stage geometry and topology.
    inner: ArenaModelBuilder,
    /// Identity shared by issued keys and bound once to the validated arena at publication.
    scope: Arc<ConstructionScope>,
}

impl Default for ModelBuilder {
    /// Create empty arenas and a fresh scope, distinct from every other builder.
    fn default() -> Self {
        Self {
            inner: ArenaModelBuilder::new(),
            scope: Arc::default(),
        }
    }
}

impl ModelBuilder {
    /// Starts an independent construction scope.
    pub fn new() -> Self {
        Self::default()
    }

    /// Reject foreign scopes before exposing an ID to the arena builder.
    fn resolve<K: ConstructionKey>(&self, key: &K) -> Result<K::Id, BuildError> {
        if Arc::ptr_eq(&self.scope, key.scope()) {
            Ok(key.id())
        } else {
            Err(BuildError::Reference(
                GeometryReferenceError::ForeignBuilder { kind: K::KIND },
            ))
        }
    }

    /// Resolve the entire sequence before staging. Preserve repeated
    /// keys so the owning operation can diagnose duplicate references.
    fn resolve_keys<K: ConstructionKey>(&self, keys: &[K]) -> Result<Vec<K::Id>, BuildError> {
        crate::reservation::collect_geometry(keys.iter().map(|key| self.resolve(key)))
    }

    /// Stage an exact point with an empty list of incident edges. Even
    /// coincident points get distinct keys. Reuse the key to share a vertex.
    pub fn vertex(&mut self, point: GeometricPoint3) -> Result<VertexKey, BuildError> {
        self.inner.vertex(point).map(|id| VertexKey {
            scope: self.scope.clone(),
            id,
        })
    }
    /// Stage a spatial carrier. Each edge using this key supplies its own
    /// trim and endpoint keys.
    pub fn curve(&mut self, curve: Curve3) -> Result<Curve3Key, BuildError> {
        self.inner.curve(curve).map(|id| Curve3Key {
            scope: self.scope.clone(),
            id,
        })
    }
    /// Retain a face-local curve in its own parameter chart. A directed
    /// use binds it to a spatial edge and a parameter correspondence.
    pub fn pcurve(&mut self, pcurve: Pcurve) -> Result<PcurveKey, BuildError> {
        self.inner.pcurve(pcurve).map(|id| PcurveKey {
            scope: self.scope.clone(),
            id,
        })
    }
    /// Retain a parameterized support. Faces using this key supply their
    /// orientation and any trimming wires.
    pub fn surface(&mut self, surface: Surface) -> Result<SurfaceKey, BuildError> {
        self.inner.surface(surface).map(|id| SurfaceKey {
            scope: self.scope.clone(),
            id,
        })
    }
    /// Adds an edge after checking all key owners and exact endpoints.
    ///
    /// A proved disagreement identifies the offending endpoint. A refused
    /// comparison preserves the geometry error and leaves the builder
    /// unchanged so the caller can retry with more work. A refused
    /// reservation leaves the incident edges of both vertices unchanged.
    ///
    /// A circle, ellipse, or retained rotation spanning exactly one period may
    /// use the same vertex at both endpoints. A retained invertible affine image
    /// inherits that periodicity. Other carriers with a shared endpoint return
    /// [`BuildError::UnsupportedClosedEdge`]. A closed edge appears once
    /// in the shared vertex's list of incident edges.
    pub fn edge(
        &mut self,
        start: &VertexKey,
        end: &VertexKey,
        curve: &Curve3Key,
        domain: ParameterRange,
    ) -> Result<EdgeKey, BuildError> {
        let (start, end, curve) = (
            self.resolve(start)?,
            self.resolve(end)?,
            self.resolve(curve)?,
        );
        self.inner
            .edge(start, end, curve, domain)
            .map(|id| EdgeKey {
                scope: self.scope.clone(),
                id,
            })
    }
    /// Stage a directed occurrence of a shared edge with its pcurve and
    /// parameter map. The containing face supplies the surface for image
    /// validation. Each occurrence must belong to exactly one wire by
    /// publication. Storage failure leaves the edge's list of uses intact.
    pub fn edge_use(
        &mut self,
        edge: &EdgeKey,
        direction: Direction,
        pcurve: &PcurveKey,
        correspondence: ParameterCorrespondence,
    ) -> Result<EdgeUseKey, BuildError> {
        let (edge, pcurve) = (self.resolve(edge)?, self.resolve(pcurve)?);
        self.inner
            .edge_use(edge, direction, pcurve, correspondence)
            .map(|id| EdgeUseKey {
                scope: self.scope.clone(),
                id,
            })
    }
    /// Proves a candidate pcurve's complete image on a support surface.
    ///
    /// This uses the same strict validator as face construction, including the
    /// directed endpoint correspondence and the supported whole-curve proof.
    /// A rational graph on a bounded tensor patch must stay in the native UV
    /// chart throughout the retained interval, including at interior extrema.
    /// `Ok(())` certifies image agreement on this edge's trim interval; it does
    /// not certify a wire, face, shell, source fidelity or imported topology.
    /// Unsupported combinations and undecided predicates remain typed errors.
    ///
    /// Every key must belong to this builder. The check does not stage an edge
    /// use, change incidence, or install an inherited certificate. Consumers
    /// may check alternate source representations before choosing face-local
    /// geometry; subsequent face construction still validates its own uses.
    /// Existing solver limits apply where instrumented; this is not a total
    /// work or retained-memory bound.
    pub fn validate_edge_image(
        &self,
        edge: &EdgeKey,
        direction: Direction,
        pcurve: &PcurveKey,
        correspondence: ParameterCorrespondence,
        surface: &SurfaceKey,
    ) -> Result<(), BuildError> {
        let (edge, pcurve, surface) = (
            self.resolve(edge)?,
            self.resolve(pcurve)?,
            self.resolve(surface)?,
        );
        self.inner
            .validate_edge_image(edge, direction, pcurve, correspondence, surface)
    }
    /// Claim distinct, unowned uses in traversal order. Consecutive vertex
    /// keys must match around the entire nonempty cycle. Face construction
    /// checks the chart geometry, orientation and nesting. Failure to
    /// reserve the duplicate check, wire or owner slot leaves all uses
    /// available for retry and reports [`BuildError::Geometry`].
    pub fn wire(&mut self, edge_uses: &[EdgeUseKey]) -> Result<WireKey, BuildError> {
        let edge_uses = self.resolve_keys(edge_uses)?;
        self.inner.wire(edge_uses).map(|id| WireKey {
            scope: self.scope.clone(),
            id,
        })
    }
    /// Claim an outer wire and any holes on this oriented support.
    /// Validate the spatial and chart images, trim orientation and nesting.
    /// Spherical caps and bands use their latitude and traversal rules.
    /// A failed proof leaves the wires available for another attempt.
    pub fn face(
        &mut self,
        surface: &SurfaceKey,
        orientation: Orientation,
        outer: &WireKey,
        inner: &[WireKey],
    ) -> Result<FaceKey, BuildError> {
        let (surface, outer) = (self.resolve(surface)?, self.resolve(outer)?);
        let inner = self.resolve_keys(inner)?;
        self.inner
            .face(surface, orientation, outer, inner)
            .map(|id| FaceKey {
                scope: self.scope.clone(),
                id,
            })
    }
    /// Cover a sphere without inventing pole vertices or seam edges.
    /// Other support kinds return [`BuildError::UnsupportedWholeSurface`].
    pub fn whole_face(
        &mut self,
        surface: &SurfaceKey,
        orientation: Orientation,
    ) -> Result<FaceKey, BuildError> {
        let surface = self.resolve(surface)?;
        self.inner
            .whole_face(surface, orientation)
            .map(|id| FaceKey {
                scope: self.scope.clone(),
                id,
            })
    }
    /// Claim a nonempty set of distinct, unowned faces connected through
    /// shared edges. A single face suffices. Paths through excluded faces
    /// and contacts at vertices alone cannot join components. A sheet can
    /// have more than two uses of an edge. [`Self::solid`] requires two
    /// opposite uses in the shell and checks the vertex links as well.
    pub fn shell(&mut self, faces: &[FaceKey]) -> Result<ShellKey, BuildError> {
        let faces = self.resolve_keys(faces)?;
        self.inner.shell(faces).map(|id| ShellKey {
            scope: self.scope.clone(),
            id,
        })
    }
    /// Claim an outward exterior and zero or more inward cavity shells.
    /// Each shell must be closed with two opposite uses per edge and one
    /// circular link per incident vertex. Cavities must lie strictly inside
    /// the exterior and be pairwise disjoint, including their boundaries.
    ///
    /// A sphere can consist of two caps and intervening latitude bands
    /// with independent longitude origins and opposite polar directions.
    /// Each rim must make a full turn. Validation compares the complete
    /// latitude intervals in one frame and preserves the stored charts.
    ///
    /// A pinched vertex returns [`BuildError::NonManifoldSolidVertex`].
    /// A coincident planar overlap can take precedence as a shell error.
    /// Two rectangular torus patches proved to cover the same open cell
    /// return [`BuildError::SelfIntersectingSolidShell`], even if distinct
    /// vertex keys make the local incidence checks pass.
    /// During planar validation one certified outside vertex can rule
    /// out a convexity proof. One certified shared vertex can explain
    /// a boundary contact. An undecided comparison against another
    /// candidate does not invalidate either witness.
    ///
    /// A refused polygon projection or line section buffer propagates
    /// as numeric exhaustion through [`BuildError::Geometry`].
    /// Unsupported shell families, unsupported cavity combinations and
    /// unresolved required predicates remain errors. A failed attempt
    /// leaves shell ownership unchanged. Success does not guarantee a
    /// volume formula.
    pub fn solid(&mut self, outer: &ShellKey, voids: &[ShellKey]) -> Result<SolidKey, BuildError> {
        let outer = self.resolve(outer)?;
        let voids = self.resolve_keys(voids)?;
        self.inner.solid(outer, voids).map(|id| SolidKey {
            scope: self.scope.clone(),
            id,
        })
    }
    /// Finish global ownership checks and publish the staged records with their
    /// validated geometry. The report identifies unowned edge uses, wires
    /// and faces. A refused proof, owner or cache table aborts publication
    /// with a storage error. Only success binds this builder's keys to the
    /// model. A failed finish consumes the builder and leaves its keys unbound.
    pub fn finish(self) -> Result<Model, ValidationReport> {
        let inner = self.inner.finish()?;
        self.scope.publish(&inner);
        Ok(Model::from_arena(inner))
    }
}

/// Check scope and reservation errors independently. Resolution must
/// preserve duplicates and input order on retry.
#[cfg(test)]
#[test]
fn transfer_key_storage_retry() {
    let mut builder = ModelBuilder::new();
    let a = builder.vertex(crate::Point3::origin().into()).unwrap();
    let b = builder.vertex(crate::Point3::origin().into()).unwrap();
    let foreign = ModelBuilder::new()
        .vertex(crate::Point3::origin().into())
        .unwrap();
    let keys = [b.clone(), a.clone(), b.clone()];
    let run = || builder.resolve_keys(&keys);
    assert_eq!(
        crate::reservation::with_refused_reservation::<VertexId, _>(0, run),
        Err(BuildError::Geometry(crate::GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    );
    assert!(matches!(
        builder.resolve_keys(&[a.clone(), foreign]),
        Err(BuildError::Reference(
            GeometryReferenceError::ForeignBuilder {
                kind: EntityKind::Vertex
            }
        ))
    ));
    assert_eq!(run().unwrap(), [b.id, a.id, b.id]);
}

/// Fail on the last face-cache table after constructing a complete ball.
/// Only the retry's keys may resolve in the separately published revision.
#[cfg(test)]
#[test]
fn builder_commit_scope_retry() {
    let stage = || {
        let mut builder = ModelBuilder::new();
        let surface = builder
            .surface(
                crate::Surface::sphere(
                    crate::Point3::origin(),
                    crate::Vector3::x(),
                    crate::Vector3::y(),
                    crate::Vector3::z(),
                    3.into(),
                )
                .unwrap(),
            )
            .unwrap();
        let face = builder.whole_face(&surface, Orientation::Forward).unwrap();
        let shell = builder.shell(&[face]).unwrap();
        let solid = builder.solid(&shell, &[]).unwrap();
        (builder, solid)
    };
    let (builder, key) = stage();
    let report = crate::reservation::with_refused_reservation::<
        std::sync::OnceLock<Vec<hypercurve::Contour2>>,
        _,
    >(0, || builder.finish())
    .unwrap_err();
    assert_eq!(
        report.errors(),
        &[BuildError::Geometry(crate::GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        ))]
    );
    let (builder, retry) = stage();
    let model = builder.finish().unwrap();
    assert_eq!(
        model.solid(&key).unwrap_err(),
        GeometryReferenceError::ForeignModel {
            kind: EntityKind::Solid
        }
    );
    assert_eq!(
        model.solid(&retry).unwrap().volume().unwrap(),
        crate::Real::from(36) * crate::Real::pi()
    );
}
