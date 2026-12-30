//! Borrowed topology and carrier geometry in a validated immutable revision.
//!
//! A reference pairs an arena ID with its owning model. Copying a reference
//! retains that borrow. Cloned models share entity identity. Independently
//! transformed or replayed revisions have their own IDs, even for equal geometry.
//! Adjacency accessors rely on the owner tables established during validation.
//! Geometry and parameter queries delegate to the strict kernel.

use super::*;
use std::hash::{Hash, Hasher};

/// Bind an arena entity to its revision and generate typed key lookup, ordered
/// iteration and identity-based equality and hashing for that entity family.
macro_rules! entity_reference {
    ($reference:ident, $key:ident, $id:ident, $kind:ident, $one:ident, $many:ident) => {
        /// A borrowed entity in one immutable model revision.
        ///
        /// Equality and hashing express topology identity, not geometric equality.
        #[derive(Clone, Copy, Debug)]
        pub struct $reference<'a> {
            /// Borrow of the revision that validated the arena record.
            pub(super) model: &'a Model,
            /// Position in the arena for this entity family within that revision.
            pub(super) id: $id,
        }

        impl<'a> $reference<'a> {
            /// Returns the owning model revision.
            pub fn model(self) -> &'a Model {
                self.model
            }

            /// Returns the arena position for diagnostics only.
            ///
            /// Positions are not transferable references or durable feature names.
            pub fn index(self) -> usize {
                self.id.index()
            }
        }

        impl PartialEq for $reference<'_> {
            /// Compare both the arena position and the owning snapshot.
            fn eq(&self, other: &Self) -> bool {
                self.id == other.id && self.model.same_revision(other.model)
            }
        }
        impl Eq for $reference<'_> {}
        impl Hash for $reference<'_> {
            /// Hash the snapshot address and entity ID for use during their lifetime.
            fn hash<H: Hasher>(&self, state: &mut H) {
                self.model.inner.snapshot_address().hash(state);
                self.id.hash(state);
            }
        }

        impl Model {
            /// Resolves a key issued by the builder that published this revision.
            ///
            /// Keys from another builder or from an earlier revision are rejected.
            pub fn $one(&self, key: &$key) -> Result<$reference<'_>, GeometryReferenceError> {
                if key.scope.owns(&self.inner) {
                    Ok($reference {
                        model: self,
                        id: key.id,
                    })
                } else {
                    Err(GeometryReferenceError::ForeignModel {
                        kind: EntityKind::$kind,
                    })
                }
            }

            /// Iterates over bound entities in deterministic arena order.
            pub fn $many(&self) -> impl ExactSizeIterator<Item = $reference<'_>> {
                self.inner
                    .$many()
                    .map(|(id, _)| $reference { model: self, id })
            }
        }
    };
}

entity_reference!(VertexRef, VertexKey, VertexId, Vertex, vertex, vertices);
entity_reference!(Curve3Ref, Curve3Key, Curve3Id, Curve3, curve, curves);
entity_reference!(PcurveRef, PcurveKey, PcurveId, Pcurve, pcurve, pcurves);
entity_reference!(
    SurfaceRef, SurfaceKey, SurfaceId, Surface, surface, surfaces
);
entity_reference!(EdgeRef, EdgeKey, EdgeId, Edge, edge, edges);
entity_reference!(
    EdgeUseRef, EdgeUseKey, EdgeUseId, EdgeUse, edge_use, edge_uses
);
entity_reference!(WireRef, WireKey, WireId, Wire, wire, wires);
entity_reference!(FaceRef, FaceKey, FaceId, Face, face, faces);
entity_reference!(ShellRef, ShellKey, ShellId, Shell, shell, shells);
entity_reference!(SolidRef, SolidKey, SolidId, Solid, solid, solids);

impl<'a> VertexRef<'a> {
    /// Borrow the exact model-space point, including its selected source and
    /// parameter when explicit Cartesian coordinates are unavailable.
    pub fn point(self) -> &'a GeometricPoint3 {
        self.model
            .inner
            .vertex(self.id)
            .expect("validated vertex")
            .point()
    }

    /// Iterates over distinct incident edges in insertion order. A closed edge
    /// appears once even though this vertex is both of its endpoints.
    pub fn edges(self) -> impl ExactSizeIterator<Item = EdgeRef<'a>> {
        self.model
            .inner
            .edges_at_vertex(self.id)
            .expect("validated adjacency")
            .iter()
            .map(move |&id| EdgeRef {
                model: self.model,
                id,
            })
    }
}

/// Give a bound curve, pcurve or surface direct read-only access to its
/// validated geometry record in the same revision.
macro_rules! geometry_reference {
    ($reference:ident, $geometry:ident, $lookup:ident) => {
        impl<'a> $reference<'a> {
            /// Borrows the immutable exact geometry.
            pub fn geometry(self) -> &'a $geometry {
                self.model
                    .inner
                    .$lookup(self.id)
                    .expect("validated geometry")
            }
        }
        impl std::ops::Deref for $reference<'_> {
            /// The stored carrier type exposed through autodereference.
            type Target = $geometry;
            /// Borrow the same arena record returned by the explicit geometry accessor.
            fn deref(&self) -> &Self::Target {
                self.geometry()
            }
        }
    };
}
geometry_reference!(Curve3Ref, Curve3, curve);
geometry_reference!(PcurveRef, Pcurve, pcurve);
geometry_reference!(SurfaceRef, Surface, surface);

impl<'a> EdgeRef<'a> {
    /// Borrow the validated record addressed by this revision-bound ID.
    fn record(self) -> &'a Edge {
        self.model.inner.edge(self.id).expect("validated edge")
    }
    /// Returns the canonical start vertex in this model.
    pub fn start(self) -> VertexRef<'a> {
        VertexRef {
            model: self.model,
            id: self.record().start(),
        }
    }
    /// Returns the canonical end vertex in this model.
    pub fn end(self) -> VertexRef<'a> {
        VertexRef {
            model: self.model,
            id: self.record().end(),
        }
    }
    /// Returns the exact spatial carrier.
    pub fn curve(self) -> Curve3Ref<'a> {
        Curve3Ref {
            model: self.model,
            id: self.record().curve(),
        }
    }
    /// Returns the retained exact parameter interval.
    pub fn domain(self) -> &'a ParameterRange {
        self.record().domain()
    }
    /// Iterates over this edge's uses in insertion order.
    pub fn uses(self) -> impl ExactSizeIterator<Item = EdgeUseRef<'a>> {
        self.model
            .inner
            .uses_of_edge(self.id)
            .expect("validated adjacency")
            .iter()
            .map(move |&id| EdgeUseRef {
                model: self.model,
                id,
            })
    }
}

impl<'a> EdgeUseRef<'a> {
    /// Borrow the validated record addressed by this revision-bound ID.
    fn record(self) -> &'a EdgeUse {
        self.model
            .inner
            .edge_use(self.id)
            .expect("validated edge use")
    }
    /// Returns the shared spatial edge.
    pub fn edge(self) -> EdgeRef<'a> {
        EdgeRef {
            model: self.model,
            id: self.record().edge(),
        }
    }
    /// Returns the directed traversal of that edge.
    pub fn direction(self) -> Direction {
        self.record().direction()
    }
    /// Returns this use's face-local pcurve.
    pub fn pcurve(self) -> PcurveRef<'a> {
        PcurveRef {
            model: self.model,
            id: self.record().pcurve(),
        }
    }
    /// Returns the retained exact pcurve-to-edge correspondence.
    pub fn parameter_correspondence(self) -> &'a ParameterCorrespondence {
        self.record().parameter_correspondence()
    }
    /// Returns the owning wire.
    pub fn wire(self) -> WireRef<'a> {
        WireRef {
            model: self.model,
            id: self
                .model
                .inner
                .wire_of_edge_use(self.id)
                .expect("validated owner"),
        }
    }
    /// Map a parameter on the face-local trim to the canonical spatial chart.
    /// The affine case evaluates the stored map directly. Its result alone does
    /// not certify that the supplied parameter was in the pcurve domain.
    pub fn edge_parameter_at(self, parameter: &Parameter) -> Result<Parameter, QueryError> {
        self.model.inner.edge_parameter_at(self.id, parameter)
    }
    /// Map a parameter on the spatial trim back to this use's pcurve chart.
    /// The affine inverse assumes the caller supplied a parameter on the trim.
    /// Native circular charts use the exact conic inverse. Failure to certify
    /// the mapping is returned as a query error.
    pub fn pcurve_parameter_at(self, parameter: &Parameter) -> Result<Parameter, QueryError> {
        self.model.inner.pcurve_parameter_at(self.id, parameter)
    }
}

impl<'a> WireRef<'a> {
    /// Iterates over directed uses in boundary order.
    pub fn edge_uses(self) -> impl ExactSizeIterator<Item = EdgeUseRef<'a>> {
        self.model
            .inner
            .wire(self.id)
            .expect("validated wire")
            .edge_uses()
            .iter()
            .map(move |&id| EdgeUseRef {
                model: self.model,
                id,
            })
    }
    /// Returns the owning face.
    pub fn face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self
                .model
                .inner
                .face_of_wire(self.id)
                .expect("validated owner"),
        }
    }
}

impl<'a> FaceRef<'a> {
    /// Borrow the validated record addressed by this revision-bound ID.
    fn record(self) -> &'a Face {
        self.model.inner.face(self.id).expect("validated face")
    }
    /// Returns the support surface in this revision.
    pub fn surface(self) -> SurfaceRef<'a> {
        SurfaceRef {
            model: self.model,
            id: self.record().surface(),
        }
    }
    /// Returns orientation relative to the authored support.
    pub fn orientation(self) -> Orientation {
        self.record().orientation()
    }
    /// Return the outer trim of this face in its own model revision.
    ///
    /// A whole sphere has no boundary wires. In that case this returns
    /// `None`, [`Self::inner`] is empty and [`Self::is_whole_surface`] is true.
    /// A polar cap has one outer wire. On a full spherical band the outer
    /// wire is the lower latitude in this face's chart. Reversing the
    /// polar axis exchanges the lower and upper rims.
    ///
    /// ```
    /// use hyperbrep::{ArchiveLimits, RawModel, Real, builder};
    ///
    /// let model = builder::sphere(Real::one())?.into_model();
    /// let face = model.faces().next().unwrap();
    /// assert!(face.is_whole_surface());
    /// assert!(face.outer().is_none());
    /// assert_eq!(face.inner().len(), 0);
    ///
    /// let raw = RawModel::from_json(&model.to_json()?, &ArchiveLimits::default())?;
    /// let replay = raw.validate()?;
    /// let restored = replay.faces().next().unwrap();
    /// assert_ne!(restored, face); // Different revisions.
    /// assert!(restored.is_whole_surface());
    /// assert!(restored.outer().is_none());
    /// assert_eq!(restored.inner().len(), 0);
    /// assert_eq!(replay.counts().edges, 0);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn outer(self) -> Option<WireRef<'a>> {
        self.record().outer().map(|id| WireRef {
            model: self.model,
            id,
        })
    }
    /// Iterate over inner trims in authored order. On a full spherical band
    /// this yields the upper latitude. Together with [`Self::outer`] it
    /// bounds the strip even when the face encloses a cavity.
    pub fn inner(self) -> impl ExactSizeIterator<Item = WireRef<'a>> {
        self.record().inner().iter().map(move |&id| WireRef {
            model: self.model,
            id,
        })
    }
    /// Whether this face contains its complete closed support.
    pub fn is_whole_surface(self) -> bool {
        self.record().is_whole_surface()
    }
    /// Returns the owning shell.
    pub fn shell(self) -> ShellRef<'a> {
        ShellRef {
            model: self.model,
            id: self
                .model
                .inner
                .shell_of_face(self.id)
                .expect("validated owner"),
        }
    }
    /// Return the exact area when the support and trim admit an integral.
    /// For circular profiles on a rectangular revolution patch, the circle
    /// plane must contain the axis or be perpendicular to it with monotone
    /// radial distance. A valid patch can still return an unsupported
    /// measurement or an unresolved predicate.
    ///
    /// On an affine Bézier or NURBS control grid, constant weights
    /// allow direct scaling of the trimmed parameter area. Positive
    /// rank-one weights with varying speed allow the full parallelogram
    /// formula only for complete coverage. The fallback integrates
    /// planar, equal-weight Bézier patches with a certified Jacobian
    /// sign and supported trim curves. Refused tensor trim or lattice
    /// buffers return a geometry error and the face remains reusable.
    pub fn area(self) -> Result<Real, QueryError> {
        self.model.inner.face_area(self.id)
    }
}

impl<'a> ShellRef<'a> {
    /// Iterates over oriented faces in authored order.
    pub fn faces(self) -> impl ExactSizeIterator<Item = FaceRef<'a>> {
        self.model
            .inner
            .shell(self.id)
            .expect("validated shell")
            .faces()
            .iter()
            .map(move |&id| FaceRef {
                model: self.model,
                id,
            })
    }
    /// Returns the owning solid, absent for a sheet shell.
    pub fn solid(self) -> Option<SolidRef<'a>> {
        self.model.inner.solid_of_shell(self.id).map(|id| SolidRef {
            model: self.model,
            id,
        })
    }
}

impl<'a> SolidRef<'a> {
    /// Borrow the validated record addressed by this revision-bound ID.
    fn record(self) -> &'a Solid {
        self.model.inner.solid(self.id).expect("validated solid")
    }
    /// Returns the outward shell.
    pub fn outer(self) -> ShellRef<'a> {
        ShellRef {
            model: self.model,
            id: self.record().outer(),
        }
    }
    /// Iterate over inward cavity shells in the order stored by the
    /// builder or the last committed solid replacement.
    pub fn voids(self) -> impl ExactSizeIterator<Item = ShellRef<'a>> {
        self.record().voids().iter().map(move |&id| ShellRef {
            model: self.model,
            id,
        })
    }
    /// Measure the solid including its cavities. A valid solid can lack
    /// a supported exact integral. Tensor graphs use oriented top trims
    /// and subtract holes from each planar cap before changing frames.
    /// Failed cap proofs and refused trim tables return a geometry error
    /// without publishing a partial sum. Nested scalar and polynomial
    /// storage is not uniformly fallible.
    pub fn volume(self) -> Result<Real, QueryError> {
        self.model.inner.solid_volume(self.id)
    }
    /// Classify exact material, including the boundaries of cavities.
    /// Recognized families use their retained proofs. The planar fallback
    /// tests the trims before counting crossings. It retries rays through
    /// edges or vertices with a finite sequence sized to the shell. A failed
    /// predicate, unresolved crossing or refused boundary buffer returns
    /// an error. A monotone sweep keeps the selected section root while
    /// projecting the path into the profile frame. Refused control or
    /// weight storage also stops the query. A later call can retry after
    /// a storage failure.
    pub fn classify_point(self, point: &Point3) -> Result<SolidPointLocation, QueryError> {
        self.model.inner.classify_point(self.id, point)
    }
}
