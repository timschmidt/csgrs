//! Model-bound public topology and construction ownership.

use std::sync::Arc;

use crate::topology::ConstructionScope;
use crate::*;

pub mod boolean;
pub mod builder;
mod changes;
mod edits;
mod references;
mod staging;
#[cfg(feature = "tessellation")]
pub mod tessellation;

/// Resolve each edit through the source and result revisions retained for that step. Later
/// edits can replace its descendants.
///
pub use changes::*;
/// The source stays available if the staged revision fails validation.
///
pub use edits::*;
/// References compare by revision and entity identity. Independent replays can have equal
/// geometry with distinct references.
///
pub use references::*;
/// A construction key belongs to one builder and the revision it publishes. A matching arena
/// position in a different model cannot establish ownership.
///
pub use staging::*;

/// An immutable, validated model revision.
///
/// Clones share one revision. Transforms, committed edits and decoded models
/// publish independent revisions. Entity references borrow their model and
/// cannot outlive it. Arena positions are never accepted as public references.
///
/// ```compile_fail,E0597
/// use hyperbrep::{ModelBuilder, Point3};
/// let vertex = {
///     let mut builder = ModelBuilder::new();
///     builder.vertex(Point3::origin().into()).unwrap();
///     let model = builder.finish().unwrap();
///     model.vertices().next().unwrap()
/// };
/// let point = vertex.point(); // the model no longer exists
/// ```
///
/// ```compile_fail,E0308
/// use hyperbrep::{ModelBuilder, Point3};
/// let mut builder = ModelBuilder::new();
/// builder.vertex(Point3::origin().into()).unwrap();
/// let model = builder.finish().unwrap();
/// let index = model.vertices().next().unwrap().index();
/// let vertex = model.vertex(index); // an arena position is not a construction key
/// ```
#[derive(Clone, Debug)]
pub struct Model {
    /// Validated arena snapshot and its revision-local geometry caches.
    inner: ArenaModel,
}

impl Model {
    /// Wrap a validated snapshot. Its allocation identifies the revision to
    /// every entity reference and every key issued for it.
    fn from_arena(inner: ArenaModel) -> Self {
        Self { inner }
    }

    /// Whether two values share the same immutable revision.
    ///
    /// This tests ownership identity, not geometric equality.
    pub fn same_revision(&self, other: &Self) -> bool {
        self.inner.same_snapshot(&other.inner)
    }

    /// Check a related entity before using its arena position in this model.
    /// The error identifies the family of the foreign reference.
    fn require_revision(
        &self,
        other: &Self,
        kind: EntityKind,
    ) -> Result<(), GeometryReferenceError> {
        if self.same_revision(other) {
            Ok(())
        } else {
            Err(GeometryReferenceError::ForeignModel { kind })
        }
    }

    /// Returns arena counts without scanning topology.
    pub fn counts(&self) -> ModelCounts {
        self.inner.counts()
    }

    /// Enclose the vertices, spatial curves and faces of the backing revision.
    /// The exact box can extend beyond the occupied geometry, for example when
    /// a tensor face uses a control-hull bound. With no contributing geometry
    /// the result is `Ok(None)`. Successful queries are cached. A failed strict
    /// comparison can be retried after further scalar refinement.
    pub fn bounds(&self) -> Result<Option<Aabb>, GeometryError> {
        self.inner.bounds()
    }

    /// Apply a supported invertible affine map to the entire revision.
    /// A reflection reverses wire traversal. A cylinder can follow a
    /// nonsimilarity only where the prism conversion and all affected
    /// carriers support it. Refused topology or proof tables report
    /// numeric exhaustion. A refused native contour copy keeps its
    /// planar storage diagnostic. Retry from this unchanged revision.
    /// These checks do not impose a total memory limit.
    pub fn transformed(&self, transform: &Matrix4) -> Result<Self, GeometryError> {
        self.inner.transformed(transform).map(Self::from_arena)
    }

    /// Begin a transaction against this revision. Cloned models share
    /// its references. Replacements keep the source slots even after
    /// a staged transform. The first write can copy the backing arena.
    pub fn edit(&self) -> Edit {
        Edit {
            source: self.clone(),
            inner: self.inner.edit(),
        }
    }

    /// Encodes the complete model into an untrusted archival carrier.
    ///
    /// The archive preserves selected geometric definitions, such as roots and
    /// source parameters. It does not record which solids or faces a [`BodySet`]
    /// or [`SheetSet`] selected for an operation.
    ///
    /// A refused geometry or topology table returns
    /// [`PersistenceError::Build`] with numeric exhaustion. This covers
    /// vertex flags, pcurve use counts, wire and shell membership, inner
    /// boundaries and voids. The same check applies to curve identities,
    /// spatial control nets, weights and knots, shared definition tables
    /// and their indices, selected root coefficients and polynomial branch
    /// equations. Planar span and restriction records check homogeneous
    /// controls and NURBS knots. Analytic parallels and selected points
    /// also check their rational Bézier controls. Polynomial branches check
    /// the map list and each numerator and denominator grid.
    ///
    /// Selected point definitions transfer their coefficient buffers into
    /// the archive. A refusal while Hypercurve prepares a definition retains
    /// its planar storage blocker through the build error. The model remains
    /// available for retry.
    ///
    /// Fidelity definitions, scalar internals, boxes, JSON
    /// keys and serialization have separate allocation costs. This operation
    /// does not enforce a total memory limit.
    pub fn to_raw(&self) -> Result<RawModel, PersistenceError> {
        self.inner.to_raw().map(|inner| RawModel { inner })
    }

    /// Encodes the complete [`Self::to_raw`] archive as deterministic exact JSON.
    /// Validation after decoding creates a new revision with fresh entity identities.
    pub fn to_json(&self) -> Result<String, PersistenceError> {
        self.inner.to_json()
    }
}

/// An owned selection of validated volume bodies, including the empty set.
///
/// As a Boolean operand the selection denotes the regularized union of its
/// bodies. Selected solids may overlap; summing their volumes is not in
/// general the volume of that union. Unselected entities in the backing model
/// are not part of the operand.
#[derive(Clone, Debug)]
pub struct BodySet {
    /// Immutable snapshot owning all IDs in the selection.
    model: Model,
    /// Selected solid IDs in result order.
    solids: Vec<SolidId>,
}

impl BodySet {
    /// Constructs the canonical empty volume set.
    pub fn empty() -> Self {
        Self::from_parts(
            ArenaModelBuilder::new()
                .finish()
                .expect("empty model is valid"),
            Vec::new(),
        )
    }

    /// Selects one already validated solid, sharing its immutable model.
    ///
    /// Geometry, selected roots and source parameters are retained without
    /// reconstruction. Other solids in the same model are not selected.
    ///
    /// ```
    /// use hyperbrep::{BodySet, Point3, boolean, builder};
    ///
    /// let block = |x: i32| builder::cuboid(
    ///     Point3::new(x.into(), 0.into(), 0.into()),
    ///     Point3::new((x + 1).into(), 1.into(), 1.into()),
    /// );
    /// let pair = boolean::union(&block(0)?, &block(3)?)?;
    /// let one = BodySet::from_solid(pair.bodies().next().unwrap());
    /// assert_eq!(one.bodies().len(), 1);
    /// assert_eq!(one.model().solids().len(), 2);
    /// assert_eq!(one.model().to_json()?, pair.model().to_json()?);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn from_solid(solid: SolidRef<'_>) -> Self {
        Self {
            model: solid.model.clone(),
            solids: vec![solid.id],
        }
    }

    /// Pair a validated result arena with solid IDs issued by that arena.
    fn from_parts(model: ArenaModel, solids: Vec<SolidId>) -> Self {
        Self {
            model: Model::from_arena(model),
            solids,
        }
    }

    /// Borrows the complete revision. [`Model::solids`] and [`Model::to_json`]
    /// include unselected siblings. Use [`Self::bodies`] to visit only this operand.
    pub fn model(&self) -> &Model {
        &self.model
    }

    /// Iterates over selected solids in deterministic result order.
    pub fn bodies(&self) -> impl ExactSizeIterator<Item = SolidRef<'_>> {
        self.solids.iter().map(|&id| SolidRef {
            model: &self.model,
            id,
        })
    }

    /// Returns the number of selected bodies, not their union's component count.
    pub fn len(&self) -> usize {
        self.solids.len()
    }

    /// Whether the result has no volume bodies.
    pub fn is_empty(&self) -> bool {
        self.solids.is_empty()
    }

    /// Consume the selection and return the complete backing revision, including
    /// any entities outside the selection.
    pub fn into_model(self) -> Model {
        self.model
    }

    /// Transform the entire backing model and retain this selection of solids
    /// in its original order. An unsupported carrier, even on an unselected
    /// sibling, can fail the transform. Refused storage for the new selection
    /// reports numeric exhaustion. The original revision remains available.
    pub fn transformed(&self, transform: &Matrix4) -> Result<Self, GeometryError> {
        Ok(Self {
            model: self.model.transformed(transform)?,
            solids: crate::reservation::copy_slice(&self.solids)?,
        })
    }
}

/// An owned selection of surface faces without a claim of enclosed volume.
#[derive(Clone, Debug)]
pub struct SheetSet {
    /// Immutable snapshot owning the selected face IDs.
    model: Model,
    /// Faces in deterministic selection order.
    faces: Vec<FaceId>,
}

impl SheetSet {
    /// Pair a validated result arena with face IDs issued by that arena.
    fn from_parts(model: ArenaModel, faces: Vec<FaceId>) -> Self {
        Self {
            model: Model::from_arena(model),
            faces,
        }
    }

    /// Borrows the complete revision. Use [`Self::faces`] for the selection.
    /// [`Model::to_json`] archives the model without the ordered face list of this set.
    pub fn model(&self) -> &Model {
        &self.model
    }

    /// Iterates over selected faces in deterministic result order.
    pub fn faces(&self) -> impl ExactSizeIterator<Item = FaceRef<'_>> {
        self.faces.iter().map(|&id| FaceRef {
            model: &self.model,
            id,
        })
    }

    /// Consume the selection and return the complete backing revision, including
    /// any entities outside the selection.
    pub fn into_model(self) -> Model {
        self.model
    }

    /// Transform the entire backing model and retain the ordered face IDs.
    /// Failure to transport any carrier or chart fails the operation.
    /// A refused face list reports numeric exhaustion. The original faces
    /// remain attached to their unmodified revision.
    pub fn transformed(&self, transform: &Matrix4) -> Result<Self, GeometryError> {
        Ok(Self {
            model: self.model.transformed(transform)?,
            faces: crate::reservation::copy_slice(&self.faces)?,
        })
    }
}

/// Untrusted exact archive, with no modeling or measurement operations.
#[derive(Clone, Debug)]
pub struct RawModel {
    /// Decoded archive records awaiting independent validation.
    inner: ImportedModel,
}

impl RawModel {
    /// Parses JSON under explicit input limits without asserting topology validity.
    ///
    /// Byte, nesting and token limits apply before version decoding.
    /// [`PersistenceError::UnsupportedVersion`] requires one complete JSON
    /// object with a single version field. A positional array or trailing
    /// value cannot establish the version. The reader can recover an older
    /// version even when an obsolete record precedes the field.
    ///
    /// Metadata checks cover records, dependency depth, degree, solver
    /// controls, geometry arrays and topology lists before exact scalar
    /// decoding. Exceeding an archive allowance returns
    /// [`PersistenceError::ResourceLimit`]. These limits do not bound
    /// reconstruction or validation work.
    ///
    /// For a native parallel-fidelity definition, an invalid JSON field
    /// type returns [`PersistenceError::Json`]. A failure inspecting the
    /// graph inside the string returns [`PersistenceError::NativeCurve`]
    /// with the original [`hypercurve::SvgError`]. Inspection checks the
    /// graph structure only. Call [`Self::validate`] to replay the proof,
    /// resolve selected definitions and build a model.
    pub fn from_json(json: &str, limits: &crate::ArchiveLimits) -> Result<Self, PersistenceError> {
        ImportedModel::from_json(json, limits).map(|inner| Self { inner })
    }

    /// Encodes the untrusted archive deterministically.
    pub fn to_json(&self) -> Result<String, PersistenceError> {
        self.inner.to_json()
    }

    /// Replays validation and publishes an independent model revision.
    /// Native parallel-fidelity replay can still fail with
    /// [`PersistenceError::NativeCurve`] after successful structural admission.
    /// Storage refusal while staging source tables, model curves or
    /// topology index lists reports numeric exhaustion through
    /// [`PersistenceError::Build`]. The same applies to cavity nesting
    /// tables, sweep frames and connectors, and sweep and cylinder wall
    /// coverage tables during solid insertion. Refusal while retaining revolution
    /// profiles at finalization reports it in [`PersistenceError::Validation`].
    /// No failure publishes a model. To retry, reload the archive.
    pub fn validate(self) -> Result<Model, PersistenceError> {
        self.inner.validate().map(Model::from_arena)
    }
}
