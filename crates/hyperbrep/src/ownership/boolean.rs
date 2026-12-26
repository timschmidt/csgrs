//! Exact volume operations on model-bound operands.

use super::*;
/// Inspect the failed route and its underlying geometry or topology error.
pub use crate::boolean_kernel::BooleanError;
/// Choose the regularized operation used for pairwise selection and stitching.
pub use crate::boolean_kernel::BooleanOperation;
/// Read the complete carrier relation before applying face trims.
pub use crate::boolean_kernel::FacePairRelation;
/// Inspect finite-face contacts and the availability of clipping evidence.
pub use crate::boolean_kernel::FacePairTrim;
/// Interpret a fragment's orientation and ownership in the result.
pub use crate::boolean_kernel::FaceSelectionAction;
use crate::reservation::{copy_slice, geometry_vec};

/// Publish all selected solids from a successful kernel result, including the
/// canonical empty selection. Each index remains attached to its result arena.
/// Refuse publication if the singleton ID cannot be stored.
fn bodies(result: ArenaBooleanResult) -> Result<BodySet, BooleanError> {
    Ok(match result {
        ArenaBooleanResult::Empty => BodySet::empty(),
        ArenaBooleanResult::Solid { model, solid } => {
            BodySet::from_parts(model, geometry_vec([solid])?)
        }
        ArenaBooleanResult::Solids { model, solids } => BodySet::from_parts(model, solids),
    })
}

/// Share the complete backing revision on identity paths. Copy only
/// the selected IDs, preserving order and reporting storage failure.
fn copy_selection(source: &BodySet) -> Result<BodySet, BooleanError> {
    let solids = copy_slice(&source.solids)?;
    Ok(BodySet {
        model: source.model.clone(),
        solids,
    })
}

/// Returns material in either selection, counting overlaps once.
/// See [`boolean()`] for identity cases, supported geometry and failures.
pub fn union(first: &BodySet, second: &BodySet) -> Result<BodySet, BooleanError> {
    boolean(first, second, BooleanOperation::Union)
}

/// Returns the regularized volume common to both selections. Contact only
/// along a face, edge or point contributes no volume. See [`boolean()`] for
/// supported geometry and failures.
pub fn intersection(first: &BodySet, second: &BodySet) -> Result<BodySet, BooleanError> {
    boolean(first, second, BooleanOperation::Intersection)
}

/// Removes the second selection's material from the first. A cut can leave
/// multiple solids or none. See [`boolean()`] for supported geometry and failures.
pub fn difference(first: &BodySet, second: &BodySet) -> Result<BodySet, BooleanError> {
    boolean(first, second, BooleanOperation::Difference)
}

/// Returns material belonging to exactly one operand (regularized XOR).
///
/// Both directed differences and their union use the same strict native path.
/// An unsupported intermediate result remains an error; intersections are not
/// yet shared across these three operations.
pub fn symmetric_difference(first: &BodySet, second: &BodySet) -> Result<BodySet, BooleanError> {
    let left = difference(first, second)?;
    let right = difference(second, first)?;
    union(&left, &right)
}

/// Applies a regularized operation to the unions represented by two selections.
///
/// Union with empty and subtraction of empty preserve the surviving selection.
/// When both operands share a revision and the same ordered solid IDs, union
/// and intersection reuse that selection and difference returns empty. These
/// identities can retain unselected solids in the backing [`Model`]. Iterate
/// [`BodySet::bodies`] to consume just the result.
///
/// A failed constituent operation fails the whole call without changing
/// either input. A refused reservation while relocating disjoint solids
/// reports numeric exhaustion through the construction error. Allocating
/// the result ID list, copying an identity selection or growing an
/// intermediate component list can report it through [`BooleanError::Geometry`].
///
/// Outside the identity cases, multi-body intersection tests every pair.
/// Difference subtracts each body of the second selection in order from
/// the surviving parts of the first. Both normalize the resulting union.
/// Each pair inherits the restrictions of the single-solid kernels.
/// Certified full-turn revolutions of strictly positive-radius profiles use
/// the same Hypercurve filled-region operation when their exact axis lines
/// coincide. Native and retained procedural boundaries, cavities, opposite
/// axis directions and axial-origin shifts retain their source definitions.
/// Refused profile or component tables abort the operation through
/// [`BooleanError::Geometry`]. A failed native contour copy retains
/// the planar uncertainty reason. No subset of the components is returned.
/// Certified world-Z prisms with provably equal filled profiles also support
/// partial-height difference and unions across touching or overlapping slabs.
/// Positive gaps remain separate components. Matching bounds or outer curves
/// alone do not establish profile equality; unequal-profile stepped shells
/// retain their existing intersection and stitching restrictions.
/// A resource failure during prism reduction stops the pair immediately.
/// If incompatible slabs lead to a graph attempt and that attempt runs
/// out of resources, [`BooleanError::FallbackFailed`] retains both causes.
/// No further interval construction runs on that attempt.
///
/// Fixed-frame polygon sweeps can combine cap cuts when both solids
/// prove the same translated section, including holes, on a common
/// rational Bézier wall chart with strictly positive transverse speed.
/// New intervals retain that chart for further cuts. Refused displacement
/// and hole matching buffers return [`BooleanError::Geometry`]. Failure
/// to store a reconstructed section or frame propagates through
/// [`BooleanError::Construction`], even on the second of two pieces.
/// Moving frames,
/// nonlinear parameter changes and general wall intersections still
/// depend on other routes and can return [`BooleanError::FallbackFailed`].
///
/// For intact parallel cylinders in unequal slabs, union can reuse an
/// operand that contains the other in both disk and height, including
/// internal tangency. A positive axial or radial gap keeps the two solids
/// separate. A shared cap or external wall tangency alone removes no
/// regularized volume in difference. General stepped cylinder results
/// can still return [`BooleanError::IncompatibleExtrusionSlabs`].
///
/// Input admission precedes this API: only validated `BodySet` values are
/// accepted. An untrusted archive or failed constructor cannot masquerade as
/// empty. Decisions remain strict even inside an ambient approximate scope.
/// Current solver budgets apply; total pair work, memory and cancellation are
/// not yet independently bounded. Shared expression arrangements remain future
/// work, and an unsupported intermediate topology returns its typed error.
pub fn boolean(
    first: &BodySet,
    second: &BodySet,
    operation: BooleanOperation,
) -> Result<BodySet, BooleanError> {
    if first.is_empty() || second.is_empty() {
        return match operation {
            BooleanOperation::Union if first.is_empty() => copy_selection(second),
            BooleanOperation::Union | BooleanOperation::Difference => copy_selection(first),
            BooleanOperation::Intersection => Ok(BodySet::empty()),
        };
    }
    // Identity is a proof about the complete selected sets, independent of the
    // geometric family's intersection support. Both revision AND selection
    // must match: different solids may belong to the same model.
    if first.model.same_revision(&second.model) && first.solids == second.solids {
        return match operation {
            BooleanOperation::Union | BooleanOperation::Intersection => copy_selection(first),
            BooleanOperation::Difference => Ok(BodySet::empty()),
        };
    }
    crate::boolean_kernel::sets::boolean(
        &first.model.inner,
        &first.solids,
        &second.model.inner,
        &second.solids,
        operation,
    )
    .and_then(bodies)
}

/// Evidence for one face pair, retaining both immutable source revisions.
/// Inspect the complete-carrier relation and its separate trim status to
/// distinguish proved contact from unsupported or unresolved work.
#[derive(Clone, Debug)]
pub struct FacePairIntersection {
    /// Revision owning the first face index.
    first: Model,
    /// Revision owning the second face index.
    second: Model,
    /// Carrier relation, face indices and trim evidence from the kernel.
    data: ArenaFacePairIntersection,
}

impl FacePairIntersection {
    /// Borrows the relation with model-bound source faces.
    pub fn details(&self) -> FacePairIntersectionRef<'_> {
        FacePairIntersectionRef {
            first: &self.first,
            second: &self.second,
            data: &self.data,
        }
    }
}

/// Borrowed carrier and trim evidence for two faces in their own revisions.
#[derive(Clone, Copy, Debug)]
pub struct FacePairIntersectionRef<'a> {
    /// First operand revision borrowed for the lifetime of the view.
    first: &'a Model,
    /// Second operand revision borrowed for the lifetime of the view.
    second: &'a Model,
    /// Kernel evidence referring to one face in each revision.
    data: &'a ArenaFacePairIntersection,
}

impl<'a> FacePairIntersectionRef<'a> {
    /// Returns the first operand face in its source revision.
    pub fn first_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.first,
            id: self.data.first_face(),
        }
    }
    /// Returns the second operand face in its source revision.
    pub fn second_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.second,
            id: self.data.second_face(),
        }
    }
    /// Borrows the complete-carrier relation.
    pub fn relation(self) -> &'a FacePairRelation {
        self.data.relation()
    }
    /// Borrow the trim outcome, including unavailable or undecided clipping.
    pub fn trim(self) -> &'a FacePairTrim {
        self.data.trim()
    }
}

/// Compare faces from any two validated models, including open sheets.
/// `Ok(None)` certifies separation. A retained pair can describe intersecting
/// carriers whose finite trims miss, or a carrier pair outside the solver's
/// support. Inspect [`FacePairIntersectionRef::relation`] and
/// [`FacePairIntersectionRef::trim`] before using it as contact evidence.
///
/// A plane parallel to an extrusion direction can cut several
/// generators on the same spatial line. Each isolated profile visit
/// keeps its own displacement chart through clipping. Overlapping
/// fragments can therefore describe different parts of the profile.
/// Generator anchors and profile parameters require scalar views.
/// A selected endpoint introduced by clipping can retain the line
/// as a planar image with both operand charts.
///
/// For isolated carrier points, spherical caps and bands include their
/// rim latitudes. At a sphere pole or cone tip, any retained longitude
/// suffices. The same rule applies where a plane normal to a revolution
/// axis meets the profile on the axis. With affine chart edges, any
/// visit in the closed profile range suffices. The relation retains its
/// selected witness even when the trim reports represented coordinates.
///
/// A coplanar revolution with meridian and latitude edges can fold
/// over itself. Its planar region combines the sheets separated at
/// radial turns, counting multiply covered material once. A hole removes
/// only the visits inside that chart loop. A different sheet can fill
/// part or all of its planar image. If only the boundaries meet, the
/// paired ranges in [`FacePairTrim::PlanarBoundaryContact`] refer to
/// the two projected region boundaries in operand order. Refused
/// radial cut, side or sheet buffers return numeric exhaustion through
/// [`BooleanError::Geometry`], even after earlier sheets were combined.
///
/// For a rational span, a linear or quadratic factor of the stationary
/// equation can supply a cut if its root provably equals the selected
/// parameter.
/// A required cut without a scalar representation can still return
/// [`GeometryError::UnrepresentableParameter`].
/// In the plane chart a straight meridian may use its proved segment
/// image. Its segment parameter need not be the original profile
/// parameter. Constant-radius spans, missing charts or unsupported
/// projections can prevent a region result.
///
/// The point test does not recover isolated contacts omitted
/// by curve clipping. Strict predicate and geometry failures propagate
/// as [`BooleanError`]. A refused chart, line or conic clip, including
/// native span extraction on a conic, preserves the planar blocker
/// through [`BooleanError::Geometry`]. Geometric uncertainty can
/// still leave [`FacePairTrim::Unresolved`] on a returned pair.
/// For a plane crossing a cone, each generator keeps its two face
/// charts. A refused interval or fragment buffer returns numeric
/// exhaustion without publishing a partial clip.
pub fn intersect_faces(
    first: FaceRef<'_>,
    second: FaceRef<'_>,
) -> Result<Option<FacePairIntersection>, BooleanError> {
    crate::boolean_kernel::intersect_faces(
        &first.model.inner,
        first.id,
        &second.model.inner,
        second.id,
    )
    .map(|data| {
        data.map(|data| FacePairIntersection {
            first: first.model.clone(),
            second: second.model.clone(),
            data,
        })
    })
}

/// Partition a rational Bézier or NURBS face lying in the cutter's plane.
/// Straight cutter edges supply supporting lines. Supported curved boundaries
/// transfer through their exact inverse parameter curves. The returned faces
/// partition the original face and retain its input revision.
/// `Ok(None)` means the containment or trace construction was inapplicable
/// or produced no split. A failed predicate or topology edit returns an error.
/// Work and storage refusals during clipped span extraction or
/// allocation of the public partition history propagate
/// through [`BooleanError::Geometry`].
pub fn partition_contained_face_by_plane_region(
    contained: FaceRef<'_>,
    plane: FaceRef<'_>,
) -> Result<Option<FacePartition>, BooleanError> {
    crate::boolean_kernel::partition_contained_face_by_plane_region(
        &contained.model.inner,
        contained.id,
        &plane.model.inner,
        plane.id,
    )?
    .map(|(model, data)| FacePartition::from_parts(contained.model, model, data))
    .transpose()
    .map_err(Into::into)
}

/// An owned model partitioned by retained face-intersection traces.
#[derive(Clone, Debug)]
pub struct PartitionedModel {
    /// Validated output revision containing all face descendants.
    model: Model,
    /// Original revision owning the input faces.
    source: Model,
    /// Per-face edit records and the intermediate revisions needed to interpret their traces.
    partitions: Vec<FacePartition>,
}

impl PartitionedModel {
    /// Bind original face indices to the operand and all final descendants to
    /// the common output, retaining each trace's intermediate edit revisions.
    /// Report a refused history reservation before exposing any records.
    fn from_parts(
        source: &Model,
        (model, partitions): (ArenaModel, Vec<ArenaFacePartition>),
    ) -> Result<Self, BooleanError> {
        let mut records = crate::reservation::reserved_geometry_buffer(partitions.len())?;
        for data in partitions {
            records.push(FacePartition::from_parts(source, model.clone(), data)?);
        }
        Ok(Self {
            model: Model::from_arena(model),
            source: source.clone(),
            partitions: records,
        })
    }
    /// Borrows the resulting revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the source revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// Visit the edited faces in original face order. Trace indices are
    /// local to the cuts prepared for each face. Several pairs may supply
    /// one cut and a supporting line may extend past the original contact.
    pub fn partitions(&self) -> impl ExactSizeIterator<Item = FacePartitionRef<'_>> {
        self.partitions.iter().map(FacePartition::details)
    }
    /// Consumes this result and returns its model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// Retained exact face-selection evidence and its model revision.
#[derive(Clone, Debug)]
pub struct FaceSelection {
    /// Operand revision and the partitions used to classify its boundary.
    partitioned: PartitionedModel,
    /// Selected solid index in the partitioned revision.
    solid: SolidId,
    /// Witness, location and selection action for each classified fragment.
    faces: Vec<ArenaClassifiedFace>,
}

impl FaceSelection {
    /// Preserve the partition history and bind each classified fragment to its
    /// output solid in the same revision. Propagate history allocation failure.
    fn from_parts(source: &Model, result: ArenaFaceSelection) -> Result<Self, BooleanError> {
        Ok(Self {
            partitioned: PartitionedModel::from_parts(source, (result.model, result.partitions))?,
            solid: result.solid,
            faces: result.faces,
        })
    }
    /// Borrows the partitioned model and exact partition evidence.
    pub fn partitioned(&self) -> &PartitionedModel {
        &self.partitioned
    }
    /// Returns the selected operand solid in the partitioned revision.
    pub fn solid(&self) -> SolidRef<'_> {
        SolidRef {
            model: self.partitioned.model(),
            id: self.solid,
        }
    }
    /// Iterates over exact fragment classifications.
    pub fn faces(&self) -> impl ExactSizeIterator<Item = ClassifiedFaceRef<'_>> {
        self.faces.iter().map(|data| ClassifiedFaceRef {
            model: self.partitioned.model(),
            data,
        })
    }
}

/// One exact face classification tied to the partitioned revision.
#[derive(Clone, Copy, Debug)]
pub struct ClassifiedFaceRef<'a> {
    /// Partitioned revision containing the classified fragment.
    model: &'a Model,
    /// Borrowed fragment index, spatial witness, location and action.
    data: &'a ArenaClassifiedFace,
}

impl<'a> ClassifiedFaceRef<'a> {
    /// Returns the classified face.
    pub fn face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.face,
        }
    }
    /// Borrow the spatial point evaluated at a certified interior face parameter.
    pub fn witness(self) -> &'a Point3 {
        &self.data.witness
    }
    /// Returns the witness location against the opposite solid.
    pub fn location(self) -> SolidPointLocation {
        self.data.location
    }
    /// Returns the operation-aware selection decision.
    pub fn action(self) -> FaceSelectionAction {
        self.data.action
    }
}

/// Reusable exact intersection evidence with both source revisions retained.
#[derive(Clone, Debug)]
pub struct SolidIntersectionGraph {
    /// First operand revision owning the first face of every retained pair.
    first: Model,
    /// Second operand revision owning the second face of every retained pair.
    second: Model,
    /// Pairwise carrier and trim evidence, operand solids and work counts.
    inner: ArenaSolidIntersectionGraph,
}

/// Build carrier and trim evidence for two bound solids under strict predicates.
///
/// Check the Cartesian product of the face counts before enumerating pairs.
/// If that count exceeds `usize`, return [`BooleanError::Geometry`] with
/// `GeometryError::Numeric(Problem::OutOfRange)`. Even a representable
/// product can require extensive work and storage. If reserving the
/// face bounds or growing the retained pairs fails, the geometry error
/// carries `Problem::Exhausted`. Neither array bounds the work or
/// temporary storage used to intersect one pair. A successful graph
/// can retain unsupported or unresolved pairs. Inspect the relation and
/// trim of each pair before attempting a partition. As in
/// [`intersect_faces`], work or storage refusal during chart, line
/// or conic clipping aborts construction with the original blocker.
pub fn intersection_graph(
    first: SolidRef<'_>,
    second: SolidRef<'_>,
) -> Result<SolidIntersectionGraph, BooleanError> {
    crate::boolean_kernel::intersection_graph(
        &first.model.inner,
        first.id,
        &second.model.inner,
        second.id,
    )
    .map(|inner| SolidIntersectionGraph {
        first: first.model.clone(),
        second: second.model.clone(),
        inner,
    })
}

impl SolidIntersectionGraph {
    /// Borrows the first operand's revision.
    pub fn first_model(&self) -> &Model {
        &self.first
    }
    /// Borrows the second operand's revision.
    pub fn second_model(&self) -> &Model {
        &self.second
    }
    /// Return the number of Cartesian face pairs before broad-phase rejection.
    pub fn candidate_pairs(&self) -> usize {
        self.inner.candidate_pairs()
    }
    /// Returns the number of certified bound rejections.
    pub fn broad_phase_rejections(&self) -> usize {
        self.inner.broad_phase_rejections()
    }
    /// Returns surviving pairs certified disjoint by their carriers or by
    /// strict plane separation of a finite face bound.
    pub fn exact_disjoint_pairs(&self) -> usize {
        self.inner.exact_disjoint_pairs()
    }
    /// Returns retained exact nonempty carrier relations.
    pub fn exact_intersection_pairs(&self) -> usize {
        self.inner.exact_intersection_pairs()
    }
    /// Returns pairs outside the exact carrier matrix.
    pub fn unsupported_pairs(&self) -> usize {
        self.inner.unsupported_pairs()
    }
    /// Count spatial curve fragments produced by clipping carrier sections.
    /// Exclude coincident boundary traces. Shared planar boundary ranges have separate evidence
    /// in [`FacePairTrim::PlanarBoundaryContact`].
    pub fn trimmed_curve_fragments(&self) -> usize {
        self.inner.trimmed_curve_fragments()
    }
    /// Count exact carrier pairs whose trim is [`FacePairTrim::Unresolved`].
    /// Unavailable clipping and unsupported carriers have separate statuses.
    pub fn unresolved_trim_pairs(&self) -> usize {
        self.inner.unresolved_trim_pairs()
    }
    /// Iterate all retained pairs, including unsupported carriers, with each
    /// face bound to its source model.
    pub fn intersections(&self) -> impl ExactSizeIterator<Item = FacePairIntersectionRef<'_>> {
        self.inner
            .intersections()
            .iter()
            .map(|data| FacePairIntersectionRef {
                first: &self.first,
                second: &self.second,
                data,
            })
    }
    /// Partition the first operand's planes using available straight cuts
    /// and coplanar edge supports. This diagnostic pass skips nonplanes
    /// and unresolved trims. Unusable coincident cuts or failed edits
    /// can still return an error. Refused graph trace, opposite edge,
    /// partition table or history reservations give [`BooleanError::Geometry`].
    /// Use [full partitioning](Self::partition_first_faces)
    /// before relying on a complete set of face fragments.
    pub fn partition_first_planar_faces(&self) -> Result<PartitionedModel, BooleanError> {
        self.inner
            .partition_first_planar_faces()
            .and_then(|parts| PartitionedModel::from_parts(&self.first, parts))
    }
    /// Apply the [planar diagnostic pass](Self::partition_first_planar_faces)
    /// to the second operand, with the same omissions and failure conditions.
    pub fn partition_second_planar_faces(&self) -> Result<PartitionedModel, BooleanError> {
        self.inner
            .partition_second_planar_faces()
            .and_then(|parts| PartitionedModel::from_parts(&self.second, parts))
    }
    /// Partition the first operand using straight cuts and retained surface
    /// charts. Unresolved trims, unsupported carriers and missing required
    /// charts block the operation. Joined spherical latitudes preserve
    /// the edited face's longitude map. Original fragments and opposite
    /// charts remain available through [the graph](Self::intersections).
    /// When extending a cylinder meridian, an undecided geometric bound
    /// or clip can leave the original trace in use. Work exhaustion or
    /// storage refusal in that extension, graph trace collection or
    /// comparison of duplicate traces stops partitioning with
    /// [`BooleanError::Geometry`]. An edit can also report failure
    /// through [`BooleanError::Topology`]. A failed attempt leaves the
    /// original graph available for retry.
    pub fn partition_first_faces(&self) -> Result<PartitionedModel, BooleanError> {
        self.inner
            .partition_first_faces()
            .and_then(|parts| PartitionedModel::from_parts(&self.first, parts))
    }
    /// Apply [full partitioning](Self::partition_first_faces) to the
    /// second operand using its charts, with the same failure conditions.
    pub fn partition_second_faces(&self) -> Result<PartitionedModel, BooleanError> {
        self.inner
            .partition_second_faces()
            .and_then(|parts| PartitionedModel::from_parts(&self.second, parts))
    }
    /// Partition and classify first-operand faces against the second solid.
    /// A finite search for an interior witness can fail even for a valid
    /// face. Coincident cylinders can use an exact chart transfer before
    /// spatial classification. An undecided geometric comparison there
    /// permits an independent spatial test. A boundary result still needs
    /// an ownership decision.
    ///
    /// A planar work or storage refusal stops selection with
    /// [`BooleanError::Geometry`], even if another probe could succeed.
    /// This includes failed reservations for witness candidates, accepted
    /// probes and transferred cylinder parameters. Refusal of the classification
    /// table or partition histories also prevents publication. Retry on
    /// the same graph after resolving the resource limit.
    /// Inspect [boundary actions](FaceSelectionAction::BoundaryNeedsResolution)
    /// before treating a selection as a resolved result.
    pub fn select_first_faces(
        &self,
        operation: BooleanOperation,
    ) -> Result<FaceSelection, BooleanError> {
        self.inner
            .select_first_faces(operation)
            .and_then(|data| FaceSelection::from_parts(&self.first, data))
    }
    /// Classify the second operand as in [first-face selection](Self::select_first_faces).
    /// For difference an inside fragment from this operand must be reversed.
    pub fn select_second_faces(
        &self,
        operation: BooleanOperation,
    ) -> Result<FaceSelection, BooleanError> {
        self.inner
            .select_second_faces(operation)
            .and_then(|data| FaceSelection::from_parts(&self.second, data))
    }
    /// Select both operands, split shared edges at retained visits and
    /// assemble validated solids, possibly empty. On a retraced edge,
    /// one endpoint can require several cuts. Even a known parameter
    /// can require an inverse query to find the other visits. A continuous
    /// interval of visits inside the trim returns
    /// [`GeometryError::UnsupportedIntersection`].
    /// Inverse failures, unresolved ownership, failed transfers and
    /// uncertified shell nesting also block publication.
    /// Refused storage for retained visits, ordered cuts or a singleton
    /// result ID propagates as numeric exhaustion through the geometry
    /// error. All edits use staged revisions and leave the graph intact
    /// for retry.
    pub fn stitch_selected_faces(
        &self,
        operation: BooleanOperation,
    ) -> Result<BodySet, BooleanError> {
        self.inner.stitch_selected_faces(operation).and_then(bodies)
    }
}

/// Refuse graph storage before publication and reuse the same public operands.
#[cfg(test)]
mod graph_storage {
    use super::*;
    use crate::boolean_kernel::{ArenaClassifiedFace, ArenaFacePairIntersection};
    use crate::reservation::with_refused_reservation;

    /// A refused buffer must reach the Boolean boundary as numeric exhaustion.
    #[track_caller]
    fn refused<T, R>(skip: usize, run: impl FnOnce() -> Result<R, BooleanError>) {
        let result = with_refused_reservation::<T, _>(skip, run);
        assert!(matches!(
            result,
            Err(BooleanError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
    }

    /// Intersect cubes in one unit cube, cutting three faces on each operand.
    fn boxes() -> (BodySet, BodySet) {
        let point = |n: i32| Point3::new(n.into(), n.into(), n.into());
        (
            builder::cuboid(point(0), point(2)).unwrap(),
            builder::cuboid(point(1), point(3)).unwrap(),
        )
    }

    /// Subtracting a separated body reuses the first revision. A
    /// refused singleton list must fail before publishing that result.
    #[test]
    fn component_publication_retry() {
        let a = builder::sphere(Real::one()).unwrap();
        let b = builder::cuboid(
            Point3::new(3.into(), 0.into(), 0.into()),
            Point3::new(4.into(), 1.into(), 1.into()),
        )
        .unwrap();
        let run = || difference(&a, &b);
        refused::<SolidId, _>(0, run);
        let result = run().unwrap();
        assert!(result.model().same_revision(a.model()));
        assert!(result.bodies().eq(a.bodies()));
    }

    /// These cubes also admit a graph solution. Neither a failed prism
    /// proof nor a refused output array may be hidden by stitching it.
    #[test]
    fn prism_fallback_storage_retry() {
        let (a, b) = boxes();
        let run = || intersection(&a, &b);
        refused::<VertexId, _>(0, run);
        assert!(matches!(
            with_refused_reservation::<SolidId, _>(0, run),
            Err(BooleanError::Construction(ConstructionError::Build(
                BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            )))
        ));
        let common = run().unwrap();
        assert_eq!(common.len(), 1);
        assert_eq!(
            common.bodies().next().unwrap().volume().unwrap(),
            Real::one()
        );
    }

    /// Check both bound arrays and pair growth after the first retained pair.
    /// Rebuilding from the same operands must recover all six intersections.
    #[test]
    fn pair_tables() {
        let (a, b) = boxes();
        let run = || intersection_graph(a.bodies().next().unwrap(), b.bodies().next().unwrap());
        for skip in 0..2 {
            refused::<(FaceId, Option<crate::Aabb>), _>(skip, run);
        }
        refused::<ArenaFacePairIntersection, _>(0, run);
        refused::<ArenaFacePairIntersection, _>(1, run);
        let graph = run().unwrap();
        assert_eq!(graph.candidate_pairs(), 36);
        assert_eq!(graph.intersections().len(), 6);
        assert_eq!(graph.trimmed_curve_fragments(), 6);
        assert_eq!(graph.unsupported_pairs(), 0);
        assert_eq!(graph.unresolved_trim_pairs(), 0);
    }

    /// Check a clipped support, its face row, opposite edges and both partition
    /// tables. The graph remains usable for selection and a unit-volume stitch.
    #[test]
    fn planar_tables() {
        let (a, b) = boxes();
        let graph =
            intersection_graph(a.bodies().next().unwrap(), b.bodies().next().unwrap()).unwrap();
        let diagnostic = || graph.partition_first_planar_faces();
        let full = || graph.partition_second_faces();
        refused::<Curve3, _>(0, diagnostic);
        refused::<(FaceId, Vec<Curve3>), _>(0, full);
        refused::<EdgeId, _>(0, full);
        refused::<ArenaFacePartition, _>(0, diagnostic);
        refused::<ArenaFacePartition, _>(0, full);
        let operation = BooleanOperation::Intersection;
        refused::<ArenaClassifiedFace, _>(0, || graph.select_second_faces(operation));
        for (model, partitioned) in [
            (a.model(), diagnostic().unwrap()),
            (b.model(), full().unwrap()),
        ] {
            assert!(partitioned.source_model().same_revision(model));
            assert_eq!(partitioned.partitions().len(), 3);
            assert_eq!(
                partitioned
                    .model()
                    .solids()
                    .next()
                    .unwrap()
                    .volume()
                    .unwrap(),
                Real::from(8)
            );
        }
        let stitched = graph.stitch_selected_faces(operation).unwrap();
        assert_eq!(stitched.bodies().len(), 1);
        assert_eq!(
            stitched.bodies().next().unwrap().volume().unwrap(),
            Real::one()
        );
    }

    /// The slab cuts each of four cylinder patches twice. A refused
    /// contact or interval array must stop the public query in either
    /// order. Rebuilding from the same solids recovers all eight pieces.
    #[test]
    fn periodic_clip_tables() {
        use crate::geometry::SurfaceIntersectionBoundaryContact;
        let cylinder = builder::cylinder(2.into(), 4.into()).unwrap();
        let slab = builder::cuboid(
            Point3::new((-3).into(), (-3).into(), 1.into()),
            Point3::new(3.into(), 3.into(), 3.into()),
        )
        .unwrap();
        for (first, second) in [(&cylinder, &slab), (&slab, &cylinder)] {
            let run = || {
                intersection_graph(
                    first.bodies().next().unwrap(),
                    second.bodies().next().unwrap(),
                )
            };
            refused::<SurfaceIntersectionBoundaryContact, _>(0, run);
            refused::<SurfaceIntersectionCurve, _>(0, run);
            let graph = run().unwrap();
            assert_eq!(graph.trimmed_curve_fragments(), 8);
            assert_eq!(graph.unresolved_trim_pairs(), 0);
            assert_eq!(graph.unsupported_pairs(), 0);
        }
    }

    /// Refuse the first witness and a later growth through both
    /// selection and stitching. Retry with the same overlapping cubes.
    #[test]
    fn selection_witness_storage_retry() {
        let (a, b) = boxes();
        let graph =
            intersection_graph(a.bodies().next().unwrap(), b.bodies().next().unwrap()).unwrap();
        let op = BooleanOperation::Intersection;
        refused::<(Point3, crate::Point2), _>(0, || graph.select_first_faces(op));
        refused::<(Point3, crate::Point2), _>(1, || graph.select_second_faces(op));
        refused::<(Point3, crate::Point2), _>(2, || graph.stitch_selected_faces(op));
        let result = graph.stitch_selected_faces(op).unwrap();
        assert_eq!(result.bodies().len(), 1);
        assert_eq!(
            result.bodies().next().unwrap().volume().unwrap(),
            Real::one()
        );
    }

    /// Two axial spheres share a latitude. Refuse the chart row, its trace
    /// and the comparison image, then recover both caps on the second sphere.
    #[test]
    fn chart_tables() {
        let a = builder::sphere(Real::from(2)).unwrap();
        let b = a
            .transformed(&Matrix4::affine_translation([
                Real::zero(),
                Real::zero(),
                Real::from(2),
            ]))
            .unwrap();
        let graph =
            intersection_graph(a.bodies().next().unwrap(), b.bodies().next().unwrap()).unwrap();
        let run = || graph.partition_second_faces();
        refused::<(FaceId, Vec<SurfaceIntersectionCurve>), _>(0, run);
        refused::<SurfaceIntersectionCurve, _>(0, run);
        refused::<(SurfaceIntersectionCurve, hypercurve::Curve2), _>(0, run);
        let parts = run().unwrap();
        assert!(parts.source_model().same_revision(b.model()));
        assert_eq!(parts.partitions().len(), 1);
        assert_eq!(parts.partitions().next().unwrap().traces().len(), 1);
        assert_eq!(parts.model().counts().faces, 2);
    }
}
