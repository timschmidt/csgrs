//! Assembly tree, placement, and exploded poses.
//!
//! Descendant steps freeze their children's explode offsets; the selected view
//! root starts traversal in its own documentation frame. Counts affect BOM
//! quantities, not the number of geometric placements emitted here. Public node
//! replacement can break tree links. Pose and bill traversal check them again.

use hyperlattice::{Matrix4, Point3, Real, Vector3};
use hypermesh::TriangleMesh;

use super::attachment::AttachmentFrame;
use super::metadata::{GeometryCertainty, NodeId};
use super::scalar::{translation, vector_is_zero};

/// Failure while building an assembly document or counting its parts.
#[derive(Clone, Copy, Debug, Eq, PartialEq, thiserror::Error)]
pub enum AssemblyError {
    /// The parent id is not in the document.
    #[error("assembly parent {id} is not in the document", id = .0.0)]
    MissingParent(
        /// Requested parent index that could not be found in this document.
        NodeId,
    ),
    /// A node asked for a count of zero.
    #[error("assembly instance count must be at least one")]
    ZeroCount,
    /// A link is missing, repeated or inconsistent, or a node is unreachable.
    #[error("invalid assembly link at node {id}", id = .0.0)]
    InvalidLink(
        /// Node at the rejected link or first unreachable node in insertion order.
        NodeId,
    ),
    /// The product of a node's count and its ancestors' counts exceeds `u64::MAX`.
    #[error("instance count overflows u64 for assembly node {id}", id = .0.0)]
    InstanceCountOverflow(
        /// Step or part whose project-wide quantity was requested.
        NodeId,
    ),
    /// A category and key would require more than `u64::MAX` units.
    #[error("bill of materials total overflows u64 at assembly node {id}", id = .0.0)]
    LineTotalOverflow(
        /// Contributor whose addition would overflow the accumulated quantity.
        NodeId,
    ),
}

/// Which documentation pose to evaluate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AssemblyView {
    /// Root documentation pose and descendant placements, without explode offsets.
    Assembled,
    /// Traverse from the selected node's exploded documentation frame with offsets enabled.
    Exploded {
        /// Intended step root; existence is checked, but `NodeKind::Step` is not required.
        step: NodeId,
    },
}

/// Kind of node in the assembly tree.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NodeKind {
    /// A build step. Its children freeze when a parent step is exploded.
    Step,
    /// A printed solid, named like `handle.stl`.
    Printed,
    /// A routed profile, named like `panel.dxf`.
    Routed,
    /// A catalog part that is not fabricated by this project.
    Vitamin,
    /// Geometry drawn for context and always omitted by the part-line BOM collector.
    Reference,
}

/// How a node moves in an exploded view of its owning step.
#[derive(Clone, Debug, PartialEq)]
pub struct ExplodeSpec {
    /// Offset applied in the parent frame.
    pub offset: Vector3,
    /// Start of the guide segment, in the parent frame.
    pub guide_origin: Point3,
    /// Draw the guide from `guide_origin` to `guide_origin + offset`.
    pub show_guide: bool,
    /// Keep descendant offsets enabled after this offset, unless a nested step freezes them.
    pub propagate_to_children: bool,
    /// Skip the offset. The part still participates in occlusion.
    pub suppressed: bool,
}

impl Default for ExplodeSpec {
    /// Selects zero offset/origin, no guide, no propagation and no suppression.
    fn default() -> Self {
        Self {
            offset: Vector3::new([Real::zero(), Real::zero(), Real::zero()]),
            guide_origin: Point3::origin(),
            show_guide: false,
            propagate_to_children: false,
            suppressed: false,
        }
    }
}

impl ExplodeSpec {
    /// Moves by `offset` and draws a guide from the parent origin.
    /// Merely stores the offset; posing later decides whether it is nonzero.
    pub fn translation(offset: Vector3) -> Self {
        Self {
            offset,
            guide_origin: Point3::origin(),
            show_guide: true,
            propagate_to_children: false,
            suppressed: false,
        }
    }
}

/// BOM membership for one node.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BomPolicy {
    /// Vitamin call and description, or the fabrication filename.
    pub description: String,
    /// Omit a non-step part line; step rows and their descendants are still traversed.
    pub hidden: bool,
    /// Omit this node's geometry from posed parts without pruning its descendants or BOM line.
    pub bom_only: bool,
    /// Fold this step's parts into the parent column.
    pub merge_into_parent: bool,
}

impl BomPolicy {
    /// A visible line with no merge.
    pub fn visible(description: impl Into<String>) -> Self {
        Self {
            description: description.into(),
            hidden: false,
            bom_only: false,
            merge_into_parent: false,
        }
    }
}

/// Optional camera placement for the assembled and exploded manual views.
#[derive(Clone, Debug, PartialEq)]
pub struct DocumentationPose {
    /// Assembled-view root transform; rigidness is intended but not validated here.
    pub assembled: Option<Matrix4>,
    /// Exploded-view root transform; rigidness is intended but not validated here.
    pub exploded: Option<Matrix4>,
    /// Camera distance retained for the manual. Rendering does not consume it.
    pub camera_distance: Option<Real>,
}

/// One node in an [`AssemblyDocument`].
/// Public data is mutable without revalidation. Cloning copies parent/child IDs
/// as well as geometry; use detached constructors for ordinary tree insertion.
/// Constructors assign `NativeExactCsg` metadata without inspecting the mesh's
/// construction history, topology or source fidelity.
#[derive(Clone, Debug)]
pub struct AssemblyNode {
    /// Stable name. Printed and routed nodes use this as the output filename.
    pub name: String,
    /// Role in the build.
    pub kind: NodeKind,
    /// How many identical instances this one modeled placement stands for.
    pub count: u64,
    /// Child coordinates to parent coordinates, before parent-frame explode translation.
    /// Ignored when this node is the selected view root; no rigidness check is made.
    pub placement: Matrix4,
    /// Local attachment frames.
    pub attachments: Vec<AttachmentFrame>,
    /// Explode behavior when the owning step is the exploded view.
    pub explode: ExplodeSpec,
    /// BOM text and flags.
    pub bom: BomPolicy,
    /// Markdown build instructions. Meaningful on steps.
    pub instructions: String,
    /// Manual camera pose.
    pub pose: Option<DocumentationPose>,
    /// Authored geometry-status label; not a consumed predicate receipt or validation proof.
    pub geometry_certainty: GeometryCertainty,
    /// Triangle geometry. Steps usually leave this empty.
    pub geometry: Option<TriangleMesh>,
    /// Parent link used for quantity multiplication; absent for a detached node/root.
    pub(super) parent: Option<NodeId>,
    /// Child links in insertion order; cloned nodes retain these references.
    pub(super) children: Vec<NodeId>,
}

impl AssemblyNode {
    /// A build step with no geometry.
    pub fn step(name: impl Into<String>) -> Self {
        Self::bare(name, NodeKind::Step, None)
    }

    /// A printed part.
    pub fn printed(
        name: impl Into<String>,
        description: impl Into<String>,
        mesh: TriangleMesh,
    ) -> Self {
        Self::solid(name, NodeKind::Printed, description, mesh)
    }

    /// A routed part.
    pub fn routed(
        name: impl Into<String>,
        description: impl Into<String>,
        mesh: TriangleMesh,
    ) -> Self {
        Self::solid(name, NodeKind::Routed, description, mesh)
    }

    /// A vitamin.
    pub fn vitamin(
        name: impl Into<String>,
        description: impl Into<String>,
        mesh: TriangleMesh,
    ) -> Self {
        Self::solid(name, NodeKind::Vitamin, description, mesh)
    }

    /// Creates a detached solid node and installs a visible BOM description without validating its mesh.
    fn solid(
        name: impl Into<String>,
        kind: NodeKind,
        description: impl Into<String>,
        mesh: TriangleMesh,
    ) -> Self {
        let mut node = Self::bare(name, kind, Some(mesh));
        node.bom = BomPolicy::visible(description);
        node
    }

    /// Creates a detached count-one node with identity placement and inactive documentation settings.
    /// Labels geometry `NativeExactCsg` even if absent or unvalidated; reference
    /// kind initializes hidden BOM intent, and all hierarchy links start empty.
    fn bare(name: impl Into<String>, kind: NodeKind, geometry: Option<TriangleMesh>) -> Self {
        let hidden = kind == NodeKind::Reference;
        Self {
            name: name.into(),
            kind,
            count: 1,
            placement: Matrix4::identity(),
            attachments: Vec::new(),
            explode: ExplodeSpec::default(),
            bom: BomPolicy {
                description: String::new(),
                hidden,
                bom_only: false,
                merge_into_parent: false,
            },
            instructions: String::new(),
            pose: None,
            geometry_certainty: GeometryCertainty::NativeExactCsg,
            geometry,
            parent: None,
            children: Vec::new(),
        }
    }
}

/// A project assembly: one tree of parts, steps, and documentation.
/// Callers replacing nodes must preserve their links. Drawing and bill traversal
/// check tree structure using an explicit work list without a total-work bound.
#[derive(Clone, Debug)]
pub struct AssemblyDocument {
    /// Manual title.
    pub title: String,
    /// Markdown sections placed before the parts list.
    pub description: Vec<String>,
    /// Document-local insertion table; numeric node IDs index this vector.
    nodes: Vec<AssemblyNode>,
}

impl AssemblyDocument {
    /// Creates a document whose root is a step named `root_name`.
    pub fn new(title: impl Into<String>, root_name: impl Into<String>) -> Self {
        Self {
            title: title.into(),
            description: Vec::new(),
            nodes: vec![AssemblyNode::step(root_name)],
        }
    }

    /// Root step id.
    pub const fn root(&self) -> NodeId {
        NodeId(0)
    }

    /// Borrows a node.
    pub fn node(&self, id: NodeId) -> Option<&AssemblyNode> {
        self.nodes.get(id.0 as usize)
    }

    /// Mutably borrows a node without rechecking count, hierarchy or authored geometry labels afterward.
    pub fn node_mut(&mut self, id: NodeId) -> Option<&mut AssemblyNode> {
        self.nodes.get_mut(id.0 as usize)
    }

    /// Every node, in insertion order.
    pub fn nodes(&self) -> &[AssemblyNode] {
        &self.nodes
    }

    /// Children of a node, in insertion order.
    /// Missing IDs yield an empty slice, indistinguishable from a leaf through this accessor.
    pub fn children(&self, id: NodeId) -> &[NodeId] {
        self.node(id)
            .map(|node| node.children.as_slice())
            .unwrap_or(&[])
    }

    /// Visits each reachable node once in depth-first insertion order, including
    /// the selected start at depth zero. A local view ignores the start's parent.
    /// Skip missing, repeated and nonreciprocal links after reporting them. A
    /// whole-document walk also reports the first unreachable table entry.
    /// The work list and visited flags use heap storage proportional to the table
    /// for a tree. No total allocation budget is imposed.
    pub(super) fn walk(
        &self,
        start: NodeId,
    ) -> impl Iterator<Item = Result<(NodeId, &AssemblyNode, usize), AssemblyError>> {
        let mut pending = vec![(start, None, 0)];
        let mut visited = vec![false; self.nodes.len()];
        let mut check_coverage = start == self.root();
        std::iter::from_fn(move || {
            if let Some((id, parent, depth)) = pending.pop() {
                let Some(node) = self.node(id) else {
                    return Some(Err(AssemblyError::InvalidLink(id)));
                };
                if visited[id.0 as usize]
                    || ((parent.is_some() || id == self.root()) && node.parent != parent)
                {
                    return Some(Err(AssemblyError::InvalidLink(id)));
                }
                visited[id.0 as usize] = true;
                pending.extend(
                    node.children
                        .iter()
                        .rev()
                        .map(|&child| (child, Some(id), depth + 1)),
                );
                return Some(Ok((id, node, depth)));
            }
            if check_coverage {
                check_coverage = false;
                if let Some(index) = visited.iter().position(|&seen| !seen) {
                    // Every table index was checked on insertion.
                    let id = NodeId(u32::try_from(index).expect("stored assembly index fits"));
                    return Some(Err(AssemblyError::InvalidLink(id)));
                }
            }
            None
        })
    }

    /// Inserts `node` under `parent`.
    /// Rejects zero count, a missing parent or retained child links, in that order.
    /// A cloned leaf receives its new parent. Does not validate the rest of the
    /// tree, geometry, placement or uniqueness of names. Panics if the insertion
    /// index cannot fit in `u32`; allocation is not covered by a declared resource budget.
    pub fn insert(
        &mut self,
        parent: NodeId,
        mut node: AssemblyNode,
    ) -> Result<NodeId, AssemblyError> {
        if node.count == 0 {
            return Err(AssemblyError::ZeroCount);
        }
        if self.node(parent).is_none() {
            return Err(AssemblyError::MissingParent(parent));
        }
        if let Some(child) = node.children.first() {
            return Err(AssemblyError::InvalidLink(*child));
        }
        node.parent = Some(parent);
        let id =
            NodeId(u32::try_from(self.nodes.len()).expect("assembly node count fits in u32"));
        self.nodes.push(node);
        self.nodes[parent.0 as usize].children.push(id);
        Ok(id)
    }
}

/// A part placed in world coordinates for one view.
#[derive(Clone, Debug)]
pub struct PosedPart {
    /// Source node.
    pub node: NodeId,
    /// Node name.
    pub name: String,
    /// Node-local coordinates to the selected view's documentation coordinates.
    pub world: Matrix4,
}

/// Guide segment in world coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct GuideSegment {
    /// Node that moved.
    pub node: NodeId,
    /// Guide start.
    pub start: Point3,
    /// Guide end.
    pub end: Point3,
}

/// Result of evaluating one assembled or exploded view.
#[derive(Clone, Debug)]
pub struct PosedAssembly {
    /// Whether an exploded view was requested, even if no offset moved or the root was missing.
    pub exploded: bool,
    /// Nodes with a present geometry handle and `bom_only == false`, without mesh validation or count expansion.
    pub parts: Vec<PosedPart>,
    /// Explode guide segments.
    pub guides: Vec<GuideSegment>,
    /// Link, offset and guide-transform blockers. Geometry may still be invalid.
    pub blockers: Vec<String>,
}

/// Evaluates placements and, for an exploded step, the offsets that step owns.
/// Starts at the document root for assembled views or the selected node for
/// exploded views. The root's optional documentation matrix replaces its placement
/// and ancestors; descendant poses are not used. Each eligible node contributes
/// at most one placement regardless of count. Broken or repeated links are
/// skipped with blockers. Traversal from the document root also reports any
/// unreachable nodes. A selected subtree ignores its incoming link. Inspect
/// blockers for partial output, unresolved offsets and guide failures.
/// Uses heap storage for pending links and ancestor transforms without a total
/// memory bound. Does not transform or validate mesh geometry.
pub fn posed_parts(document: &AssemblyDocument, view: AssemblyView) -> PosedAssembly {
    let (start, exploded) = match view {
        AssemblyView::Assembled => (document.root(), false),
        AssemblyView::Exploded { step } => (step, true),
    };
    let mut posed = PosedAssembly {
        exploded,
        parts: Vec::new(),
        guides: Vec::new(),
        blockers: Vec::new(),
    };
    // Each level retains its world transform and whether child offsets apply.
    let mut ancestors = Vec::new();
    for visit in document.walk(start) {
        let (id, node, depth) = match visit {
            Ok(visit) => visit,
            Err(error) => {
                posed.blockers.push(error.to_string());
                continue;
            },
        };
        ancestors.truncate(depth);
        let (world, child_explode) = match ancestors.last() {
            None => (view_root_matrix(node, exploded), exploded),
            Some((parent_world, enabled)) => {
                place_instance(id, node, parent_world, *enabled, &mut posed)
            },
        };
        if !node.bom.bom_only && node.geometry.is_some() {
            posed.parts.push(PosedPart {
                node: id,
                name: node.name.clone(),
                world: world.clone(),
            });
        }
        ancestors.push((world, child_explode));
    }
    posed
}

/// Returns the selected documentation pose or identity.
/// Ignores node placement and camera distance. No matrix validity check is performed.
fn view_root_matrix(node: &AssemblyNode, exploded: bool) -> Matrix4 {
    let pose = node.pose.as_ref();
    let extra = if exploded {
        pose.and_then(|pose| pose.exploded.as_ref())
    } else {
        pose.and_then(|pose| pose.assembled.as_ref())
    };
    extra.cloned().unwrap_or_else(Matrix4::identity)
}

/// Composes `parent_world * translate(offset) * placement` when motion is decided.
/// Suppression and disabled explosion bypass offset classification. Guides use
/// the parent frame. Nested steps and applied nonpropagating offsets freeze
/// descendants. A guide failure adds a blocker while retaining the placement.
fn place_instance(
    id: NodeId,
    node: &AssemblyNode,
    parent_world: &Matrix4,
    explode_enabled: bool,
    posed: &mut PosedAssembly,
) -> (Matrix4, bool) {
    let apply = explode_enabled && !node.explode.suppressed && offset_moves(node, posed);
    let world = if apply {
        parent_world * &translation(&node.explode.offset) * &node.placement
    } else {
        parent_world * &node.placement
    };
    if apply && node.explode.show_guide {
        let start = node.explode.guide_origin.clone();
        let end = start.clone() + &node.explode.offset;
        match (
            parent_world.transform_point3(&start),
            parent_world.transform_point3(&end),
        ) {
            (Ok(start), Ok(end)) => posed.guides.push(GuideSegment {
                node: id,
                start,
                end,
            }),
            _ => posed
                .blockers
                .push(format!("{} guide transform is undecided", node.name)),
        }
    }
    let child_explode = explode_enabled
        && node.kind != NodeKind::Step
        && (!apply || node.explode.propagate_to_children);
    (world, child_explode)
}

/// Strictly tests squared offset length, recording uncertainty and skipping that offset if undecided.
/// A skipped undecided offset does not itself disable descendants' explode processing.
fn offset_moves(node: &AssemblyNode, posed: &mut PosedAssembly) -> bool {
    match vector_is_zero(&node.explode.offset) {
        Some(true) => false,
        Some(false) => true,
        None => {
            posed
                .blockers
                .push(format!("{} explode offset sign is undecided", node.name));
            false
        },
    }
}

/// Product of instance counts from the root through `id`, including `id`.
/// Returns `None` for a broken or cyclic parent chain, zero count or
/// product outside `u64`. Follows at most one table length of parent links.
/// The bill of materials preserves the failure reason for counted nodes.
pub fn instance_count(document: &AssemblyDocument, id: NodeId) -> Option<u64> {
    project_quantity(document, id).ok()
}

/// Follows stored parent links from the requested node, rejecting the first
/// invalid count, missing link or overflowing product. A chain longer than the
/// node table must repeat a node. This checks no reciprocal child links.
pub(super) fn project_quantity(
    document: &AssemblyDocument,
    id: NodeId,
) -> Result<u64, AssemblyError> {
    let mut count = 1u64;
    let mut current = id;
    for _ in document.nodes() {
        let node = document
            .node(current)
            .ok_or(AssemblyError::InvalidLink(current))?;
        if node.count == 0 {
            return Err(AssemblyError::ZeroCount);
        }
        count = count
            .checked_mul(node.count)
            .ok_or(AssemblyError::InstanceCountOverflow(id))?;
        match node.parent {
            None if current == document.root() => return Ok(count),
            Some(parent) if current != document.root() => current = parent,
            _ => return Err(AssemblyError::InvalidLink(current)),
        }
    }
    Err(AssemblyError::InvalidLink(current))
}

/// Exact small-tree witnesses for local exploded views, step freezing and suppression.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::parts::scalar::real_eq;
    use crate::solid::{self, SolidExt};

    /// Transforms the origin and extracts native Z, requiring a finite affine fixture result.
    fn point_z(world: &Matrix4) -> Real {
        world.transform_point3(&Point3::origin()).expect("origin").z
    }

    /// Builds a merged handle step with counted inserts and a root screw, each with independent offsets.
    fn handle_document() -> (AssemblyDocument, NodeId, NodeId, NodeId) {
        let mut document = AssemblyDocument::new("Handle", "main");
        let mut handle = AssemblyNode::step("handle");
        handle.count = 1;
        handle.explode = ExplodeSpec::translation(Vector3::new([
            Real::zero(),
            Real::zero(),
            Real::from(30),
        ]));
        handle.bom.merge_into_parent = true;
        handle.instructions = "Place inserts in the posts.".into();
        let handle_id = document.insert(document.root(), handle).expect("handle");

        let block = solid::cube(Real::from(10)).expect("valid primitive fixture");
        let printed = AssemblyNode::printed("handle.stl", "Handle", block);
        document.insert(handle_id, printed).expect("printed");

        let insert_mesh = solid::cube(Real::from(2))
            .expect("valid primitive fixture")
            .translated(Real::from(4), Real::zero(), Real::zero())
            .expect("valid transform fixture");
        let mut insert =
            AssemblyNode::vitamin("insert(M3)", "insert(M3): Heatfit insert M3", insert_mesh);
        insert.count = 2;
        insert.explode = ExplodeSpec::translation(Vector3::new([
            Real::zero(),
            Real::zero(),
            Real::from(15),
        ]));
        let insert_id = document.insert(handle_id, insert).expect("insert");

        let screw_mesh = solid::cube(Real::from(1))
            .expect("valid primitive fixture")
            .translated(Real::from(10), Real::zero(), Real::zero())
            .expect("valid transform fixture");
        let mut screw =
            AssemblyNode::vitamin("screw(M3)", "screw(M3): Screw M3 pan x 16mm", screw_mesh);
        screw.count = 4;
        screw.explode = ExplodeSpec::translation(Vector3::new([
            Real::zero(),
            Real::zero(),
            Real::from(20),
        ]));
        let screw_id = document.insert(document.root(), screw).expect("screw");
        (document, handle_id, insert_id, screw_id)
    }

    /// Finds the fixture node's emitted pose and reads the transformed origin Z coordinate.
    fn z_of(posed: &PosedAssembly, id: NodeId) -> Real {
        let part = posed
            .parts
            .iter()
            .find(|part| part.node == id)
            .expect("part is posed");
        point_z(&part.world)
    }

    /// A copied step cannot alias the original leaves. Replacing an existing
    /// child with that copy must still leave the valid branch usable once.
    #[test]
    fn copied_step_cannot_duplicate_geometry() {
        let (mut doc, handle, insert, screw) = handle_document();
        let root = doc.root();
        let step = doc.node(handle).unwrap().clone();
        let printed = doc.children(handle)[0];
        let length = doc.nodes().len();
        assert_eq!(
            doc.insert(root, step.clone()),
            Err(AssemblyError::InvalidLink(printed))
        );
        assert_eq!(doc.nodes().len(), length);
        assert_eq!(doc.children(root), &[handle, screw]);

        *doc.node_mut(screw).unwrap() = step;
        let pose = posed_parts(&doc, AssemblyView::Assembled);
        let ids: Vec<_> = pose.parts.iter().map(|part| part.node).collect();
        assert_eq!(ids, [printed, insert]);
        assert!(!pose.blockers.is_empty());
        assert_eq!(
            crate::parts::bill_of_materials(&doc),
            Err(AssemblyError::InvalidLink(printed))
        );
        let drawing = crate::parts::blueprint_from_posed_mesh(
            &doc,
            &pose,
            crate::parts::BlueprintProjection::Front,
            false,
        );
        assert!(drawing.blockers.starts_with(&pose.blockers));
    }

    /// Replacing a step with a leaf leaves the original children unreachable.
    /// A local view of the intact leaf is independent of the broken parent.
    #[test]
    fn unreachable_entries_block_the_whole_view() {
        let (mut doc, handle, insert, screw) = handle_document();
        let printed = doc.children(handle)[0];
        *doc.node_mut(handle).unwrap() = doc.node(screw).unwrap().clone();
        assert_eq!(
            crate::parts::bill_of_materials(&doc),
            Err(AssemblyError::InvalidLink(printed))
        );
        let pose = posed_parts(&doc, AssemblyView::Assembled);
        assert!(!pose.blockers.is_empty());
        let local = posed_parts(&doc, AssemblyView::Exploded { step: insert });
        assert!(local.blockers.is_empty());
        assert_eq!(local.parts.len(), 1);
        assert_eq!(local.parts[0].node, insert);
    }

    /// A local view starting inside a cycle must stop on its first repeated ID.
    #[test]
    fn cyclic_local_pose_stops_at_the_back_edge() {
        let (mut doc, handle, _, _) = handle_document();
        let node = doc.node_mut(handle).unwrap();
        node.parent = Some(handle);
        node.children.push(handle);
        let pose = posed_parts(&doc, AssemblyView::Exploded { step: handle });
        assert_eq!(pose.parts.len(), 2);
        assert_eq!(
            pose.blockers,
            [AssemblyError::InvalidLink(handle).to_string()]
        );
    }

    /// Exercise both traversals and merged column forwarding on a small native
    /// stack. The deepest part must appear in the root column at its exact count.
    #[cfg(not(target_family = "wasm"))]
    #[test]
    fn deep_merged_steps_do_not_consume_the_thread_stack() {
        std::thread::Builder::new()
            .stack_size(512 * 1024)
            .spawn(|| {
                let mut doc = AssemblyDocument::new("Depth", "root");
                let mut parent = doc.root();
                for _ in 0..1024 {
                    let mut step = AssemblyNode::step("step");
                    step.bom.merge_into_parent = true;
                    parent = doc.insert(parent, step).unwrap();
                }
                let mut part =
                    AssemblyNode::printed("part", "plate", solid::cube(Real::one()).unwrap());
                part.count = 3;
                let leaf = doc.insert(parent, part).unwrap();
                let pose = posed_parts(&doc, AssemblyView::Assembled);
                assert!(pose.blockers.is_empty());
                assert_eq!(pose.parts.len(), 1);
                assert_eq!(pose.parts[0].node, leaf);
                let bom = crate::parts::bill_of_materials(&doc).unwrap();
                assert_eq!(bom.hierarchical.len(), 1025);
                assert_eq!(bom.columns.len(), 1);
                assert_eq!(bom.columns[0].lines.len(), 1);
                assert_eq!(bom.columns[0].lines[0].node, leaf);
                assert_eq!(bom.columns[0].lines[0].quantity, 3);
            })
            .unwrap()
            .join()
            .unwrap();
    }

    /// Checks parent-view child-step freezing, assembled Z values and local handle-view membership/guides.
    #[test]
    fn parent_explode_keeps_child_step_seated() {
        let (document, handle_id, insert_id, screw_id) = handle_document();
        let exploded = posed_parts(
            &document,
            AssemblyView::Exploded {
                step: document.root(),
            },
        );
        assert!(exploded.blockers.is_empty(), "{:?}", exploded.blockers);
        let printed_id = document.children(handle_id)[0];
        assert_eq!(
            real_eq(&z_of(&exploded, printed_id), &Real::from(30)),
            Some(true)
        );
        assert_eq!(
            real_eq(&z_of(&exploded, insert_id), &Real::from(30)),
            Some(true)
        );
        assert_eq!(
            real_eq(&z_of(&exploded, screw_id), &Real::from(20)),
            Some(true)
        );

        let assembled = posed_parts(&document, AssemblyView::Assembled);
        assert_eq!(
            real_eq(&z_of(&assembled, insert_id), &Real::zero()),
            Some(true)
        );
        assert_eq!(
            real_eq(&z_of(&assembled, screw_id), &Real::zero()),
            Some(true)
        );

        let handle_view = posed_parts(&document, AssemblyView::Exploded { step: handle_id });
        assert_eq!(
            real_eq(&z_of(&handle_view, insert_id), &Real::from(15)),
            Some(true)
        );
        assert!(handle_view.parts.iter().all(|part| part.node != screw_id));
        assert!(handle_view.guides.iter().any(|guide| guide.node == insert_id));
    }

    /// Requires suppression to keep the screw at assembled Z while retaining its drawable pose.
    #[test]
    fn suppressed_explode_stays_put() {
        let (mut document, _, _, screw_id) = handle_document();
        document.node_mut(screw_id).expect("screw").explode.suppressed = true;
        let exploded = posed_parts(
            &document,
            AssemblyView::Exploded {
                step: document.root(),
            },
        );
        assert_eq!(real_eq(&z_of(&exploded, screw_id), &Real::zero()), Some(true));
        assert!(exploded.parts.iter().any(|part| part.node == screw_id));
    }
}
