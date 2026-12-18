//! Bills of materials derived from an assembly document.
//!
//! Quantities multiply instance counts from the root. A step marked
//! `merge_into_parent` contributes its parts to the nearest ancestor column
//! and does not receive a column of its own.
//! Each reported quantity and each consolidated total must fit in `u64`.
//! Failed counts stop the report before it can be used to write a manual.

use super::assembly::{
    AssemblyDocument, AssemblyError, AssemblyNode, NodeKind, project_quantity,
};
use super::metadata::NodeId;

/// BOM section a line belongs to.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum BomCategory {
    /// Catalog part.
    Vitamin,
    /// Printed solid.
    Printed,
    /// Routed sheet.
    Routed,
    /// Named build-step category available to callers; this collector represents steps separately.
    Subassembly,
}

/// One counted part or subassembly.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BomLine {
    /// Section.
    pub category: BomCategory,
    /// Stable key. Vitamins use the call text before the colon. Fabricated
    /// parts use the node name.
    pub key: String,
    /// Text shown in the table.
    pub description: String,
    /// Project-wide quantity, after ancestor instance counts.
    pub quantity: u64,
    /// Contributing node, or the first contributing node retained when flat duplicates are merged.
    pub node: NodeId,
}

impl BomLine {
    /// Add one contribution to a flat, column or row total. Preserve the
    /// contributor's ID if the addition exceeds the report's quantity range.
    pub(super) fn add_to(&self, subtotal: &mut u64) -> Result<(), AssemblyError> {
        *subtotal = subtotal
            .checked_add(self.quantity)
            .ok_or(AssemblyError::LineTotalOverflow(self.node))?;
        Ok(())
    }
}

/// Reference to a named child step from a hierarchical or global-column row.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BomSubassembly {
    /// Child step.
    pub node: NodeId,
    /// Child name.
    pub name: String,
    /// Project-wide count including all ancestors, not a per-parent multiplicity.
    pub quantity: u64,
}

/// One step in the hierarchical BOM.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BomAssembly {
    /// Step node.
    pub node: NodeId,
    /// Step name.
    pub name: String,
    /// Project-wide step count, including all ancestor multiplicities.
    pub quantity: u64,
    /// Parts of this step are folded into the parent column.
    pub merge_into_parent: bool,
    /// Direct part lines for hierarchical rows; global columns also concatenate merged descendants' lines.
    pub lines: Vec<BomLine>,
    /// Child steps.
    pub subassemblies: Vec<BomSubassembly>,
}

/// Flat and hierarchical bills, plus the columns of the global table.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BomReport {
    /// Steps reached through step-only child links, in depth-first insertion order.
    pub hierarchical: Vec<BomAssembly>,
    /// Lines merged by category/key with checked quantities and first-source text/ID.
    /// Sorted by category, then description text and key.
    pub flat: Vec<BomLine>,
    /// Steps that own a column in the global table.
    pub columns: Vec<BomAssembly>,
}

/// Builds the bill of materials for `document`.
/// Traverses step children only; non-step nodes contribute lines but their
/// descendants are not searched. Hidden parts/references are omitted, while
/// hidden step rows remain. BOM-only parts still contribute quantities.
/// Flat duplicates retain the first description and source with a checked sum.
/// Global columns concatenate merged-step lines without duplicate aggregation.
/// Marking the root merged removes its column without an ancestor to receive it;
/// its hierarchical and flat lines remain.
/// Requires a consistent acyclic document. Recursion and collection growth have
/// no declared resource bound.
///
/// # Errors
///
/// Returns [`AssemblyError`] for an invalid count or link encountered in counting,
/// an overflowing ancestor product, or a duplicate total above `u64::MAX`.
/// No partial rows are returned.
pub fn bill_of_materials(document: &AssemblyDocument) -> Result<BomReport, AssemblyError> {
    let mut hierarchical = Vec::new();
    collect_steps(document, document.root(), &mut hierarchical)?;
    let flat = flatten(&hierarchical)?;
    let columns = hierarchical
        .iter()
        .filter(|assembly| !assembly.merge_into_parent)
        .map(|assembly| column_assembly(document, &hierarchical, assembly.node))
        .collect();
    Ok(BomReport {
        hierarchical,
        flat,
        columns,
    })
}

/// Emits one hierarchical row per reachable step, then recurses into its direct step children.
/// Child references and rows use project-wide counts. A failed lookup or count
/// stops traversal before the caller publishes any of the accumulated rows.
fn collect_steps(
    document: &AssemblyDocument,
    id: NodeId,
    output: &mut Vec<BomAssembly>,
) -> Result<(), AssemblyError> {
    let node = document.node(id).ok_or(AssemblyError::InvalidLink(id))?;
    if node.kind != NodeKind::Step {
        return Ok(());
    }
    let quantity = project_quantity(document, id)?;
    let mut lines = Vec::new();
    let mut subassemblies = Vec::new();
    let mut child_steps = Vec::new();
    for child_id in &node.children {
        let child = document
            .node(*child_id)
            .ok_or(AssemblyError::InvalidLink(*child_id))?;
        if child.parent != Some(id) {
            return Err(AssemblyError::InvalidLink(*child_id));
        }
        if child.kind == NodeKind::Step {
            let child_quantity = project_quantity(document, *child_id)?;
            subassemblies.push(BomSubassembly {
                node: *child_id,
                name: child.name.clone(),
                quantity: child_quantity,
            });
            child_steps.push(*child_id);
        } else if let Some(line) = part_line(document, child, *child_id)? {
            lines.push(line);
        }
    }
    sort_lines(&mut lines);
    output.push(BomAssembly {
        node: id,
        name: node.name.clone(),
        quantity,
        merge_into_parent: node.bom.merge_into_parent,
        lines,
        subassemblies,
    });
    for child in child_steps {
        collect_steps(document, child, output)?;
    }
    Ok(())
}

/// Builds one nonhidden printed/routed/vitamin line with ancestor-multiplied quantity.
/// References and steps are omitted. Failed counts propagate. BOM-only is not an
/// exclusion. Empty descriptions fall back to the node name before key derivation.
fn part_line(
    document: &AssemblyDocument,
    node: &AssemblyNode,
    id: NodeId,
) -> Result<Option<BomLine>, AssemblyError> {
    if node.bom.hidden {
        return Ok(None);
    }
    let category = match node.kind {
        NodeKind::Vitamin => BomCategory::Vitamin,
        NodeKind::Printed => BomCategory::Printed,
        NodeKind::Routed => BomCategory::Routed,
        NodeKind::Step | NodeKind::Reference => return Ok(None),
    };
    let quantity = project_quantity(document, id)?;
    let description = if node.bom.description.is_empty() {
        node.name.clone()
    } else {
        node.bom.description.clone()
    };
    Ok(Some(BomLine {
        category,
        key: line_key(category, &node.name, &description),
        description,
        quantity,
        node: id,
    }))
}

/// Uses a vitamin's nonempty trimmed prefix before the first colon, otherwise the node name.
/// Non-vitamin categories always use the unmodified name; a colon-free vitamin
/// description does not itself become its key.
fn line_key(category: BomCategory, name: &str, description: &str) -> String {
    match category {
        BomCategory::Vitamin => description
            .split_once(':')
            .map(|(call, _)| call.trim().to_string())
            .filter(|call| !call.is_empty())
            .unwrap_or_else(|| name.to_string()),
        BomCategory::Printed | BomCategory::Routed | BomCategory::Subassembly => {
            name.to_string()
        },
    }
}

/// Stably sorts by enum category, display-sort text and key, preserving ties' existing order.
fn sort_lines(lines: &mut [BomLine]) {
    lines.sort_by(|left, right| {
        left.category
            .cmp(&right.category)
            .then_with(|| sort_text(left).cmp(&sort_text(right)))
            .then_with(|| left.key.cmp(&right.key))
    });
}

/// Returns trimmed post-colon vitamin text or the full description for sorting.
/// Other categories and colon-free vitamin descriptions retain their exact text.
fn sort_text(line: &BomLine) -> String {
    if line.category == BomCategory::Vitamin {
        line.description
            .split_once(':')
            .map(|(_, description)| description.trim().to_string())
            .unwrap_or_else(|| line.description.clone())
    } else {
        line.description.clone()
    }
}

/// Sums matching category/key lines and sorts, retaining the first description
/// and node ID. Reports the first contributor that would overflow a total.
fn flatten(hierarchical: &[BomAssembly]) -> Result<Vec<BomLine>, AssemblyError> {
    let mut lines = Vec::new();
    for assembly in hierarchical {
        for line in &assembly.lines {
            if let Some(existing) = lines.iter_mut().find(|existing: &&mut BomLine| {
                existing.category == line.category && existing.key == line.key
            }) {
                line.add_to(&mut existing.quantity)?;
            } else {
                lines.push(line.clone());
            }
        }
    }
    sort_lines(&mut lines);
    Ok(lines)
}

/// Builds a visible step column, recursively appending lines from merged child steps.
/// Direct unmerged child references are retained; subassembly references found
/// inside merged children are not forwarded. Duplicate lines remain separate.
/// The step must exist in the hierarchical report or this helper panics.
fn column_assembly(
    document: &AssemblyDocument,
    hierarchical: &[BomAssembly],
    step: NodeId,
) -> BomAssembly {
    let assembly = hierarchical
        .iter()
        .find(|assembly| assembly.node == step)
        .expect("column step is in the hierarchical BOM");
    let mut lines = assembly.lines.clone();
    let mut subassemblies = Vec::new();
    if let Some(node) = document.node(step) {
        for child in &node.children {
            let Some(child_node) = document.node(*child) else {
                continue;
            };
            if child_node.kind != NodeKind::Step {
                continue;
            }
            if child_node.bom.merge_into_parent {
                let merged = column_assembly(document, hierarchical, *child);
                lines.extend(merged.lines);
            } else if let Some(sub) =
                assembly.subassemblies.iter().find(|sub| sub.node == *child)
            {
                subassemblies.push(sub.clone());
            }
        }
    }
    sort_lines(&mut lines);
    BomAssembly {
        node: assembly.node,
        name: assembly.name.clone(),
        quantity: assembly.quantity,
        merge_into_parent: false,
        lines,
        subassemblies,
    }
}

/// Small-tree quantity, merge, category sorting and hidden-part witnesses.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::parts::assembly::{AssemblyDocument, AssemblyNode, ExplodeSpec};
    use crate::solid;
    use hyperlattice::{Real, Vector3};

    /// Builds a count-two merged handle with printed/insert lines, root screws and a hidden nut.
    fn sample() -> AssemblyDocument {
        let mut document = AssemblyDocument::new("Handle", "main");
        let mut handle = AssemblyNode::step("handle");
        handle.bom.merge_into_parent = true;
        handle.count = 2;
        let handle_id = document.insert(document.root(), handle).expect("handle");
        let mut printed = AssemblyNode::printed(
            "handle.stl",
            "Printed handle",
            solid::cube(Real::from(4)).expect("valid primitive fixture"),
        );
        printed.count = 1;
        document.insert(handle_id, printed).expect("printed");
        let mut insert = AssemblyNode::vitamin(
            "insert(M3)",
            "insert(M3): Heatfit insert M3",
            solid::cube(Real::from(1)).expect("valid primitive fixture"),
        );
        insert.count = 2;
        document.insert(handle_id, insert).expect("insert");
        let mut screw = AssemblyNode::vitamin(
            "screw(M3)",
            "screw(M3): Screw M3 pan x 16mm",
            solid::cube(Real::from(1)).expect("valid primitive fixture"),
        );
        screw.count = 4;
        screw.explode = ExplodeSpec::translation(Vector3::new([
            Real::zero(),
            Real::zero(),
            Real::from(8),
        ]));
        document.insert(document.root(), screw).expect("screw");
        let mut hidden = AssemblyNode::vitamin(
            "nut(M3)",
            "nut(M3): Nut M3",
            solid::cube(Real::from(1)).expect("valid primitive fixture"),
        );
        hidden.bom.hidden = true;
        document.insert(document.root(), hidden).expect("nut");
        document
    }

    /// Drive the same counting failure through both public reports before any drawing callback.
    fn assert_count_error(document: &AssemblyDocument, error: AssemblyError) {
        assert_eq!(bill_of_materials(document), Err(error));
        assert_eq!(
            crate::parts::assembly_manual(
                document,
                |_| panic!("requested exploded view for failed count"),
                |_| panic!("requested assembled view for failed count"),
            ),
            Err(error)
        );
    }

    /// Replacing nodes can bypass insertion checks. Reject zero counts, a detached
    /// child and a parent loop before using any of them for the project total.
    #[test]
    fn edited_counts_and_links_cannot_create_valid_rows() {
        use crate::parts::instance_count;
        let mut doc = AssemblyDocument::new("Counts", "main");
        let root = doc.root();
        let child = doc.insert(root, AssemblyNode::step("sub")).unwrap();
        let leaf = doc.insert(child, AssemblyNode::step("leaf")).unwrap();
        doc.node_mut(child).unwrap().count = 0;
        assert_eq!(instance_count(&doc, leaf), None);
        assert_count_error(&doc, AssemblyError::ZeroCount);

        *doc.node_mut(child).unwrap() = AssemblyNode::step("detached");
        assert_eq!(instance_count(&doc, child), None);
        assert_count_error(&doc, AssemblyError::InvalidLink(child));

        *doc.node_mut(child).unwrap() = doc.node(leaf).unwrap().clone();
        assert_eq!(instance_count(&doc, child), None);
        assert_count_error(&doc, AssemblyError::InvalidLink(child));
        assert_eq!(instance_count(&doc, NodeId(u32::MAX)), None);
    }

    /// Ancestor products must neither erase a printed line nor make a step disappear as zero.
    #[test]
    fn ancestor_product_overflow_stops_both_reports() {
        let mut doc = AssemblyDocument::new("Counts", "main");
        let root = doc.root();
        doc.node_mut(root).unwrap().count = 2;
        let mut child = AssemblyNode::step("plate");
        child.count = u64::MAX;
        let id = doc.insert(root, child).unwrap();
        for kind in [NodeKind::Step, NodeKind::Printed] {
            doc.node_mut(id).unwrap().kind = kind;
            assert_count_error(&doc, AssemblyError::InstanceCountOverflow(id));
        }

        doc.node_mut(id).unwrap().bom.hidden = true;
        assert!(bill_of_materials(&doc).unwrap().flat.is_empty());
        doc.node_mut(id).unwrap().bom.hidden = false;
        doc.node_mut(id).unwrap().count = u64::MAX / 2;
        assert_eq!(
            bill_of_materials(&doc).unwrap().flat[0].quantity,
            u64::MAX - 1
        );
    }

    /// Exercise a duplicate key within a merged column and across distinct step columns.
    /// Exactly u64::MAX remains printable after repairing the overflowing document.
    #[test]
    fn duplicate_totals_reject_overflow_and_accept_the_limit() {
        let mut doc = AssemblyDocument::new("Counts", "main");
        let root = doc.root();
        let step = doc.insert(root, AssemblyNode::step("sub")).unwrap();
        let mut part = AssemblyNode::step("plate");
        part.kind = NodeKind::Printed;
        part.count = u64::MAX;
        let first = doc.insert(root, part.clone()).unwrap();
        part.count = 1;
        let second = doc.insert(step, part).unwrap();
        for merged in [false, true] {
            doc.node_mut(step).unwrap().bom.merge_into_parent = merged;
            doc.node_mut(first).unwrap().count = u64::MAX;
            assert_count_error(&doc, AssemblyError::LineTotalOverflow(second));
            doc.node_mut(first).unwrap().count -= 1;
            let report = bill_of_materials(&doc).unwrap();
            assert_eq!(report.flat.len(), 1);
            assert_eq!(report.flat[0].quantity, u64::MAX);
            assert_eq!(report.flat[0].node, first);
            let manual =
                crate::parts::assembly_manual(&doc, |_| String::new(), |_| String::new())
                    .unwrap();
            let row = if merged {
                "| plate | 18446744073709551615 | 18446744073709551615 |"
            } else {
                "| plate | 18446744073709551614 | 1 | 18446744073709551615 |"
            };
            assert!(manual.markdown.lines().any(|line| line == row));
        }
    }

    /// Requires exact expected counts/order in the root column, hidden-nut omission and retained merged hierarchy.
    /// Does not cover overflow, duplicate descriptions, arbitrary mutation or cyclic documents.
    #[test]
    fn quantities_merge_and_sort() {
        let report = bill_of_materials(&sample()).expect("valid sample counts");
        assert_eq!(report.columns.len(), 1);
        assert_eq!(report.columns[0].name, "main");
        let descriptions: Vec<_> = report.columns[0]
            .lines
            .iter()
            .map(|line| (line.description.as_str(), line.quantity))
            .collect();
        assert_eq!(
            descriptions,
            vec![
                ("insert(M3): Heatfit insert M3", 4),
                ("screw(M3): Screw M3 pan x 16mm", 4),
                ("Printed handle", 2),
            ]
        );
        assert!(report.flat.iter().all(|line| line.key != "nut(M3)"));
        assert!(
            report
                .hierarchical
                .iter()
                .any(|assembly| assembly.name == "handle" && assembly.merge_into_parent)
        );
    }
}
