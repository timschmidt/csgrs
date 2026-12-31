//! Canonical exact surface-arrangement Boolean entry point.

use crate::context::{DecisionContext, MeshContext, MeshOutcome};
use crate::error::{BooleanProgramError, HypermeshError, HypermeshResult};
use crate::mesh::{TriangleMeshRef, build_polygon_soup_internal};
use crate::output::BooleanMeshBatch;
use crate::surface_arrangement::build_surface_arrangement;
use crate::winding::{BooleanExpression, BooleanProgram};

/// Check the expression graph independently of the geometric arrangement.
impl BooleanProgram<'_> {
    /// Require operands, then a root and in-range references. Check even
    /// unreachable nodes, visiting binary inputs left to right. Repeated roots
    /// are valid. The scan neither allocates nor consumes a geometric policy.
    pub(crate) fn validate(self, operand_count: usize) -> HypermeshResult<()> {
        if operand_count == 0 {
            return Err(HypermeshError::EmptyInput);
        }
        let Self::Expressions { nodes, roots } = self else {
            return Ok(());
        };
        let invalid = |reason| HypermeshError::InvalidBooleanProgram { reason };
        if roots.is_empty() {
            return Err(invalid(BooleanProgramError::EmptyRoots));
        }
        for (node, &instruction) in nodes.iter().enumerate() {
            let check = |dependency: u32| {
                if dependency as usize >= node {
                    Err(invalid(BooleanProgramError::NonEarlierDependency {
                        node,
                        dependency,
                    }))
                } else {
                    Ok(())
                }
            };
            match instruction {
                BooleanExpression::False
                | BooleanExpression::True
                | BooleanExpression::Operation(_) => {}
                BooleanExpression::Operand(operand) => {
                    if operand as usize >= operand_count {
                        return Err(invalid(BooleanProgramError::OperandOutOfBounds {
                            node,
                            operand,
                            operand_count,
                        }));
                    }
                }
                BooleanExpression::Not(input) => check(input)?,
                BooleanExpression::And([left, right])
                | BooleanExpression::Or([left, right])
                | BooleanExpression::Xor([left, right]) => {
                    check(left)?;
                    check(right)?;
                }
            }
        }
        for (output, &root) in roots.iter().enumerate() {
            if root as usize >= nodes.len() {
                return Err(invalid(BooleanProgramError::RootOutOfBounds {
                    output,
                    root,
                    node_count: nodes.len(),
                }));
            }
        }
        Ok(())
    }
}

/// Evaluates one or more Boolean expressions from one exact surface
/// arrangement of borrowed mesh views.
///
/// An empty operand slice returns [`HypermeshError::EmptyInput`]. With at
/// least one operand, an invalid program returns
/// [`HypermeshError::InvalidBooleanProgram`] with a [`BooleanProgramError`]
/// before mesh construction. Geometric decisions use the policy selected
/// by `context`. The returned
/// receipt records any use of the approximate terminal during this operation.
/// [`BooleanMeshBatch::construction_evidence`] also carries qualifications
/// inherited from each input, including when this operation runs under strict policy.
///
/// Every requested result shares one compact exact vertex arena. Supplying
/// additional roots does not repeat input intersection or corefinement. The
/// operation publishes the batch after every root has been materialized. Checked
/// expression and output table reservations distinguish a proven size overflow
/// from a valid-size request refused by the collection.
pub fn boolean(
    context: &MeshContext,
    meshes: &[TriangleMeshRef<'_>],
    program: BooleanProgram<'_>,
) -> HypermeshResult<MeshOutcome<BooleanMeshBatch>> {
    program.validate(meshes.len())?;

    let decisions = DecisionContext::new(context);
    crate::trace_dispatch!("boolean", "start");
    let soup = build_polygon_soup_internal(&decisions, meshes)?;
    crate::trace_dispatch!("boolean", "input-certified");
    let arrangement = build_surface_arrangement(
        &decisions,
        &soup.polygons,
        &soup.certified_embedded_inputs,
        &soup.retained_plane_classes,
        soup.source_vertex_count,
    )?;
    crate::trace_dispatch!("boolean", "surface-arranged");
    let evidence = meshes.iter().fold(
        crate::ConstructionEvidence::DECLARED_COORDINATES,
        |evidence, mesh| evidence.combine(mesh.construction_evidence()),
    );
    let output = arrangement
        .materialize_program(&decisions, &soup.polygons, program)?
        .with_inherited_construction(evidence);
    crate::trace_dispatch!("boolean", "output-certified");
    crate::trace_dispatch!("boolean", "complete");
    Ok(decisions.finish(output))
}
