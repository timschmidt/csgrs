//! Canonical exact surface-arrangement Boolean entry point.

use crate::context::{DecisionContext, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult};
use crate::mesh::{TriangleMeshRef, build_polygon_soup_internal};
use crate::output::BooleanMeshBatch;
use crate::surface_arrangement::{build_surface_arrangement, validate_surface_boolean_program};
use crate::winding::BooleanProgram;

/// Evaluates one or more Boolean expressions from one exact surface
/// arrangement of borrowed mesh views.
///
/// An empty operand slice returns [`HypermeshError::EmptyInput`]. With at
/// least one operand, program validation precedes mesh construction. A required
/// geometric decision consumes the policy selected by `context`. The returned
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
    if meshes.is_empty() {
        return Err(HypermeshError::EmptyInput);
    }
    validate_surface_boolean_program(program, meshes.len())?;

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
