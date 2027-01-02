//! Sample one to five decoded metaballs and an optional tiny ball using STRICT.
//! A single unit ball on the aligned 3³ grid must complete. Other native
//! failures end the case. Completed meshes must agree with bordered
//! grid dimensions, the input ball count, sampling provenance and diagnostic rows.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use csgrs::solid::{MetaBall, MetaballDiagnostics};
use hyperlattice::{Point3, Real};
use libfuzzer_sys::fuzz_target;

/// Compare grid diagnostics and extrema with the aligned unit-ball fixture.
#[path = "../../tests/support/sampled_metaball.rs"]
mod sampled_metaball;
use sampled_metaball::assert_unit_ball;

use csgrs_fuzz::{
    assert_mesh_rows,
    input::{decode_real, real},
};

/// Verify the sign and finiteness partitions and the three indices per emitted triangle.
fn assert_diagnostics_consistent(diagnostics: &MetaballDiagnostics) {
    assert_eq!(
        diagnostics.sample_count,
        diagnostics.finite_sample_count + diagnostics.non_finite_sample_count
    );
    assert_eq!(
        diagnostics.sample_count,
        diagnostics.negative_sample_count
            + diagnostics.zero_sample_count
            + diagnostics.positive_sample_count
    );
    assert_eq!(diagnostics.surface_nets_index_count % 3, 0);
    assert_eq!(
        diagnostics.surface_nets_index_count / 3,
        diagnostics.emitted_triangle_count + diagnostics.skipped_non_finite_triangle_count
    );
}

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 4 {
        return;
    }

    let mut idx = 0usize;
    let ball_count = (bytes[idx % bytes.len()] as usize % 5) + 1;
    idx += 1;
    let resolution = (bytes[idx % bytes.len()] as usize % 8) + 2;
    idx += 1;

    let mut balls = Vec::with_capacity(ball_count);
    for _ in 0..ball_count {
        let center = Point3::new(
            decode_real(bytes, &mut idx, 100.0),
            decode_real(bytes, &mut idx, 100.0),
            decode_real(bytes, &mut idx, 100.0),
        );
        let radius = decode_real(bytes, &mut idx, 100.0);
        balls.push(MetaBall::new(center, radius));
    }
    if bytes[idx % bytes.len()] & 1 == 1 {
        balls.push(MetaBall::new(
            Point3::new(Real::zero(), Real::zero(), Real::zero()),
            real(1.0e-25),
        ));
    }

    let iso_value = decode_real(bytes, &mut idx, 100.0);
    let padding = decode_real(bytes, &mut idx, 100.0);
    let unit_fixture = resolution == 3
        && balls.len() == 1
        && balls[0].radius == Real::one()
        && iso_value == Real::one()
        && padding == Real::zero();
    let result = csgrs::solid::metaballs_with_context(
        &balls,
        (resolution, resolution, resolution),
        iso_value,
        padding,
        csgrs::GeometryContext::STRICT,
        csgrs::solid::SampleOptions::with_diagnostics(),
    );

    let outcome = match result {
        Ok(outcome) => outcome,
        Err(error) if unit_fixture => panic!("single unit ball must complete: {error}"),
        Err(_) => return,
    };
    let certainty = outcome.certainty;
    let csgrs::solid::SampledMesh { mesh, diagnostics } = outcome.value;
    let diagnostics = diagnostics.expect("requested diagnostics must be returned");
    if unit_fixture {
        assert_unit_ball(&balls[0].center, &mesh, &diagnostics);
    }
    assert_eq!(certainty, csgrs::GeometryCertainty::Certified);
    assert!(mesh.construction_evidence().source_sampled());
    assert_mesh_rows(&mesh);
    let n = resolution as u32 + 2;
    assert_eq!(diagnostics.resolution, (n, n, n));
    assert_eq!(diagnostics.ball_count, balls.len());
    assert_eq!(diagnostics.sample_count, (resolution + 2).pow(3));
    assert_eq!(diagnostics.surface_nets_vertex_count, mesh.positions.len());
    assert_eq!(diagnostics.skipped_non_finite_triangle_count, 0);
    assert_eq!(diagnostics.degenerate_triangle_count, 0);
    assert_diagnostics_consistent(&diagnostics);
    assert_eq!(diagnostics.emitted_triangle_count, mesh.triangles.len());
});
