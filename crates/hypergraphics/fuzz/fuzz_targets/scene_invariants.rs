//! Exact scene operations across pairs of Hyperreal representations.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: SceneInput) -> ()`")]
#![no_main]

use arbitrary::Arbitrary;
use hypergraphics::{
    Certainty, Color3, ExactCamera, ExactMesh, ExactVertex, Point2, Point3, PredicatePolicy,
    Primitive, ScreenPoint, TriangleOrientation, TriangulationContext, Viewport, axes_mesh,
    grid_mesh, polygon_surface_mesh,
};
use hyperreal::{Rational, Real, StructuralKind};
use libfuzzer_sys::fuzz_target;

/// Select exact translations, render attributes and camera inputs for one replay.
#[derive(Arbitrary, Debug)]
struct SceneInput {
    /// Select the X translation modulo the eight structural representatives.
    representation_x: u8,
    /// Select the Y translation independently of X.
    representation_y: u8,
    /// Raw binary32 bit patterns for testing rejection of nonfinite channels.
    raw_color: [u32; 3],
    /// RGB bytes scaled to the unit interval for valid scene construction.
    display_color: [u8; 3],
    /// Allow the 512-bit terminal on the initial query and camera and polygon operations.
    approximate_policy: bool,
    /// Nonzero values probe missing triangle rows in the single-triangle mesh.
    triangle_index: u8,
    /// Select which of the three triangle vertices to raise to unit height.
    mutated_vertex: u8,
    /// Bound the generated grid to at most seven steps on each side.
    grid_half_steps: u8,
    /// Pixel width minus one, admitting only positive widths.
    viewport_width: u16,
    /// Pixel height minus one, admitting only positive heights.
    viewport_height: u16,
    /// Horizontal coordinate of the screen-space ground pick.
    screen_x: i16,
    /// Vertical coordinate of the screen-space ground pick.
    screen_y: i16,
}

fuzz_target!(|input: SceneInput| {
    let values = representative_values();
    let tx = &values[usize::from(input.representation_x) % values.len()];
    let ty = &values[usize::from(input.representation_y) % values.len()];

    let raw_color = input.raw_color.map(f32::from_bits);
    assert_eq!(
        Color3::new(raw_color[0], raw_color[1], raw_color[2]).is_ok(),
        raw_color.iter().all(|channel| channel.is_finite())
    );
    let color = Color3::new(
        f32::from(input.display_color[0]) / 255.0,
        f32::from(input.display_color[1]) / 255.0,
        f32::from(input.display_color[2]) / 255.0,
    )
    .expect("finite color");
    let policy = if input.approximate_policy {
        PredicatePolicy::APPROXIMATE_512
    } else {
        PredicatePolicy::STRICT
    };

    let a = Point3::new(tx.clone(), ty.clone(), Real::zero());
    let b = Point3::new(tx + Real::one(), ty.clone(), Real::zero());
    let c = Point3::new(tx.clone(), ty + Real::one(), Real::zero());
    let query = Point3::new(tx.clone(), ty.clone(), Real::one());
    let mut mesh = ExactMesh::new(
        Primitive::Triangles,
        vec![
            ExactVertex::new(a, color),
            ExactVertex::new(b, color),
            ExactVertex::new(c, color),
        ],
    );
    assert_eq!(mesh.triangle_count(), 1);
    let first = mesh
        .triangle_orientation_against(0, &query, policy)
        .expect("triangle index");
    // Translation cancels. In the triangle's local frame the query is (0, 0, 1).
    assert!(matches!(
        first,
        TriangleOrientation::Negative(Certainty::Exact | Certainty::Filtered)
    ));
    assert_eq!(
        mesh.triangle_orientation_against(0, &query, policy)
            .expect("cached triangle"),
        first
    );
    if input.triangle_index != 0 {
        assert!(
            mesh.triangle_orientation_against(usize::from(input.triangle_index), &query, policy,)
                .is_err()
        );
    }
    assert_eq!(mesh.to_render_vertices64().expect("finite values").len(), 3);
    assert_eq!(mesh.to_xyz_rgb_f64().expect("finite values").len(), 18);

    let mutated_vertex = usize::from(input.mutated_vertex) % 3;
    mesh.vertices_mut()[mutated_vertex].position.z = Real::one();
    let after = mesh
        .triangle_orientation_against(0, &query, PredicatePolicy::STRICT)
        .expect("cache invalidated");
    // Raising A puts it exactly at the query. Raising B or C keeps the query above A.
    match mutated_vertex {
        0 => assert!(matches!(
            after,
            TriangleOrientation::Coplanar(Certainty::Exact | Certainty::Filtered)
        )),
        _ => assert!(matches!(
            after,
            TriangleOrientation::Negative(Certainty::Exact | Certainty::Filtered)
        )),
    }

    assert_eq!(
        axes_mesh(tx.clone(), ty.clone())
            .expect("exact axis values")
            .vertex_count(),
        6
    );
    let half_steps = u32::from(input.grid_half_steps % 8);
    assert_eq!(
        grid_mesh(half_steps, tx.clone(), color)
            .expect("small grid")
            .vertex_count(),
        usize::try_from((u64::from(half_steps) * 2 + 1) * 4).unwrap()
    );

    let width = f64::from(input.viewport_width) + 1.0;
    let height = f64::from(input.viewport_height) + 1.0;
    let viewport = Viewport::new(0.0, 0.0, width, height).expect("positive viewport");
    let projection = ExactCamera::default()
        .projection64(viewport, policy)
        .expect("default projection");
    let screen = ScreenPoint::new(f64::from(input.screen_x), f64::from(input.screen_y))
        .expect("finite screen point");
    if let Some(point) = hypergraphics::camera::unproject_to_z0(&projection, viewport, screen)
        .expect("conditioned unprojection")
    {
        let coordinates = point.to_array();
        assert!(coordinates.iter().all(|coordinate| coordinate.is_finite()));
        assert_eq!(coordinates[2], 0.0);
    }

    let polygon = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(Real::from(2), Real::zero()),
        Point2::new(Real::from(2), Real::from(2)),
        Point2::new(Real::zero(), Real::from(2)),
    ];
    let context = TriangulationContext::new(policy);
    let triangulated = polygon_surface_mesh(&context, &polygon, &[], Real::zero(), color)
        .expect("valid rectangle")
        .into_value();
    assert_eq!(triangulated.triangle_count(), 2);
});

/// Build finite translations and verify that the scalar layer still assigns each
/// representative to the structural family the generator intends to exercise.
fn representative_values() -> Vec<Real> {
    let pi_squared = &Real::pi() * &Real::pi();
    let values = vec![
        Real::new(Rational::fraction(3, 2).expect("valid rational")),
        Real::pi(),
        Real::e(),
        Real::new(Rational::new(2)).sqrt().expect("positive"),
        Real::new(Rational::new(3)).ln().expect("positive"),
        Real::new(Rational::fraction(1, 5).expect("valid rational")).sin_pi(),
        pi_squared * Real::e(),
        Real::new(Rational::one()).sin(),
    ];
    assert_eq!(
        values
            .iter()
            .map(|value| value.detailed_facts().symbolic.kind)
            .collect::<Vec<_>>(),
        vec![
            StructuralKind::ExactRational,
            StructuralKind::PiLike,
            StructuralKind::ExpLike,
            StructuralKind::SqrtLike,
            StructuralKind::LogLike,
            StructuralKind::TrigExact,
            StructuralKind::ProductConstant,
            StructuralKind::ComputableOpaque,
        ]
    );
    values
}
