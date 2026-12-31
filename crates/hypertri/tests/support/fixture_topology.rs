//! Exact incidence expectations for the five-site triangulation fixtures.

use hypertri::{Constraint, DelaunayComplex, Triangle, cdt::ConstrainedTriangulation};

/// A site strictly inside a rectangle excludes both corner diagonals.
/// Require one triangle from each boundary edge to the fifth site.
/// The four supplied indices must follow the perimeter in either direction.
#[track_caller]
pub(crate) fn assert_fan(triangles: &[Triangle], ring: [usize; 4]) {
    assert_eq!(triangles.len(), 4);
    for i in 0..4 {
        let a = ring[i];
        let b = ring[(i + 1) % 4];
        assert!(
            triangles
                .iter()
                .any(|face| face.contains(&a) && face.contains(&b) && face.contains(&4)),
            "missing fan triangle {a}, {b}, 4 in {triangles:?}"
        );
    }
}

/// Both diagonals split at site four, even when the upper row lies below the base.
#[track_caller]
pub(crate) fn assert_crossing(mesh: &ConstrainedTriangulation) {
    assert_eq!(mesh.points().len(), 5);
    assert_eq!(
        mesh.constraints(),
        [Constraint::new(0, 1), Constraint::new(2, 3)]
    );
    assert_fan(mesh.triangles(), [0, 3, 1, 2]);
    assert_eq!(mesh.constraint_edges().len(), 4);
    for endpoint in 0..4 {
        assert!(
            mesh.constraint_edges()
                .iter()
                .any(|edge| (edge.from == endpoint && edge.to == 4)
                    || (edge.from == 4 && edge.to == endpoint)),
            "missing protected segment to {endpoint}"
        );
    }
}

/// Fixtures have an axis tetrahedron and a fifth site inside its open sphere.
/// The three cells through the origin always occur. The cell opposite
/// the origin also occurs exactly when the site is inside the tetrahedron.
/// Each expected cell must occur once, irrespective of winding or cell order.
#[track_caller]
pub(crate) fn assert_tetrahedra(complex: &DelaunayComplex, interior: bool) {
    assert_eq!(complex.dimension(), 3);
    assert_eq!(complex.points().len(), 5);
    assert_eq!(complex.cells().len(), if interior { 4 } else { 3 });
    for omitted in usize::from(!interior)..4 {
        assert!(
            complex.cells().iter().any(|cell| {
                cell.indices().len() == 4
                    && (0..5).all(|index| index == omitted || cell.indices().contains(&index))
            }),
            "missing tetrahedron opposite site {omitted}"
        );
    }
}
