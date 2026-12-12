//! Indexed triangle assertions shared by the topology and representation fixtures.

/// Check the flat triple count, source index bounds and three distinct indices per face.
pub(crate) fn assert_triangle_indices(
    indices: &[usize],
    vertex_count: usize,
    expected_triangles: usize,
) {
    assert_eq!(
        indices.len(),
        expected_triangles * 3,
        "triangle index count"
    );
    for triangle in indices.as_chunks::<3>().0 {
        assert!(triangle.iter().all(|&index| index < vertex_count));
        assert_ne!(triangle[0], triangle[1]);
        assert_ne!(triangle[1], triangle[2]);
        assert_ne!(triangle[2], triangle[0]);
    }
}

/// A successful empty result cannot triangulate a six-vertex simple polygon.
#[cfg(test)]
#[test]
#[should_panic(expected = "triangle index count")]
fn rejects_an_empty_triangulation_of_a_nonempty_polygon() {
    assert_triangle_indices(&[], 6, 4);
}
