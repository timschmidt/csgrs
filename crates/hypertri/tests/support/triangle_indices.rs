//! Indexed triangle assertions shared by the topology and representation fixtures.

/// Check the flat triple count, source bounds and three distinct indices per face.
/// These small fixtures also exclude repeated faces in either orientation.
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
    let triangles = indices.as_chunks::<3>().0;
    for (i, triangle) in triangles.iter().enumerate() {
        assert!(triangle.iter().all(|&index| index < vertex_count));
        assert_ne!(triangle[0], triangle[1]);
        assert_ne!(triangle[1], triangle[2]);
        assert_ne!(triangle[2], triangle[0]);
        assert!(
            !triangles[..i]
                .iter()
                .any(|earlier| triangle.iter().all(|v| earlier.contains(v))),
            "repeated triangle {triangle:?}"
        );
    }
}

/// A successful empty result cannot triangulate a six-vertex simple polygon.
#[cfg(test)]
#[test]
#[should_panic(expected = "triangle index count")]
fn rejects_an_empty_triangulation_of_a_nonempty_polygon() {
    assert_triangle_indices(&[], 6, 4);
}

/// Reversing one face cannot substitute for the missing half of the square.
#[cfg(test)]
#[test]
#[should_panic(expected = "repeated triangle")]
fn rejects_repeated_face_with_reversed_winding() {
    assert_triangle_indices(&[0, 1, 2, 2, 1, 0], 4, 2);
}
