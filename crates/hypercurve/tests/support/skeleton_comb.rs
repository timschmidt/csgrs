//! Orthogonal comb from the Hypercurve resource atlas.

/// Return the counterclockwise vertices of a comb with width-two columns
/// and gaps. The floor of gap i lies at y = i + 1, counting from the left.
/// Callers use 1 through 127 gaps, so all integer coordinates fit in i32.
pub(crate) fn comb_vertices(teeth: i32) -> Vec<(i32, i32)> {
    let width = 4 * teeth + 2;
    let height = 4 * teeth + 4;
    let mut points = vec![(0, 0), (width, 0), (width, height)];
    for tooth in (0..teeth).rev() {
        let right = 4 * tooth + 4;
        let left = 4 * tooth + 2;
        let depth = tooth + 1;
        points.extend([
            (right, height),
            (right, depth),
            (left, depth),
            (left, height),
        ]);
    }
    points.push((0, height));
    points
}
