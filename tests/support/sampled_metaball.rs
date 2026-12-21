//! Independent exact expectations for the bordered, zero-padding unit metaball at iso one.

use csgrs::solid::MetaballDiagnostics;
use hyperlattice::{Point3, Real};

/// On the bordered 5³ grid the center value is −1. One step h = 101/100
/// away the normalized value is (h²−1)/(h²+1) = 201/20201. A crossing
/// lies h·20201/20402 from the center. Each coordinate of a cell mean
/// averages one such displacement and two zeros.
pub(crate) fn assert_unit_ball(
    center: &Point3,
    mesh: &hypermesh::TriangleMesh,
    report: &MetaballDiagnostics,
) {
    assert_eq!(
        (
            report.negative_sample_count,
            report.zero_sample_count,
            report.positive_sample_count
        ),
        (1, 0, 124)
    );
    assert_eq!((mesh.positions.len(), mesh.triangles.len()), (8, 12));
    assert!(mesh.has_paired_indexed_edges().unwrap());
    let offset = (Real::from(20201) / Real::from(60600)).unwrap();
    for x in [-1, 1] {
        for y in [-1, 1] {
            for z in [-1, 1] {
                assert!(mesh.positions.contains(&Point3::new(
                    &center.x + Real::from(x) * &offset,
                    &center.y + Real::from(y) * &offset,
                    &center.z + Real::from(z) * &offset,
                )));
            }
        }
    }
    let expected = Real::from(4) * &offset * &offset * &offset;
    for triangle in mesh.triangles.iter() {
        let [a, b, c] = triangle.indices().map(|i| mesh.positions[i].to_vector());
        assert_eq!(
            (&a - center.to_vector()).dot(&(&b - &a).cross(&(&c - &a))),
            expected
        );
    }
}
