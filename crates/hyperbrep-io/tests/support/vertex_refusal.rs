//! Check source attribution when advanced STEP export declines a Cartesian coordinate.

use hyperbrep::{EntityKind, SolidRef};
use hyperbrep_io::step::{WriteError, WriteErrorKind};

/// Resolve the reported vertex in the first selected solid and verify that an
/// incident edge belongs to its shell. At least one Cartesian component must
/// lack an exact rational normal form accepted by the writer.
pub(super) fn check(error: &WriteError, solid: SolidRef<'_>) {
    assert!(
        matches!(error.kind, WriteErrorKind::NonRational),
        "{error:?}"
    );
    assert_eq!(error.body, Some(0));
    let Some((EntityKind::Vertex, index)) = error.entity else {
        panic!("{error:?}")
    };
    let vertex = solid.model().vertices().nth(index).unwrap();
    assert!(vertex.edges().any(|edge| {
        edge.uses()
            .any(|u| u.wire().face().shell() == solid.outer())
    }));
    let point = vertex.point().try_coordinates().unwrap();
    assert!(
        [&point.x, &point.y, &point.z]
            .iter()
            .any(|v| v.exact_rational_normal_form().is_none())
    );
}
