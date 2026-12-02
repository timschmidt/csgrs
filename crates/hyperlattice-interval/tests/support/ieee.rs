//! IEEE qualification for Cartesian conformance tests.

#[path = "../../../hyperinterval/tests/support/float_target.rs"]
mod float_target;
use hyperlattice_interval::hyperinterval::{F32Enclosure, F64Enclosure};

/// Require both widths on the published targets. A workspace consumer may also
/// enable a scalar opt-in directly, in which case exercise that backend too.
pub fn qualified() -> bool {
    let supported = F32Enclosure::backend_supported();
    assert_eq!(F64Enclosure::backend_supported(), supported);
    assert!(
        supported || !float_target::required(),
        "missing qualified IEEE backend"
    );
    supported
}
