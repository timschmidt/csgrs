//! Native model replay for fixtures that require byte-for-byte round trips.

use hyperbrep::{ArchiveLimits, Model, RawModel};

/// Revalidate under default admission limits and require deterministic
/// encoding. The caller must check the intended geometry separately.
#[track_caller]
pub(super) fn decode(text: &str) -> Model {
    let model = RawModel::from_json(text, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.to_json().unwrap(), text);
    model
}
