//! Archive admission and geometric replay of chords constructed from supporting-line intersections.

/// Fixtures that mutate graph definitions and exercise the native loader.
#[path = "support/supporting_line_archive.rs"]
mod support;

/// Check the exact archive record limit, reject degenerate supports and malformed coordinates, and retry the original chord.
#[test]
fn supporting_line_archive_limits_and_forgery_recover() {
    support::supporting_line_archive_limits_and_forgery_recover();
}

/// Rebuild up to eight nested intersections at their deduplicated record budgets and compare the selected endpoint.
#[test]
fn nested_supporting_line_archives_replay_with_record_limits() {
    support::nested_supporting_line_archives_replay_with_record_limits();
}
