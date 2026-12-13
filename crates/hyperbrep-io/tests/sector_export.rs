//! STEP acceptance and attributed refusals for torus and frustum sectors.

/// Independent sector measures, membership probes and exchange checks.
#[path = "support/sector_export.rs"]
mod acceptance;

/// Exchange the encodable sectors, locate the nonrational band refusal and reuse the context.
#[test]
fn analytic_sectors_report_exchange_blockers_then_recover() {
    acceptance::failures_and_recovery();
}
