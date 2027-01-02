//! Compare cold physical seam decisions with ordinary angular comparisons.

#![cfg(feature = "dispatch-trace")]

/// Shared exact input labels and reference identity.
mod common;

use common::*;
use hyperlattice::Point3;
use hyperspatial::*;
use std::sync::Arc;

/// Check that the ordinary path stays unchanged, and neither policy runs
/// a terminal approximation before trying the certified easting bound.
#[test]
fn strip_proof_precedes_approximation() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        // The second pass reuses scalar facts from the first exact seam.
        let seam_events = if policy == PredicatePolicy::STRICT {
            328
        } else {
            263
        };
        for (seam, steps, dispatch, predicates) in [(false, 6, 20, 2), (true, 8, seam_events, 5)] {
            let mut setup = context();
            let surface = Arc::new(Ellipsoid::wgs84(&mut setup).unwrap());
            let mut parameters =
                MercatorParameters::greenwich(LongitudePolicy::RejectOutsidePrincipal);
            parameters.scale = Real::pi() * Real::pi() * Real::e();
            parameters.false_easting = Length::metres(100.into());
            let width = Real::from(6_378_137) * &parameters.scale * Real::pi();
            let chart =
                SphericalMercator::new(surface, reference(), parameters, &mut setup).unwrap();
            let x = if seam {
                Real::from(100) - width
            } else {
                Real::from(100)
            };
            let coords = Point3::new(x, 0.into(), 0.into());
            let mut ctx = Context::new(policy, Limits::default());
            hyperreal::dispatch_trace::reset();
            let recording = hyperreal::dispatch_trace::recording_scope();
            let projected = chart.position(coords, input(), &mut ctx).unwrap();
            drop(recording);

            let snapshot = hyperreal::dispatch_trace::snapshot_trace();
            let trace = snapshot.correlation_summary();
            assert_eq!(
                snapshot.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                2
            );
            assert_eq!(
                snapshot.path_count("hyperlimit", "compare_reals", "difference-sign-cascade"),
                u64::from(seam)
            );
            assert_eq!(
                snapshot.path_count("hyperlimit", "resolve_real_sign_direct", "unknown"),
                u64::from(seam)
            );
            assert_eq!(projected.receipt().certainty(), Certainty::Exact);
            assert_eq!(ctx.steps_used(), steps);
            assert_eq!(trace.dispatch_events, dispatch);
            assert_eq!(trace.predicate_events, predicates);
            assert_eq!(trace.approximation_events, 0);
        }
    }
}
