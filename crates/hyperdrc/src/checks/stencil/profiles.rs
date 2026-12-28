//! Source order, local uncertainty and native stencil decisions across report limits.

use super::*;
use crate::geometry::{circle_region, regions_to_profile};
use crate::scalar::scalar;

/// A native unit disk with finite mathematical coordinates outside binary64.
fn remote() -> PcbRegion {
    PcbRegion::new(
        circle_region(&[scalar("1e400"), Scalar::zero()], &Scalar::one()).unwrap(),
        None,
    )
}

/// Assert a warning on the named profile, with one report shape.
fn warning(hit: &Violation, check: &str, index: usize) {
    assert_eq!(hit.check(), check, "{hit:?}");
    assert_eq!(hit.severity(), Severity::Warning);
    assert_eq!(hit.island_index(), Some(index));
    assert_eq!(hit.polygons().len(), 1);
}

/// Two elongated apertures around a compact native disk, in retained source order.
fn mixed() -> PcbRegion {
    let pad = |x| polygon_to_profile(rect_polygon([x, 0.], [2., 0.5], 0.), None);
    regions_to_profile(&[&pad(-4.), &remote(), &pad(4.)], None).unwrap()
}

/// The remote disk passes the ratio gate. Its projection is unnecessary.
#[test]
fn stencil_native_area_ratio() {
    let paste = mixed();
    let v = stencil_area_ratio_readiness("P", &paste, &1.into(), &scalar("0.3"), &0.into());
    assert_eq!(v.len(), 2, "{v:?}");
    for (hit, i) in v.iter().zip([0, 2]) {
        warning(hit, "stencil-area-ratio-readiness", i);
        assert_eq!(hit.polygons()[0].area, 1.);
    }
}

/// The remote disk's aspect ratio is one even without a finite report.
#[test]
fn stencil_native_aspect() {
    let v = paste_aperture_aspect_ratio_readiness("P", &mixed(), &2.into(), &0.into());
    assert_eq!(v.len(), 2, "{v:?}");
    for (hit, i) in v.iter().zip([0, 2]) {
        warning(hit, "paste-aperture-aspect-ratio-readiness", i);
    }
}

/// Require a failed marker or metric between two independent warnings.
fn retained(v: &[Violation], check: &str) {
    assert_eq!(v.len(), 3, "{v:?}");
    assert_eq!(v[0].check(), check);
    uncertainty(&v[1..2]);
    assert_eq!(v[2].check(), check);
}

/// A required but impossible report blocks only the middle disk.
#[test]
fn stencil_local_area_projection() {
    let v = stencil_area_ratio_readiness("P", &mixed(), &1.into(), &1.into(), &0.into());
    retained(&v, "stencil-area-ratio-readiness");
    assert_eq!(v[1].layers(), ["P"]);
    assert_eq!(v[2].island_index(), Some(2));
}

/// Equality at an unresolved area gate cannot suppress either neighbor.
#[test]
fn stencil_local_aspect_gate() {
    let paste = polygons_to_profile(
        [-4., 0., 4.]
            .map(|x| rect_polygon([x, 0.], [if x == 0. { 1. } else { 2. }, 1.], 0.))
            .to_vec(),
        None,
    );
    let v = paste_aperture_aspect_ratio_readiness(
        "P",
        &paste,
        &1.into(),
        &(Scalar::one() + unknown_zero()),
    );
    retained(&v, "paste-aperture-aspect-ratio-readiness");
}

/// One eligible copper profile has full coverage and the remote aperture has none.
#[test]
fn stencil_native_window() {
    let (paste, copper) = pads();
    let paste = regions_to_profile(&[&remote(), &paste], None).unwrap();
    let v = thermal_pad_paste_windowpane_readiness(
        "P",
        &paste,
        "C",
        &copper,
        &scalar("0.25"),
        &scalar("0.9"),
        &0.into(),
    );
    assert_eq!(v.len(), 1, "{v:?}");
    warning(&v[0], "thermal-pad-paste-windowpane-readiness", 0);
}

/// An unresolved copper size affects only that windowpane review.
#[test]
fn stencil_local_window_gate() {
    let copper = polygons_to_profile(
        [-4., 0., 4.]
            .map(|x| rect_polygon([x, 0.], [if x == 0. { 1. } else { 2. }, 1.], 0.))
            .to_vec(),
        None,
    );
    let v = thermal_pad_paste_windowpane_readiness(
        "P",
        &copper,
        "C",
        &copper,
        &(Scalar::one() + unknown_zero()),
        &scalar("0.9"),
        &0.into(),
    );
    retained(&v, "thermal-pad-paste-windowpane-readiness");
    assert_eq!(v[1].layers(), ["P", "C"]);
}

/// No opening cannot support a warning about a single aperture.
#[test]
fn stencil_empty_is_not_a_window() {
    let (_, copper) = pads();
    assert!(
        thermal_pad_paste_windowpane_readiness(
            "P",
            &crate::geometry::empty_profile(None),
            "C",
            &copper,
            &0.into(),
            &(-1).into(),
            &0.into()
        )
        .is_empty()
    );
}

/// Remote copper and paste are unrelated to the two local pads.
#[test]
fn stencil_native_tombstone() {
    let (paste, copper) = pads();
    let copper = regions_to_profile(&[&copper, &remote()], None).unwrap();
    let v = tombstone_paste_imbalance_readiness(
        "P",
        &paste,
        "C",
        &copper,
        &2.into(),
        &scalar("0.25"),
        &0.into(),
    );
    assert_eq!(v.len(), 1, "{v:?}");
    assert_eq!(v[0].check(), "tombstone-paste-imbalance-readiness");
    assert_eq!(v[0].polygons().len(), 2);
}

/// Two close pairs remain reportable across one unresolved center distance.
#[test]
fn stencil_local_tombstone_gap() {
    let pad = |x| rect_polygon([x, 0.], [0.5, 0.5], 0.);
    let copper = polygons_to_profile([0., 1., 3., 4.].map(pad).to_vec(), None);
    let paste = polygons_to_profile(vec![pad(0.), pad(3.)], None);
    let v = tombstone_paste_imbalance_readiness(
        "P",
        &paste,
        "C",
        &copper,
        &(Scalar::from(2) + unknown_zero()),
        &scalar("0.25"),
        &0.into(),
    );
    retained(&v, "tombstone-paste-imbalance-readiness");
    assert_eq!(v[0].island_index(), Some(0));
    assert_eq!(v[2].island_index(), Some(2));
}

/// An unprojectable paste component does not touch the local via.
#[test]
fn stencil_native_via() {
    let source = board([0.into(), 0.into()], vec![]);
    let (paste, _) = pads();
    let paste = regions_to_profile(&[&paste, &remote()], None).unwrap();
    let v = paste_via_exposure_readiness("P", &paste, &source, &[], &0.into());
    assert_eq!(v.len(), 1, "{v:?}");
    assert_eq!(v[0].check(), "paste-via-exposure-readiness");
    assert_eq!(v[0].locations(), [[0., 0.]]);
    assert!(v[0].message().unwrap().contains("copper"));
}

/// A distant via needs no opening projection or report anchor.
#[test]
fn stencil_native_remote_opening() {
    let mut source = board([scalar("1e400"), 0.into()], vec![]);
    source.copper[0].region = remote();
    assert!(exposure(&source).is_empty());
}

/// Fail a middle anchor without clearing completed exposure findings.
#[test]
fn stencil_local_via_marker() {
    let mut source = board([0.into(), 0.into()], vec![]);
    source.copper = vec![source.copper[0].clone(); 3];
    source.copper[1].location[0] = scalar("1e400");
    let v = exposure(&source);
    retained(&v, "paste-via-exposure-readiness");
    assert_eq!(v[1].layers(), ["F.Paste", "F.Cu"]);
}

/// Reject an unresolved first match for one net and continue with the next.
#[test]
fn stencil_local_via_match() {
    let mut source = board(
        [0.into(), 0.into()],
        vec![drill([Scalar::one() + unknown_zero(), 0.into()], 1.into())],
    );
    source.copper = vec![source.copper[0].clone(); 3];
    source.copper[0].net = None;
    source.copper[2].net = None;
    retained(&exposure(&source), "paste-via-exposure-readiness");
}

/// Retained sample counts and duplicate indices survive a warm native cache.
/// Both circles pass a native area gate above their inscribed polygon area.
#[test]
fn stencil_authored_profiles_keep_order_and_samples() {
    let paste = polygons_to_profile(
        vec![
            circle_polygon([0., 0.], 1., 17),
            circle_polygon([0., 0.], 1., 32),
        ],
        None,
    );
    assert_eq!(paste.exact_component_regions().unwrap().len(), 1);
    let hits = stencil_area_ratio_readiness("P", &paste, &1.into(), &1.into(), &scalar("3.13"));
    assert_eq!(hits.len(), 2);
    for (index, n) in [18, 33].into_iter().enumerate() {
        warning(&hits[index], "stencil-area-ratio-readiness", index);
        assert_eq!(hits[index].polygons()[0].exterior.len(), n);
    }
}

/// Cached report rings cannot change cold profile identity or hide a denial.
/// A replacement must discard both the cached components and old report.
#[test]
fn stencil_native_cache_and_replacement() {
    let mut source = PcbRegion::new(
        circle_region(&[0.into(), 0.into()], &1.into()).unwrap(),
        None,
    );
    let run = |layer: &PcbRegion| {
        stencil_area_ratio_readiness("P", layer, &1.into(), &1.into(), &0.into())
    };
    let cold = run(&source);
    warning(&cold[0], "stencil-area-ratio-readiness", 0);
    assert!(source.views.finite_projection.get().is_none());
    let view = source.try_to_multipolygon().unwrap();
    let expected = serde_json::to_value(cold).unwrap();
    assert_eq!(expected, serde_json::to_value(run(&source)).unwrap());
    assert_eq!(view.0.len(), 1);
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            assert!(source.native_profiles().is_err());
            uncertainty(&run(&source));
        },
    );
    assert!(denied.result.is_err());
    assert_eq!(expected, serde_json::to_value(run(&source)).unwrap());
    source.replace_native(hypercurve::CurveRegion2::empty());
    assert!(run(&source).is_empty());
}

/// The contact area gate precedes any projection of a distant native overlap.
#[test]
fn stencil_native_via_filters_before_projection() {
    let mut source = board([scalar("1e400"), 0.into()], vec![]);
    source.copper[0].region = remote();
    let paste = source.copper[0].region.clone();
    let run = |limit| paste_via_exposure_readiness("P", &paste, &source, &[], &Scalar::from(limit));
    assert!(run(4).is_empty());
    uncertainty(&run(3));
}

/// Shared denial blocks all five checks, including disabled and empty inputs.
/// Independent fresh calls must recover their clear results.
#[test]
fn stencil_empty_denial_and_retry() {
    let empty = crate::geometry::empty_profile(None);
    let board = board([0.into(), 0.into()], vec![]);
    let zero = Scalar::zero();
    let run = || {
        [
            stencil_area_ratio_readiness("P", &empty, &zero, &zero, &zero),
            paste_aperture_aspect_ratio_readiness("P", &empty, &zero, &zero),
            thermal_pad_paste_windowpane_readiness("P", &empty, "C", &empty, &zero, &zero, &zero),
            tombstone_paste_imbalance_readiness("P", &empty, "C", &empty, &zero, &zero, &zero),
            paste_via_exposure_readiness("P", &empty, &board, &[], &zero),
        ]
    };
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for hits in run() {
                uncertainty(&hits);
            }
        },
    );
    assert!(denied.result.is_err());
    assert!(run().iter().all(Vec::is_empty));
}

/// An earlier warning must not obscure the later blocking receipt.
#[test]
fn stencil_mixed_coverage_is_uncertain() {
    let mut hits = Vec::new();
    let result = crate::ReadinessRunner::new([crate::Check::StencilAreaRatioReadiness])
        .run(&mut hits, |_, sink| {
            sink.extend(stencil_area_ratio_readiness(
                "P",
                &mixed(),
                &1.into(),
                &1.into(),
                &0.into(),
            ));
            Ok::<_, std::convert::Infallible>(crate::CheckRunDisposition::Executed)
        })
        .unwrap();
    retained(&hits, "stencil-area-ratio-readiness");
    assert_eq!(
        result.checks[0].status,
        crate::CheckExecutionStatus::Uncertain
    );
    assert_eq!(result.checks[0].finding_count, 3);
    assert_eq!(result.checks[0].reason.as_deref(), hits[1].message());
    assert_eq!(result.blocking_count(), 1);
}
