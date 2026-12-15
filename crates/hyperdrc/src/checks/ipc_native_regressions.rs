//! Native center and tolerance decisions, transactional annotation and readiness failures.

use super::board::{apply_ipc356_nets, ipc356_coverage};
use crate::ipc356::Ipc356Point;
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::scalar::scalar;
use crate::{PcbRegion, Scalar, Violation};

/// Place an unnamed circular pad on the X axis without converting its center to binary64.
fn copper(x: Scalar) -> CopperFeature {
    let location = [x, Scalar::zero()];
    CopperFeature {
        layer: "F.Cu".into(),
        net: None,
        kind: CopperKind::Pad,
        region: PcbRegion::new(
            crate::geometry::circle_region(&location, &Scalar::one()).unwrap(),
            None,
        ),
        location,
    }
}

/// Create an unnamed plated hole with the supplied native diameter.
fn drill(x: Scalar, diameter: Scalar) -> DrillFeature {
    DrillFeature {
        location: [x, Scalar::zero()],
        diameter,
        plated: true,
        net: None,
    }
}

/// Keep feature order and omit outlines so only center predicates matter.
fn board(copper: Vec<CopperFeature>, drills: Vec<DrillFeature>) -> BoardModel {
    BoardModel {
        source: "native IPC fixture".into(),
        copper,
        drills,
        board_outline: None,
        panel_features: None,
    }
}

/// Place one TP1 record on the X axis without inferring side or mask hints.
fn point(x: Scalar, net: &str, diameter: Option<Scalar>) -> Ipc356Point {
    Ipc356Point {
        net: net.into(),
        reference: Some("TP1".into()),
        pin: None,
        location: [x, Scalar::zero()],
        diameter,
        access_side: None,
        feature_type: None,
        soldermask: None,
    }
}

/// Retain the trigonometric identity and require an independently unresolved zero.
fn unknown_zero() -> Scalar {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one())
}

/// Require one explicit refusal with no ordinary warning in its place.
fn uncertain(findings: &[Violation]) {
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].check, "geometry-uncertainty", "{findings:?}");
}

/// Snapshot all names and drill sizes that annotation can change.
type BoardMetadata = (Vec<Option<String>>, Vec<(Option<String>, Scalar)>);

/// Clone the mutable fields in board order for rollback and precedence assertions.
fn metadata(board: &BoardModel) -> BoardMetadata {
    (
        board
            .copper
            .iter()
            .map(|feature| feature.net.clone())
            .collect(),
        board
            .drills
            .iter()
            .map(|drill| (drill.net.clone(), drill.diameter.clone()))
            .collect(),
    )
}

/// Match a pad beyond binary64 range without requesting a report marker.
#[test]
fn annotation_matches_unprojectable_copper_centers() {
    let mut board = board(vec![copper(scalar("1e400"))], vec![]);
    let points = [point(scalar("1e400"), "HUGE", None)];
    apply_ipc356_nets(&mut board, &points, &scalar("0.1")).unwrap();
    assert_eq!(board.copper[0].net.as_deref(), Some("HUGE"));
}

/// Recover both a name and diameter at an unprojectable drill center.
#[test]
fn annotation_matches_unprojectable_drill_centers() {
    let mut board = board(vec![], vec![drill(scalar("1e400"), Scalar::zero())]);
    let points = [point(scalar("1e400"), "HUGE", Some(scalar("0.4")))];
    apply_ipc356_nets(&mut board, &points, &scalar("0.1")).unwrap();
    assert_eq!(board.drills[0].net.as_deref(), Some("HUGE"));
    assert_eq!(board.drills[0].diameter, scalar("0.4"));
}

/// Use a native radius even when its display conversion would overflow.
#[test]
fn annotation_accepts_native_tolerance_without_finite_projection() {
    let mut board = board(vec![copper(0.into())], vec![]);
    apply_ipc356_nets(
        &mut board,
        &[point(1.into(), "WIDE", None)],
        &scalar("1e400"),
    )
    .unwrap();
    assert_eq!(board.copper[0].net.as_deref(), Some("WIDE"));
}

/// Roll back the first successful point when a later match is undecidable.
#[test]
fn unresolved_later_match_cannot_publish_earlier_annotations() {
    let mut board = board(
        vec![copper(0.into()), copper(10.into())],
        vec![drill(0.into(), Scalar::zero())],
    );
    let original = metadata(&board);
    let points = [
        point(0.into(), "FIRST", Some(scalar("0.4"))),
        point(Scalar::from(11) + unknown_zero(), "UNKNOWN", None),
    ];
    let error = apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap_err();
    assert_eq!(error.source.as_deref(), Some(board.source.as_str()));
    assert_eq!(metadata(&board), original);
}

/// Withhold all names when a nearby drill cannot be certified empty.
#[test]
fn unresolved_missing_diameter_cannot_publish_net_annotation() {
    let mut board = board(
        vec![copper(0.into())],
        vec![drill(0.into(), unknown_zero())],
    );
    let original = metadata(&board);
    apply_ipc356_nets(
        &mut board,
        &[point(0.into(), "NET", Some(scalar("0.4")))],
        &Scalar::one(),
    )
    .unwrap_err();
    assert_eq!(metadata(&board), original);
}

/// Reject a negative replacement and preserve names and sizes together.
#[test]
fn invalid_sidecar_diameter_cannot_enter_board_metadata() {
    let mut board = board(
        vec![copper(0.into())],
        vec![drill(0.into(), Scalar::zero())],
    );
    let original = metadata(&board);
    apply_ipc356_nets(
        &mut board,
        &[point(0.into(), "NET", Some((-1).into()))],
        &Scalar::one(),
    )
    .unwrap_err();
    assert_eq!(metadata(&board), original);
}

/// Check rollback under zero work and successful retry outside the exhausted scope.
#[test]
fn exhausted_annotation_leaves_metadata_unchanged() {
    let mut board = board(
        vec![copper(0.into())],
        vec![drill(0.into(), Scalar::zero())],
    );
    let original = metadata(&board);
    let result = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            apply_ipc356_nets(
                &mut board,
                &[point(0.into(), "NET", Some(scalar("0.4")))],
                &Scalar::one(),
            )
            .unwrap_err();
            assert_eq!(metadata(&board), original);
        },
    );
    assert!(result.result.is_err());
    apply_ipc356_nets(
        &mut board,
        &[point(0.into(), "NET", Some(scalar("0.4")))],
        &Scalar::one(),
    )
    .unwrap();
    assert_eq!(board.copper[0].net.as_deref(), Some("NET"));
    assert_eq!(board.drills[0].diameter, scalar("0.4"));
}

/// Keep an unknown radius comparison separate from certified absence.
#[test]
fn coverage_unresolved_match_is_not_a_definite_missing_feature() {
    let board = board(vec![copper(0.into())], vec![]);
    uncertain(&ipc356_coverage(
        &board,
        &[point(Scalar::one() + unknown_zero(), "NET", None)],
        &Scalar::one(),
    ));
}

/// Fail explicitly when a missing site cannot be marked for display.
#[test]
fn coverage_unprojectable_missing_point_remains_a_required_failure() {
    let board = board(vec![], vec![]);
    uncertain(&ipc356_coverage(
        &board,
        &[point(scalar("1e400"), "NET", None)],
        &Scalar::one(),
    ));
}

/// Successful coverage beyond display range requires no marker.
#[test]
fn coverage_matches_unprojectable_native_centers() {
    let board = board(vec![copper(scalar("1e400"))], vec![]);
    assert!(
        ipc356_coverage(
            &board,
            &[point(scalar("1e400"), "NET", None)],
            &Scalar::one()
        )
        .is_empty()
    );
}

/// Decide coverage even when the search radius exceeds display range.
#[test]
fn coverage_accepts_native_tolerance_without_finite_projection() {
    let board = board(vec![copper(0.into())], vec![]);
    assert!(ipc356_coverage(&board, &[point(1.into(), "NET", None)], &scalar("1e400")).is_empty());
}

/// Check shared budget denial before the empty-input shortcut.
#[test]
fn coverage_rejects_exhausted_work_before_an_empty_fast_path() {
    let board = board(vec![], vec![]);
    let result = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            uncertain(&ipc356_coverage(&board, &[], &Scalar::one()));
        },
    );
    assert!(result.result.is_err());
}

/// Accept the closed boundary and reject an excess below binary64 resolution.
#[test]
fn exact_matching_boundary_and_nearby_distinct_point_are_preserved() {
    let board = board(vec![copper(0.into())], vec![]);
    assert!(ipc356_coverage(&board, &[point(1.into(), "AT", None)], &Scalar::one()).is_empty());
    let findings = ipc356_coverage(
        &board,
        &[point(scalar("1.0000000000000001"), "BEYOND", None)],
        &Scalar::one(),
    );
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "ipc356-coverage");
}

/// Preserve authored fields and let the first eligible record fill each gap.
#[test]
fn annotation_preserves_existing_values_and_first_matching_record() {
    let mut board = board(
        vec![copper(0.into()), copper(0.into())],
        vec![
            drill(0.into(), Scalar::zero()),
            drill(0.into(), scalar("0.3")),
        ],
    );
    board.copper[0].net = Some("AUTHORED".into());
    board.drills[1].net = Some("AUTHORED".into());
    let points = [
        point(0.into(), "FIRST", Some(scalar("0.4"))),
        point(0.into(), "LATER", Some(scalar("0.5"))),
    ];
    apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap();
    assert_eq!(
        metadata(&board),
        (
            vec![Some("AUTHORED".into()), Some("FIRST".into())],
            vec![
                (Some("FIRST".into()), scalar("0.4")),
                (Some("AUTHORED".into()), scalar("0.3"))
            ]
        )
    );
}

/// Skip undecidable predicates when no board field needs a replacement.
#[test]
fn complete_metadata_does_not_require_irrelevant_match_certificates() {
    let mut board = board(vec![copper(0.into())], vec![drill(0.into(), Scalar::one())]);
    board.copper[0].net = Some("AUTHORED".into());
    board.drills[0].net = Some("AUTHORED".into());
    let before = metadata(&board);
    let points = [point(
        Scalar::one() + unknown_zero(),
        "UNKNOWN",
        Some(2.into()),
    )];
    apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap();
    assert_eq!(metadata(&board), before);
}

/// A distant replacement cannot make a local unknown diameter relevant.
#[test]
fn unresolved_missing_diameter_is_irrelevant_without_a_nearby_replacement() {
    let mut board = board(vec![], vec![drill(0.into(), unknown_zero())]);
    let original_diameter = board.drills[0].diameter.clone();
    let points = [
        point(0.into(), "NEAR", None),
        point(10.into(), "FAR", Some(1.into())),
    ];
    apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap();
    assert_eq!(board.drills[0].net.as_deref(), Some("NEAR"));
    assert_eq!(board.drills[0].diameter, original_diameter);
}

/// Refuse to publish names if the replacement diameter sign is unknown.
#[test]
fn unresolved_supplied_diameter_leaves_all_metadata_unchanged() {
    let mut board = board(
        vec![copper(0.into())],
        vec![drill(0.into(), Scalar::zero())],
    );
    let before = metadata(&board);
    let points = [point(0.into(), "NET", Some(unknown_zero()))];
    apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap_err();
    assert_eq!(metadata(&board), before);
}

/// A zero replacement leaves the size open but reserves its supplied net.
#[test]
fn zero_sidecar_diameter_keeps_a_later_diameter_eligible() {
    let mut board = board(vec![], vec![drill(0.into(), Scalar::zero())]);
    let points = [
        point(0.into(), "FIRST", Some(0.into())),
        point(0.into(), "SECOND", Some(scalar("0.4"))),
    ];
    apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap();
    assert_eq!(board.drills[0].net.as_deref(), Some("FIRST"));
    assert_eq!(board.drills[0].diameter, scalar("0.4"));
}

/// Let a certified match settle coverage regardless of candidate order.
#[test]
fn certified_coverage_match_dominates_an_unresolved_alternative() {
    let uncertain = copper(Scalar::one() + unknown_zero());
    let certain = copper(0.into());
    for copper in [
        vec![uncertain.clone(), certain.clone()],
        vec![certain, uncertain],
    ] {
        assert!(
            ipc356_coverage(
                &board(copper, vec![]),
                &[point(0.into(), "NET", None)],
                &Scalar::one()
            )
            .is_empty()
        );
    }
}

/// Even coincidence is outside a negative match radius.
#[test]
fn negative_match_tolerance_does_not_match_coincident_centers() {
    let mut board = board(
        vec![copper(0.into())],
        vec![drill(0.into(), Scalar::zero())],
    );
    let before = metadata(&board);
    let points = [point(0.into(), "NET", Some(1.into()))];
    apply_ipc356_nets(&mut board, &points, &scalar("-0.1")).unwrap();
    assert_eq!(metadata(&board), before);
    let findings = ipc356_coverage(&board, &points, &scalar("-0.1"));
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "ipc356-coverage");
}

/// Require the same STRICT refusal and rollback inside a preview scope.
#[test]
fn surrounding_preview_cannot_change_annotation_or_coverage_policy() {
    let mut board = board(vec![copper(0.into())], vec![]);
    let points = [point(Scalar::one() + unknown_zero(), "NET", None)];
    let original = metadata(&board);
    let direct = apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap_err();
    let preview = hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
        let error = apply_ipc356_nets(&mut board, &points, &Scalar::one()).unwrap_err();
        uncertain(&ipc356_coverage(&board, &points, &Scalar::one()));
        error
    })
    .certified()
    .unwrap();
    assert_eq!(direct, preview);
    assert_eq!(metadata(&board), original);
}

/// Propagate board attribution and a blocking uncertain disposition through the runner.
#[test]
fn unresolved_coverage_becomes_a_blocking_readiness_receipt() {
    let board = board(vec![copper(0.into())], vec![]);
    let points = [point(Scalar::one() + unknown_zero(), "NET", None)];
    let mut findings = Vec::new();
    let coverage = crate::ReadinessRunner::new([crate::Check::Ipc356Coverage])
        .run(&mut findings, |_, sink| {
            sink.extend(ipc356_coverage(&board, &points, &Scalar::one()));
            Ok::<_, std::convert::Infallible>(crate::CheckRunDisposition::Executed)
        })
        .unwrap();
    assert_eq!(
        coverage.checks[0].status,
        crate::CheckExecutionStatus::Uncertain
    );
    assert_eq!(coverage.blocking_count(), 1);
    assert_eq!(findings[0].layers, [board.source]);
}

/// Keep the typed drill error and suppress report output after failed annotation.
#[test]
fn cli_retains_annotation_error_and_does_not_emit_a_report_summary() {
    use clap::Parser;
    let root = std::env::temp_dir().join(format!(
        "hyperdrc-ipc-annotation-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos(),
    ));
    std::fs::create_dir(&root).unwrap();
    let board_path = root.join("board.kicad_pcb");
    let ipc_path = root.join("board.ipc");
    let summary_path = root.join("summary.json");
    std::fs::write(
        &board_path,
        "(kicad_pcb (via (at 0 0) (size 1) (drill 0) (layers F.Cu B.Cu)))",
    )
    .unwrap();
    std::fs::write(&ipc_path, "327 /NET TP1 1 X0.0Y0.0D-1.0\n").unwrap();
    let cli = crate::cli::Cli::parse_from([
        "hyperdrc",
        "--kicad-pcb",
        board_path.to_str().unwrap(),
        "--ipc356",
        ipc_path.to_str().unwrap(),
        "--check",
        "ipc356-coverage",
        "--summary-file",
        summary_path.to_str().unwrap(),
    ]);
    let error = crate::app::run(cli).unwrap_err();
    let uncertainty = error
        .downcast_ref::<crate::PcbGeometryUncertainty>()
        .unwrap();
    assert_eq!(uncertainty.operation, "drill-radius");
    assert_eq!(uncertainty.source.as_deref(), board_path.to_str());
    assert!(uncertainty.detail.contains("negative drill diameter"));
    assert!(!summary_path.exists());
    std::fs::remove_dir_all(root).unwrap();
}

/// An unnamed point can supply a diameter, never an invented net or
/// a reservation preventing a later named point from annotating the board.
#[test]
fn blank_records_do_not_claim_a_net() {
    let mut b = board(
        vec![copper(0.into())],
        vec![drill(0.into(), Scalar::zero())],
    );
    let points = [
        point(0.into(), "  ", Some(scalar("0.3"))),
        point(0.into(), "SIG", Some(scalar("0.9"))),
    ];
    apply_ipc356_nets(&mut b, &points, &Scalar::zero()).unwrap();
    assert_eq!(b.copper[0].net.as_deref(), Some("SIG"));
    assert_eq!(b.drills[0].net.as_deref(), Some("SIG"));
    assert_eq!(b.drills[0].diameter, scalar("0.3"));
}

/// A failed marker on one record cannot erase independent missing
/// copper or drill mismatches on either side in source order.
#[test]
fn ipc_neighboring_failures_are_local() {
    let xs = [0.into(), scalar("1e400"), 2.into()];
    let board = board(
        vec![],
        xs.iter().map(|x| drill(x.clone(), 1.into())).collect(),
    );
    let points = xs
        .into_iter()
        .zip(["A", "B", "C"])
        .map(|(x, name)| point(x, name, Some(2.into())))
        .collect::<Vec<_>>();
    for (check, hits) in [
        (
            "ipc356-coverage",
            ipc356_coverage(&board, &points, &0.into()),
        ),
        (
            "ipc356-drill-diameter",
            super::ipc356_drill_diameter(&board, &points, &0.into()),
        ),
    ] {
        assert_eq!(hits.len(), 3, "{hits:?}");
        uncertain(&hits[1..2]);
        assert_eq!(hits[1].layers, [board.source.as_str()]);
        for (i, net, x) in [(0, "A", 0.), (2, "C", 2.)] {
            assert_eq!(hits[i].check, check);
            assert_eq!(hits[i].layers, [net]);
            assert_eq!(hits[i].locations[0], [x, 0.]);
        }
    }
}

/// A refusal on a candidate at the radius leaves another missing point reportable.
#[test]
fn ipc_neighboring_refusal_is_local() {
    let b = board(vec![copper(0.into())], vec![]);
    let points = [
        point(Scalar::one() + unknown_zero(), "A", None),
        point(3.into(), "B", None),
    ];
    let hits = ipc356_coverage(&b, &points, &Scalar::one());
    assert_eq!(hits.len(), 2, "{hits:?}");
    uncertain(&hits[..1]);
    assert_eq!(hits[1].layers, ["B"]);
    assert_eq!(hits[1].check, "ipc356-coverage");
}
