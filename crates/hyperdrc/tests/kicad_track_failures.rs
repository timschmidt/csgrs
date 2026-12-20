//! Malformed track source cannot be published as a successful board.
use hypercurve::RegionPointLocation;
use hyperdrc::Scalar;
use hyperdrc::kicad::{BoardModel, TrackLoadError, TrackLoadFailure, load_kicad_pcb};

/// Load a temporary front-copper segment and remove its file even on a parse error.
fn board(fields: &str) -> anyhow::Result<BoardModel> {
    let fixture = tempfile::tempdir().unwrap();
    let path = fixture.path().join("hyperdrc-track-failure.kicad_pcb");
    std::fs::write(
        &path,
        format!("(kicad_pcb (net 1 signal) (segment (layer F.Cu) (net 1) {fields}))"),
    )
    .unwrap();
    let result = load_kicad_pcb(&path);
    fixture.close().unwrap();
    result
}

/// Require the first segment to fail with the same typed cause under STRICT, preview and STRICT again.
fn invalid_source(fields: &str, expected: TrackLoadFailure) {
    for policy in [
        hyperlimit::PredicatePolicy::STRICT,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
        hyperlimit::PredicatePolicy::STRICT,
    ] {
        let result = hypercurve::evaluate_under(policy, || board(fields)).into_unverified();
        let error = result.expect_err("invalid source must not publish a board");
        let track = error
            .downcast_ref::<TrackLoadError>()
            .expect("typed track source error");
        assert_eq!(track.segment_index, 0);
        assert_eq!(track.failure, expected, "{fields}");
        assert!(format!("{error:#}").contains("failed to load tracks from"));
    }
}

/// Generate a documented one-segment regression for the specified source
/// text and typed failure. Every case runs across both policy transitions.
macro_rules! malformed {
    (#[doc = $description:literal] $name:ident, $fields:literal, $failure:expr) => {
        #[doc = $description]
        #[test]
        fn $name() {
            invalid_source($fields, $failure);
        }
    };
}
malformed!(
    /// Report the absent start field by name.
    start_missing,
    " (end 12 20) (width 2)",
    TrackLoadFailure::MissingField { field: "start" }
);
malformed!(
    /// Distinguish an empty start list from an absent field.
    start_empty,
    "(start) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidArity {
        field: "start",
        expected: 2,
        actual: 0
    }
);
malformed!(
    /// Identify the nonnumeric start X coordinate at value index zero.
    start_bad,
    "(start bad 20) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "start",
        value_index: 0
    }
);
malformed!(
    /// Reject a trailing value beyond the expected start arity.
    start_extra,
    "(start 10 20 30) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidArity {
        field: "start",
        expected: 2,
        actual: 3
    }
);
malformed!(
    /// Reject a second start field even when both values agree.
    start_duplicate,
    "(start 10 20) (start 10 20) (end 12 20) (width 2)",
    TrackLoadFailure::DuplicateField { field: "start" }
);
malformed!(
    /// Reject a nested list in place of the start X coordinate.
    start_nested,
    "(start (value 10) 20) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "start",
        value_index: 0
    }
);
malformed!(
    /// Reject NaN in the start X coordinate during source parsing.
    start_nan,
    "(start NaN 20) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "start",
        value_index: 0
    }
);
malformed!(
    /// Reject an infinite start X coordinate before geometry construction.
    start_infinity,
    "(start inf 20) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "start",
        value_index: 0
    }
);
malformed!(
    /// Report the arity of a start point missing its second coordinate.
    start_short,
    "(start 10) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidArity {
        field: "start",
        expected: 2,
        actual: 1
    }
);
malformed!(
    /// Attribute a malformed start Y coordinate to value index one.
    start_bad_y,
    "(start 10 bad) (end 12 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "start",
        value_index: 1
    }
);
malformed!(
    /// Report the absent end field by name.
    end_missing,
    "(start 10 20)  (width 2)",
    TrackLoadFailure::MissingField { field: "end" }
);
malformed!(
    /// Distinguish an empty end list from an absent field.
    end_empty,
    "(start 10 20) (end) (width 2)",
    TrackLoadFailure::InvalidArity {
        field: "end",
        expected: 2,
        actual: 0
    }
);
malformed!(
    /// Identify the nonnumeric end X coordinate at value index zero.
    end_bad,
    "(start 10 20) (end bad 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "end",
        value_index: 0
    }
);
malformed!(
    /// Reject a trailing value beyond the expected end arity.
    end_extra,
    "(start 10 20) (end 10 20 30) (width 2)",
    TrackLoadFailure::InvalidArity {
        field: "end",
        expected: 2,
        actual: 3
    }
);
malformed!(
    /// Reject a second end field even when both values agree.
    end_duplicate,
    "(start 10 20) (end 12 20) (end 12 20) (width 2)",
    TrackLoadFailure::DuplicateField { field: "end" }
);
malformed!(
    /// Reject a nested list in place of the end X coordinate.
    end_nested,
    "(start 10 20) (end (value 10) 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "end",
        value_index: 0
    }
);
malformed!(
    /// Reject NaN in the end X coordinate during source parsing.
    end_nan,
    "(start 10 20) (end NaN 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "end",
        value_index: 0
    }
);
malformed!(
    /// Reject an infinite end X coordinate before geometry construction.
    end_infinity,
    "(start 10 20) (end inf 20) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "end",
        value_index: 0
    }
);
malformed!(
    /// Report the arity of a end point missing its second coordinate.
    end_short,
    "(start 10 20) (end 10) (width 2)",
    TrackLoadFailure::InvalidArity {
        field: "end",
        expected: 2,
        actual: 1
    }
);
malformed!(
    /// Attribute a malformed end Y coordinate to value index one.
    end_bad_y,
    "(start 10 20) (end 10 bad) (width 2)",
    TrackLoadFailure::InvalidNumber {
        field: "end",
        value_index: 1
    }
);
malformed!(
    /// Report the absent width field by name.
    width_missing,
    "(start 10 20) (end 12 20) ",
    TrackLoadFailure::MissingField { field: "width" }
);
malformed!(
    /// Distinguish an empty width list from an absent field.
    width_empty,
    "(start 10 20) (end 12 20) (width)",
    TrackLoadFailure::InvalidArity {
        field: "width",
        expected: 1,
        actual: 0
    }
);
malformed!(
    /// Identify the nonnumeric width at value index zero.
    width_bad,
    "(start 10 20) (end 12 20) (width bad)",
    TrackLoadFailure::InvalidNumber {
        field: "width",
        value_index: 0
    }
);
malformed!(
    /// Reject a trailing value beyond the expected width arity.
    width_extra,
    "(start 10 20) (end 12 20) (width 2 3)",
    TrackLoadFailure::InvalidArity {
        field: "width",
        expected: 1,
        actual: 2
    }
);
malformed!(
    /// Reject a second width field even when both values agree.
    width_duplicate,
    "(start 10 20) (end 12 20) (width 2) (width 2)",
    TrackLoadFailure::DuplicateField { field: "width" }
);
malformed!(
    /// Reject a nested list in place of the width.
    width_nested,
    "(start 10 20) (end 12 20) (width (value 10))",
    TrackLoadFailure::InvalidNumber {
        field: "width",
        value_index: 0
    }
);
malformed!(
    /// Reject NaN in the width during source parsing.
    width_nan,
    "(start 10 20) (end 12 20) (width NaN)",
    TrackLoadFailure::InvalidNumber {
        field: "width",
        value_index: 0
    }
);
malformed!(
    /// Reject an infinite width before geometry construction.
    width_infinity,
    "(start 10 20) (end 12 20) (width inf)",
    TrackLoadFailure::InvalidNumber {
        field: "width",
        value_index: 0
    }
);
malformed!(
    /// Reject a negative stroke width before constructing copper.
    width_negative,
    "(start 10 20) (end 12 20) (width -1)",
    TrackLoadFailure::NegativeWidth
);
malformed!(
    /// Detect a negative width even when binary64 conversion would yield zero.
    width_negative_subrange,
    "(start 10 20) (end 12 20) (width -1e-400)",
    TrackLoadFailure::NegativeWidth
);
malformed!(
    /// A zero width still requires an end point.
    zero_width_missing_end,
    "(start 10 20) (width 0)",
    TrackLoadFailure::MissingField { field: "end" }
);
malformed!(
    /// Validate the first start coordinate before omitting a zero-width segment.
    zero_width_invalid_start,
    "(start bad 20) (end 12 20) (width 0)",
    TrackLoadFailure::InvalidNumber {
        field: "start",
        value_index: 0
    }
);

/// Verify the layer, net, midpoint and two membership controls through both aggregations.
#[test]
fn valid_source_controls_preserve_metadata_and_known_membership() {
    let model = board("(start 10 20) (end 12 20) (width 2)").unwrap();
    assert_eq!(model.copper.len(), 1);
    let feature = &model.copper[0];
    assert_eq!(feature.layer, "F.Cu");
    assert_eq!(feature.net.as_deref(), Some("signal"));
    assert_eq!(feature.location, [Scalar::from(11), Scalar::from(20)]);
    // Both the exact rectangle and the intended round stroke contain this
    // central point and exclude this distant point. This is not full fidelity.
    for region in [
        feature.region.clone(),
        model.all_copper().unwrap(),
        model.copper_layers(&[]).unwrap().pop().unwrap().1,
    ] {
        assert_eq!(
            region.classify_xy(11.into(), 20.into()),
            Ok(RegionPointLocation::Inside)
        );
        assert_eq!(
            region.classify_xy(1000.into(), 1000.into()),
            Ok(RegionPointLocation::Outside)
        );
        assert!(region.try_into_native().is_ok());
    }
}

/// Validated zero-width segments contribute no material even outside the finite coordinate range.
#[test]
fn validated_zero_width_is_empty_even_when_coordinates_exceed_binary64() {
    for fields in [
        "(start 10 20) (end 12 20) (width 0)",
        "(start 1e400 0) (end 1e400 2) (width 0)",
    ] {
        let model = board(fields).unwrap();
        assert!(model.copper.is_empty());
        assert_eq!(model.all_copper().unwrap().try_is_empty(), Ok(true));
    }
}

/// Force root isolation to exhaust a zero-work scope and verify the blocker reason.
fn deny_refinement() {
    let polynomial = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-36, 1368, -11034, 31728, -38280, 16620]
            .into_iter()
            .map(Scalar::from)
            .collect(),
    )
    .unwrap();
    assert!(matches!(polynomial.isolate_unit_interval_roots(),
        Err(hypercurve::ExactCurveError::Blocked(blocker))
        if blocker.reason()==hypercurve::UncertaintyReason::BudgetExhausted));
}

/// Check the escaped load error and work counters before retrying in a fresh scope.
#[test]
fn exhausted_source_load_cannot_escape_as_a_board_and_later_load_recovers() {
    let mut escaped = None;
    let denied = hypercurve::evaluate_with_budget(
        hyperlimit::PredicatePolicy::STRICT,
        hypercurve::WorkBudget::ZERO,
        || {
            deny_refinement();
            escaped = Some(board("(start 10 20) (end 12 20) (width 2)"));
        },
    );
    assert!(denied.result.is_err());
    let error = escaped
        .unwrap()
        .expect_err("exhausted load cannot escape as a board");
    let track = error
        .downcast_ref::<TrackLoadError>()
        .expect("typed budget failure survives scope exit");
    let TrackLoadFailure::BudgetExceeded(budget) = track.failure else {
        panic!("{track:?}")
    };
    assert_eq!(budget.limit(), 0);
    assert_eq!(budget.used(), 0);
    assert_eq!(budget.requested(), 1);
    assert!(std::error::Error::source(track).is_some());
    let retried = board("(start 10 20) (end 12 20) (width 2)").unwrap();
    assert_eq!(
        retried.copper[0].region.classify_xy(11.into(), 20.into()),
        Ok(RegionPointLocation::Inside)
    );
}

/// Positive widths and distinct endpoints that collapse or overflow must block the board load.
#[test]
fn positive_source_that_the_finite_adapter_cannot_construct_is_an_error() {
    for fields in [
        "(start 0 0) (end 2 0) (width 1e-400)",
        "(start 0 0) (end 1e-200 0) (width 2)",
        "(start 1e400 0) (end 1e400 2) (width 2)",
        "(start -1e308 0) (end 1e308 0) (width 2)",
        "(start 0 0) (end 2 0) (width 1e400)",
        "(start 100000000000000000000 0) (end 100000000000000000001 0) (width 2)",
    ] {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
            hyperlimit::PredicatePolicy::STRICT,
        ] {
            let result = hypercurve::evaluate_under(policy, || board(fields)).into_unverified();
            let error = result.expect_err("positive source must not disappear as empty geometry");
            let track = error
                .downcast_ref::<TrackLoadError>()
                .expect("typed adapter failure");
            assert!(
                matches!(
                    track.failure,
                    TrackLoadFailure::UnsupportedGeometry { .. } | TrackLoadFailure::Geometry(_)
                ),
                "{track:?}"
            );
        }
    }
}

/// Attribute a missing width to segment index one and discard the valid prefix.
#[test]
fn second_segment_failure_does_not_publish_the_valid_prefix() {
    let error = board("(start 10 20) (end 12 20) (width 2)) (segment (start 0 0) (end 2 0)")
        .expect_err("valid prefix must not escape as a complete board");
    let track = error.downcast_ref::<TrackLoadError>().unwrap();
    assert_eq!(track.segment_index, 1);
    assert_eq!(
        track.failure,
        TrackLoadFailure::MissingField { field: "width" }
    );
}

/// Even with findings allowed, require exit code one, no report and a one-based source diagnostic.
#[test]
fn cli_preserves_source_diagnostic_and_cannot_allow_a_failed_load() {
    let fixture = tempfile::tempdir().unwrap();
    let path = fixture.path().join("hyperdrc-track-cli.kicad_pcb");
    std::fs::write(
        &path,
        "(kicad_pcb (segment (start 10 20) (end 12 20) (width 2)) (segment (start 0 0) (end 2 0)))",
    )
    .unwrap();
    let result = std::process::Command::new(env!("CARGO_BIN_EXE_hyperdrc"))
        .args(["--kicad-pcb"])
        .arg(&path)
        .args([
            "--check",
            "copper-net-intent",
            "--format",
            "json",
            "--allow-findings",
        ])
        .output()
        .unwrap();
    fixture.close().unwrap();
    assert_eq!(result.status.code(), Some(1));
    assert!(
        result.stdout.is_empty(),
        "no success report for a partial board"
    );
    let diagnostic = String::from_utf8(result.stderr).unwrap();
    assert!(diagnostic.contains(&path.display().to_string()));
    assert!(
        diagnostic.contains("KiCad segment 2: missing width"),
        "{diagnostic}"
    );
}

/// Check exact disk bounds, area and three radial classifications across policies and decimal spellings.
#[test]
fn coincident_tracks_are_exact_disks_including_decimal_source_precision() {
    for (fields, center, radius) in [
        ("(start 1 2) (end 1 2) (width 2)", ["1", "2"], "1"),
        ("(start 3.0000 4.00) (end 3 4) (width 2)", ["3", "4"], "1"),
        (
            "(start 9007199254740992.1 -0.00000000000000000000001) (end 9007199254740992.1 -0.00000000000000000000001) (width 0.20000000000000000000004)",
            ["9007199254740992.1", "-0.00000000000000000000001"],
            "0.10000000000000000000002",
        ),
    ] {
        let center = center.map(|value| value.parse::<Scalar>().unwrap());
        let radius = radius.parse::<Scalar>().unwrap();
        let expected_area = Scalar::pi() * &radius * &radius;
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
            hyperlimit::PredicatePolicy::STRICT,
        ] {
            let outcome = hypercurve::evaluate_under(policy, || {
                let model = board(fields).unwrap();
                assert_eq!(model.copper.len(), 1);
                let feature = &model.copper[0];
                assert_eq!(feature.location, center);
                assert_eq!(feature.layer, "F.Cu");
                assert_eq!(feature.net.as_deref(), Some("signal"));
                let region = &feature.region;
                assert_eq!(
                    hyperlimit::compare_reals(
                        &region.try_area().unwrap(),
                        &expected_area,
                        hyperlimit::PredicatePolicy::STRICT
                    )
                    .value(),
                    Some(std::cmp::Ordering::Equal)
                );
                assert_eq!(
                    region.classify_xy(center[0].clone(), center[1].clone()),
                    Ok(RegionPointLocation::Inside)
                );
                assert_eq!(
                    region.classify_xy(&center[0] + &radius, center[1].clone()),
                    Ok(RegionPointLocation::Boundary)
                );
                assert_eq!(
                    region.classify_xy(&center[0] + &radius * Scalar::from(2), center[1].clone()),
                    Ok(RegionPointLocation::Outside)
                );
                let native = region.clone().try_into_native().unwrap();
                let bounds = native.bounds().unwrap().unwrap();
                assert_eq!(bounds.min_x(), &(&center[0] - &radius));
                assert_eq!(bounds.max_x(), &(&center[0] + &radius));
                assert_eq!(
                    hyperlimit::compare_reals(
                        &native.filled_area().unwrap().unwrap(),
                        &expected_area,
                        hyperlimit::PredicatePolicy::STRICT
                    )
                    .value(),
                    Some(std::cmp::Ordering::Equal)
                );
            });
            assert!(outcome.certified().is_some());
        }
    }
}

/// Translation and reversal preserve the exact decimal width. The diagonal
/// uses a 3-4-5 direction, so its half-width displacement is (-0.044, 0.033).
#[test]
fn admitted_decimal_tracks_keep_the_source_rectangle() {
    let q = |n| (Scalar::from(n) / Scalar::from(1000)).unwrap();
    for (fields, bounds, area, boundary) in [
        (
            "(start 0 1) (end 2 1) (width 0.11)",
            [0, 945, 2000, 1055],
            220,
            [1000, 1055],
        ),
        (
            "(start 2 1) (end 0 1) (width 0.11)",
            [0, 945, 2000, 1055],
            220,
            [1000, 945],
        ),
        (
            "(start 0 0) (end 3 4) (width 0.11)",
            [-44, -33, 3044, 4033],
            550,
            [1456, 2033],
        ),
    ] {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let model = hypercurve::evaluate_under(policy, || board(fields))
                .certified()
                .unwrap()
                .unwrap();
            for region in [&model.copper[0].region, &model.all_copper().unwrap()] {
                let b = region
                    .clone()
                    .try_into_native()
                    .unwrap()
                    .bounds()
                    .unwrap()
                    .unwrap();
                assert_eq!(
                    [b.min_x(), b.min_y(), b.max_x(), b.max_y()],
                    bounds.map(q).each_ref(),
                    "{fields}"
                );
                assert_eq!(region.try_area().unwrap(), q(area));
                assert_eq!(
                    region.classify_xy(q(boundary[0]), q(boundary[1])),
                    Ok(RegionPointLocation::Boundary)
                );
            }
        }
    }
}

/// A 45-degree stroke of width 11/100 has area 11√2/100 and
/// half-width projections 11√2/400 along both coordinate axes.
#[test]
fn diagonal_track_keeps_irrational_normal_displacement() {
    let root = Scalar::from(2).sqrt().unwrap();
    let area = (&root * Scalar::from(11) / Scalar::from(100)).unwrap();
    let offset = (&area / Scalar::from(4)).unwrap();
    let half = (Scalar::from(1) / Scalar::from(2)).unwrap();
    for policy in [
        hyperlimit::PredicatePolicy::STRICT,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let model = board("(start 0 0) (end 1 1) (width 0.11)").unwrap();
            for region in [&model.copper[0].region, &model.all_copper().unwrap()] {
                assert_eq!(
                    hyperlimit::compare_reals(
                        &region.try_area().unwrap(),
                        &area,
                        hyperlimit::PredicatePolicy::STRICT,
                    )
                    .value(),
                    Some(std::cmp::Ordering::Equal)
                );
                assert_eq!(
                    region.classify_xy(&half - &offset, &half + &offset),
                    Ok(RegionPointLocation::Boundary)
                );
            }
        });
        assert!(outcome.certified().is_some());
    }
}
