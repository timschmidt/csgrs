//! Exercise rule conversion, deck ownership and file behavior through the
//! public HyperDRC API. The fixture board has one 0.1 mm track. These tests
//! inspect what an external rule evaluator receives.

use hyperdrc::Scalar;
use hyperdrc::config::{EffectiveRules, RuleConfig, RuleOverrides, effective_rules};
use hyperdrc::kicad_dru::{
    KicadDruError, ThresholdFailure, merge_rules_into_kicad_dru, rules_to_kicad_dru,
};
use std::sync::{Arc, atomic::AtomicBool};

/// Resolve repository defaults with just the track minimum replaced.
fn rules_with_width(width: Scalar) -> EffectiveRules {
    effective_rules(
        &RuleConfig::default(),
        RuleOverrides {
            min_width: Some(width),
            ..RuleOverrides::default()
        },
    )
}

/// Check the emitted decimal for a direct call and after enclosure preparation.
fn assert_width(width: Scalar, expected: &str) {
    for prepared in [false, true] {
        let rules = rules_with_width(width.clone());
        if prepared {
            let _ = rules.min_width.certified_rational_interval(-256);
        }
        let deck = rules_to_kicad_dru(&rules).unwrap();
        assert!(
            deck.contains(&format!("(constraint track_width (min {expected}mm))")),
            "unexpected deck for {expected}: {deck}"
        );
    }
}

/// Check integer and exact decimal boundaries, ties, carry and the largest minimum.
#[test]
fn exact_thresholds_round_on_the_nanometer_grid() {
    for (source, expected) in [
        ("0.15", "0.15"),
        ("1", "1"),
        ("10", "10"),
        ("0.0000005", "0.000001"),
        ("0.00000149999999999999999999999999", "0.000001"),
        ("0.0000015", "0.000002"),
        ("0.0000025", "0.000003"),
        ("0.12345649999999999999999999999999", "0.123456"),
        ("0.1234565", "0.123457"),
        ("0.1234567", "0.123457"),
        ("0.9999995", "1"),
        ("2147.483647", "2147.483647"),
    ] {
        assert_width(source.parse().unwrap(), expected);
    }
}

/// Check irrational minima and a composite value displaced from a rounding boundary.
#[test]
fn computable_thresholds_require_matching_exact_enclosure_rounding() {
    assert_width(Scalar::pi(), "3.141593");
    assert_width(Scalar::from(2).sqrt().unwrap(), "1.414214");
    assert_width(unresolved_zero() + "0.2".parse::<Scalar>().unwrap(), "0.2");
}

/// Reject both positive sub-grid values and overflows before formatting.
#[test]
fn tiny_or_large_thresholds_cannot_become_a_different_rule() {
    for (tokens, reason) in [
        (
            ["1e-7", "1e-40", "1e-400", "0.0000004999999999999999999999"],
            ThresholdFailure::BelowResolution,
        ),
        (
            ["1e20", "1e400", "2147.483648", "2147.48364700000000000001"],
            ThresholdFailure::OutOfRange,
        ),
    ] {
        for token in tokens {
            let rules = rules_with_width(token.parse().unwrap());
            assert_eq!(
                rules_to_kicad_dru(&rules),
                Err(KicadDruError::Threshold {
                    rule: "hyperdrc-track-width",
                    reason,
                }),
                "{token}"
            );
        }
    }
}

/// Form sin²(e) + cos²(e) − 1 without supplying an identity certificate.
fn unresolved_zero() -> Scalar {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    &sine * &sine + &cosine * &cosine - Scalar::one()
}

/// Force uncertainty at zero and at a half-grid tie with and without finer cached data.
#[test]
fn unresolved_sign_and_rounding_are_errors_with_cold_or_warm_caches() {
    for width in [
        unresolved_zero(),
        unresolved_zero() + "0.1234565".parse::<Scalar>().unwrap(),
    ] {
        for prepared in [false, true] {
            let rules = rules_with_width(width.clone());
            if prepared {
                let _ = rules.min_width.certified_rational_interval(-512);
            }
            assert_eq!(
                rules_to_kicad_dru(&rules),
                Err(KicadDruError::Threshold {
                    rule: "hyperdrc-track-width",
                    reason: ThresholdFailure::Uncertified,
                })
            );
        }
    }
}

/// An attached cancellation request must survive prior evaluation of π.
#[test]
fn final_value_abort_cannot_export_a_zero_minimum() {
    for prepared in [false, true] {
        let mut width = Scalar::pi();
        if prepared {
            let _ = width.certified_rational_interval(-256);
        }
        width.abort(Arc::new(AtomicBool::new(true)));
        assert_eq!(
            rules_to_kicad_dru(&rules_with_width(width)),
            Err(KicadDruError::Threshold {
                rule: "hyperdrc-track-width",
                reason: ThresholdFailure::Aborted,
            })
        );
    }
}

/// Exercise all five inputs, including the two rules that share one clearance.
#[test]
fn every_exported_field_is_checked_and_nonpositive_values_are_omitted() {
    for field in 0..5 {
        for token in ["0", "-0.1", "1e40"] {
            let mut rules = rules_with_width("0.15".parse().unwrap());
            let (target, name) = match field {
                0 => (&mut rules.net_clearance, "hyperdrc-copper-clearance"),
                1 => (&mut rules.min_width, "hyperdrc-track-width"),
                2 => (&mut rules.annular_ring, "hyperdrc-annular-ring"),
                3 => (&mut rules.clearance, "hyperdrc-silk-clearance"),
                _ => (&mut rules.drill_clearance, "hyperdrc-hole-clearance"),
            };
            *target = token.parse().unwrap();
            let result = rules_to_kicad_dru(&rules);
            if token == "1e40" {
                assert_eq!(
                    result,
                    Err(KicadDruError::Threshold {
                        rule: name,
                        reason: ThresholdFailure::OutOfRange,
                    })
                );
            } else {
                let deck = result.unwrap();
                assert!(!deck.contains(name));
                if field == 3 {
                    assert!(!deck.contains("hyperdrc-board-edge-clearance"));
                }
            }
        }
    }
}

/// Require the original denied work category and amount at the export boundary.
#[test]
fn exhausted_shared_budget_prevents_publication() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let outcome = with_budget(WorkBudget::ZERO, || {
        let denied = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert_eq!(
            rules_to_kicad_dru(&rules_with_width(Scalar::one())),
            Err(KicadDruError::BudgetExceeded(denied))
        );
    });
    assert!(outcome.result.is_err());
}

/// Check that new decks use hash comments for the header and rule notes.
#[test]
fn generated_comments_use_kicad_syntax() {
    let deck = rules_to_kicad_dru(&rules_with_width(Scalar::one())).unwrap();
    assert!(!deck.lines().any(|line| line.trim_start().starts_with(';')));
    assert!(deck.contains("# Generated by HyperDRC"));
    assert!(deck.contains("# Minimum copper width"));
}

/// Reconstruct the retained bytes and check the entire generated prefix
/// against a standalone export, preserving the header's original line ending.
fn retained_deck(merged: &str, header: &str, rules: &EffectiveRules) -> String {
    let generated = rules_to_kicad_dru(rules).unwrap();
    let body = generated.strip_prefix("(version 1)\n").unwrap();
    let expected =
        format!("{header}# BEGIN HYPERDRC GENERATED RULES\n{body}# END HYPERDRC GENERATED RULES\n");
    let custom = merged
        .strip_prefix(&expected)
        .expect("defaults must come first");
    format!("{header}{custom}")
}

/// Remove only the reserved rule, preserving adjacent Unicode text and line endings.
#[test]
fn merge_preserves_same_line_rules_and_ignores_comment_parentheses() {
    let rules = rules_with_width(Scalar::one());
    let custom = " (rule \"keep-λ\" (condition \"A.NetName == 'paren()'\") (constraint clearance (min 0.2mm))) # keep ()\r\n";
    let owned = "(rule \"hyperdrc-track-width\"\n # unmatched comment (\n (constraint track_width (min 0.01mm)))";
    let existing = format!("(version 1)\r\n{owned}{custom}");
    let merged = merge_rules_into_kicad_dru(&existing, &rules).unwrap();
    let retained = retained_deck(&merged, "(version 1)\r\n", &rules);
    assert_eq!(retained, format!("(version 1)\r\n{custom}"));
    assert!(!merged.contains("0.01mm"));
    assert_eq!(merged.matches("(rule \"hyperdrc-track-width\"").count(), 1);
    assert_eq!(merge_rules_into_kicad_dru(&merged, &rules).unwrap(), merged);
}

/// Keep unrelated names and literal markers inside quotes through repeated merges.
#[test]
fn merge_keeps_unreserved_names_and_quoted_marker_text() {
    let custom = r##"(version 1)
# an unrelated comment containing ( ) and "
(rule 'hyperdrc-custom' (condition "A.NetName == 'quote\"()'"))
(rule "# BEGIN HYPERDRC GENERATED RULES" (condition "A.NetName == 'a#b'"))
"##;
    let rules = rules_with_width(Scalar::one());
    let merged = merge_rules_into_kicad_dru(custom, &rules).unwrap();
    assert_eq!(retained_deck(&merged, "(version 1)\n", &rules), custom);
    assert_eq!(merge_rules_into_kicad_dru(&merged, &rules).unwrap(), merged);
}

/// Insert one version before headerless content, including empty and comment-only input.
#[test]
fn merge_adds_a_header_and_is_idempotent_even_without_a_final_newline() {
    let rules = rules_with_width(Scalar::one());
    for input in ["", "# just a comment", "(rule \"custom\")", " \n\t"] {
        let merged = merge_rules_into_kicad_dru(input, &rules).unwrap();
        assert!(merged.starts_with("(version 1)\n"));
        assert_eq!(merged.matches("(version 1)").count(), 1);
        assert!(merged.contains(input));
        assert_eq!(merge_rules_into_kicad_dru(&merged, &rules).unwrap(), merged);
    }
}

/// Accept obsolete comments and markers while retaining the project rule outside them.
#[test]
fn merge_migrates_only_known_legacy_comments_and_owned_blocks() {
    let rules = rules_with_width(Scalar::one());
    let custom = "(rule \"custom\" (constraint clearance (min 0.25mm)))\n";
    let old = format!(
        "(version 1)\n; Generated by HyperDRC. Review before merging with project-specific KiCad rules.\n; Units are millimeters.\n; BEGIN HYPERDRC GENERATED RULES\n; owned legacy comment\n(rule \"old-generated\")\n; END HYPERDRC GENERATED RULES\n{custom}"
    );
    let merged = merge_rules_into_kicad_dru(&old, &rules).unwrap();
    assert!(merged.contains(custom));
    assert!(!merged.contains("old-generated"));
    assert!(
        !merged
            .lines()
            .any(|line| line.trim_start().starts_with(';'))
    );
}

/// Reject malformed headers, delimiters, comments, strings and marker nesting.
#[test]
fn malformed_decks_return_errors_instead_of_discarding_custom_rules() {
    let rules = rules_with_width(Scalar::one());
    for input in [
        "(version 2)",
        "(version 1 extra)",
        "(version (1))",
        "(version 1)(version 1)",
        "(rule \"custom\")(version 1)",
        "(version 1))",
        "(rule \"custom\"",
        "(rule \"unterminated)",
        "(rule \"new\nline\")",
        "(rule \"escape\\\nline\")",
        "(version 1)\n; unknown semicolon comment\n",
        "# BEGIN HYPERDRC GENERATED RULES\n(rule \"custom\")",
        "; END HYPERDRC GENERATED RULES\n(rule \"custom\")",
        "# BEGIN HYPERDRC GENERATED RULES\n# BEGIN HYPERDRC GENERATED RULES\n# END HYPERDRC GENERATED RULES\n",
        "# BEGIN HYPERDRC GENERATED RULES\n(version 1)\n# END HYPERDRC GENERATED RULES\n",
        "(rule \"custom\"\n# BEGIN HYPERDRC GENERATED RULES\n)\n# END HYPERDRC GENERATED RULES\n",
        "(version 1) # BEGIN HYPERDRC GENERATED RULES\n# END HYPERDRC GENERATED RULES\n",
    ] {
        assert!(
            matches!(
                merge_rules_into_kicad_dru(input, &rules),
                Err(KicadDruError::InvalidDeck { .. })
            ),
            "accepted malformed deck: {input}"
        );
    }
}

/// Check typed conversion and merge failures before an in-place CLI write.
#[test]
fn cli_conversion_failures_preserve_existing_destination_bytes() {
    use clap::Parser;
    let directory = tempfile::tempdir().unwrap();
    let board = directory.path().join("board.kicad_pcb");
    let destination = directory.path().join("rules.kicad_dru");
    std::fs::write(&board, include_str!("fixtures/rule-export.kicad_pcb")).unwrap();
    for merge in [false, true] {
        for width in ["1e-40", "1e20"] {
            let original = b"(version 1)\n(rule \"keep-destination\")\n";
            std::fs::write(&destination, original).unwrap();
            let mut arguments = vec![
                "hyperdrc",
                "--kicad-pcb",
                board.to_str().unwrap(),
                "--check",
                "drill-spacing",
                "--min-width",
                width,
            ];
            if merge {
                arguments.extend([
                    "--kicad-dru-merge-input",
                    destination.to_str().unwrap(),
                    "--kicad-dru-merge-output",
                    destination.to_str().unwrap(),
                ]);
            } else {
                arguments.extend(["--kicad-dru-output", destination.to_str().unwrap()]);
            }
            let cli = hyperdrc::Cli::try_parse_from(arguments).unwrap();
            let error = hyperdrc::run(cli).unwrap_err();
            assert!(error.downcast_ref::<KicadDruError>().is_some(), "{error:#}");
            assert_eq!(std::fs::read(&destination).unwrap(), original);
        }
    }
    let original = b"(version 1)\n# BEGIN HYPERDRC GENERATED RULES\n(rule \"keep-destination\")\n";
    std::fs::write(&destination, original).unwrap();
    let cli = hyperdrc::Cli::try_parse_from([
        "hyperdrc",
        "--kicad-pcb",
        board.to_str().unwrap(),
        "--check",
        "drill-spacing",
        "--kicad-dru-merge-input",
        destination.to_str().unwrap(),
        "--kicad-dru-merge-output",
        destination.to_str().unwrap(),
    ])
    .unwrap();
    let error = hyperdrc::run(cli).unwrap_err();
    assert!(
        matches!(
            error.downcast_ref::<KicadDruError>(),
            Some(KicadDruError::InvalidDeck { .. })
        ),
        "{error:#}"
    );
    assert_eq!(std::fs::read(&destination).unwrap(), original);
}

/// A set signal takes priority over the exact-rational shortcut, even for an
/// otherwise omitted rule. Clearing it allows the same inputs to be retried.
#[test]
fn cancelled_rational_thresholds_require_a_retry() {
    use std::sync::atomic::Ordering;
    for mut width in [Scalar::one(), Scalar::zero(), Scalar::from(-1)] {
        let signal = Arc::new(AtomicBool::new(true));
        width.abort(signal.clone());
        let rules = rules_with_width(width);
        assert!(matches!(
            rules_to_kicad_dru(&rules),
            Err(KicadDruError::Threshold {
                rule: "hyperdrc-track-width",
                reason: ThresholdFailure::Aborted
            })
        ));
        signal.store(false, Ordering::Relaxed);
        rules_to_kicad_dru(&rules).unwrap();
    }
}

/// Retain the actual denial for callers that walk the standard error chain.
#[test]
fn shared_budget_denial_is_an_error_source() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    use std::error::Error;
    let outcome = with_budget(WorkBudget::ZERO, || {
        let denied = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        let error = rules_to_kicad_dru(&rules_with_width(Scalar::one())).unwrap_err();
        assert_eq!(
            error.source().and_then(|cause| cause.downcast_ref()),
            Some(&denied)
        );
    });
    assert!(outcome.result.is_err());
}

/// KiCad checks the last matching rule first. The 0.1 mm fixture track must
/// still violate the project's 0.25 mm minimum after adding a 0.05 mm default.
#[test]
fn project_constraints_keep_priority_over_generated_warnings() {
    let rules = rules_with_width("0.05".parse().unwrap());
    let project = r#"(rule "project" (severity error) (constraint track_width (min 0.25mm)) (condition "A.Type == 'track'"))"#;
    let other = r#"(rule "custom" (constraint track_width (min 0.5mm)))"#;
    let custom = format!("{other} {project}");
    let generated = rules_to_kicad_dru(&rules).unwrap();
    let legacy = format!(
        "(version 1)\n{custom}\n# BEGIN HYPERDRC GENERATED RULES\n{}# END HYPERDRC GENERATED RULES\n",
        generated.strip_prefix("(version 1)\n").unwrap()
    );
    for input in [
        custom.clone(),
        format!("(version 1){custom}"),
        format!("# preface\r\n(version 1) # hdr\r\n{custom}\r\n"),
        legacy,
    ] {
        let merged = merge_rules_into_kicad_dru(&input, &rules).unwrap();
        let last = merged.rfind("(constraint track_width").unwrap();
        assert!(
            merged[last..].starts_with("(constraint track_width (min 0.25mm))"),
            "{merged}"
        );
        assert!(merged.contains(&custom));
        assert!(merged.contains("(constraint track_width (min 0.05mm))"));
        assert_eq!(
            merged.matches("# BEGIN HYPERDRC GENERATED RULES").count(),
            1
        );
        assert_eq!(merge_rules_into_kicad_dru(&merged, &rules).unwrap(), merged);
    }
}

/// An escape spelling supplied by a user is not a literal generated identifier.
#[test]
fn escaped_names_cannot_transfer_ownership_of_a_custom_rule() {
    let custom = r#"(rule "hyperdrc-\track-width" (constraint track_width (min 0.25mm)))"#;
    let merged = merge_rules_into_kicad_dru(custom, &rules_with_width(Scalar::one())).unwrap();
    assert!(merged.contains(custom), "{merged}");
}

/// Reject a standalone output that would overwrite a merge source or compete
/// with the merged output, including aliases through the filesystem.
#[test]
fn standalone_and_merged_outputs_cannot_clobber_one_another() {
    use clap::Parser;
    let temp = tempfile::tempdir().unwrap();
    let board = temp.path().join("board.kicad_pcb");
    let deck = temp.path().join("original.kicad_dru");
    let alias = temp.path().join("alias.kicad_dru");
    let output = temp.path().join("merged.kicad_dru");
    let original = b"(version 1)\n(rule \"project\")\n";
    std::fs::write(&board, include_str!("fixtures/rule-export.kicad_pcb")).unwrap();
    std::fs::write(&deck, original).unwrap();
    std::fs::hard_link(&deck, &alias).unwrap();
    let run = |path: &std::path::Path| {
        let cli = hyperdrc::Cli::try_parse_from([
            "hyperdrc",
            "--kicad-pcb",
            board.to_str().unwrap(),
            "--check",
            "drill-spacing",
            "--kicad-dru-output",
            path.to_str().unwrap(),
            "--kicad-dru-merge-input",
            deck.to_str().unwrap(),
            "--kicad-dru-merge-output",
            output.to_str().unwrap(),
        ])
        .unwrap();
        hyperdrc::run(cli)
    };
    let assert_conflict = |path: &std::path::Path| {
        let error = run(path).expect_err("conflicting destinations");
        assert!(
            error.to_string().contains("--kicad-dru-output"),
            "{error:#}"
        );
        assert_eq!(std::fs::read(&deck).unwrap(), original);
        assert!(!output.exists());
    };
    for path in [&deck, &alias, &output] {
        assert_conflict(path);
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        let linked_dir = temp.path().join("linked");
        symlink(temp.path(), &linked_dir).unwrap();
        assert_conflict(&linked_dir.join("merged.kicad_dru"));
        let link = temp.path().join("linked-deck");
        symlink(&deck, &link).unwrap();
        assert_conflict(&link);
        let dangling = temp.path().join("dangling");
        symlink(&output, &dangling).unwrap();
        assert_conflict(&dangling);
    }
    let standalone = temp.path().join("standalone.kicad_dru");
    run(&standalone).unwrap();
    assert_eq!(std::fs::read(&deck).unwrap(), original);
    assert!(
        !std::fs::read_to_string(standalone)
            .unwrap()
            .contains("\"project\"")
    );
    assert!(
        std::fs::read_to_string(output)
            .unwrap()
            .contains("\"project\"")
    );
}

/// Reject over-limit canonical endpoints before sign or range can mask
/// the resource denial, including a sub-grid input with a huge denominator.
#[test]
fn rational_size_limit_is_distinct_from_grid_range() {
    use hyperreal::Rational;
    let large = Rational::new(1).shifted_big_integer(4_000_000);
    let tiny = Rational::from_bigint_fraction(1.into(), large.magnitude().clone()).unwrap();
    for number in [Rational::from_bigint(large), tiny] {
        assert_eq!(
            rules_to_kicad_dru(&rules_with_width(number.into())),
            Err(KicadDruError::Threshold {
                rule: "hyperdrc-track-width",
                reason: ThresholdFailure::ResourceLimit
            })
        );
    }
}

/// A removed prefix must not displace the insertion offset. A trailing
/// comment on the header remains on that same line through a second pass.
#[test]
fn version_boundary_survives_legacy_prefix_edits() {
    let rules = rules_with_width(Scalar::one());
    for prefix in [
        "; Units are millimeters.\n",
        "# BEGIN HYPERDRC GENERATED RULES\n# END HYPERDRC GENERATED RULES\n",
    ] {
        let header = "(version 1) # µ header\r\n";
        let custom = "(rule \"µ\" (constraint clearance (min 0.5mm)))";
        let input = format!("{prefix}{header}{custom}");
        let merged = merge_rules_into_kicad_dru(&input, &rules).unwrap();
        assert_eq!(
            retained_deck(&merged, header, &rules),
            format!("{header}{custom}")
        );
        assert_eq!(merge_rules_into_kicad_dru(&merged, &rules).unwrap(), merged);
    }
}

/// The error position addresses the original UTF-8 bytes even after earlier
/// generated content has been scheduled for deletion.
#[test]
fn invalid_deck_reports_the_original_byte_offset() {
    let input = "# λ\n(version 1)\n(rule \"hyperdrc-track-width\")\n)";
    assert!(
        matches!(merge_rules_into_kicad_dru(input,&rules_with_width(Scalar::one())),Err(KicadDruError::InvalidDeck { offset, .. }) if offset == input.len()-1)
    );
}
