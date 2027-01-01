//! Check the published quick start, route example and release headings against the crate.

/// Markdown distributed with the crate.
const README: &str = include_str!("../README.md");
/// Complete runnable source expected between the two quick-start markers.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Compare the marked Rust block with the example, ignoring surrounding whitespace.
#[test]
fn readme_quickstart_matches_the_runnable_example() {
    let start = "<!-- quickstart:start -->\n```rust\n";
    let end = "\n```\n<!-- quickstart:end -->";
    let block = README
        .split_once(start)
        .expect("README must contain the quick-start start marker")
        .1
        .split_once(end)
        .expect("README must contain the quick-start end marker")
        .0;
    assert_eq!(block.trim(), QUICKSTART.trim());
}

/// Require the manifest version and each release-guide heading in the distributed Markdown.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    assert!(README.contains(env!("CARGO_PKG_VERSION")));
    for heading in [
        "## Primary types",
        "## Quick start",
        "## API guide",
        "## Guarantees and boundaries",
        "## Feature flags",
        "## References",
        "## Acknowledgements",
        "## License and contributing",
    ] {
        assert!(README.contains(heading), "missing {heading}");
    }
}

/// Parse the guide's route with annotations, then consume the imported
/// copper under both policies. Check exemptions, contact and the exact
/// positive gap against caller thresholds. Round-trip the grid records
/// before checking every width and pair against the file rule.
#[test]
fn route_example_separates_records_geometry_and_spacing() {
    use hyperlimit::PredicatePolicy;
    use hyperpath::{
        ClearanceStatus, NetId,
        SpecctraRouteRuleTraceClearanceStatus::{
            ClearanceViolation, NoShortViolation, NotApplicable,
        },
        SpecctraRouteRuleWidthStatus, TraceLayer, audit_specctra_trace_rule_clearances,
        check_trace_clearance, import_specctra_text_route, parse_specctra_grid_route_records,
        serialize_specctra_grid_route_records, specctra_grid_route_rule_record,
        specctra_grid_trace_record,
    };
    use hyperreal::Real;

    let (_, block) = README
        .split_once("<!-- route:start -->\n```text\n")
        .unwrap();
    let (text, _) = block.split_once("\n```\n<!-- route:end -->").unwrap();
    let records = parse_specctra_grid_route_records(text).unwrap();
    let canonical = serialize_specctra_grid_route_records(&records);
    let replay = parse_specctra_grid_route_records(&canonical).unwrap();
    assert_eq!(replay, records);
    assert_eq!(serialize_specctra_grid_route_records(&replay), canonical);
    assert_eq!(records.net_aliases[0].name, "Data out");
    assert_eq!(records.layer_aliases[0].name, "Top copper");
    assert_eq!(records.traces.len(), 5);
    assert!(records.traces.iter().all(|wire| wire.grid_denominator == 2));
    assert_eq!(records.keepouts.len(), 1);
    assert_eq!(records.rules.len(), 1);
    assert_eq!(
        (
            records.rules[0].clearance,
            records.rules[0].grid_denominator
        ),
        (4, 2)
    );

    let wires = replay
        .traces
        .into_iter()
        .map(specctra_grid_trace_record)
        .collect::<Result<Vec<_>, _>>()
        .unwrap();
    let rules = [specctra_grid_route_rule_record(replay.rules[0]).unwrap()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let route = import_specctra_text_route(text, policy).unwrap();
        let traces = route.traces();
        assert_eq!(traces.len(), 5);
        assert_eq!(traces[0].net(), NetId(7));
        assert_eq!(traces[0].layer(), TraceLayer(3));
        assert_eq!(traces[0].swept().width(), &Real::from(1));
        let status = |index: usize, gap: i32| {
            check_trace_clearance(&traces[0], &traces[index], &Real::from(gap), policy).status
        };
        assert_eq!(status(1, 2), ClearanceStatus::NotApplicable);
        assert_eq!(status(2, 2), ClearanceStatus::NotApplicable);
        assert_eq!(status(3, 0), ClearanceStatus::NoShortViolation);
        assert_eq!(status(4, 1), ClearanceStatus::CertifiedClear);
        assert_eq!(status(4, 2), ClearanceStatus::ClearanceViolation);

        let audit = audit_specctra_trace_rule_clearances(&wires, &rules, policy).unwrap();
        assert!(audit.widths().all_widths_certified());
        assert_eq!(audit.widths().items().len(), 5);
        for (index, item) in audit.widths().items().iter().enumerate() {
            assert_eq!(item.item_index, index);
            assert_eq!(item.selected_rule_indices, [0]);
            assert_eq!(item.width, Real::one());
            assert_eq!(item.effective_width, Some(Real::one()));
            assert_eq!(item.width_status, SpecctraRouteRuleWidthStatus::Certified);
        }

        assert!(!audit.all_clearances_certified());
        let expected = [
            (0, 1, NotApplicable),
            (0, 2, NotApplicable),
            (0, 3, NoShortViolation),
            (0, 4, ClearanceViolation),
            (1, 2, NotApplicable),
            (1, 3, NoShortViolation),
            (1, 4, ClearanceViolation),
            (2, 3, NotApplicable),
            (2, 4, NotApplicable),
            (3, 4, NotApplicable),
        ];
        assert_eq!(audit.pairs().len(), expected.len());
        for (pair, row) in audit.pairs().iter().zip(expected) {
            assert_eq!((pair.first_index, pair.second_index, pair.status), row);
            assert_eq!(pair.required_clearance, Some(Real::from(2)));
        }
        let fifth = audit.pairs()[3].clearance_report.as_ref().unwrap();
        assert_eq!(fifth.status, ClearanceStatus::ClearanceViolation);
        assert_eq!(fifth.axis_gap, Some(Real::from(2)));
    }
}
