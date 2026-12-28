//! Keep the published package introduction consistent with the runnable example and manifest.

/// The package README embedded at test compilation.
const README: &str = include_str!("../README.md");
/// Complete source of the native coverage example.
const QUICKSTART: &str = include_str!("../examples/basic.rs");

/// Require literal agreement inside the marked Rust block apart from outer whitespace.
#[test]
fn readme_quickstart_matches_the_runnable_example() {
    let start = "<!-- quickstart:start -->\n```rust\n";
    let end = "\n```\n<!-- quickstart:end -->";
    let body = README
        .split_once(start)
        .expect("README quick-start start marker")
        .1
        .split_once(end)
        .expect("README quick-start end marker")
        .0;
    assert_eq!(body.trim(), QUICKSTART.trim());
}

/// Check the manifest version and expected sections, keeping performance history separate.
#[test]
fn readme_release_metadata_matches_the_manifest() {
    assert!(README.contains(&format!("hyperdrc {}", env!("CARGO_PKG_VERSION"))));
    for heading in [
        "## What HyperDRC is for",
        "## Primary types",
        "## Quick start",
        "## Command-line use",
        "## Useful API",
        "## Guarantees and boundaries",
        "## References",
        "## Acknowledgements",
        "## License",
    ] {
        assert!(README.contains(heading), "missing {heading}");
    }
    assert!(!README.contains("\n## Current Status"));
    assert!(!README.contains("\n## Performance Model"));
}

/// Both USB selectors should respond to one change in the example's parent class.
/// Horizontal traces make the smaller bounding dimension their authored width.
#[test]
fn example_usb_width_comes_from_the_shared_class() {
    use hyperdrc::{checks::net_constraint_readiness, config::RuleConfig, kicad::load_kicad_pcb};

    let mut config =
        RuleConfig::load(std::path::Path::new("examples/hyperdrc-config.json")).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let board = dir.path().join("usb.kicad_pcb");
    std::fs::write(
        &board,
        r#"(kicad_pcb (version 20240108) (generator pcbnew)
        (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
        (net 1 "USB_D+") (net 2 "USB_D-")
        (segment (start 0 0) (end 2 0) (width 0.11) (layer "F.Cu") (net 1))
        (segment (start 0 1) (end 2 1) (width 0.11) (layer "F.Cu") (net 2))
    )"#,
    )
    .unwrap();
    let board = load_kicad_pcb(&board).unwrap();
    let widths = |deck: &RuleConfig| {
        net_constraint_readiness(
            &deck.net_classes,
            deck.stackup.as_ref(),
            std::slice::from_ref(&board),
            &deck.kicad_copper_layers,
        )
        .into_iter()
        .filter_map(hyperdrc::Violation::into_message)
        .filter(|message| message.contains("width") && message.contains("below configured minimum"))
        .collect::<Vec<_>>()
    };
    let findings = widths(&config);
    assert_eq!(findings.len(), 2, "{findings:?}");
    for label in [
        "USB_D+ in class usb positive",
        "USB_D- in class usb negative",
    ] {
        assert!(
            findings.iter().any(|message| message.contains(label)),
            "{findings:?}"
        );
    }
    let parent = config
        .net_classes
        .iter_mut()
        .find(|class| class.name == "controlled signal defaults")
        .unwrap();
    // Exact equality with the minimum is allowed.
    parent.min_width = Some((hyperdrc::Scalar::from(11) / hyperdrc::Scalar::from(100)).unwrap());
    assert_eq!(widths(&config), Vec::<String>::new());
}
