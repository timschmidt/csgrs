//! Review release notes using explicit vocabularies and grouped evidence requirements.

use super::*;

/// A review topic satisfied by at least one vocabulary match in the supplied notes.
struct ReadmeRequirement {
    /// Topic named when this requirement lacks evidence.
    label: &'static str,
    /// Alternate spellings and phrases accepted for the topic.
    needles: &'static [&'static str],
}

/// A review topic requiring independent evidence from every vocabulary group.
struct ReadmeGroupedRequirement {
    /// Topic named when this requirement lacks evidence.
    label: &'static str,
    /// Sets of alternatives, one match needed per set.
    groups: &'static [&'static [&'static str]],
}

/// Fabrication decisions that warrant a note even when the feature is expressly excluded.
const README_ORDER_REQUIREMENTS: &[ReadmeRequirement] = &[
    ReadmeRequirement {
        label: "board thickness",
        needles: &[
            "board thickness",
            "thickness",
            "1.6mm",
            "1.6 mm",
            "0.8mm",
            "0.8 mm",
        ],
    },
    ReadmeRequirement {
        label: "copper weight",
        needles: &[
            "copper weight",
            "copper thickness",
            "1 oz",
            "1oz",
            "2 oz",
            "2oz",
        ],
    },
    ReadmeRequirement {
        label: "surface finish",
        needles: &["finish", "enig", "enepig", "hasl", "hard gold", "osp"],
    },
    ReadmeRequirement {
        label: "soldermask color/process",
        needles: &[
            "soldermask",
            "solder mask",
            "mask color",
            "green mask",
            "black mask",
        ],
    },
    ReadmeRequirement {
        label: "controlled impedance",
        needles: &["controlled impedance", "impedance", "no impedance"],
    },
    ReadmeRequirement {
        label: "panelization or depanelization",
        needles: &[
            "panel",
            "panelization",
            "depanel",
            "v-score",
            "vscore",
            "tab route",
        ],
    },
    ReadmeRequirement {
        label: "via treatment",
        needles: &[
            "via tent",
            "tented via",
            "via fill",
            "filled via",
            "plugged via",
            "capped via",
        ],
    },
    ReadmeRequirement {
        label: "edge plating/castellation",
        needles: &[
            "edge plating",
            "edge plated",
            "no edge plating",
            "castellation",
            "castellated",
            "no castellation",
        ],
    },
];

// OASIS SARIF 2.1.0 and IEEE Std 828-2012 both frame findings/release records
// as durable review artifacts. The preflight vocabulary therefore asks for
// generated overlays and waiver/baseline drift evidence, not only a pass/fail
// statement from the checker.
/// Export, independent review and recordkeeping evidence expected in each release note.
const README_PREFLIGHT_REQUIREMENTS: &[ReadmeRequirement] = &[
    ReadmeRequirement {
        label: "EDA DRC/ERC",
        needles: &["drc", "erc", "design rule check", "electrical rule check"],
    },
    ReadmeRequirement {
        label: "zone refill",
        needles: &[
            "zone refill",
            "zones refilled",
            "refilled zones",
            "pour refill",
        ],
    },
    ReadmeRequirement {
        label: "fresh output generation",
        needles: &["generated", "plotted", "exported", "fabrication output"],
    },
    ReadmeRequirement {
        label: "independent viewer review",
        needles: &[
            "viewer",
            "gerber viewer",
            "independent review",
            "reloaded outputs",
        ],
    },
    ReadmeRequirement {
        label: "HyperDRC review",
        needles: &["hyperdrc"],
    },
    ReadmeRequirement {
        label: "review overlay artifacts",
        needles: &[
            "svg overlay",
            "violation overlay",
            "review overlay",
            "overlay artifact",
            "overlays generated",
            "geojson artifact",
            "html report",
        ],
    },
    ReadmeRequirement {
        label: "waiver review",
        needles: &["waiver", "waivers", "no waivers"],
    },
    ReadmeRequirement {
        label: "waiver or baseline diff",
        needles: &[
            "waiver diff",
            "waiver delta",
            "baseline diff",
            "baseline comparison",
            "finding baseline",
            "finding-set diff",
            "new/resolved findings",
            "waiver stubs",
        ],
    },
    ReadmeRequirement {
        label: "submitted package archive",
        needles: &[
            "archive",
            "archived",
            "release package",
            "submitted package",
        ],
    },
];

/// General assembly acceptance and traceability topics checked independently of part classes.
const README_ASSEMBLY_REQUIREMENTS: &[ReadmeRequirement] = &[
    ReadmeRequirement {
        label: "pin-1 or polarity review",
        needles: &["pin 1", "pin-1", "polarity", "polarized"],
    },
    ReadmeRequirement {
        label: "test or programming handoff",
        needles: &["test", "programming", "fixture", "ict", "fct"],
    },
    ReadmeRequirement {
        label: "first-article or sample approval",
        needles: &[
            "first article",
            "fai",
            "sample approval",
            "golden sample",
            "pilot build",
        ],
    },
    ReadmeRequirement {
        label: "production acceptance criteria",
        needles: &[
            "acceptance criteria",
            "acceptance",
            "pass/fail",
            "pass fail",
            "aql",
            "inspection criteria",
        ],
    },
    ReadmeRequirement {
        label: "lot traceability",
        needles: &[
            "traceability",
            "lot",
            "date code",
            "coc",
            "certificate of conformance",
            "traveler",
        ],
    },
];

/// Additional evidence for a claimed engineering packet, including the three-part BOM,
/// centroid and check requirement.
const README_REVIEW_PACKET_REQUIREMENTS: &[ReadmeGroupedRequirement] = &[
    ReadmeGroupedRequirement {
        label: "checklist summary",
        groups: &[&[
            "checklist summary",
            "checklist",
            "readiness summary",
            "summary table",
            "finding summary",
        ]],
    },
    ReadmeGroupedRequirement {
        label: "stackup",
        groups: &[&["stackup", "layer stack", "laminate stack", "board stack"]],
    },
    ReadmeGroupedRequirement {
        label: "rule deck",
        groups: &[&[
            "rule deck",
            "rule-deck",
            "ruleset",
            "drc rules",
            "hyperdrc config",
            "hyperdrc rules",
        ]],
    },
    ReadmeGroupedRequirement {
        label: "plots",
        groups: &[&[
            "plot",
            "plots",
            "plotted",
            "gerber plot",
            "gerber plots",
            "pdf plot",
            "pdf plots",
        ]],
    },
    ReadmeGroupedRequirement {
        label: "DRC/ERC reports",
        groups: &[&[
            "drc/erc report",
            "drc/erc reports",
            "drc report",
            "erc report",
            "design rule check report",
            "electrical rule check report",
        ]],
    },
    ReadmeGroupedRequirement {
        label: "BOM/centroid checks",
        groups: &[
            &["bom", "bill of materials"],
            &["centroid", "pick and place", "pick-and-place", "placement"],
            &[
                "check",
                "checked",
                "review",
                "reviewed",
                "validated",
                "parity",
            ],
        ],
    },
    ReadmeGroupedRequirement {
        label: "open manufacturing questions",
        groups: &[&[
            "open manufacturing question",
            "open manufacturing questions",
            "manufacturing questions",
            "open questions",
            "fabricator questions",
            "assembly questions",
            "assembler questions",
            "unresolved manufacturing",
            "no open manufacturing questions",
            "no open questions",
        ]],
    },
];

/// Follow-up evidence for selective soldering and coating respectively, indexed by process in
/// the per-file review.
const README_CONDITIONAL_ASSEMBLY_REQUIREMENTS: &[ReadmeRequirement] = &[
    ReadmeRequirement {
        label: "selective/wave solder process",
        needles: &[
            "selective solder",
            "wave solder",
            "solder pallet",
            "solder fixture",
            "solder thieves",
            "wave keepout",
            "pallet clearance",
            "thieving",
        ],
    },
    ReadmeRequirement {
        label: "conformal coating process",
        needles: &[
            "coating keepout",
            "mask coating",
            "coating fixture",
            "coating mask",
            "coat keepout",
            "no-clean",
            "cleanliness",
        ],
    },
];

/// Review a single note for order, assembly, verification and release records. An empty note
/// gets one local warning before returning.
pub(super) fn analyze_readme(artifact: &TextArtifact) -> Vec<Violation> {
    let mut violations = Vec::new();
    let normalized = artifact.text.to_ascii_lowercase();

    if artifact.text.trim().is_empty() {
        violations.push(artifact_violation(
            &artifact.path,
            Some("README artifact is empty".to_string()),
        ));
        return violations;
    }

    if release::extract_revision_markers(&normalized).is_empty() {
        violations.push(artifact_violation(
            &artifact.path,
            Some("README artifact does not mention a revision or version".to_string()),
        ));
    }

    if !has_any(
        &normalized,
        &[
            "stackup",
            "layer",
            "thickness",
            "finish",
            "assembly",
            "impedance",
            "fabrication",
            "fab",
        ],
    ) {
        violations.push(artifact_violation(
            &artifact.path,
            Some(
                "README artifact does not mention stackup, fabrication, finish, assembly, or impedance notes"
                    .to_string(),
            ),
        ));
    }

    for requirement in README_ORDER_REQUIREMENTS {
        if !has_any(&normalized, requirement.needles) {
            violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "README artifact does not mention {} order intent",
                    requirement.label
                )),
            ));
        }
    }

    for requirement in README_PREFLIGHT_REQUIREMENTS {
        if !has_any(&normalized, requirement.needles) {
            violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "README artifact does not mention {} preflight evidence",
                    requirement.label
                )),
            ));
        }
    }

    for requirement in README_ASSEMBLY_REQUIREMENTS {
        if !has_any(&normalized, requirement.needles) {
            violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "README artifact does not mention {} assembly evidence",
                    requirement.label
                )),
            ));
        }
    }

    if readme_mentions_selective_or_wave_solder(&normalized)
        && !has_any(
            &normalized,
            README_CONDITIONAL_ASSEMBLY_REQUIREMENTS[0].needles,
        )
    {
        violations.push(artifact_violation(
            &artifact.path,
            Some(
                "README artifact mentions through-hole/wave/selective assembly but not selective/wave solder process notes"
                    .to_string(),
            ),
        ));
    }

    if readme_mentions_conformal_coating(&normalized)
        && !has_any(
            &normalized,
            README_CONDITIONAL_ASSEMBLY_REQUIREMENTS[1].needles,
        )
    {
        violations.push(artifact_violation(
            &artifact.path,
            Some(
                "README artifact mentions conformal coating but not coating keepout, fixture, or cleanliness notes"
                    .to_string(),
            ),
        ));
    }

    if has_any(&normalized, &["impedance", "controlled impedance"])
        && !has_any(
            &normalized,
            &["coupon", "stackup", "trace width", "trace/space"],
        )
    {
        violations.push(artifact_violation(
            &artifact.path,
            Some(
                "README artifact mentions impedance but not coupon, stackup, or trace geometry intent"
                    .to_string(),
            ),
        ));
    }

    violations.extend(readme_review_packet_violations(&artifact.path, &normalized));
    violations.extend(readme_surface_finish_compatibility(
        &artifact.path,
        &normalized,
    ));
    violations.extend(readme_contradictions(&artifact.path, &normalized));

    violations
}

/// Require all applicable packet evidence groups only when the note claims a review packet.
fn readme_review_packet_violations(path: &str, normalized: &str) -> Vec<Violation> {
    if !readme_mentions_engineering_review_packet(normalized) {
        return Vec::new();
    }

    let mut violations = Vec::new();
    for requirement in README_REVIEW_PACKET_REQUIREMENTS {
        if !readme_has_grouped_requirement(normalized, requirement.groups) {
            // IEEE Std 828-2012 treats release baselines as configuration
            // records that must be identifiable and reviewable. A claimed PCB
            // engineering review packet should therefore name the concrete
            // DFM/DRC evidence and the unresolved manufacturing questions a
            // release reviewer would need to reproduce the handoff decision.
            violations.push(artifact_violation(
                path,
                Some(format!(
                    "README artifact mentions an engineering review packet but does not mention {} review-packet evidence",
                    requirement.label
                )),
            ));
        }
    }

    violations
}

/// Report opposing phrases and distinct listed order parameters within one note. This
/// vocabulary check cannot resolve intent or scope.
fn readme_contradictions(path: &str, normalized: &str) -> Vec<Violation> {
    let mut violations = Vec::new();
    for (negative, positive, label) in [
        (
            &["no impedance", "impedance not required"][..],
            &[
                "controlled impedance required",
                "impedance required",
                "impedance coupon required",
            ][..],
            "controlled impedance",
        ),
        (
            &["no panel", "single board only", "no panelization"][..],
            &["panelized", "tab route", "v-score", "vscore"][..],
            "panelization",
        ),
        (
            &["no edge plating", "edge plating not required"][..],
            &["edge plating required", "edge plated"][..],
            "edge plating",
        ),
        (
            &["no castellation", "no castellations"][..],
            &["castellation required", "castellated"][..],
            "castellation",
        ),
        (
            &["no conformal coating", "coating not required"][..],
            &["conformal coating required", "coating required"][..],
            "conformal coating",
        ),
        (
            &["no programming", "programming not required", "no firmware"][..],
            &[
                "programming required",
                "firmware required",
                "flash firmware",
            ][..],
            "programming",
        ),
        (
            &[
                "no test fixture",
                "fixture not required",
                "no ict",
                "no fct",
            ][..],
            &["test fixture required", "ict required", "fct required"][..],
            "test fixture",
        ),
    ] {
        if has_any(normalized, negative) && has_any(normalized, positive) {
            violations.push(artifact_violation(
                path,
                Some(format!(
                    "README artifact contains contradictory {label} order intent"
                )),
            ));
        }
    }
    for (label, tokens) in [
        (
            "surface finish",
            &["enig", "hasl", "osp", "enepig", "hard gold"][..],
        ),
        (
            "soldermask color",
            &[
                "green mask",
                "black mask",
                "blue mask",
                "red mask",
                "white mask",
                "yellow mask",
                "purple mask",
            ][..],
        ),
        (
            "via treatment",
            &[
                "tented vias",
                "open vias",
                "untented vias",
                "filled vias",
                "plugged vias",
                "capped vias",
            ][..],
        ),
        (
            "board thickness",
            &[
                "0.6mm", "0.8mm", "1.0mm", "1.2mm", "1.6mm", "2.0mm", "2.4mm",
            ][..],
        ),
        (
            "layer count",
            &[
                "1 layer", "1-layer", "2 layer", "2-layer", "4 layer", "4-layer", "6 layer",
                "6-layer", "8 layer", "8-layer", "10 layer", "10-layer", "12 layer", "12-layer",
            ][..],
        ),
        ("copper weight", &["0.5 oz", "1 oz", "2 oz", "3 oz"][..]),
    ] {
        let matches = distinct_present_tokens(normalized, tokens);
        if matches.len() > 1 {
            violations.push(artifact_violation(
                path,
                Some(format!(
                    "README artifact contains contradictory {label} order intent: {}",
                    matches.join(", ")
                )),
            ));
        }
    }
    violations
}

/// Match complete parameter phrases with ASCII boundaries. Count hyphenated and spaced layer
/// counts as one setting.
fn distinct_present_tokens(text: &str, tokens: &[&str]) -> Vec<String> {
    tokens
        .iter()
        .filter(|&&token| {
            text.match_indices(token).any(|(index, _)| {
                let before = &text[..index];
                let after = &text[index + token.len()..];
                let after = if token.ends_with("layer") {
                    after.strip_prefix('s').unwrap_or(after)
                } else {
                    after
                };
                !before
                    .as_bytes()
                    .last()
                    .is_some_and(u8::is_ascii_alphanumeric)
                    && !after
                        .as_bytes()
                        .first()
                        .is_some_and(u8::is_ascii_alphanumeric)
            })
        })
        .map(|token| token.replace("-layer", " layer"))
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect()
}

/// Recognize references to an assembly second pass or bottom side.
pub(super) fn readme_mentions_double_sided_assembly(text: &str) -> bool {
    has_any(
        text,
        &[
            "double-sided",
            "double sided",
            "two-sided",
            "two sided",
            "both sides",
            "bottom-side",
            "bottom side",
            "second side",
            "b-side",
            "b side",
        ],
    )
}

/// Find through-hole and solder process cues for follow-up notes and drawings.
pub(super) fn readme_mentions_selective_or_wave_solder(text: &str) -> bool {
    has_any(
        text,
        &[
            "through-hole",
            "through hole",
            "tht",
            "wave",
            "selective",
            "hand solder",
            "pin header",
        ],
    )
}

/// Recognize coating instructions that call for masking or cleanliness evidence.
pub(super) fn readme_mentions_conformal_coating(text: &str) -> bool {
    has_any(
        text,
        &[
            "conformal coating",
            "coated assembly",
            "coat board",
            "coating required",
        ],
    )
}

/// Search for inspection, void review or imaging language for hidden joints.
pub(super) fn readme_mentions_inspection_process(text: &str) -> bool {
    has_any(
        text,
        &[
            "x-ray",
            "xray",
            "x ray",
            "aoi",
            "automated optical inspection",
            "inspection",
            "inspect",
            "bga review",
            "voiding review",
        ],
    )
}

/// Recognize software, programming or functional test terms that trigger more specific
/// follow-up checks.
pub(super) fn readme_mentions_programming_handoff(text: &str) -> bool {
    has_any(
        text,
        &[
            "programming",
            "program",
            "firmware",
            "flashing",
            "flash",
            "bootloader",
            "test fixture",
            "ict",
            "fct",
            "functional test",
        ],
    )
}

/// Look for terminal polarity, pin-one or orientation instructions.
pub(super) fn readme_mentions_pin1_or_polarity_handoff(text: &str) -> bool {
    has_any(
        text,
        &[
            "pin-1",
            "pin 1",
            "pin one",
            "polarity",
            "polarized",
            "orientation mark",
            "orientation dot",
            "cathode",
            "anode",
            "positive terminal",
            "negative terminal",
        ],
    )
}

/// Look for moisture sensitivity, drying and protective storage language.
pub(super) fn readme_mentions_moisture_handoff(text: &str) -> bool {
    has_any(
        text,
        &[
            "msl",
            "moisture",
            "dry pack",
            "dry-pack",
            "drypack",
            "bake",
            "humidity card",
            "desiccant",
            "moisture barrier",
            "vacuum pack",
            "floor life",
        ],
    )
}

/// Recognize build identity, image file and digest cues without checking the firmware.
pub(super) fn readme_mentions_firmware_revision(text: &str) -> bool {
    has_any(
        text,
        &[
            "firmware revision",
            "firmware version",
            "fw revision",
            "fw version",
            "firmware image",
            "image version",
            "hex file",
            "bin file",
            "checksum",
            "sha256",
            "crc",
        ],
    )
}

/// Look for a programming interface, fixture, loader or method.
pub(super) fn readme_mentions_programming_method(text: &str) -> bool {
    has_any(
        text,
        &[
            "swd",
            "jtag",
            "bootloader",
            "tag-connect",
            "tag connect",
            "pogo",
            "programming fixture",
            "test fixture",
            "ict",
            "uart boot",
            "usb dfu",
            "fixture method",
        ],
    )
}

/// Find acceptance criteria, test records or named test processes.
pub(super) fn readme_mentions_test_acceptance(text: &str) -> bool {
    has_any(
        text,
        &[
            "acceptance",
            "pass/fail",
            "pass fail",
            "test record",
            "test report",
            "functional test",
            "fct",
            "ict",
            "production test",
            "calibration record",
        ],
    )
}

/// Look for build-option instructions when the BOM names more than one variant.
pub(super) fn readme_mentions_assembly_variants(text: &str) -> bool {
    has_any(
        text,
        &[
            "assembly variant",
            "build variant",
            "bom variant",
            "variant handling",
            "variant:",
            "variants:",
            "prototype variant",
            "production variant",
            "do-not-populate variant",
        ],
    )
}

/// Recognize board marking requests that call for a fabrication drawing and an allowed
/// location.
pub(super) fn readme_mentions_fabrication_marking(text: &str) -> bool {
    has_any(
        text,
        &[
            "ul mark",
            "ul logo",
            "fab mark",
            "fabrication marking",
            "board label",
            "serial",
            "serialization",
            "barcode",
            "qr code",
            "revision text",
        ],
    )
}

/// Detect unique identification and barcode language for traceability review.
pub(super) fn readme_mentions_serialization(text: &str) -> bool {
    has_any(
        text,
        &[
            "serial",
            "serialization",
            "serialized",
            "barcode",
            "qr code",
            "uid label",
            "unit id",
        ],
    )
}

/// Require both a format or location indication and a recordkeeping cue.
pub(super) fn readme_mentions_serialization_handoff(text: &str) -> bool {
    has_any(
        text,
        &[
            "serial format",
            "serial range",
            "barcode format",
            "label location",
        ],
    ) && has_any(
        text,
        &[
            "traceability",
            "traveler",
            "lot record",
            "unit record",
            "label file",
            "label drawing",
        ],
    )
}

/// Detect shipping, ESD or container instructions for handling review.
pub(super) fn readme_mentions_packaging(text: &str) -> bool {
    has_any(
        text,
        &[
            "packaging",
            "shipping",
            "ship in",
            "esd bag",
            "moisture barrier",
            "tray",
            "tape and reel",
            "reel",
            "vacuum pack",
        ],
    )
}

/// Look for protection, labeling or container choices alongside packaging language.
pub(super) fn readme_mentions_packaging_handoff(text: &str) -> bool {
    has_any(
        text,
        &[
            "esd",
            "moisture",
            "msl",
            "humidity card",
            "desiccant",
            "tray",
            "tape and reel",
            "lot label",
            "box label",
            "labeling",
        ],
    )
}

/// Detect a claimed review bundle before requesting packet-specific documentation.
pub(super) fn readme_mentions_engineering_review_packet(text: &str) -> bool {
    has_any(
        text,
        &[
            "engineering review packet",
            "manufacturing review packet",
            "release review packet",
            "design review packet",
            "review packet",
            "review bundle",
        ],
    )
}

/// Require one match in each group. All groups search the same lowercase note.
fn readme_has_grouped_requirement(text: &str, groups: &[&[&str]]) -> bool {
    groups.iter().all(|needles| has_any(text, needles))
}

/// Detect explicit impedance requirements that call for stackup or coupon drawings.
pub(super) fn readme_requests_controlled_impedance(text: &str) -> bool {
    has_any(
        text,
        &[
            "controlled impedance required",
            "impedance required",
            "impedance coupon required",
            "controlled impedance: yes",
        ],
    )
}

/// Find requests for plated edges or castellations to check against fabrication drawings.
pub(super) fn readme_requests_edge_or_castellation_process(text: &str) -> bool {
    has_any(
        text,
        &[
            "edge plating required",
            "edge plated",
            "plated edge",
            "castellation required",
            "castellated",
            "castellations required",
        ],
    )
}

/// Recognize single-board instructions that can conflict with rout or panel drawings.
pub(super) fn readme_denies_panelization(text: &str) -> bool {
    has_any(
        text,
        &[
            "no panel",
            "no panelization",
            "single board",
            "single-board",
            "individual board",
        ],
    )
}

/// Detect tabs, scoring, rails and breakaway instructions that call for panel drawings.
pub(super) fn readme_requests_panelization(text: &str) -> bool {
    has_any(
        text,
        &[
            "panelized",
            "panelised",
            "tab route",
            "mouse bite",
            "mouse-bite",
            "v-score",
            "vscore",
            "breakaway",
            "rails",
        ],
    )
}
