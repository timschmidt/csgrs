//! Compare exact placements and collect connectivity records from netlist tables.

use super::*;

/// Check each supplied axis and angle independently. Index complete position and face tuples
/// within the file. Retain exact rotations separately from location collisions.
pub(super) fn analyze_centroid(artifact: &TextArtifact) -> ArtifactAnalysis {
    let mut analysis = ArtifactAnalysis::default();
    let Some(table) = parse_table(&artifact.text) else {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("centroid file has no parseable rows".to_string()),
        ));
        return analysis;
    };
    if table.rows.is_empty() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("centroid file has no placement rows".to_string()),
        ));
    }

    let ref_col = find_column(&table.headers, CENTROID_REFERENCE_COLUMNS);
    analysis.has_reference_column = ref_col.is_some();
    let x_col = find_column(&table.headers, CENTROID_X_COLUMNS);
    let y_col = find_column(&table.headers, CENTROID_Y_COLUMNS);
    let rotation_col = find_column(&table.headers, CENTROID_ROTATION_COLUMNS);
    let side_col = find_column(&table.headers, CENTROID_SIDE_COLUMNS);
    let value_col = find_column(&table.headers, &["value", "val", "description", "comment"]);
    let package_col = find_column(&table.headers, &["package", "pkg", "footprint", "case"]);

    for (name, column) in [
        ("reference/designator", ref_col),
        ("x coordinate", x_col),
        ("y coordinate", y_col),
        ("rotation", rotation_col),
        ("side/layer", side_col),
    ] {
        if column.is_none() {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("centroid header has no {name} column")),
            ));
        }
    }
    // IPC-7351B land-pattern and assembly data is only meaningful when the
    // placement origin, side, units, and rotation convention are unambiguous.
    // Many EDA centroid exports omit that context, so hyperdrc treats missing
    // package-level metadata as a production-handoff warning rather than trying
    // to infer the assembly house convention.
    let normalized_text = artifact.text.to_ascii_lowercase();
    if !has_any(
        &normalized_text,
        &[
            "unit",
            "units",
            "mm",
            "millimeter",
            "millimetre",
            "inch",
            "inches",
        ],
    ) {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some(
                "centroid file does not state placement units; review mm/inch export settings"
                    .to_string(),
            ),
        ));
    }
    if !has_any(
        &normalized_text,
        &[
            "origin",
            "aux origin",
            "grid origin",
            "board origin",
            "absolute",
            "relative",
        ],
    ) {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some(
                "centroid file does not state placement origin; review board/aux-origin convention"
                    .to_string(),
            ),
        ));
    }
    if rotation_col.is_some()
        && !has_any(
            &normalized_text,
            &[
                "rotation convention",
                "angle",
                "deg",
                "degree",
                "degrees",
                "clockwise",
                "counterclockwise",
                "ccw",
            ],
        )
    {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("centroid file has rotations but does not state rotation convention".to_string()),
        ));
    }

    let mut occurrences = BTreeMap::<String, usize>::new();
    #[expect(
        clippy::mutable_key_type,
        reason = "Rational caches preserve the exact value and ordering"
    )]
    let mut placements = BTreeMap::<(ArtifactNumber, ArtifactNumber, String), Vec<String>>::new();
    for (line, row) in &table.rows {
        let mut row_reference = None;
        if let Some(column) = ref_col {
            let reference = cell(row, column).trim();
            if is_unreleased_cell(reference) {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!("centroid row {line} has no reference")),
                ));
            } else {
                let reference = normalize_reference(reference);
                *occurrences.entry(reference.clone()).or_default() += 1;
                analysis.refs.insert(reference.clone());
                row_reference = Some(reference.clone());
                if !is_reference_designator(&reference) {
                    analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "centroid row {} has unusual reference designator {:?}",
                            line, reference
                        )),
                    ));
                }
            }
        }

        let mut row_x = None;
        let mut row_y = None;
        for (label, column, unit) in [
            ("x", x_col, NumericUnit::Millimeters),
            ("y", y_col, NumericUnit::Millimeters),
            ("rotation", rotation_col, NumericUnit::Degrees),
        ] {
            if let Some(column) = column {
                let numeric = match ArtifactNumber::parse(cell(row, column), unit) {
                    Ok(numeric) => numeric,
                    Err(problem) => {
                        analysis.violations.push(artifact_violation(
                            &artifact.path,
                            Some(format!(
                                "centroid row {} has {} {label} value {:?}: {problem:?}",
                                line,
                                numeric_failure_kind(problem),
                                cell(row, column)
                            )),
                        ));
                        continue;
                    }
                };
                if matches!(label, "x" | "y")
                    && (numeric.0 < Rational::new(-5000) || numeric.0 > Rational::new(5000))
                {
                    analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "centroid row {} {label} coordinate {:?} is unusually large; review placement units and origin",
                            line,
                            cell(row, column)
                        )),
                    ));
                }
                if label == "rotation"
                    && (numeric.0 < Rational::new(-360) || numeric.0 > Rational::new(360))
                {
                    analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "centroid row {} rotation {:?} is outside the expected -360..360 degree range",
                            line,
                            cell(row, column)
                        )),
                    ));
                }
                if label == "x" {
                    row_x = Some(numeric);
                } else if label == "y" {
                    row_y = Some(numeric);
                } else if label == "rotation"
                    && let Some(reference) = &row_reference
                {
                    analysis
                        .rotations
                        .entry(reference.clone())
                        .or_default()
                        .insert(numeric.rotation());
                }
            }
        }

        let mut row_side = None;
        if let Some(column) = side_col {
            let side = cell(row, column).trim().to_ascii_lowercase();
            if let Some(side) = normalize_centroid_side(&side) {
                let side = side.to_string();
                row_side = Some(side.clone());
                if let Some(reference) = &row_reference {
                    analysis
                        .sides
                        .entry(reference.clone())
                        .or_default()
                        .insert(side);
                }
            } else {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "centroid row {} has invalid side value {:?}",
                        line,
                        cell(row, column)
                    )),
                ));
            }
        }

        if let (Some(reference), Some(x), Some(y), Some(side)) =
            (row_reference.clone(), row_x, row_y, row_side)
        {
            placements.entry((x, y, side)).or_default().push(reference);
        }

        if let Some(reference) = &row_reference {
            if let Some(column) = value_col
                && let Some(value) = released_bom_key(cell(row, column))
            {
                analysis
                    .values
                    .entry(reference.clone())
                    .or_default()
                    .insert(value);
            }
            if let Some(column) = package_col
                && let Some(package) = released_bom_key(cell(row, column))
            {
                analysis
                    .packages
                    .entry(reference.clone())
                    .or_default()
                    .insert(package);
            }
        }
    }

    for (reference, count) in occurrences {
        if count > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "centroid reference {reference} appears in {count} rows"
                )),
            ));
        }
    }

    for ((x, y, side), mut references) in placements {
        if references.len() > 1 {
            let mut seen = BTreeSet::new();
            references.retain(|r| seen.insert(r.clone()));
        }
        if references.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "centroid places multiple references at {x},{y} on {side}: {}",
                    references.join(", ")
                )),
            ));
        }
    }

    for (reference, values) in &analysis.values {
        if values.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "centroid reference {reference} appears with multiple values/descriptions: {}",
                    join_set(values)
                )),
            ));
        }
    }
    for (reference, packages) in &analysis.packages {
        if packages.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "centroid reference {reference} appears with multiple footprints/packages: {}",
                    join_set(packages)
                )),
            ));
        }
    }
    for (reference, rotations) in &analysis.rotations {
        if rotations.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "centroid reference {reference} appears with multiple rotations: {}",
                    join_set(rotations)
                )),
            ));
        }
    }

    analysis
}

/// Keep named references even on incomplete rows. Only complete pin and net triples
/// contribute duplicates, conflicting assignments and single-pin warnings.
pub(super) fn analyze_netlist(artifact: &TextArtifact) -> ArtifactAnalysis {
    let mut analysis = ArtifactAnalysis::default();
    let Some(table) = parse_table(&artifact.text) else {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("netlist file has no parseable rows".to_string()),
        ));
        return analysis;
    };
    if table.rows.is_empty() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("netlist file has no pin rows".to_string()),
        ));
    }

    let net_col = find_column(&table.headers, &["net", "netname", "signal"]);
    let ref_col = find_column(
        &table.headers,
        &["ref", "reference", "designator", "component"],
    );
    analysis.has_reference_column = ref_col.is_some();
    let pin_col = find_column(&table.headers, &["pin", "pad", "terminal"]);

    for (name, column) in [
        ("net", net_col),
        ("reference/designator", ref_col),
        ("pin/pad", pin_col),
    ] {
        if column.is_none() {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("netlist header has no {name} column")),
            ));
        }
    }

    let mut pin_nets = BTreeMap::<(String, String), BTreeSet<String>>::new();
    let mut pin_rows = BTreeMap::<(String, String, String), usize>::new();
    let mut net_pins = BTreeMap::<String, BTreeSet<(String, String)>>::new();
    for (line, row) in &table.rows {
        let net = net_col.map(|column| cell(row, column).trim()).unwrap_or("");
        let reference = ref_col.map(|column| cell(row, column).trim()).unwrap_or("");
        let pin = pin_col.map(|column| cell(row, column).trim()).unwrap_or("");
        let normalized_reference =
            (!is_unreleased_cell(reference)).then(|| normalize_reference(reference));

        if is_unreleased_cell(net) {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("netlist row {line} has no net name")),
            ));
        }
        if is_unreleased_cell(reference) {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("netlist row {line} has no reference")),
            ));
        } else if let Some(reference) = &normalized_reference {
            analysis.refs.insert(reference.clone());
            if !is_reference_designator(reference) {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "netlist row {} has unusual reference designator {:?}",
                        line, reference
                    )),
                ));
            }
        }
        if is_unreleased_cell(pin) {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("netlist row {line} has no pin/pad")),
            ));
        }

        if let Some(reference) = normalized_reference
            && !is_unreleased_cell(pin)
            && !is_unreleased_cell(net)
        {
            let net = net.to_string();
            let pin = pin.to_string();
            pin_nets
                .entry((reference.clone(), pin.clone()))
                .or_default()
                .insert(net.clone());
            *pin_rows
                .entry((reference.clone(), pin.clone(), net.clone()))
                .or_default() += 1;
            net_pins.entry(net).or_default().insert((reference, pin));
        }
    }

    for ((reference, pin), nets) in pin_nets {
        if nets.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "netlist assigns {reference}.{pin} to multiple nets: {}",
                    nets.into_iter().collect::<Vec<_>>().join(", ")
                )),
            ));
        }
    }

    for ((reference, pin, net), count) in pin_rows {
        if count > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "netlist repeats {reference}.{pin} on net {net} in {count} rows"
                )),
            ));
        }
    }

    for (net, pins) in net_pins {
        if pins.len() < 2 && !is_intentional_single_pin_net(&net) {
            let pin = pins
                .into_iter()
                .next()
                .map(|(reference, pin)| format!("{reference}.{pin}"))
                .unwrap_or_else(|| "unknown pin".to_string());
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("netlist net {net} has only one pin record ({pin})")),
            ));
        }
    }

    analysis
}

/// Fold punctuation and case in face aliases. Unknown spellings cannot supply a placement
/// side.
fn normalize_centroid_side(side: &str) -> Option<&'static str> {
    let normalized = side
        .chars()
        .filter(|ch| ch.is_ascii_alphanumeric())
        .collect::<String>()
        .to_ascii_lowercase();
    match normalized.as_str() {
        "top" | "front" | "f" | "t" | "fcu" | "toplayer" | "topsidelayer" | "topside"
        | "component" | "componentside" | "primary" => Some("top"),
        "bottom" | "back" | "b" | "bot" | "bcu" | "bottomlayer" | "bottomsidelayer"
        | "bottomside" | "solder" | "solderside" | "secondary" => Some("bottom"),
        _ => None,
    }
}

/// Recognize explicit no-connect names, numbered or delimited NC prefixes and exclusion
/// markers before warning on isolated nets.
fn is_intentional_single_pin_net(net: &str) -> bool {
    let normalized = net.to_ascii_lowercase();
    let compact = normalized
        .chars()
        .filter(|ch| ch.is_ascii_alphanumeric())
        .collect::<String>();
    matches!(compact.as_str(), "nc" | "noconnect" | "dnp" | "dni")
        || ["nc", "noconnect"].iter().any(|prefix| {
            normalized.strip_prefix(prefix).is_some_and(|suffix| {
                suffix
                    .as_bytes()
                    .first()
                    .is_some_and(|b| !b.is_ascii_alphabetic())
            })
        })
        || normalized.contains("no connect")
        || normalized.contains("not connected")
}
