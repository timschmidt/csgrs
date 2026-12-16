//! Validate part rows, group designators and collect evidence for assembly review.

use super::*;

/// Check required procurement fields, fitted quantities, part reuse and assembly risks.
/// Unfitted rows retain identity and quantity checks but supply no placement metadata.
pub(super) fn analyze_bom(artifact: &TextArtifact) -> ArtifactAnalysis {
    let mut analysis = ArtifactAnalysis::default();
    let Some(table) = parse_table(&artifact.text) else {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM file has no parseable rows".to_string()),
        ));
        return analysis;
    };
    if table.rows.is_empty() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM file has no component rows".to_string()),
        ));
    }

    let ref_col = find_column(&table.headers, &["ref", "reference", "designator"]);
    analysis.has_reference_column = ref_col.is_some();
    let part_col = find_column(&table.headers, BOM_PART_COLUMNS);
    // A "Manufacturer Part Number" header alone supplies no manufacturer name.
    let manufacturer_col =
        find_column(&table.headers, &["manufacturer", "mfr", "maker"]).filter(|&index| {
            Some(index) != part_col && !table.headers[index].key.contains("manufacturerpart")
        });
    let supplier_col = find_column(
        &table.headers,
        &[
            "supplier",
            "vendor",
            "distributor",
            "sku",
            "ordercode",
            "orderable",
        ],
    );
    let lifecycle_col = find_column(
        &table.headers,
        &[
            "lifecycle",
            "life cycle",
            "status",
            "partstatus",
            "part status",
        ],
    );
    let alternate_col = find_column(
        &table.headers,
        &[
            "alternate",
            "alternates",
            "approvedalternate",
            "approved alternate",
            "substitute",
            "substitution",
            "secondsource",
            "second source",
        ],
    );
    let value_col = find_column(&table.headers, &["value", "description"]);
    let package_col = find_column(&table.headers, &["package", "footprint", "case"]);
    let qty_col = find_column(&table.headers, &["qty", "quantity"]);
    let unit_cost_col = find_column(
        &table.headers,
        &[
            "unitcost",
            "unit cost",
            "price",
            "cost",
            "extendedcost",
            "extended cost",
        ],
    );
    let population_col = find_column(
        &table.headers,
        &[
            "population",
            "populate",
            "fitted",
            "fit",
            "mount",
            "mounted",
        ],
    );
    let variant_col = find_column(
        &table.headers,
        &[
            "assemblyoption",
            "assembly option",
            "buildvariant",
            "build variant",
            "variant",
            "variantname",
            "variant name",
            "bomvariant",
            "bom variant",
        ],
    );
    let rotation_col = find_column(&table.headers, CENTROID_ROTATION_COLUMNS)
        .filter(|&index| !table.headers[index].key.contains("orientationmark"));
    let polarity_col = find_column(
        &table.headers,
        &[
            "polarity",
            "pin1",
            "pin 1",
            "orientationmark",
            "orientation mark",
            "cathode",
            "anode",
            "marking",
        ],
    );
    let moisture_col = find_column(
        &table.headers,
        &[
            "msl",
            "moisture",
            "moisturesensitivity",
            "moisture sensitivity",
            "bake",
            "drypack",
            "dry pack",
        ],
    );
    let height_col = find_column(
        &table.headers,
        &[
            "height",
            "maxheight",
            "max height",
            "componentheight",
            "component height",
            "zheight",
            "z height",
        ],
    );
    let side_col = find_column(
        &table.headers,
        &[
            "side",
            "mountside",
            "mount side",
            "assemblyside",
            "assembly side",
            "layer",
        ],
    );
    let compliance_col = find_column(
        &table.headers,
        &[
            "compliance",
            "rohs",
            "reach",
            "leadfree",
            "lead free",
            "materialdeclaration",
            "material declaration",
        ],
    );
    let traceability_col = find_column(
        &table.headers,
        &[
            "traceability",
            "lot",
            "lotcode",
            "lot code",
            "datecode",
            "date code",
            "coc",
            "certificate",
        ],
    );
    let source_control_col = find_column(
        &table.headers,
        &[
            "sourcecontrol",
            "source control",
            "approvedvendor",
            "approved vendor",
            "AVL",
            "authorized",
        ],
    );

    if ref_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no reference/designator column".to_string()),
        ));
    }
    if part_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no part number, manufacturer part, or value column".to_string()),
        ));
    }
    if qty_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no quantity column".to_string()),
        ));
    }
    if manufacturer_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no manufacturer column".to_string()),
        ));
    }
    if supplier_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some(
                "BOM header has no supplier, distributor, SKU, or orderable part column"
                    .to_string(),
            ),
        ));
    }
    if lifecycle_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no lifecycle/status column".to_string()),
        ));
    }
    if alternate_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no approved alternate/substitute column".to_string()),
        ));
    }
    if value_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no value or description column".to_string()),
        ));
    }
    if package_col.is_none() {
        analysis.violations.push(artifact_violation(
            &artifact.path,
            Some("BOM header has no footprint, package, or case column".to_string()),
        ));
    }
    let mut occurrences = BTreeMap::<String, usize>::new();
    let mut mpn_values = BTreeMap::<String, BTreeSet<String>>::new();
    let mut mpn_packages = BTreeMap::<String, BTreeSet<String>>::new();
    let mut mpn_manufacturers = BTreeMap::<String, BTreeSet<String>>::new();
    let mut mpn_suppliers = BTreeMap::<String, BTreeSet<String>>::new();
    let mut mpn_lifecycle = BTreeMap::<String, BTreeSet<String>>::new();
    let mut supplier_parts = BTreeMap::<String, BTreeSet<String>>::new();
    let mut row_sides = BTreeMap::<String, BTreeSet<String>>::new();
    for (line, row) in &table.rows {
        let not_populated = is_not_populated_row(row)
            || population_col
                .is_some_and(|column| is_not_populated_population_cell(cell(row, column)));
        let references = ref_col
            .map(|column| cell(row, column))
            .filter(|value| !is_unreleased_cell(value))
            .map(split_references)
            .unwrap_or_default();
        if ref_col.is_some() && references.is_empty() && !not_populated {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("BOM row {line} has no reference designator")),
            ));
        }
        if ref_col.is_some() {
            for reference in &references {
                *occurrences.entry(reference.clone()).or_default() += 1;
                if !not_populated {
                    analysis.refs.insert(reference.clone());
                } else {
                    analysis.not_populated_refs.insert(reference.clone());
                }
                if !is_reference_designator(reference) {
                    analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {} has unusual reference designator {:?}",
                            line, reference
                        )),
                    ));
                }
            }
        }
        if let Some(column) = variant_col
            && !not_populated
            && let Some(variant) = released_bom_key(cell(row, column))
        {
            analysis
                .assembly_variants
                .entry(variant)
                .or_default()
                .extend(references.iter().cloned());
        }
        if let Some(column) = side_col
            && !not_populated
        {
            let side = cell(row, column).trim().to_ascii_lowercase();
            if !side.is_empty() {
                if matches!(
                    side.as_str(),
                    "top" | "bottom" | "front" | "back" | "f" | "b" | "f.cu" | "b.cu"
                ) {
                    let side = normalize_side(&side).to_string();
                    for reference in &references {
                        row_sides
                            .entry(reference.clone())
                            .or_default()
                            .insert(side.clone());
                        analysis
                            .sides
                            .entry(reference.clone())
                            .or_default()
                            .insert(side.clone());
                    }
                } else {
                    analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {} has invalid assembly side value {:?}",
                            line,
                            cell(row, column)
                        )),
                    ));
                }
            }
        }
        if let Some(column) = part_col
            && is_unreleased_cell(cell(row, column))
            && !not_populated
        {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("BOM row {line} has no populated part identifier")),
            ));
        }
        if let Some(column) = manufacturer_col
            && is_unreleased_cell(cell(row, column))
            && !not_populated
        {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("BOM row {line} has no populated manufacturer")),
            ));
        }
        if let Some(column) = supplier_col
            && is_unreleased_cell(cell(row, column))
            && !not_populated
        {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM row {line} has no populated supplier/distributor/SKU"
                )),
            ));
        }
        if let Some(column) = lifecycle_col
            && !not_populated
        {
            let lifecycle = cell(row, column).trim();
            if is_unreleased_cell(lifecycle) {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!("BOM row {line} has no populated lifecycle/status")),
                ));
            } else if is_risky_lifecycle(lifecycle) {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {} lifecycle/status {:?} requires procurement review",
                        line, lifecycle
                    )),
                ));
            }
        }
        if let Some(column) = alternate_col
            && is_unreleased_cell(cell(row, column))
            && !not_populated
        {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM row {line} has no approved alternate/substitute"
                )),
            ));
        }
        if !not_populated
            && let (Some(part_column), Some(alternate_column)) = (part_col, alternate_col)
        {
            let part = released_bom_key(cell(row, part_column));
            let alternate = released_bom_key(cell(row, alternate_column));
            if let (Some(part), Some(alternate)) = (part, alternate)
                && part == alternate
            {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {line} approved alternate/substitute is the same as the primary part"
                    )),
                ));
            }
        }
        if let Some(column) = value_col
            && is_unreleased_cell(cell(row, column))
            && !not_populated
        {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("BOM row {line} has no populated value/description")),
            ));
        }
        if let Some(column) = package_col
            && is_unreleased_cell(cell(row, column))
            && !not_populated
        {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("BOM row {line} has no populated footprint/package")),
            ));
        }
        if !not_populated
            && let Some(part_column) = part_col
            && let Some(part) = released_bom_key(cell(row, part_column))
        {
            if let Some(value) = value_col.and_then(|column| released_bom_key(cell(row, column))) {
                mpn_values.entry(part.clone()).or_default().insert(value);
            }
            if let Some(package) =
                package_col.and_then(|column| released_bom_key(cell(row, column)))
            {
                mpn_packages
                    .entry(part.clone())
                    .or_default()
                    .insert(package);
            }
            if let Some(column) = manufacturer_col
                && let Some(manufacturer) = released_bom_key(cell(row, column))
            {
                mpn_manufacturers
                    .entry(part.clone())
                    .or_default()
                    .insert(manufacturer);
            }
            if let Some(column) = supplier_col
                && let Some(supplier) = released_bom_key(cell(row, column))
            {
                mpn_suppliers
                    .entry(part.clone())
                    .or_default()
                    .insert(supplier.clone());
                supplier_parts
                    .entry(supplier)
                    .or_default()
                    .insert(part.clone());
            }
            if let Some(column) = lifecycle_col
                && let Some(lifecycle) = released_bom_key(cell(row, column))
            {
                mpn_lifecycle
                    .entry(part.clone())
                    .or_default()
                    .insert(lifecycle);
            }
        }
        if !not_populated {
            // The same descriptions feed every package-class test. Only the
            // traceability check also uses lifecycle status.
            let descriptions = [part_col, value_col, package_col, lifecycle_col]
                .map(|column| column.map(|index| cell(row, index).to_ascii_lowercase()));
            let parts = &descriptions[..3];
            if likely_through_hole_bom_row(&references, parts) {
                analysis
                    .through_hole_refs
                    .extend(references.iter().cloned());
            }
            if likely_inspection_sensitive_bom_row(parts) {
                analysis
                    .inspection_sensitive_refs
                    .extend(references.iter().cloned());
            }
            if likely_programmable_bom_row(parts) {
                analysis
                    .programmable_refs
                    .extend(references.iter().cloned());
            }
            if likely_polarized_bom_row(&references, parts) {
                analysis.polarized_refs.extend(references.iter().cloned());
                match polarity_col {
                    Some(column) if !is_unreleased_cell(cell(row, column)) => {}
                    Some(_) => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely contains polarized or pin-1-sensitive parts but has no populated polarity/orientation note"
                        )),
                    )),
                    None => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely contains polarized or pin-1-sensitive parts but BOM has no polarity/orientation column"
                        )),
                    )),
                }
            }
            if likely_moisture_sensitive_bom_row(parts) {
                analysis
                    .moisture_sensitive_refs
                    .extend(references.iter().cloned());
                match moisture_col {
                    Some(column) if !is_unreleased_cell(cell(row, column)) => {}
                    Some(_) => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely uses an MSL-sensitive package but has no populated moisture/MSL handling note"
                        )),
                    )),
                    None => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely uses an MSL-sensitive package but BOM has no moisture/MSL column"
                        )),
                    )),
                }
            }
            if likely_reflow_sensitive_bom_row(parts) {
                analysis
                    .reflow_sensitive_refs
                    .extend(references.iter().cloned());
            }
            if likely_thermal_validation_bom_row(parts) {
                analysis
                    .thermal_validation_refs
                    .extend(references.iter().cloned());
            }
            if likely_low_standoff_bom_row(parts) {
                analysis
                    .low_standoff_refs
                    .extend(references.iter().cloned());
            }
            if likely_press_fit_bom_row(parts) {
                analysis.press_fit_refs.extend(references.iter().cloned());
            }
            if likely_wire_bond_bom_row(parts) {
                analysis.wire_bond_refs.extend(references.iter().cloned());
            }
            if likely_traceability_sensitive_bom_row(&descriptions) {
                // IPC J-STD-001H frames assembly acceptance as process and
                // material-control evidence, while IPC-7351B makes package
                // class central to land-pattern/assembly interpretation. These
                // BOM heuristics therefore ask for explicit lot/date-code or
                // certificate traceability on packages and lifecycle states
                // that often drive production risk.
                match traceability_col {
                    Some(column) if !is_unreleased_cell(cell(row, column)) => {}
                    Some(_) => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely needs lot/date-code or certificate traceability but has no populated traceability note"
                        )),
                    )),
                    None => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely needs lot/date-code or certificate traceability but BOM has no traceability column"
                        )),
                    )),
                }
            }
            if likely_regulatory_sensitive_bom_row(parts) {
                match compliance_col {
                    Some(column) if !is_unreleased_cell(cell(row, column)) => {}
                    Some(_) => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely needs RoHS/REACH/lead-free compliance evidence but has no populated compliance note"
                        )),
                    )),
                    None => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely needs RoHS/REACH/lead-free compliance evidence but BOM has no compliance column"
                        )),
                    )),
                }
            }
            if likely_source_control_sensitive_bom_row(parts) {
                match source_control_col {
                    Some(column) if !is_unreleased_cell(cell(row, column)) => {}
                    Some(_) => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely needs approved-vendor/source-control evidence but has no populated source-control note"
                        )),
                    )),
                    None => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely needs approved-vendor/source-control evidence but BOM has no source-control column"
                        )),
                    )),
                }
            }
            if likely_height_sensitive_bom_row(&references, parts) {
                match height_col {
                    Some(column) => match exceeds_height_limit(cell(row, column)) {
                        Ok(true) => analysis.tall_component_refs.extend(references.iter().cloned()),
                        Ok(false) => {}
                        Err(Problem::Exhausted) => analysis.violations.push(artifact_violation(
                            &artifact.path,
                            Some(format!("BOM row {line} has unavailable exact height {:?}: Exhausted",cell(row,column))),
                        )),
                        Err(_) => analysis.violations.push(artifact_violation(
                            &artifact.path,
                            Some(format!(
                                "BOM row {line} likely needs component-height review but has no valid populated height"
                            )),
                        )),
                    },
                    None => analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!(
                            "BOM row {line} likely needs component-height review but BOM has no component-height column"
                        )),
                    )),
                }
            }
            if let Some(column) = rotation_col {
                let rotation_text = cell(row, column).trim();
                if !rotation_text.is_empty() {
                    match normalized_rotation(rotation_text) {
                        Ok(rotation) => {
                            for reference in &references {
                                analysis
                                    .rotations
                                    .entry(reference.clone())
                                    .or_default()
                                    .insert(rotation.clone());
                            }
                        }
                        Err(problem) => analysis.violations.push(artifact_violation(
                            &artifact.path,
                            Some(format!(
                                "BOM row {} has {} rotation/orientation value {:?}: {problem:?}",
                                line,
                                numeric_failure_kind(problem),
                                rotation_text
                            )),
                        )),
                    }
                }
            }
            if let Some(value) = value_col.and_then(|column| released_bom_key(cell(row, column))) {
                for reference in &references {
                    analysis
                        .values
                        .entry(reference.clone())
                        .or_default()
                        .insert(value.clone());
                }
            }
            if let Some(package) =
                package_col.and_then(|column| released_bom_key(cell(row, column)))
            {
                for reference in &references {
                    analysis
                        .packages
                        .entry(reference.clone())
                        .or_default()
                        .insert(package.clone());
                }
            }
        }
        if let Some(column) = qty_col {
            let quantity_text = cell(row, column).trim();
            let quantity = parse_quantity(quantity_text);
            if quantity_text.is_empty() {
                if !not_populated {
                    analysis.violations.push(artifact_violation(
                        &artifact.path,
                        Some(format!("BOM row {line} has no populated quantity")),
                    ));
                }
            } else if let Err(problem) = quantity {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {line} has {} quantity {quantity_text:?}: {problem:?}",
                        numeric_failure_kind(problem)
                    )),
                ));
            }
            let quantity = quantity.ok();
            if let Some(quantity) = quantity
                && quantity != references.len()
                && !not_populated
            {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {} quantity {} does not match {} reference designator(s)",
                        line,
                        quantity,
                        references.len()
                    )),
                ));
            }
            if let Some(quantity) = quantity
                && quantity > 0
                && not_populated
            {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {} is marked DNP/DNI but has nonzero quantity {}",
                        line, quantity
                    )),
                ));
            }
            if let Some(0) = quantity
                && !not_populated
            {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {line} has zero quantity but is not marked DNP/DNI or not fitted"
                    )),
                ));
            }
        }
        if let Some(column) = unit_cost_col
            && !not_populated
        {
            let cost_text = cell(row, column).trim();
            if is_unreleased_cell(cost_text) {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {line} has no populated unit cost or price"
                    )),
                ));
            } else if parse_non_negative_money(cost_text).is_none() {
                analysis.violations.push(artifact_violation(
                    &artifact.path,
                    Some(format!(
                        "BOM row {} has invalid unit cost/price {:?}",
                        line, cost_text
                    )),
                ));
            }
        }
    }

    for (reference, count) in occurrences {
        if count > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!("BOM reference {reference} appears in {count} rows")),
            ));
        }
    }
    for (reference, sides) in row_sides {
        if sides.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM reference {reference} appears with multiple assembly sides: {}",
                    join_set(&sides)
                )),
            ));
        }
    }
    for (part, values) in mpn_values {
        if values.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM part {part} is used with multiple values/descriptions: {}",
                    values.into_iter().collect::<Vec<_>>().join(", ")
                )),
            ));
        }
    }
    for (part, packages) in mpn_packages {
        if packages.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM part {part} is used with multiple footprints/packages: {}",
                    packages.into_iter().collect::<Vec<_>>().join(", ")
                )),
            ));
        }
    }
    for (part, manufacturers) in mpn_manufacturers {
        if manufacturers.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM part {part} is used with multiple manufacturers: {}",
                    manufacturers.into_iter().collect::<Vec<_>>().join(", ")
                )),
            ));
        }
    }
    for (part, suppliers) in mpn_suppliers {
        if suppliers.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM part {part} is used with multiple supplier/distributor/SKU values: {}",
                    suppliers.into_iter().collect::<Vec<_>>().join(", ")
                )),
            ));
        }
    }
    for (part, lifecycle_values) in mpn_lifecycle {
        if lifecycle_values.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM part {part} is used with multiple lifecycle/status values: {}",
                    lifecycle_values.into_iter().collect::<Vec<_>>().join(", ")
                )),
            ));
        }
    }
    for (supplier, parts) in supplier_parts {
        if parts.len() > 1 {
            analysis.violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "BOM supplier/distributor/SKU value {supplier} is assigned to multiple parts: {}",
                    parts.into_iter().collect::<Vec<_>>().join(", ")
                )),
            ));
        }
    }

    analysis
}

/// Separate grouped designators at whitespace, commas, semicolons and pipes before expanding
/// non-placeholder ranges.
fn split_references(value: &str) -> Vec<String> {
    value
        .split(|ch: char| ch.is_whitespace() || matches!(ch, ',' | ';' | '|'))
        .map(str::trim)
        .filter(|reference| !reference.is_empty())
        .filter(|reference| !is_unreleased_cell(reference))
        .flat_map(expand_reference_token)
        .collect()
}

/// Expand at most 501 increasing same-prefix designators, retaining leading zero width. Leave
/// unsupported and ambiguous ranges as one label for review.
fn expand_reference_token(token: &str) -> Vec<String> {
    let normalized = normalize_reference(token);
    let Some((start, end)) = normalized.split_once('-') else {
        return vec![normalized];
    };
    let Some((start_prefix, start_number)) = split_reference_designator(start) else {
        return vec![normalized];
    };
    let Some((end_prefix, end_number)) = split_reference_designator(end) else {
        return vec![normalized];
    };
    if start_prefix != end_prefix || start_number > end_number || end_number - start_number > 500 {
        return vec![normalized];
    }

    let start_digits = &start[start_prefix.len()..];
    let end_digits = &end[end_prefix.len()..];
    let width = if start_digits.starts_with('0') {
        start_digits.len()
    } else {
        0
    };
    if end_digits.len() > 1 && end_digits.starts_with('0') && end_digits.len() != width {
        return vec![normalized];
    }
    (start_number..=end_number)
        .map(|number| format!("{start_prefix}{number:0width$}"))
        .collect()
}

/// Check a positive component height against the strict handoff limit.
/// When a decimal power cannot be materialized, use the significand length
/// to bound the magnitude before attempting any expensive comparison.
fn exceeds_height_limit(value: &str) -> Result<bool, Problem> {
    let text = NumericUnit::Millimeters.number(value);
    let limit = TALL_COMPONENT_HEIGHT_MM;
    match text.parse::<Rational>() {
        Ok(height) if height > Rational::zero() => Ok(height > Rational::from(limit)),
        Ok(_) => Err(Problem::OutOfRange),
        Err(Problem::Exhausted) => {
            // For a nonzero decimal with at most n digits, 10^-n <= |m| < 10^n.
            // An exponent of magnitude > n puts m*10^e above 10 or below 1.
            // Check the spelling independently of the reason parsing exhausted.
            const { assert!(TALL_COMPONENT_HEIGHT_MM >= 1 && TALL_COMPONENT_HEIGHT_MM < 10) };
            let (base, exponent) = text.split_once(['e', 'E']).ok_or(Problem::Exhausted)?;
            let digits = exponent.strip_prefix(['+', '-']).unwrap_or(exponent);
            if digits.is_empty()
                || !digits.bytes().all(|b| b.is_ascii_digit())
                || digits.parse::<usize>().unwrap_or(usize::MAX) <= base.len()
            {
                return Err(Problem::Exhausted);
            }
            let significand = base.parse::<Rational>()?;
            if significand <= Rational::zero() {
                return Err(Problem::OutOfRange);
            }
            Ok(!exponent.starts_with('-'))
        }
        Err(problem) => Err(problem),
    }
}

/// Permit one currency marker and optional groups of three integer digits.
/// Keep the exact scalar reader for fractions and scientific notation.
fn parse_non_negative_money(value: &str) -> Option<Scalar> {
    let value = value.trim();
    let currency = ['$', '€', '£'];
    let value = value
        .strip_prefix(currency)
        .or_else(|| value.strip_suffix(currency))
        .unwrap_or(value)
        .trim();
    let compact;
    let numeric = if value.contains(',') {
        let unsigned = value.strip_prefix(['+', '-']).unwrap_or(value);
        let (integer, tail) =
            unsigned.split_at(unsigned.find(['.', 'e', 'E']).unwrap_or(unsigned.len()));
        let mut groups = integer.split(',');
        let first = groups.next()?;
        if !(1..=3).contains(&first.len())
            || !first.bytes().all(|b| b.is_ascii_digit())
            || groups.any(|g| g.len() != 3 || !g.bytes().all(|b| b.is_ascii_digit()))
            || tail.contains(',')
        {
            return None;
        }
        compact = value.replace(',', "");
        compact.as_str()
    } else {
        value
    };
    let numeric = crate::scalar::parse_source_scalar(numeric)?;
    crate::scalar::ge(&numeric, &Scalar::zero()).then_some(numeric)
}

/// Fold known BOM face aliases to top or bottom. The caller rejects unknown spellings before
/// collecting evidence.
fn normalize_side(side: &str) -> &'static str {
    match side {
        "top" | "front" | "f" | "f.cu" => "top",
        "bottom" | "back" | "b" | "b.cu" => "bottom",
        _ => "unknown",
    }
}

/// Accept any materializable exact integer spelling in the platform count range.
/// Keep exponent exhaustion distinct from fractional, negative and oversized counts.
fn parse_quantity(value: &str) -> Result<usize, Problem> {
    if let Ok(integer) = value.parse::<usize>() {
        return Ok(integer);
    }
    let integer = u64::try_from(value.parse::<Rational>()?)?;
    usize::try_from(integer).map_err(|_| Problem::OutOfRange)
}

/// Search every cell for explicit assembly exclusion wording, even without a dedicated
/// population field.
fn is_not_populated_row(row: &[String]) -> bool {
    row.iter().any(|cell| is_not_populated_text(cell))
}

/// Recognize exclusion flags and common prose instructions after ASCII case folding.
fn is_not_populated_text(value: &str) -> bool {
    let normalized = value.trim().to_ascii_lowercase();
    matches!(
        normalized.as_str(),
        "dnp"
            | "dni"
            | "dnf"
            | "do not populate"
            | "do not install"
            | "do not fit"
            | "not populated"
            | "not fitted"
            | "not installed"
            | "no fit"
            | "nofit"
            | "unfitted"
            | "unplaced"
            | "exclude"
            | "excluded"
    ) || has_any(
        &normalized,
        &[
            "do not populate",
            "do not install",
            "do not fit",
            "not fitted",
            "not populated",
            "no stuff",
        ],
    )
}

/// Accept negative, off and zero flags only in the designated population field.
fn is_not_populated_population_cell(value: &str) -> bool {
    is_not_populated_text(value)
        || matches!(
            value.trim().to_ascii_lowercase().as_str(),
            "false" | "no" | "n" | "0" | "off"
        )
}

/// Use reference families and descriptions to flag polarity, pin-one and terminal orientation
/// risks.
fn likely_polarized_bom_row(references: &[String], descriptions: &[Option<String>]) -> bool {
    references.iter().any(|reference| {
        split_reference_designator(reference).is_some_and(|(prefix, _)| {
            matches!(
                prefix,
                "D" | "LED" | "U" | "Q" | "J" | "P" | "SW" | "K" | "BT"
            )
        })
    }) || row_text_matches(
        descriptions,
        &[
            "diode",
            "led",
            "schottky",
            "tvs",
            "zener",
            "mosfet",
            "transistor",
            "ic",
            "mcu",
            "processor",
            "connector",
            "header",
            "switch",
            "electrolytic",
            "polarized",
            "pin 1",
            "pin-1",
        ],
    )
}

/// Flag array, flat-pack and module descriptions for moisture handling evidence.
fn likely_moisture_sensitive_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "bga", "lga", "qfn", "dfn", "wlcsp", "csp", "qfp", "tqfp", "module",
        ],
    )
}

/// Identify fine-pitch and array package text for oven profile review.
fn likely_reflow_sensitive_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "bga",
            "lga",
            "qfn",
            "dfn",
            "wlcsp",
            "csp",
            "ucsp",
            "fbga",
            "ubga",
            "flip chip",
            "flip-chip",
            "qfp",
            "tqfp",
            "lqfp",
            "fine pitch",
            "fine-pitch",
            "module",
        ],
    )
}

/// Flag low-clearance, leadless or array packages for residue and wash guidance.
fn likely_low_standoff_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "bga",
            "lga",
            "qfn",
            "dfn",
            "wlcsp",
            "csp",
            "ucsp",
            "flip chip",
            "flip-chip",
            "land grid",
            "no-lead",
            "no lead",
            "leadless",
        ],
    )
}

/// Recognize heat-transfer hardware and power components that warrant thermal review.
fn likely_thermal_validation_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "heatsink",
            "heat sink",
            "heat spreader",
            "thermal pad",
            "thermal slug",
            "exposed pad",
            "power module",
            "powerstage",
            "power stage",
            "buck regulator",
            "boost regulator",
            "dc-dc",
            "dcdc",
            "ldo",
            "linear regulator",
            "mosfet",
            "gan fet",
            "sic fet",
            "high power led",
            "high-power led",
            "power led",
            "hot swap",
            "load switch",
            "motor driver",
            "h-bridge",
        ],
    )
}

/// Find insertion and compliant-pin terms that need tooling and hole tolerances.
fn likely_press_fit_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "press-fit",
            "press fit",
            "pressfit",
            "compliant pin",
            "compliant-pin",
            "eye of needle",
            "eye-of-needle",
            "solderless connector",
            "press-in",
            "press in",
        ],
    )
}

/// Identify die, wire-bond and encapsulation terms that warrant bond process review.
fn likely_wire_bond_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "wire bond",
            "wire-bond",
            "wirebond",
            "bond pad",
            "bondable",
            "chip on board",
            "chip-on-board",
            "bare die",
            "known good die",
            "kgt die",
            "die attach",
            "glob top",
            "dam and fill",
            "cob",
        ],
    )
}

/// Flag connector and switch designators or process wording suggestive of manual, selective
/// or wave soldering.
fn likely_through_hole_bom_row(references: &[String], descriptions: &[Option<String>]) -> bool {
    references.iter().any(|reference| {
        split_reference_designator(reference).is_some_and(|(prefix, _)| {
            matches!(prefix, "J" | "P" | "CN" | "CON" | "K" | "SW" | "T")
        })
    }) || row_text_matches(
        descriptions,
        &[
            "through-hole",
            "through hole",
            "tht",
            "pht",
            "pin header",
            "header",
            "terminal block",
            "barrel jack",
            "switch",
            "relay",
            "connector",
            "press-fit",
            "press fit",
        ],
    )
}

/// Identify hidden joints on arrays and flip chips for inspection planning.
fn likely_inspection_sensitive_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "bga",
            "lga",
            "wlcsp",
            "csp",
            "ucsp",
            "fbga",
            "ubga",
            "flip chip",
            "flip-chip",
        ],
    )
}

/// Recognize controller, radio, memory and firmware terms for programming and test review.
fn likely_programmable_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "mcu",
            "microcontroller",
            "processor",
            "fpga",
            "cpld",
            "soc",
            "flash",
            "eeprom",
            "bootloader",
            "firmware",
            "esp32",
            "stm32",
            "nrf52",
            "nrf53",
            "module",
            "wifi",
            "bluetooth",
            "radio module",
        ],
    )
}

/// Use designator families and mechanical part terms to decide which populated heights need
/// checking.
fn likely_height_sensitive_bom_row(references: &[String], descriptions: &[Option<String>]) -> bool {
    references.iter().any(|reference| {
        split_reference_designator(reference).is_some_and(|(prefix, _)| {
            matches!(
                prefix,
                "J" | "P" | "CN" | "CON" | "SW" | "BT" | "K" | "L" | "T"
            )
        })
    }) || row_text_matches(
        descriptions,
        &[
            "connector",
            "header",
            "usb",
            "jack",
            "switch",
            "button",
            "battery",
            "terminal",
            "inductor",
            "transformer",
            "relay",
            "heatsink",
            "module",
            "display",
        ],
    )
}

/// Consider lifecycle status as well as component descriptions when checking lot and
/// certificate evidence.
fn likely_traceability_sensitive_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "bga",
            "csp",
            "lga",
            "qfn",
            "dfn",
            "mcu",
            "processor",
            "fpga",
            "flash",
            "memory",
            "radio",
            "wireless",
            "crystal",
            "oscillator",
            "tvs",
            "esd",
            "connector",
            "battery",
            "engineering sample",
            "sample",
            "allocation",
            "last time buy",
            "ltb",
        ],
    )
}

/// Flag part classes for material and compliance documentation based on their exported
/// descriptions.
fn likely_regulatory_sensitive_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "connector",
            "cable",
            "battery",
            "fuse",
            "relay",
            "display",
            "led",
            "module",
            "wireless",
            "radio",
            "antenna",
            "power supply",
            "adapter",
        ],
    )
}

/// Flag likely vendor-sensitive components for an approved source or authorization record.
fn likely_source_control_sensitive_bom_row(descriptions: &[Option<String>]) -> bool {
    row_text_matches(
        descriptions,
        &[
            "mcu",
            "processor",
            "fpga",
            "asic",
            "module",
            "wireless",
            "radio",
            "connector",
            "battery",
            "crystal",
            "oscillator",
            "regulator",
            "pmic",
        ],
    )
}

/// Match the lowercase spelling of any present candidate cell against the handoff vocabulary.
fn row_text_matches(descriptions: &[Option<String>], needles: &[&str]) -> bool {
    descriptions
        .iter()
        .flatten()
        .any(|text| has_any(text, needles))
}

/// Recognize procurement warnings such as samples, limited supply and retirement notices.
fn is_risky_lifecycle(value: &str) -> bool {
    let normalized = value.to_ascii_lowercase();
    has_any(
        &normalized,
        &[
            "obsolete",
            "discontinued",
            "deprecated",
            "inactive",
            "eol",
            "end of life",
            "not recommended",
            "not for new design",
            "nrnd",
            "last time buy",
            "ltb",
            "preliminary",
            "preview",
            "sample",
            "engineering sample",
            "prototype only",
            "allocation",
            "shortage",
        ],
    )
}
