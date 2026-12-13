//! Assembly CSV rendering, dialect metadata, numeric and identity decoding, and reconciliation.
//! The reader materializes the input fields, decoded rows and designator indexes.
//! Caller-supplied CSV has no adapter-level byte or row limit. Numeric parsing and
//! strict comparisons have costs that also depend on the represented values.

use super::*;
use std::str::FromStr;

impl AssemblyOutputs {
    /// Write one BOM row per group. Ordinary designators are space-separated.
    /// A group containing whitespace in a designator uses a tab followed by `json:`
    /// and a JSON array of complete names inside the CSV cell.
    pub fn bom_csv(&self) -> String {
        let mut output = "quantity,references,part,model,land_pattern\n".to_owned();
        for line in &self.bom {
            let references = encode_references(&line.references);
            output.push_str(&format!(
                "{},{},{},{},{}\n",
                line.quantity,
                csv(&references),
                csv(line.part.as_ref().map(PartRef::as_str).unwrap_or("")),
                csv(line.model.as_str()),
                csv(line.land_pattern.as_str())
            ));
        }
        output
    }

    /// Write board-local placement numbers in designator order for derived outputs.
    /// Rational coordinates and angles use integers or signed fractions. Other scalar
    /// classes use diagnostic text and may fail numeric re-import. Canonical assembly
    /// records retain the underlying scalars.
    pub fn pick_and_place_csv(&self) -> String {
        let mut output = "reference,part,land_pattern,x,y,rotation_degrees,side\n".to_owned();
        for row in &self.pick_and_place {
            output.push_str(&format!(
                "{},{},{},{},{},{},{}\n",
                csv(row.reference.as_str()),
                csv(row.part.as_ref().map(PartRef::as_str).unwrap_or("")),
                csv(row.land_pattern.as_str()),
                csv(&placement_number(&row.position.x)),
                csv(&placement_number(&row.position.y)),
                csv(&placement_number(&row.rotation_degrees)),
                match row.side {
                    BoardSide::Front => "front",
                    BoardSide::Back => "back",
                }
            ));
        }
        output
    }

    /// Writes an explicit DNP list for assembly documentation.
    pub fn dnp_csv(&self) -> String {
        let mut output = "reference,variant\n".to_owned();
        for instance in &self.dnp_instances {
            output.push_str(&format!(
                "{},{}\n",
                csv(instance.as_str()),
                csv(self
                    .variant
                    .as_ref()
                    .map(AssemblyVariantId::as_str)
                    .unwrap_or(""))
            ));
        }
        output
    }

    /// Describes each rendered CSV's exact parser dialect and columns.
    pub fn csv_dialect(document: AssemblyCsvDocument) -> AssemblyCsvDialect {
        let (name, columns) = match document {
            AssemblyCsvDocument::Bom => (
                "bom",
                vec!["quantity", "references", "part", "model", "land_pattern"],
            ),
            AssemblyCsvDocument::PickAndPlace => (
                "pick_and_place",
                vec![
                    "reference",
                    "part",
                    "land_pattern",
                    "x",
                    "y",
                    "rotation_degrees",
                    "side",
                ],
            ),
            AssemblyCsvDocument::Dnp => ("dnp", vec!["reference", "variant"]),
        };
        AssemblyCsvDialect {
            schema: "hypercircuit.assembly-csv-dialect".into(),
            schema_version: 1,
            document: name.into(),
            delimiter: ',',
            quote: '"',
            line_ending: "LF".into(),
            encoding: "UTF-8".into(),
            columns: columns.into_iter().map(str::to_owned).collect(),
            row_schema: Self::csv_row_json_schema(document),
        }
    }

    /// JSON Schema for one decoded row of a rendered assembly CSV.
    pub fn csv_row_json_schema(document: AssemblyCsvDocument) -> serde_json::Value {
        let dialect = match document {
            AssemblyCsvDocument::Bom => (
                "bom",
                vec!["quantity", "references", "part", "model", "land_pattern"],
            ),
            AssemblyCsvDocument::PickAndPlace => (
                "pick-and-place",
                vec![
                    "reference",
                    "part",
                    "land_pattern",
                    "x",
                    "y",
                    "rotation_degrees",
                    "side",
                ],
            ),
            AssemblyCsvDocument::Dnp => ("dnp", vec!["reference", "variant"]),
        };
        let properties = dialect
            .1
            .iter()
            .map(|column| {
                (
                    (*column).to_owned(),
                    serde_json::json!({ "type": "string" }),
                )
            })
            .collect::<serde_json::Map<_, _>>();
        serde_json::json!({
            "$schema": "https://json-schema.org/draft/2020-12/schema",
            "$id": format!("urn:hypercircuit:assembly-csv-row:{}:1", dialect.0),
            "type": "object",
            "additionalProperties": false,
            "required": dialect.1,
            "properties": properties
        })
    }

    /// Serializes and independently re-imports all assembly CSV documents.
    pub fn audit_csv_round_trip(&self) -> AssemblyRoundTripReport {
        self.audit_csv_documents(&self.bom_csv(), &self.pick_and_place_csv(), &self.dnp_csv())
    }

    /// Re-import caller-supplied CSV, retaining decoded rows and all structural or
    /// design mismatches. BOM grouping and order are significant. Placement and DNP
    /// rows are matched by designator. Unplaced fitted references always yield issues.
    pub fn audit_csv_documents(
        &self,
        bom_csv: &str,
        pick_and_place_csv: &str,
        dnp_csv: &str,
    ) -> AssemblyRoundTripReport {
        let mut issues = self
            .unplaced_instances
            .iter()
            .cloned()
            .map(AssemblyRoundTripIssue::UnplacedInstance)
            .collect::<Vec<_>>();
        let bom = parse_bom_csv(bom_csv, &mut issues);
        let pick_and_place = parse_pick_and_place_csv(pick_and_place_csv, &mut issues);
        let dnp = parse_dnp_csv(dnp_csv, &mut issues);
        reconcile_bom(&self.bom, &bom, &mut issues);
        reconcile_pick_and_place(&self.pick_and_place, &pick_and_place, &mut issues);
        reconcile_dnp(self, &dnp, &mut issues);
        AssemblyRoundTripReport {
            bom,
            pick_and_place,
            dnp,
            issues,
        }
    }
}

/// Prefix for an exact JSON string list inside the BOM references cell. The leading tab
/// cannot occur at the start of a canonical space-separated list of whitespace-free IDs.
const JSON_REFERENCES: &str = "\tjson:";

/// Preserve the compact space-separated field for simple IDs. Encode the complete group
/// as a tagged JSON string array when any ID contains Unicode whitespace.
fn encode_references(ids: &[CircuitInstanceId]) -> String {
    let names: Vec<_> = ids.iter().map(CircuitInstanceId::as_str).collect();
    if names.iter().any(|name| name.contains(char::is_whitespace)) {
        let list = serde_json::to_string(&names).expect("a list of strings serializes to JSON");
        format!("{JSON_REFERENCES}{list}")
    } else {
        names.join(" ")
    }
}

/// Recover whole names before validating them as instance IDs. A malformed tagged list
/// is a field error and cannot fall back to the whitespace-separated grammar.
fn decode_references(field: &str) -> Result<Vec<String>, serde_json::Error> {
    match field.strip_prefix(JSON_REFERENCES) {
        Some(list) => serde_json::from_str(list),
        None => Ok(field.split_whitespace().map(str::to_owned).collect()),
    }
}

/// Emit a canonical signed ratio for nonintegral rational values. Symbolic display
/// remains review text and may be refused by the numeric CSV reader.
fn placement_number(value: &Real) -> String {
    if let Some(rational) = value.exact_rational_ref()
        && !rational.is_integer()
    {
        let sign = if rational.is_negative() { "-" } else { "" };
        return format!("{sign}{}/{}", rational.numerator(), rational.denominator());
    }
    value.to_string()
}

/// Read a numeric literal or a canonical mixed fraction emitted by earlier releases.
/// In a mixed fraction the leading sign applies to the entire magnitude.
fn parse_placement_number(text: &str) -> Result<Real, hyperreal::Problem> {
    let Some((whole, fraction)) = text.split_once(' ') else {
        return Real::from_str(text);
    };
    let magnitude = whole.strip_prefix('-').unwrap_or(whole);
    let (numerator, denominator) = fraction
        .split_once('/')
        .ok_or(hyperreal::Problem::ParseError)?;
    if ![magnitude, numerator, denominator]
        .iter()
        .all(|part| !part.is_empty() && part.bytes().all(|byte| byte.is_ascii_digit()))
    {
        return Err(hyperreal::Problem::ParseError);
    }
    let value =
        magnitude.parse::<hyperreal::Rational>()? + fraction.parse::<hyperreal::Rational>()?;
    let signed = if whole.starts_with('-') {
        -value
    } else {
        value
    };
    if signed.to_string() != text {
        return Err(hyperreal::Problem::ParseError);
    }
    Ok(Real::from(signed))
}

/// Quote a CSV field containing a comma, quote or record terminator, doubling literal quotes.
fn csv(value: &str) -> String {
    if value.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", value.replace('"', "\"\""))
    } else {
        value.to_owned()
    }
}

/// One decoded CSV record with the starting physical line retained for diagnostics.
#[derive(Clone, Debug)]
struct CsvRecord {
    /// First physical line, counted from one.
    line: usize,
    /// Fields with outer quoting removed and doubled quotes unescaped.
    fields: Vec<String>,
}

/// Split comma-separated records with doubled-quote escapes and LF, CRLF or CR terminators.
/// Retain line breaks inside quoted fields and report the first syntax error.
fn parse_csv(
    input: &str,
    document: AssemblyCsvDocument,
) -> Result<Vec<CsvRecord>, AssemblyRoundTripIssue> {
    let mut records = Vec::new();
    let mut fields = Vec::new();
    let mut field = String::new();
    let mut chars = input.chars().peekable();
    let mut line = 1;
    let mut record_line = 1;
    let mut quoted = false;
    let mut quote_closed = false;
    let mut field_started = false;

    while let Some(ch) = chars.next() {
        if quoted {
            match ch {
                '"' if chars.peek() == Some(&'"') => {
                    chars.next();
                    field.push('"');
                }
                '"' => {
                    quoted = false;
                    quote_closed = true;
                }
                '\r' if chars.peek() != Some(&'\n') => {
                    field.push('\r');
                    line += 1;
                }
                '\n' => {
                    field.push('\n');
                    line += 1;
                }
                _ => field.push(ch),
            }
            continue;
        }
        if quote_closed && !matches!(ch, ',' | '\n' | '\r') {
            return Err(AssemblyRoundTripIssue::CsvSyntax {
                document,
                line,
                detail: "characters follow a closing quote".into(),
            });
        }
        match ch {
            '"' if !field_started => {
                quoted = true;
                field_started = true;
            }
            '"' => {
                return Err(AssemblyRoundTripIssue::CsvSyntax {
                    document,
                    line,
                    detail: "quote appears inside an unquoted field".into(),
                });
            }
            ',' => {
                fields.push(std::mem::take(&mut field));
                field_started = false;
                quote_closed = false;
            }
            '\n' => {
                fields.push(std::mem::take(&mut field));
                records.push(CsvRecord {
                    line: record_line,
                    fields: std::mem::take(&mut fields),
                });
                line += 1;
                record_line = line;
                field_started = false;
                quote_closed = false;
            }
            '\r' if chars.peek() == Some(&'\n') => {}
            '\r' => {
                fields.push(std::mem::take(&mut field));
                records.push(CsvRecord {
                    line: record_line,
                    fields: std::mem::take(&mut fields),
                });
                line += 1;
                record_line = line;
                field_started = false;
                quote_closed = false;
            }
            _ => {
                field.push(ch);
                field_started = true;
            }
        }
    }
    if quoted {
        return Err(AssemblyRoundTripIssue::CsvSyntax {
            document,
            line,
            detail: "unterminated quoted field".into(),
        });
    }
    if field_started || quote_closed || !fields.is_empty() {
        fields.push(field);
        records.push(CsvRecord {
            line: record_line,
            fields,
        });
    }
    Ok(records)
}

/// Require the declared column names in order and return data rows. Syntax or header
/// failures append one issue and yield no rows for this document.
fn records_with_header(
    input: &str,
    document: AssemblyCsvDocument,
    expected: &[&str],
    issues: &mut Vec<AssemblyRoundTripIssue>,
) -> Vec<CsvRecord> {
    let records = match parse_csv(input, document) {
        Ok(records) => records,
        Err(issue) => {
            issues.push(issue);
            return Vec::new();
        }
    };
    let Some((header, rows)) = records.split_first() else {
        issues.push(AssemblyRoundTripIssue::Header {
            document,
            expected: expected.iter().map(|field| (*field).to_owned()).collect(),
            parsed: Vec::new(),
        });
        return Vec::new();
    };
    let expected = expected
        .iter()
        .map(|field| (*field).to_owned())
        .collect::<Vec<_>>();
    if header.fields != expected {
        issues.push(AssemblyRoundTripIssue::Header {
            document,
            expected,
            parsed: header.fields.clone(),
        });
        return Vec::new();
    }
    rows.to_vec()
}

/// Record a width mismatch before any typed decoder indexes the row.
fn row_width(
    record: &CsvRecord,
    document: AssemblyCsvDocument,
    expected: usize,
    issues: &mut Vec<AssemblyRoundTripIssue>,
) -> bool {
    if record.fields.len() == expected {
        true
    } else {
        issues.push(AssemblyRoundTripIssue::RowWidth {
            document,
            line: record.line,
            expected,
            parsed: record.fields.len(),
        });
        false
    }
}

/// Attach the document, physical line, column name and original decoded text to a field error.
fn invalid_field(
    document: AssemblyCsvDocument,
    record: &CsvRecord,
    field: &str,
    index: usize,
) -> AssemblyRoundTripIssue {
    AssemblyRoundTripIssue::InvalidField {
        document,
        line: record.line,
        field: field.into(),
        value: record.fields[index].clone(),
    }
}

/// Decode groups, verify quantities and track repeated designators across the document.
fn parse_bom_csv(input: &str, issues: &mut Vec<AssemblyRoundTripIssue>) -> Vec<BomLine> {
    let document = AssemblyCsvDocument::Bom;
    let records = records_with_header(
        input,
        document,
        &["quantity", "references", "part", "model", "land_pattern"],
        issues,
    );
    let mut output = Vec::new();
    let mut seen = BTreeSet::new();
    for record in records {
        if !row_width(&record, document, 5, issues) {
            continue;
        }
        let Ok(quantity) = record.fields[0].parse::<usize>() else {
            issues.push(invalid_field(document, &record, "quantity", 0));
            continue;
        };
        let Ok(names) = decode_references(&record.fields[1]) else {
            issues.push(invalid_field(document, &record, "references", 1));
            continue;
        };
        let mut references = Vec::with_capacity(names.len());
        let mut valid = true;
        for value in names {
            match CircuitInstanceId::new(value) {
                Ok(reference) => {
                    if !seen.insert(reference.clone()) {
                        issues.push(AssemblyRoundTripIssue::DuplicateReference {
                            document,
                            reference: reference.clone(),
                        });
                    }
                    references.push(reference);
                }
                Err(_) => {
                    issues.push(invalid_field(document, &record, "references", 1));
                    valid = false;
                }
            }
        }
        if quantity != references.len() {
            issues.push(AssemblyRoundTripIssue::BomQuantity {
                line: record.line,
                declared: quantity,
                references: references.len(),
            });
        }
        let part = if record.fields[2].is_empty() {
            None
        } else {
            match PartRef::new(record.fields[2].clone()) {
                Ok(part) => Some(part),
                Err(_) => {
                    issues.push(invalid_field(document, &record, "part", 2));
                    valid = false;
                    None
                }
            }
        };
        let model = match DeviceModelId::new(record.fields[3].clone()) {
            Ok(model) => model,
            Err(_) => {
                issues.push(invalid_field(document, &record, "model", 3));
                continue;
            }
        };
        let land_pattern = match LandPatternId::new(record.fields[4].clone()) {
            Ok(pattern) => pattern,
            Err(_) => {
                issues.push(invalid_field(document, &record, "land_pattern", 4));
                continue;
            }
        };
        if valid {
            output.push(BomLine {
                part,
                model,
                land_pattern,
                quantity,
                references,
            });
        }
    }
    output
}

/// Decode identifiers, exact numeric literals and the front/back token. Skip malformed rows
/// while preserving their diagnostics and any repeated references.
fn parse_pick_and_place_csv(
    input: &str,
    issues: &mut Vec<AssemblyRoundTripIssue>,
) -> Vec<PickAndPlaceRow> {
    let document = AssemblyCsvDocument::PickAndPlace;
    let records = records_with_header(
        input,
        document,
        &[
            "reference",
            "part",
            "land_pattern",
            "x",
            "y",
            "rotation_degrees",
            "side",
        ],
        issues,
    );
    let mut output = Vec::new();
    let mut seen = BTreeSet::new();
    for record in records {
        if !row_width(&record, document, 7, issues) {
            continue;
        }
        let reference = match CircuitInstanceId::new(record.fields[0].clone()) {
            Ok(reference) => reference,
            Err(_) => {
                issues.push(invalid_field(document, &record, "reference", 0));
                continue;
            }
        };
        if !seen.insert(reference.clone()) {
            issues.push(AssemblyRoundTripIssue::DuplicateReference {
                document,
                reference: reference.clone(),
            });
        }
        let part = if record.fields[1].is_empty() {
            None
        } else {
            match PartRef::new(record.fields[1].clone()) {
                Ok(part) => Some(part),
                Err(_) => {
                    issues.push(invalid_field(document, &record, "part", 1));
                    continue;
                }
            }
        };
        let land_pattern = match LandPatternId::new(record.fields[2].clone()) {
            Ok(pattern) => pattern,
            Err(_) => {
                issues.push(invalid_field(document, &record, "land_pattern", 2));
                continue;
            }
        };
        let x = match parse_placement_number(&record.fields[3]) {
            Ok(value) => value,
            Err(_) => {
                issues.push(invalid_field(document, &record, "x", 3));
                continue;
            }
        };
        let y = match parse_placement_number(&record.fields[4]) {
            Ok(value) => value,
            Err(_) => {
                issues.push(invalid_field(document, &record, "y", 4));
                continue;
            }
        };
        let rotation_degrees = match parse_placement_number(&record.fields[5]) {
            Ok(value) => value,
            Err(_) => {
                issues.push(invalid_field(document, &record, "rotation_degrees", 5));
                continue;
            }
        };
        let side = match record.fields[6].as_str() {
            "front" => BoardSide::Front,
            "back" => BoardSide::Back,
            _ => {
                issues.push(invalid_field(document, &record, "side", 6));
                continue;
            }
        };
        output.push(PickAndPlaceRow {
            reference,
            part,
            land_pattern,
            position: Point2::new(x, y),
            rotation_degrees,
            side,
        });
    }
    output
}

/// Decode unpopulated designators and optional variant names, recording duplicates.
fn parse_dnp_csv(input: &str, issues: &mut Vec<AssemblyRoundTripIssue>) -> Vec<AssemblyDnpRow> {
    let document = AssemblyCsvDocument::Dnp;
    let records = records_with_header(input, document, &["reference", "variant"], issues);
    let mut output = Vec::new();
    let mut seen = BTreeSet::new();
    for record in records {
        if !row_width(&record, document, 2, issues) {
            continue;
        }
        let reference = match CircuitInstanceId::new(record.fields[0].clone()) {
            Ok(reference) => reference,
            Err(_) => {
                issues.push(invalid_field(document, &record, "reference", 0));
                continue;
            }
        };
        if !seen.insert(reference.clone()) {
            issues.push(AssemblyRoundTripIssue::DuplicateReference {
                document,
                reference: reference.clone(),
            });
        }
        let variant = if record.fields[1].is_empty() {
            None
        } else {
            match AssemblyVariantId::new(record.fields[1].clone()) {
                Ok(variant) => Some(variant),
                Err(_) => {
                    issues.push(invalid_field(document, &record, "variant", 1));
                    continue;
                }
            }
        };
        output.push(AssemblyDnpRow { reference, variant });
    }
    output
}

/// Append missing and unexpected designators in sorted order for a pair of row indexes.
fn reconcile_reference_sets<T, U>(
    document: AssemblyCsvDocument,
    expected: &BTreeMap<CircuitInstanceId, T>,
    parsed: &BTreeMap<CircuitInstanceId, U>,
    issues: &mut Vec<AssemblyRoundTripIssue>,
) {
    for reference in expected.keys() {
        if !parsed.contains_key(reference) {
            issues.push(AssemblyRoundTripIssue::MissingReference {
                document,
                reference: reference.clone(),
            });
        }
    }
    for reference in parsed.keys() {
        if !expected.contains_key(reference) {
            issues.push(AssemblyRoundTripIssue::UnexpectedReference {
                document,
                reference: reference.clone(),
            });
        }
    }
}

/// Record a design-field difference with the originating document and optional designator.
fn mismatch(
    document: AssemblyCsvDocument,
    reference: Option<&CircuitInstanceId>,
    field: AssemblyCsvField,
    expected: impl Into<String>,
    parsed: impl Into<String>,
    issues: &mut Vec<AssemblyRoundTripIssue>,
) {
    issues.push(AssemblyRoundTripIssue::FieldMismatch {
        document,
        reference: reference.cloned(),
        field,
        expected: expected.into(),
        parsed: parsed.into(),
    });
}

/// Use an empty cell for an absent part handle during field reconciliation.
fn optional_part(part: Option<&PartRef>) -> &str {
    part.map(PartRef::as_str).unwrap_or("")
}

/// Compare part, model and footprint for each reference, then require canonical group and row order.
fn reconcile_bom(
    expected: &[BomLine],
    parsed: &[BomLine],
    issues: &mut Vec<AssemblyRoundTripIssue>,
) {
    /// The three fields shared by every reference in one fitted BOM group.
    type BomFacts = (Option<PartRef>, DeviceModelId, LandPatternId);
    let flatten = |lines: &[BomLine]| {
        lines
            .iter()
            .flat_map(|line| {
                line.references.iter().cloned().map(|reference| {
                    (
                        reference,
                        (
                            line.part.clone(),
                            line.model.clone(),
                            line.land_pattern.clone(),
                        ),
                    )
                })
            })
            .collect::<BTreeMap<CircuitInstanceId, BomFacts>>()
    };
    let expected_map = flatten(expected);
    let parsed_map = flatten(parsed);
    reconcile_reference_sets(AssemblyCsvDocument::Bom, &expected_map, &parsed_map, issues);
    for (reference, (expected_part, expected_model, expected_pattern)) in &expected_map {
        let Some((parsed_part, parsed_model, parsed_pattern)) = parsed_map.get(reference) else {
            continue;
        };
        if expected_part != parsed_part {
            mismatch(
                AssemblyCsvDocument::Bom,
                Some(reference),
                AssemblyCsvField::Part,
                optional_part(expected_part.as_ref()),
                optional_part(parsed_part.as_ref()),
                issues,
            );
        }
        if expected_model != parsed_model {
            mismatch(
                AssemblyCsvDocument::Bom,
                Some(reference),
                AssemblyCsvField::Model,
                expected_model.as_str(),
                parsed_model.as_str(),
                issues,
            );
        }
        if expected_pattern != parsed_pattern {
            mismatch(
                AssemblyCsvDocument::Bom,
                Some(reference),
                AssemblyCsvField::LandPattern,
                expected_pattern.as_str(),
                parsed_pattern.as_str(),
                issues,
            );
        }
    }
    if expected_map == parsed_map && expected != parsed {
        mismatch(
            AssemblyCsvDocument::Bom,
            None,
            AssemblyCsvField::Grouping,
            "canonical grouped BOM",
            "noncanonical grouping or ordering",
            issues,
        );
    }
}

/// Match placed references by name. Compare coordinates and angles through the strict
/// scalar predicate and retain its stage and need on an undecided comparison.
fn reconcile_pick_and_place(
    expected: &[PickAndPlaceRow],
    parsed: &[PickAndPlaceRow],
    issues: &mut Vec<AssemblyRoundTripIssue>,
) {
    let expected = expected
        .iter()
        .map(|row| (row.reference.clone(), row))
        .collect::<BTreeMap<_, _>>();
    let parsed = parsed
        .iter()
        .map(|row| (row.reference.clone(), row))
        .collect::<BTreeMap<_, _>>();
    reconcile_reference_sets(
        AssemblyCsvDocument::PickAndPlace,
        &expected,
        &parsed,
        issues,
    );
    for (reference, expected) in &expected {
        let Some(parsed) = parsed.get(reference) else {
            continue;
        };
        if expected.part != parsed.part {
            mismatch(
                AssemblyCsvDocument::PickAndPlace,
                Some(reference),
                AssemblyCsvField::Part,
                optional_part(expected.part.as_ref()),
                optional_part(parsed.part.as_ref()),
                issues,
            );
        }
        if expected.land_pattern != parsed.land_pattern {
            mismatch(
                AssemblyCsvDocument::PickAndPlace,
                Some(reference),
                AssemblyCsvField::LandPattern,
                expected.land_pattern.as_str(),
                parsed.land_pattern.as_str(),
                issues,
            );
        }
        for (field, retained, imported) in [
            (
                AssemblyCsvField::PositionX,
                &expected.position.x,
                &parsed.position.x,
            ),
            (
                AssemblyCsvField::PositionY,
                &expected.position.y,
                &parsed.position.y,
            ),
            (
                AssemblyCsvField::RotationDegrees,
                &expected.rotation_degrees,
                &parsed.rotation_degrees,
            ),
        ] {
            match hyperlimit::compare_reals(retained, imported, crate::PREDICATE_POLICY) {
                hyperlimit::PredicateOutcome::Decided {
                    value: std::cmp::Ordering::Equal,
                    ..
                } => {}
                hyperlimit::PredicateOutcome::Decided { .. } => mismatch(
                    AssemblyCsvDocument::PickAndPlace,
                    Some(reference),
                    field,
                    placement_number(retained),
                    placement_number(imported),
                    issues,
                ),
                hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
                    issues.push(AssemblyRoundTripIssue::UndecidedPlacement {
                        reference: reference.clone(),
                        field,
                        needed,
                        stage,
                    })
                }
            }
        }
        if expected.side != parsed.side {
            mismatch(
                AssemblyCsvDocument::PickAndPlace,
                Some(reference),
                AssemblyCsvField::Side,
                format!("{:?}", expected.side),
                format!("{:?}", parsed.side),
                issues,
            );
        }
    }
}

/// Compare the set of unpopulated references and the optional variant attached to each.
fn reconcile_dnp(
    expected: &AssemblyOutputs,
    parsed: &[AssemblyDnpRow],
    issues: &mut Vec<AssemblyRoundTripIssue>,
) {
    let expected = expected
        .dnp_instances
        .iter()
        .map(|reference| (reference.clone(), expected.variant.as_ref()))
        .collect::<BTreeMap<_, _>>();
    let parsed = parsed
        .iter()
        .map(|row| (row.reference.clone(), row.variant.as_ref()))
        .collect::<BTreeMap<_, _>>();
    reconcile_reference_sets(AssemblyCsvDocument::Dnp, &expected, &parsed, issues);
    for (reference, expected_variant) in &expected {
        let Some(parsed_variant) = parsed.get(reference) else {
            continue;
        };
        if expected_variant != parsed_variant {
            mismatch(
                AssemblyCsvDocument::Dnp,
                Some(reference),
                AssemblyCsvField::Variant,
                expected_variant
                    .map(AssemblyVariantId::as_str)
                    .unwrap_or(""),
                parsed_variant.map(AssemblyVariantId::as_str).unwrap_or(""),
                issues,
            );
        }
    }
}
