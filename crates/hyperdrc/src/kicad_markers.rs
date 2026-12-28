//! KiCad user-layer review graphics for active findings. Create a standalone board
//! or edit a copy of source text. Neither route changes original copper geometry or
//! recovers exact source boundaries from report points.

use std::hash::{Hash, Hasher};

use crate::report::{Report, ReviewError, Severity, Violation, ViolationPolygon};

/// Build a standalone marker board with error and warning user layers. Draw polygon
/// outlines, dashed holes, location circles and at most one text label per active
/// occurrence. Values use six decimal places in board units. No geometry means no
/// marker.
///
/// Return [`ReviewError::NonFinite`] for nonfinite active geometry. No layer stack,
/// nets or other design objects are imported. The resulting projection is intended
/// for visual review.
pub fn report_to_kicad_markers(report: &Report) -> Result<String, ReviewError> {
    let mut out = String::new();
    out.push_str("(kicad_pcb\n");
    out.push_str("  (version 20240108)\n");
    out.push_str("  (generator \"hyperdrc\")\n");
    out.push_str("  (generator_version \"hyperdrc-marker-output\")\n");
    out.push_str("  (general\n    (thickness 1.6)\n  )\n");
    out.push_str("  (paper \"A4\")\n");
    out.push_str("  (layers\n");
    out.push_str("    (0 \"F.Cu\" signal)\n");
    out.push_str("    (31 \"B.Cu\" signal)\n");
    out.push_str("    (44 \"User.1\" user \"HYPERDRC_ERROR\")\n");
    out.push_str("    (45 \"User.2\" user \"HYPERDRC_WARNING\")\n");
    out.push_str("  )\n");
    out.push_str("  (setup\n");
    out.push_str(
        "    (pcbplotparams\n      (layerselection 0x00000000_00000000_00003000_00000000)\n    )\n",
    );
    out.push_str("  )\n");

    append_markers(&mut out, report)?;
    out.push_str(")\n");
    Ok(out)
}

/// Insert the same markers inside the root of a copy of one `kicad_pcb` expression.
/// Preserve existing bytes, including whitespace and quoted text. Add missing user
/// layers to the direct layer table or create a table. Prefer numbers 44 and 45 with
/// fallbacks 50 and 51.
///
/// # Errors
///
/// Return [`ReviewError::Board`] on malformed list structure, duplicate layer tables
/// or occupied marker numbers without a fallback. Nonfinite active geometry also
/// fails. This is a structural edit with no full KiCad version or design validation.
/// Use the original board for each run because earlier markers are retained.
pub fn merge_report_into_kicad_board(source: &str, report: &Report) -> Result<String, ReviewError> {
    let (end, table) = crate::sexp::insertion_sites(source, "kicad_pcb", "layers")
        .map_err(|e| ReviewError::Board(e.to_string()))?;
    let mut board = source[..end].to_owned();
    let mut additions = String::new();
    for (mut id, layer, label) in [
        (44, "User.1", "HYPERDRC_ERROR"),
        (45, "User.2", "HYPERDRC_WARNING"),
    ] {
        if let Some((_, table)) = &table {
            if table
                .children()
                .iter()
                .any(|entry| entry.atom_at(1) == Some(layer))
            {
                continue;
            }
            let occupied = |number| {
                table
                    .children()
                    .iter()
                    .any(|entry| entry.i32_at(0) == Some(number))
            };
            // Older boards often reserve 44 and 45 for Edge.Cuts and Margin.
            if occupied(id) {
                id += 6;
            }
            if occupied(id) {
                return Err(ReviewError::Board(format!(
                    "layer number {id} already in use"
                )));
            }
        }
        additions.push_str(&format!("    ({id} \"{layer}\" user \"{label}\")\n"));
    }
    if let Some((close, _)) = table {
        board.insert_str(close, &additions);
    } else {
        board.push_str("  (layers\n");
        board.push_str(&additions);
        board.push_str("  )\n");
    }
    append_markers(&mut board, report)?;
    board.push_str(&source[end..]);
    Ok(board)
}

/// Validate active geometry and choose one marker radius from one percent of the
/// larger extent clamped to 0.10–1.00 mm. Include occurrence order in marker
/// identity.
fn append_markers(out: &mut String, report: &Report) -> Result<(), ReviewError> {
    let marker_radius = report.overlay_bounds()?.map_or(0.50, |bounds| {
        (bounds.marker_span() * 0.01).clamp(0.10, 1.00)
    });
    for (index, violation) in report.violations.iter().enumerate() {
        append_violation_markers(out, violation, index, marker_radius);
    }
    Ok(())
}

/// Emit outlines before point markers, then label the first available anchor for this
/// finding.
fn append_violation_markers(out: &mut String, violation: &Violation, index: usize, radius: f64) {
    let layer = marker_layer(violation.severity());
    for (polygon_index, polygon) in violation.polygons().iter().enumerate() {
        append_polygon_marker(out, violation, index, polygon_index, polygon, layer);
    }
    for (point_index, point) in violation.locations().iter().enumerate() {
        append_circle_marker(out, violation, index, point_index, *point, radius, layer);
    }
    if let Some(anchor) = violation_anchor(violation) {
        append_text_marker(out, violation, index, anchor, layer);
    }
}

/// Write the exterior as a solid unfilled outline and its holes as dashed outlines.
/// Skip rings shorter than two vertices and use the polygon index to scope each hole
/// ID.
fn append_polygon_marker(
    out: &mut String,
    violation: &Violation,
    index: usize,
    polygon_index: usize,
    polygon: &ViolationPolygon,
    layer: &str,
) {
    if polygon.exterior.len() < 2 {
        return;
    }
    out.push_str("  (gr_poly\n");
    out.push_str("    (pts");
    for point in &polygon.exterior {
        out.push_str(&format!(" (xy {:.6} {:.6})", point[0], point[1]));
    }
    out.push_str(")\n");
    out.push_str(&format!(
        "    (stroke (width 0.100000) (type solid))\n    (fill none)\n    (layer \"{layer}\")\n    (uuid {})\n",
        marker_uuid(violation.id(), index, polygon_index, "polygon")
    ));
    out.push_str("  )\n");
    for (hole_index, hole) in polygon.holes.iter().enumerate() {
        if hole.len() < 2 {
            continue;
        }
        out.push_str("  (gr_poly\n");
        out.push_str("    (pts");
        for point in hole {
            out.push_str(&format!(" (xy {:.6} {:.6})", point[0], point[1]));
        }
        out.push_str(")\n");
        out.push_str(&format!(
            "    (stroke (width 0.050000) (type dash))\n    (fill none)\n    (layer \"{layer}\")\n    (uuid {})\n",
            marker_uuid(violation.id(), index, hole_index, &format!("hole-{polygon_index}"))
        ));
        out.push_str("  )\n");
    }
}

/// Draw a fixed-width circle on the severity layer with a radius endpoint on the
/// positive X axis.
fn append_circle_marker(
    out: &mut String,
    violation: &Violation,
    index: usize,
    point_index: usize,
    point: [f64; 2],
    radius: f64,
    layer: &str,
) {
    out.push_str(&format!(
        "  (gr_circle\n    (center {:.6} {:.6})\n    (end {:.6} {:.6})\n    (stroke (width 0.100000) (type solid))\n    (fill none)\n    (layer \"{layer}\")\n    (uuid {})\n  )\n",
        point[0],
        point[1],
        point[0] + radius,
        point[1],
        marker_uuid(violation.id(), index, point_index, "point")
    ));
}

/// Place the severity and escaped check name at the supplied board location, left and
/// bottom justified.
fn append_text_marker(
    out: &mut String,
    violation: &Violation,
    index: usize,
    point: [f64; 2],
    layer: &str,
) {
    let label = format!(
        "{} {}",
        match violation.severity() {
            Severity::Error => "ERROR",
            Severity::Warning => "WARNING",
        },
        violation.check()
    );
    out.push_str(&format!(
        "  (gr_text \"{}\"\n    (at {:.6} {:.6} 0)\n    (layer \"{layer}\")\n    (effects (font (size 1.000000 1.000000) (thickness 0.150000)) (justify left bottom))\n    (uuid {})\n  )\n",
        escape_kicad_string(&label),
        point[0],
        point[1],
        marker_uuid(violation.id(), index, 0, "text")
    ));
}

/// Prefer the first point, then the first vertex of the first polygon. Return no
/// anchor when both are absent.
fn violation_anchor(violation: &Violation) -> Option<[f64; 2]> {
    violation.locations().first().copied().or_else(|| {
        violation
            .polygons()
            .first()
            .and_then(|polygon| polygon.exterior.first().copied())
    })
}

/// Map errors to `User.1` and warnings to `User.2`.
fn marker_layer(severity: Severity) -> &'static str {
    match severity {
        Severity::Error => "User.1",
        Severity::Warning => "User.2",
    }
}

/// Format two hashes of the display ID, occurrence, subindex and marker role as a
/// UUID-shaped label. The hash is toolchain dependent and does not guarantee global
/// uniqueness or authenticate evidence.
fn marker_uuid(id: &str, index: usize, sub_index: usize, kind: &str) -> String {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    id.hash(&mut hasher);
    index.hash(&mut hasher);
    sub_index.hash(&mut hasher);
    kind.hash(&mut hasher);
    let left = hasher.finish();
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    kind.hash(&mut hasher);
    sub_index.hash(&mut hasher);
    index.hash(&mut hasher);
    id.hash(&mut hasher);
    let right = hasher.finish();
    let bytes = [
        ((left >> 56) & 0xff) as u8,
        ((left >> 48) & 0xff) as u8,
        ((left >> 40) & 0xff) as u8,
        ((left >> 32) & 0xff) as u8,
        ((left >> 24) & 0xff) as u8,
        ((left >> 16) & 0xff) as u8,
        ((left >> 8) & 0xff) as u8,
        (left & 0xff) as u8,
        ((right >> 56) & 0xff) as u8,
        ((right >> 48) & 0xff) as u8,
        ((right >> 40) & 0xff) as u8,
        ((right >> 32) & 0xff) as u8,
        ((right >> 24) & 0xff) as u8,
        ((right >> 16) & 0xff) as u8,
        ((right >> 8) & 0xff) as u8,
        (right & 0xff) as u8,
    ];
    format!(
        "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        bytes[0],
        bytes[1],
        bytes[2],
        bytes[3],
        bytes[4],
        bytes[5],
        bytes[6],
        bytes[7],
        bytes[8],
        bytes[9],
        bytes[10],
        bytes[11],
        bytes[12],
        bytes[13],
        bytes[14],
        bytes[15]
    )
}

/// Escape quotes and backslashes, flatten line breaks and tabs, and replace
/// unsupported characters with question marks.
fn escape_kicad_string(value: &str) -> String {
    value
        .chars()
        .flat_map(|ch| match ch {
            '\\' => "\\\\".chars().collect::<Vec<_>>(),
            '"' => "\\\"".chars().collect::<Vec<_>>(),
            '\n' | '\r' | '\t' => " ".chars().collect::<Vec<_>>(),
            ch if ch.is_ascii_graphic() || ch == ' ' => vec![ch],
            _ => "?".chars().collect::<Vec<_>>(),
        })
        .collect()
}

/// Parse generated and merged marker expressions and verify layer and identifier
/// ownership.
#[cfg(test)]
mod tests {
    use crate::report::{Report, Severity, Violation, ViolationPolygon, report_summary};

    use super::{merge_report_into_kicad_board, report_to_kicad_markers};

    /// Require standalone layer records, outlines, point graphics and a severity
    /// label.
    #[test]
    fn kicad_markers_write_user_layer_graphics() {
        let violations = vec![
            Violation::new(
                "poly",
                Severity::Error,
                vec!["F.Cu".to_string()],
                None,
                vec![ViolationPolygon {
                    area: 1.0,
                    exterior: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0]],
                    holes: Vec::new(),
                }],
                Vec::new(),
                Some("bad \"poly\"".to_string()),
            ),
            Violation::new(
                "point",
                Severity::Warning,
                vec!["B.Cu".to_string()],
                None,
                Vec::new(),
                vec![[2.0, 3.0]],
                None,
            ),
        ];
        let report = Report {
            files: Vec::new(),
            inputs: Vec::new(),
            diagnostics: Vec::new(),
            coverage: Default::default(),
            violation_count: 2,
            waived_count: 0,
            waived_violations: Vec::new(),
            summary: report_summary(&violations, 0),
            violations,
        };

        let board = report_to_kicad_markers(&report).unwrap();

        assert!(board.starts_with("(kicad_pcb"));
        assert!(board.contains("(44 \"User.1\" user \"HYPERDRC_ERROR\")"));
        assert!(board.contains("(45 \"User.2\" user \"HYPERDRC_WARNING\")"));
        assert!(board.contains("(gr_poly"));
        assert!(board.contains("(gr_circle"));
        assert!(board.contains("(gr_text \"ERROR poly\""));
        assert!(board.contains("(layer \"User.1\")"));
        assert!(board.contains("(layer \"User.2\")"));
    }

    /// Verify preservation of the copper entry and final newline alongside inserted
    /// markers.
    #[test]
    fn kicad_markers_merge_into_existing_board_copy() {
        let violation = Violation::new(
            "point",
            Severity::Warning,
            vec!["F.Cu".to_string()],
            None,
            Vec::new(),
            vec![[2.0, 3.0]],
            None,
        );
        let report = Report {
            files: Vec::new(),
            inputs: Vec::new(),
            diagnostics: Vec::new(),
            coverage: Default::default(),
            violation_count: 1,
            waived_count: 0,
            waived_violations: Vec::new(),
            summary: report_summary(std::slice::from_ref(&violation), 0),
            violations: vec![violation],
        };
        let source = "(kicad_pcb\n  (version 20240108)\n  (layers\n    (0 \"F.Cu\" signal)\n    (31 \"B.Cu\" signal)\n  )\n)\n";

        let board = merge_report_into_kicad_board(source, &report).unwrap();

        assert!(board.starts_with("(kicad_pcb"));
        assert!(board.contains("(0 \"F.Cu\" signal)"));
        assert!(board.contains("(44 \"User.1\" user \"HYPERDRC_ERROR\")"));
        assert!(board.contains("(45 \"User.2\" user \"HYPERDRC_WARNING\")"));
        assert!(board.contains("(gr_circle"));
        assert!(board.ends_with(")\n"));
    }

    /// Match a direct board layer table even if quoted text and nested lists
    /// contain the same spelling. Keep graphics inside the root on one line.
    #[test]
    fn merge_into_compact_board_with_decoys() {
        let report = crate::report::review_fixture();
        let source = r#"(kicad_pcb (title_block (title "(layers) µ")) (footprint "x" (pad "1" smd rect (layers "F.Cu"))) (layers (0 "F.Cu" signal "User.1") (31 "B.Cu" signal)))  "#;
        let text = merge_report_into_kicad_board(source, &report).unwrap();
        let board = crate::sexp::parse(&text).unwrap();
        assert_eq!(board.named_children("gr_circle").count(), 2);
        let layers = board.named_child("layers").unwrap();
        for name in ["User.1", "User.2"] {
            assert_eq!(
                layers
                    .children()
                    .iter()
                    .filter(|l| l.atom_at(1) == Some(name))
                    .count(),
                1
            );
        }
        assert!(text.contains(r#"(title "(layers) µ")"#));
        assert!(text.ends_with(")  "));
    }

    /// Equal hole indices on different polygons must have distinct UUIDs.
    #[test]
    fn marker_ids_include_the_hole_owner() {
        let mut report = crate::report::review_fixture();
        let polygons = [0., 10.].map(|a| ViolationPolygon {
            area: 15.,
            exterior: vec![[a, 0.], [a + 4., 0.], [a + 4., 4.], [a, 4.]],
            holes: vec![vec![[a + 1., 1.], [a + 2., 1.], [a + 2., 2.], [a + 1., 2.]]],
        });
        report.violations[0] =
            crate::report::review_fixture_finding("first", polygons.into(), vec![[2., 3.]]);
        let text = report_to_kicad_markers(&report).unwrap();
        let board = crate::sexp::parse(&text).unwrap();
        let ids: std::collections::HashSet<_> = board
            .named_children("gr_poly")
            .map(|poly| poly.named_child("uuid").unwrap().atom_at(1).unwrap())
            .collect();
        assert_eq!(ids.len(), 4);
    }

    /// Preserve Edge.Cuts when its number matches the standalone marker default.
    /// Do not publish an invalid board when both choices are occupied.
    #[test]
    fn layer_conflicts_and_invalid_boards_are_explicit() {
        let report = crate::report::review_fixture();
        let source = r#"(kicad_pcb (layers (44 "Edge.Cuts" user) (45 "Margin" user)))"#;
        let text = merge_report_into_kicad_board(source, &report).unwrap();
        assert!(text.contains(r#"(44 "Edge.Cuts" user)"#));
        assert!(text.contains(r#"(50 "User.1" user"#));
        assert!(text.contains(r#"(51 "User.2" user"#));
        for invalid in [
            "(kicad_pcb",
            "(kicad_pcb) (extra)",
            "(other)",
            "(kicad_pcb (layers) (layers))",
            r#"(kicad_pcb (layers (44 "Edge.Cuts" user) (50 "other" user)))"#,
        ] {
            assert!(matches!(
                merge_report_into_kicad_board(invalid, &report),
                Err(crate::report::ReviewError::Board(_))
            ));
        }
    }
}
