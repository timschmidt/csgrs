//! Source declarations, command boundaries and fixed-point fields at the Gerber reader.
#![cfg(feature = "gerber-io")]

use csgrs::{
    GeometryCertainty, GeometryContext, Real,
    io::{
        IoError,
        gerber::{export_gerber, import_gerber, import_gerber_with_context},
    },
};
use hypercurve::{CurveRegion2, Point2, RegionPointLocation};

/// Exercise source decoding independently of the native predicate policy.
const POLICIES: [GeometryContext; 2] =
    [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512];

/// Require the source line on lexical failures, including after valid exposures.
fn rejected(data: &str, line: usize) {
    for context in POLICIES {
        match import_gerber_with_context(data.as_bytes(), context) {
            Err(IoError::GerberParsing(detail)) => {
                assert!(detail.contains(&format!("line {line}:")), "{data:?} {detail}")
            },
            Err(other) => panic!("expected source error for {data:?}, got {other:?}"),
            Ok(_) => panic!("accepted {data:?}"),
        }
    }
}

/// Import a single filled image and retain its certified native decision receipt.
fn image(data: &str, context: GeometryContext) -> CurveRegion2 {
    let result = import_gerber_with_context(data.as_bytes(), context).unwrap();
    assert_eq!(result.certainty, GeometryCertainty::Certified);
    let (region, strings, paths) = result.value;
    assert!(strings.is_empty() && paths.is_empty());
    region
}

/// Test an integer point against the actual constructed set.
fn location(region: &CurveRegion2, x: i64, y: i64) -> RegionPointLocation {
    region
        .classify_point(&Point2::from_values(x, y).into())
        .unwrap()
}

/// The locked parser uses only the first two X digits even when Y disagrees.
#[test]
fn gerber_requires_a_single_valid_grid() {
    for digits in [
        "46Y45", "46Y", "46Y466", "460Y46", "47Y47", "06Y06", "4aY4a", "66Y-6",
    ] {
        rejected(&format!("%MOMM*%\n%FSLAX{digits}*%\nM02*\n"), 2);
    }
    rejected("%FSLAX46Y46*%\n%MOMM*%\n%FSLAX46Y46*%\nM02*", 3);
    rejected("%MOMM*%\nX1D02*\nM02*", 2);
}

/// Padding counts towards field width, but an explicit sign does not.
/// Reject before the dependency can overflow during conversion to millionths.
#[test]
fn gerber_field_width_precedes_numeric_conversion() {
    for omit in ['L', 'T'] {
        for instruction in [
            "X00001D02*",
            "Y-00001D03*",
            "G01X0Y00000D01*",
            "G03X0Y0I00000J0D01*",
            "G02X0Y0I0J-00000D01*",
            "X9223372036854775807D02*",
            "X-9223372036854775808D02*",
        ] {
            rejected(
                &format!(
                    "%FS{omit}AX22Y22*%\n%MOMM*%\n%ADD10R,2X2*%\nD10*\nX0Y0D03*\n{instruction}\nM02*"
                ),
                6,
            );
        }
    }
}

/// Never adopt a suffix match when a malformed field precedes a valid D code.
#[test]
fn gerber_rejects_partial_coordinate_matches() {
    for instruction in [
        "X1X2Y3D02*",
        "Y1X2D02*",
        "X1.2Y3D02*",
        "X1Y-D02*",
        "X--1D02*",
        "X+Y1D02*",
        "X1Y2junkD02*",
        "G01X1Y2Y3D01*",
        "X1Y2I1D02*",
        "G03X0Y1I0I1J2D01*",
        "X1Y1D003*",
        "X1Y2D02",
        "G36X1Y1D02*",
    ] {
        rejected(&format!("%FSLAX46Y46*%\n%MOMM*%\n{instruction}\nM02*"), 3);
    }
}

/// Trailing omission must count digits after each sign. Explicit plus signs
/// on the second axis used to erase the X value and move Y into its place.
#[test]
fn gerber_signed_modal_fields_preserve_axes() {
    for context in POLICIES {
        for (format, anchor, next) in [
            ("LA", "X-0300Y+0400", "X+0200"),
            ("TA", "X-03Y+04", "X+02"),
            ("LI", "X-0300Y+0400", "X+0500"),
            ("TI", "X-03Y+04", "X+05"),
        ] {
            let source = format!(
                "%FS{format}X22Y22*%\n%MOMM*%\n%ADD10R,2X2*%\nD10*\n{anchor}D02*\n{next}D03*\nM02*"
            );
            let region = image(&source, context);
            assert_eq!(region.filled_area().unwrap(), Some(Real::from(4)));
            assert_eq!(
                location(&region, 2, 4),
                RegionPointLocation::Inside,
                "{source}"
            );
            assert_eq!(location(&region, 1, 5), RegionPointLocation::Boundary);
            assert_eq!(location(&region, 2, 0), RegionPointLocation::Outside);
        }
    }
}

/// Packed mode and operation commands are separate, even after a comment.
/// All four vertices survive import, quantization and a second import.
#[test]
fn gerber_packed_records_preserve_the_whole_region() {
    let source = "G04 X+9999999Y1D03*%FSLAX22Y22*%%MOMM*%\r\nG36*X0Y0D02*G01*X300D01*Y200D01*X0D01*Y0D01*G37*M02*";
    for context in POLICIES {
        let region = image(source, context);
        let replay = import_gerber(&export_gerber(&region).unwrap()).unwrap().0;
        for set in [&region, &replay] {
            assert_eq!(set.filled_area().unwrap(), Some(Real::from(6)));
            for (x, y) in [(0, 0), (3, 0), (3, 2), (0, 2)] {
                assert_eq!(location(set, x, y), RegionPointLocation::Boundary);
            }
        }
    }
}

/// Neither a second command on the same line nor a second end marker can
/// conceal a malformed field or publish material after the end of the image.
#[test]
fn gerber_checks_packed_and_post_eof_commands() {
    let prefix = "%FSLAX22Y22*%\n%MOMM*%\n";
    for bad in [
        "G36*X00000D02*G37*",
        "G04 message*X00000D02*",
        "M02*X0D02*",
        "M02*M02*",
        "M99*",
        "M02junk*",
    ] {
        rejected(&format!("{prefix}{bad}\nM02*"), 3);
    }
}

/// A center-only circular draw keeps its start as the end of the full turn.
/// Both signed offsets are relative to the pen even in absolute mode.
#[test]
fn gerber_center_only_full_turn() {
    for context in POLICIES {
        for (mode, offset) in [("G02", "I+200"), ("G03", "J+200")] {
            let data = format!(
                "%FSLAX22Y22*%\n%MOMM*%\nG75*\nG36*\nX0Y0D02*\n{mode}*\n{offset}D01*\nG37*\nM02*"
            );
            let region = image(&data, context);
            let (x, y) = if mode == "G02" { (2, 0) } else { (0, 2) };
            assert_eq!(location(&region, x, y), RegionPointLocation::Inside);
            assert_eq!(location(&region, 0, 0), RegionPointLocation::Boundary);
            assert_eq!(location(&region, -x, -y), RegionPointLocation::Outside);
        }
    }
}

/// I/J belong to circular draws. A missing center must not produce a chord,
/// and a linear draw must not discard an authored offset.
#[test]
fn gerber_requires_a_center_for_circular_interpolation_only() {
    for draw in [
        "G02X200Y0D01*",
        "G03*X200Y0D01*",
        "G01X200Y0I100D01*",
        "G03*D01*",
    ] {
        rejected(
            &format!("%FSLAX22Y22*%\n%MOMM*%\n%ADD10R,1X1*%\nD10*\nX0Y0D02*\n{draw}\nM02*"),
            6,
        );
    }
}

/// A combined interpolation prefix introduces a draw, move or flash.
/// A D13 selection there used to flash the previous aperture at the pen.
#[test]
fn gerber_does_not_reinterpret_a_selection_as_a_flash() {
    rejected(
        "%FSLAX22Y22*%\n%MOMM*%\n%ADD10R,2X2*%\nD10*\nG01D13*\nM02*",
        5,
    );
}

/// The source line survives a packed command and a multiline macro.
/// Plus signs in image offsets and comments are outside fixed-point fields.
#[test]
fn gerber_keeps_macro_boundaries_and_line_numbers() {
    let setup = "%FSLAX22Y22*%%MOMM*%\n%AMUNUSED*\n1,1,1,0,0*%\nG04 +X00000Y0*%OFA+2B-1*%\n%ADD10R,2X2*%D10*\n";
    rejected(&format!("{setup}X+00000Y1D03*M02*"), 6);
    for context in POLICIES {
        let region = image(&format!("{setup}X+0200Y+0300D03*M02*"), context);
        assert_eq!(location(&region, 4, 2), RegionPointLocation::Inside);
        assert_eq!(location(&region, 2, 3), RegionPointLocation::Outside);
    }
}

/// The completed parser table must never supply a future aperture to a flash.
#[test]
fn gerber_rejects_forward_aperture_references() {
    rejected("%FSLAX22Y22*%\n%MOMM*%\nD10*X0Y0D03*\n%ADD10R,2X2*%\nM02*", 3);
    rejected("%MOMM*%\nD10*%ADD10C,1*%M02*", 2);
}

/// A bad selection invalidates the whole image even when no exposure follows.
#[test]
fn gerber_rejects_unknown_selection_after_valid_material() {
    rejected("%MOMM*%%FSLAX22Y22*%\n%ADD10R,2X2*%D10*X0Y0D03*\nD11*M02*", 3);
}

/// A late unit cannot supply the scale of a previous pen position.
#[test]
fn gerber_requires_units_before_motion() {
    rejected(
        "%FSLAX22Y22*%\nX100Y0D02*\n%MOIN*%\n%ADD10R,2X2*%D10*D03*M02*",
        2,
    );
}

/// Dimensions already need units when defined, even if the flash comes later.
#[test]
fn gerber_requires_units_before_aperture_dimensions() {
    rejected("%FSLAX22Y22*%\n%ADD10R,2X2*%\n%MOMM*%D10*X0Y0D03*M02*", 2);
}

/// Image displacement needs a scale even without an exposure.
#[test]
fn gerber_requires_units_before_image_offsets() {
    rejected("%FSLAX22Y22*%\n%OFA+2B-1*%\n%MOMM*%M02*", 2);
}

/// A repeat may not acquire its spacing from a later declaration.
#[test]
fn gerber_requires_units_before_repeat_pitch() {
    rejected("%FSLAX22Y22*%\n%SRX2Y1I3J0*%\n%MOMM*%%SR*%M02*", 2);
}

/// Identifiers are numeric. Switching tools and selecting a previous tool
/// must expose the intended rectangle each time, including after export.
#[test]
fn gerber_reuses_only_previously_defined_apertures() {
    let data = "%MOMM*%%ADD010R,2X2*%D10*%FSLAX22Y22*%X0Y0D03*\n\
                %ADD11R,1X2*%D011*X400Y0D03*D010*X800Y0D03*M02*";
    for context in POLICIES {
        let region = image(data, context);
        let replay = import_gerber(&export_gerber(&region).unwrap()).unwrap().0;
        for set in [&region, &replay] {
            assert_eq!(set.filled_area().unwrap(), Some(Real::from(10)));
            for x in [0, 4, 8] {
                assert_eq!(location(set, x, 0), RegionPointLocation::Inside);
                assert_eq!(location(set, x, 1), RegionPointLocation::Boundary);
            }
            assert_eq!(location(set, 1, 0), RegionPointLocation::Boundary);
            assert_eq!(location(set, 5, 0), RegionPointLocation::Outside);
            assert_eq!(location(set, 9, 0), RegionPointLocation::Boundary);
        }
    }
}

/// Check the original line for repeated numeric codes, repeated units and
/// malformed declarations, even after a packed comment or unused definition.
#[test]
fn gerber_identifies_invalid_declarations_at_the_source() {
    let setup = "%MOMM*%G04 header*\n%ADD10R,1X2*%\n";
    for record in [
        "%ADD010C,2*%",
        "%ADD9C,1*%",
        "%ADD2147483648C,1*%",
        "%ADjunk%ADD11C,1*%",
        "%ADD12%ADD11C,1*%",
        "%MOIN*%",
        "%MOjunk%MOMM*%",
    ] {
        rejected(&format!("{setup}{record}M02*"), 3);
    }
}

/// A parsed standard template must be admissible before its first exposure.
fn malformed_aperture(template: &str, operations: &str) {
    let data = format!("%FSLAX46Y46*%\n%MOMM*%\n%ADD10{template}*%\n{operations}M02*");
    for context in POLICIES {
        match import_gerber_with_context(data.as_bytes(), context) {
            Err(IoError::MalformedInput(detail)) => {
                assert!(detail.contains("aperture"), "{detail}")
            },
            Err(other) => panic!("expected malformed aperture {template}, got {other:?}"),
            Ok(_) => panic!("accepted {template} followed by {operations}"),
        }
    }
}

/// The parser admits nonfinite binary64 values. An unused definition must
/// not hide them, negative lengths, too few sides or an invalid hole.
#[test]
fn gerber_validates_unused_standard_apertures() {
    for template in [
        "C,NaN",
        "C,-2",
        "C,1X-1",
        "C,2X2",
        "R,2Xinf",
        "R,-2X4",
        "R,2X3X2",
        "O,1X-2",
        "O,2X3XNaN",
        "O,4X2X2",
        "P,4X2",
        "P,4X3Xinf",
        "P,-2X3",
        "P,4X4X0X0",
        "P,4X3X0X2",
    ] {
        malformed_aperture(template, "");
    }
}

/// A nonzero stroke sweeps the outer outline. It must still reject a hole
/// that touches or crosses the aperture boundary.
#[test]
fn gerber_strokes_cannot_bypass_aperture_validation() {
    for template in ["R,1X2X1", "O,2X1X2", "C,1X2", "P,4X4X0X3"] {
        malformed_aperture(template, "D10*X0Y0D02*X3000000Y0D01*");
    }
}

/// The diameter between opposite vertices is four. The distance between
/// square edges is only 2√2, so a hole of diameter three cuts through them.
#[test]
fn gerber_polygon_hole_must_clear_every_edge() {
    malformed_aperture("P,4X4X0X3", "D10*X0Y0D03*");
    malformed_aperture("P,4X4X45X3", "");
    malformed_aperture("P,4X3X15X2", "");
}

/// Compare both neighbors of the square's inscribed diameter with the
/// exact bound. The upper binary64 neighbor equals a rounded sqrt(2).
#[test]
fn gerber_polygon_clearance_distinguishes_adjacent_diameters() {
    let outside = 2.0_f64.sqrt();
    let inside = outside.next_down();
    let square = |v| {
        let h = Real::try_from(v).unwrap();
        &h * &h
    };
    assert!(square(inside) < Real::from(2));
    assert!(square(outside) > Real::from(2));
    malformed_aperture(&format!("P,2X4X0X{outside}"), "");
    for context in POLICIES {
        let source = format!("%MOMM*%%ADD10P,2X4X0X{inside}*%D10*M02*");
        assert!(image(&source, context).is_empty());
    }
}

/// A valid centered hole survives flash construction as one owned hole,
/// with a boundary vertex at (1,0) and a diamond vertex at (2,0).
#[test]
fn gerber_retains_a_fitting_polygon_hole() {
    let data = "%MOMM*%%FSLAX46Y46*%%ADD10P,4X4X0X2*%D10*X0Y0D03*M02*";
    for context in POLICIES {
        let region = image(data, context);
        let profiles = region.boundary_profiles().unwrap();
        assert_eq!(profiles.len(), 1);
        let (outer, holes) = profiles[0].linear_contours().unwrap().unwrap();
        assert_eq!(outer.segments().len(), 4);
        assert_eq!(holes.len(), 1);
        assert_eq!(holes[0].segments().len(), 64);
        assert_eq!(location(&region, 0, 0), RegionPointLocation::Outside);
        assert_eq!(location(&region, 1, 0), RegionPointLocation::Boundary);
        assert_eq!(location(&region, 2, 0), RegionPointLocation::Boundary);
    }
}

/// Independent binary64 scaling of a valid aperture and its hole can
/// remove their clearance. Reject before trying to subtract touching sets.
#[test]
fn gerber_detects_clearance_lost_in_unit_conversion() {
    // For a square, compare 2h² with D² in each binary64 model.
    let fits = |scale: f64| {
        let d = Real::try_from(3.0 * scale).unwrap();
        let h = Real::try_from(2.1213203435596424 * scale).unwrap();
        Real::from(2) * &h * &h < &d * &d
    };
    assert!(fits(1.0));
    assert!(!fits(25.4));
    let source = b"%MOIN*%%FSLAX46Y46*%%ADD10P,3X4X0X2.1213203435596424*%D10*X0Y0D03*M02*";
    for context in POLICIES {
        assert!(matches!(
            import_gerber_with_context(source, context),
            Err(IoError::UnrepresentableCoordinate {
                format: "Gerber",
                field: "aperture hole clearance",
                ..
            })
        ));
    }
}

/// Halving a positive parsed diameter must not erase a circle or its hole.
#[test]
fn gerber_halves_native_flash_dimensions_after_promotion() {
    let least = f64::from_bits(1);
    for context in POLICIES {
        for (diameter, hole, expected) in [
            (least, String::new(), 0),
            (4.0 * least, format!("X{least}"), 1),
        ] {
            let source =
                format!("%MOMM*%%FSLAX46Y46*%%ADD10C,{diameter}{hole}*%D10*X0Y0D03*M02*");
            let region = image(&source, context);
            let profiles = region.boundary_profiles().unwrap();
            assert_eq!(profiles.len(), 1);
            let (outer, holes) = profiles[0].linear_contours().unwrap().unwrap();
            assert_eq!(holes.len(), expected);
            let radius = (Real::try_from(diameter).unwrap() / Real::from(2)).unwrap();
            assert!(
                outer
                    .segments()
                    .iter()
                    .any(|edge| edge.start().x() == &radius)
            );
        }
    }
}

/// A region can select a zero-diameter tool without exposing it.
#[test]
fn gerber_region_can_use_a_zero_diameter_marker() {
    let data =
        "%MOMM*%%FSLAX22Y22*%%ADD10C,0*%D10*G36*X0Y0D02*X200D01*Y200D01*X0D01*Y0D01*G37*M02*";
    for context in POLICIES {
        assert_eq!(
            image(data, context).filled_area().unwrap(),
            Some(Real::from(4))
        );
    }
    malformed_aperture("C,0", "D10*X0Y0D03*");
}

/// For both rectangular templates and the circular one, a valid hole
/// has a separate contour. A second, solid flash fills just its center.
#[test]
fn gerber_standard_holes_survive_tool_reuse_and_composition() {
    for template in ["R,8X6X4", "O,8X6X4", "C,6X4"] {
        let source = format!(
            "%MOMM*%%FSLAX22Y22*%%ADD10{template}*%%ADD11R,2X2*%D10*X0Y0D03*D11*D03*M02*"
        );
        for context in POLICIES {
            let region = image(&source, context);
            let profiles = region.boundary_profiles().unwrap();
            assert_eq!(profiles.len(), 2);
            assert_eq!(profiles.iter().map(|p| p.holes().len()).sum::<usize>(), 1);
            assert_eq!(location(&region, 0, 0), RegionPointLocation::Inside);
            assert_eq!(location(&region, 1, 0), RegionPointLocation::Boundary);
            assert_eq!(location(&region, 2, 0), RegionPointLocation::Boundary);
            assert_eq!(location(&region, 0, 3), RegionPointLocation::Boundary);
        }
    }
}

/// An exact scale change preserves the sole owner of a certified hole.
/// Replaying the query under approximate permission must not reinterpret
/// a very short, nonzero sampled edge as an invalid zero-length line.
#[test]
fn gerber_scaled_flash_keeps_hole_ownership_under_both_policies() {
    let data = "%MOMM*%%FSLAX46Y46*%%ADD10C,8X2*%D10*X0Y0D03*M02*";
    for context in POLICIES {
        let region = image(data, context);
        let scale = Real::try_from(f64::from_bits(1)).unwrap();
        let scaled =
            csgrs::curve::scaled_with_context(&region, scale.clone(), scale, context).unwrap();
        assert_eq!(scaled.certainty, GeometryCertainty::Certified);
        let region = scaled.value;
        hypercurve::evaluate_under(context.predicate_policy(), || {
            let profiles = region.boundary_profiles().unwrap();
            assert_eq!(profiles.len(), 1);
            assert_eq!(profiles[0].hole_loop_indices(), [1]);
            assert!(std::ptr::eq(
                profiles[0].holes()[0],
                &region.boundary_loops()[1]
            ));
            let parts = region.material_components().unwrap();
            assert_eq!(parts.len(), 1);
            assert_eq!(
                parts[0].boundary_profiles().unwrap()[0].hole_loop_indices(),
                [1]
            );
        })
        .certified()
        .unwrap();
    }
}

/// A nonzero diameter must never become an unused zero marker. Exercise
/// ordinary decimal notation, a signed exponent and negative underflow.
#[test]
fn gerber_rejects_underflow_in_standard_lengths() {
    let tiny = format!("0.{}1", "0".repeat(324));
    for template in [
        format!("C,{tiny}"),
        "C,-1e-400".into(),
        "R,1X+1E-400".into(),
        "O,1e-400X1".into(),
        "P,1e-400X5".into(),
    ] {
        rejected(&format!("%MOMM*%\n%ADD10{template}*%M02*"), 2);
    }
}

/// Reject lost hole diameters at the source, before they can look like
/// intentionally specified zero diameters in the typed parser output.
#[test]
fn gerber_distinguishes_underflow_from_zero_holes() {
    for template in ["C,2", "R,2X2", "O,2X2", "P,2X4X45"] {
        rejected(&format!("%MOMM*%\n%ADD10{template}X1e-400*%M02*"), 2);
        malformed_aperture(&format!("{template}X0e-400"), "");
    }
}

/// A lost angular parameter silently changes every corner of the flash.
#[test]
fn gerber_rejects_underflow_in_polygon_rotation() {
    rejected(
        "%FSLAX46Y46*%%MOMM*%\n%ADD10P,4X4X-1e-400*%D10*X0Y0D03*M02*",
        2,
    );
}

/// Exponent digits do not make a zero significand nonzero. A rounded
/// subnormal just above the zero boundary is still a usable dimension.
#[test]
fn gerber_keeps_zero_significands_and_nonzero_subnormals() {
    let data = "%MOMM*%%FSLAX46Y46*%%ADD10C,-0.0e-400*%%ADD11P,2X4X+0E99*%%ADD12C,3e-324*%D12*X0Y0D03*M02*";
    for context in POLICIES {
        let region = image(data, context);
        assert_eq!(region.boundary_loops().len(), 1);
        let (outer, _) = region.boundary_profiles().unwrap()[0]
            .linear_contours()
            .unwrap()
            .unwrap();
        let diameter = Real::try_from(f64::from_bits(1)).unwrap();
        assert!(
            outer
                .segments()
                .iter()
                .any(|edge| edge.start().x() * Real::from(2) == diameter)
        );
    }
}

/// The name must already exist when the aperture is defined, even when
/// selected only after its macro body or never exposed.
#[test]
fn gerber_resolves_macro_names_in_source_order() {
    rejected("%MOMM*%\n%ADD10ROUND*%%AMROUND*1,1,1,0,0*%D10*M02*", 2);
    rejected("%MOMM*%\n%ADD10MISSING,1X2*%M02*", 2);
    rejected("%MOMM*%%AMRound*\n1,1,1,0,0*%\n%ADD10ROUND*%M02*", 3);
    rejected("%MOMM*%%ADD10C,2*%\n%ADD11CX1*%M02*", 2);
}

/// One name identifies one declaration, including across packed records
/// and multiline bodies. Reject both identical and conflicting duplicates.
#[test]
fn gerber_rejects_redefined_macros() {
    for diameter in [1, 2] {
        rejected(
            &format!("%AMTOOL*\n1,1,1,0,0*%\n%MOMM*%%AMTOOL*1,1,{diameter},0,0*%M02*"),
            3,
        );
    }
}

/// A template header must name a usable identifier. A second prefix
/// cannot hide a bad header from an unanchored dependency parser.
#[test]
fn gerber_checks_macro_headers() {
    for name in ["", "9A", "A B", "bad%AMGOOD", "C", "R", "O", "P"] {
        rejected(&format!("%MOMM*%\n%AM{name}*1,1,1,0,0*%M02*"), 2);
    }
}

/// An X in the name belongs to the template, even next to a standard
/// prefix. Distinct case and repeated references survive preflight.
/// Macro exposure remains explicitly unsupported.
#[test]
fn gerber_resolved_macros_do_not_enable_exposure() {
    let setup = "%AMCX1*\n1,1,1,0,0*%%AMcx1*1,1,2,0,0*%\n%MOMM*%%FSLAX46Y46*%%ADD10CX1*%%ADD11cx1,1X2*%%ADD12CX1*%D10*D11*D12*";
    for context in POLICIES {
        assert!(image(&format!("{setup}M02*"), context).is_empty());
        for exposure in ["X0Y0D03*", "X0Y0D02*X100Y0D01*"] {
            let data = format!("{setup}{exposure}M02*");
            assert!(matches!(
                import_gerber_with_context(data.as_bytes(),context),
                Err(IoError::Unsupported {format:"Gerber",detail}) if detail.contains("macro")
            ));
        }
    }
}

/// Preserve all 127 identifier bytes accepted at a macro reference.
/// In particular a dollar is a name character, not an argument marker.
#[test]
fn gerber_preserves_macro_name_boundaries() {
    let name = format!("$._{}", "X".repeat(124));
    let source = format!("%AM{name}*1,1,1,0,0*%%MOMM*%%ADD10{name}*%D10*M02*");
    for context in POLICIES {
        assert!(image(&source, context).is_empty());
    }
    rejected(&format!("%MOMM*%\n%AM{name}X*1,1,1,0,0*%M02*"), 2);
}

/// Earlier material does not make a later invalid template admissible.
#[test]
fn gerber_checks_templates_after_valid_material() {
    let prefix = "%MOMM*%%FSLAX46Y46*%%ADD10R,2X2*%D10*X0Y0D03*\n";
    rejected(&format!("{prefix}%ADD11MISSING*%M02*"), 2);
    rejected(&format!("{prefix}%ADD11P,4X4X1e-400*%M02*"), 2);
}
