//! Source declarations, command boundaries and fixed-point fields at the Gerber reader.
#![cfg(feature = "gerber-io")]

#[path = "../crates/hyperreal/tests/support/real_order.rs"]
mod fixture_order;
use fixture_order::real_order;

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
    assert!(real_order(&square(inside), &Real::from(2)).is_lt());
    assert!(real_order(&square(outside), &Real::from(2)).is_gt());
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
        real_order(&(Real::from(2) * &h * &h), &(&d * &d)).is_lt()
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
        let scaled = csgrs::curve::scaled(&region, scale.clone(), scale, context).unwrap();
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

/// Check the number of profiles and a known translated boundary point under both policies.
fn repeated_boundary(data: &str, copies: usize, x: Real, y: Real) {
    let point = Point2::new(x, y).into();
    for context in POLICIES {
        let region = image(data, context);
        assert_eq!(region.boundary_profiles().unwrap().len(), copies);
        assert_eq!(
            region.classify_point(&point).unwrap(),
            RegionPointLocation::Boundary,
            "{data}"
        );
    }
}

/// Neither the decimal pitch nor its product by the third index should
/// acquire an extra binary rounding. A packed second block changes axes.
#[test]
fn gerber_repeats_preserve_decimal_pitch() {
    let data = "%MOMM*%%FSLAX46Y46*%%ADD10R,2X2*%D10*%SRX4Y1I2.1J0*%X0Y0D03*%SR*%\n%SRX1Y3I0J3.2*%X20000000Y0D03*%SR*%M02*";
    repeated_boundary(data, 7, "7.3".parse().unwrap(), Real::zero());
    repeated_boundary(data, 7, Real::from(21), "6.4".parse().unwrap());
}

/// An inch is exactly 127/5 mm for both the aperture and the pitch.
/// The binary64 approximation to half an inch lies inside the right edge.
#[test]
fn gerber_converts_repeat_inches_before_translation() {
    let data = "%MOIN*%%FSLAX46Y46*%%ADD10R,1X1*%D10*%SRX2Y2I2.J3*%X0Y0D03*%SR*%M02*";
    repeated_boundary(data, 4, "63.5".parse().unwrap(), "76.2".parse().unwrap());
    let half = Real::try_from(12.7).unwrap();
    assert!(real_order(&half, &"12.7".parse::<Real>().unwrap()).is_lt());
    let previous = Point2::new(
        (Real::from(254) / Real::from(5)).unwrap() + half,
        "76.2".parse().unwrap(),
    )
    .into();
    for context in POLICIES {
        assert_eq!(
            image(data, context).classify_point(&previous).unwrap(),
            RegionPointLocation::Inside
        );
    }
}

/// A gap beyond binary64 resolution keeps the two filled sets disjoint.
#[test]
fn gerber_repeats_keep_a_positive_gap() {
    let data = "%MOMM*%%FSLAX46Y46*%%ADD10R,2X2*%D10*%SRX2Y1I2.00000000000000001J0*%X0Y0D03*%SR*%M02*";
    repeated_boundary(data, 2, "3.00000000000000001".parse().unwrap(), Real::zero());
}

/// A finite decimal translation may exceed the range of the dependency's
/// binary64 field. Native positions and the copied shape remain finite.
#[test]
fn gerber_repeats_preserve_large_decimal_pitch() {
    let pitch = format!("1{}", "0".repeat(309));
    let data =
        format!("%MOMM*%%FSLAX46Y46*%%ADD10R,2X2*%D10*%SRX2Y1I{pitch}J0*%X0Y0D03*%SR*%M02*");
    repeated_boundary(
        &data,
        2,
        pitch.parse::<Real>().unwrap() + Real::one(),
        Real::zero(),
    );
}

/// A maximal grid cannot fit in a vector even on a 64-bit host. Count
/// multiplication or byte capacity must fail before any copy is made.
#[test]
fn gerber_repeat_capacity_is_typed() {
    use csgrs::errors::ValidationError;
    let data = b"%MOMM*%%FSLAX46Y46*%%ADD10R,2X2*%D10*%SRX4294967295Y4294967295I3J4*%X0Y0D03*%SR*%M02*";
    for context in POLICIES {
        assert!(matches!(
            import_gerber_with_context(data, context),
            Err(IoError::Construction {
                format: "Gerber",
                line: None,
                source: ValidationError::CapacityOverflow
            }) | Err(IoError::SizeOverflow {
                format: "Gerber",
                limit: "step-repeat instance count"
            })
        ));
    }
}

/// Repeated clear flashes subtract from the full dark image. Duplicate
/// locations from a zero pitch and a subsequent block close are valid.
#[test]
fn gerber_repeat_clear_and_close_preserve_ownership() {
    let data = "%MOMM*%%FSLAX46Y46*%%ADD10R,20X8*%%ADD11R,2X2*%D10*X0Y0D03*%LPC*%D11*%SRX2Y2I6J0*%X0Y0D03*%SR*%%LPD*%X16000000Y0D03*M02*";
    for context in POLICIES {
        let region = image(data, context);
        assert_eq!(region.filled_area().unwrap(), Some(Real::from(156)));
        let profiles = region.boundary_profiles().unwrap();
        assert_eq!(profiles.len(), 2);
        assert_eq!(profiles.iter().filter(|p| p.holes().len() == 2).count(), 1);
        for x in [0, 6, 22] {
            assert_eq!(location(&region, x, 0), RegionPointLocation::Outside);
        }
        for x in [3, 16] {
            assert_eq!(location(&region, x, 0), RegionPointLocation::Inside);
        }
    }
}

/// A nested delimiter cannot replace a transform or an entire repeat header.
#[test]
fn gerber_rejects_hidden_transform_and_repeat_prefixes() {
    for record in [
        "%SRXbad%SRX1Y1I0J0*%%SR*%",
        "%OFbad%OFA2*%",
        "%SFbad%SFA2*%",
        "%LRbad%LR90*%",
        "%LSbad%LS2*%",
        "%MIbad%MIA1*%",
        "%LMbad%LMY*%",
        "%IRbad%IR180*%",
        "%ASbad%ASAYBX*%",
    ] {
        rejected(&format!("%MOMM*%\n{record}M02*"), 2);
    }
}

/// Do not silently replace a nonzero offset, rotation or scale by zero,
/// or let an infinite transform enter modal state before a reset.
#[test]
fn gerber_rejects_unrepresentable_transform_parameters() {
    for value in [format!("0.{}1", "0".repeat(324)), "9".repeat(310)] {
        for field in ["OFA", "OFB", "SFA", "SFB", "LR", "LS"] {
            rejected(&format!("%MOMM*%\n%{field}{value}*%M02*"), 2);
        }
    }
}

/// A nonzero grid position can underflow during multiplication by a
/// representable subnormal image scale. A move alone must report it.
#[test]
fn gerber_rejects_image_component_underflow() {
    let scale = format!("0.{}5", "0".repeat(323));
    for (axis, point) in [("A", "X1"), ("B", "Y1")] {
        let data = format!("%MOMM*%%FSLAX46Y46*%%SF{axis}{scale}*%{point}D02*M02*");
        for context in POLICIES {
            assert!(matches!(
                import_gerber_with_context(data.as_bytes(), context),
                Err(IoError::UnrepresentableCoordinate {
                    format: "Gerber",
                    field: "image vector",
                    target: "f64"
                })
            ));
        }
    }
}

/// Loading a finite factor does not make every length representable.
/// A vanished aperture or stroke radius is a projection failure.
#[test]
fn gerber_reports_lost_aperture_scale_products() {
    let tiny = format!("0.{}5", "0".repeat(323));
    for template in ["R,0.1X1", "O,1X0.1", "P,0.1X4", "C,0.1", "C,2X0.1"] {
        let data =
            format!("%MOMM*%%FSLAX46Y46*%%ADD10{template}*%%LS{tiny}*%D10*X0Y0D03*M02*");
        for context in POLICIES {
            assert!(
                matches!(
                    import_gerber_with_context(data.as_bytes(), context),
                    Err(IoError::UnrepresentableCoordinate {
                        format: "Gerber",
                        field: "scaled aperture dimension",
                        target: "f64"
                    })
                ),
                "{template}"
            );
        }
    }
    for template in ["C,1", "R,1X2", "P,1X4", "O,1X2"] {
        let data = format!(
            "%MOMM*%%FSLAX46Y46*%%ADD10{template}*%%LS{tiny}*%D10*X0Y0D02*X1000000Y0D01*M02*"
        );
        for context in POLICIES {
            assert!(
                matches!(
                    import_gerber_with_context(data.as_bytes(), context),
                    Err(IoError::UnrepresentableCoordinate {
                        format: "Gerber",
                        field: "stroke half dimension",
                        target: "f64"
                    })
                ),
                "{template}"
            );
        }
    }
}

/// Finite scale and offset inputs can overflow at a moved pen, even if
/// the next command ends the document without exposing the bad position.
#[test]
fn gerber_rejects_nonfinite_pen_positions() {
    let large = format!("1{}", "0".repeat(308));
    for (transform, x, expected) in [
        (format!("%SFA{large}*%"), 2000000, "image vector"),
        (format!("%SFA{large}*%%OFA{large}*%"), 1000000, "image point"),
    ] {
        let data = format!("%MOMM*%%FSLAX46Y46*%{transform}X{x}Y0D02*M02*");
        for context in POLICIES {
            assert!(matches!(import_gerber_with_context(data.as_bytes(),context),
            Err(IoError::UnrepresentableCoordinate{format:"Gerber",field,target:"f64"}) if field==expected));
        }
    }
}

/// A zero offset and rotation are legitimate. The repeat vector lives
/// in output axes after the image transform acts on the flash position.
#[test]
fn gerber_repeat_pitch_is_independent_of_image_transforms() {
    let data = "%MOMM*%%FSLAX46Y46*%%ADD10R,2X4*%%OFA-0B+0.0*%%LR0*%%LS1*%%ASAYBX*%%SFA2B1*%%IR90*%D10*%SRX2Y1I4J0*%X1000000Y2000000D03*%SR*%M02*";
    for context in POLICIES {
        let region = image(data, context);
        assert_eq!(region.boundary_profiles().unwrap().len(), 2);
        assert_eq!(location(&region, -1, 4), RegionPointLocation::Inside);
        assert_eq!(location(&region, 3, 4), RegionPointLocation::Inside);
        assert_eq!(location(&region, 1, 4), RegionPointLocation::Outside);
    }
}

/// Decimal widths equal to the pitch must share the full edge in both
/// unit systems. Nonzero gaps must not be snapped shut either.
#[test]
fn gerber_repeats_keep_declared_contacts() {
    for (unit, mm) in [("MM", Real::one()), ("IN", "25.4".parse().unwrap())] {
        for (width, scale, pitch) in [
            ("0.3", "1", "0.3"),
            ("1", "1", "1"),
            ("1", "0.7", "0.7"),
            (".23", "10", "2.3"),
        ] {
            let source = format!(
                "%MO{unit}*%%FSLAX46Y46*%%ADD10R,{width}X1*%%LS{scale}*%D10*%SRX2Y1I{pitch}J0*%X0Y0D03*%SR*%M02*"
            );
            let expected = Real::from(2)
                * pitch.parse::<Real>().unwrap()
                * scale.parse::<Real>().unwrap()
                * &mm
                * &mm;
            for context in POLICIES {
                let region = image(&source, context);
                assert_eq!(region.boundary_profiles().unwrap().len(), 1, "{source}");
                assert_eq!(
                    region.filled_area().unwrap().as_ref(),
                    Some(&expected),
                    "{source}"
                );
            }
        }
    }
}

/// At the same authored width, keep the positive gap and the small
/// overlap distinct from full-edge contact, including on the Y axis.
#[test]
fn gerber_repeated_rectangles_resolve_both_sides_of_contact() {
    for (pitch, count) in [
        ("0.29999999999999999", 1),
        ("0.3", 1),
        ("0.30000000000000001", 2),
    ] {
        let data = format!(
            "%MOMM*%%FSLAX46Y46*%%ADD10R,1X0.3*%D10*%SRX1Y2I0J{pitch}*%X0Y0D03*%SR*%M02*"
        );
        repeated_boundary(
            &data,
            count,
            Real::zero(),
            pitch.parse::<Real>().unwrap() + "0.15".parse::<Real>().unwrap(),
        );
    }
}

/// The rightmost point of a flash must retain its decimal diameter or
/// width through both explicit flashes and zero-length interpolations.
#[test]
fn gerber_decimal_flash_extents_survive_repetition() {
    for tool in ["C,0.3", "P,0.3X4", "R,0.3X1", "O,0.3X1"] {
        for op in ["X0Y0D03*", "X0Y0D02*X0Y0D01*"] {
            let source =
                format!("%MOMM*%%FSLAX46Y46*%%ADD10{tool}*%D10*%SRX2Y1I1.1J0*%{op}%SR*%M02*");
            repeated_boundary(&source, 2, "1.25".parse().unwrap(), Real::zero());
        }
    }
}

/// A decimal width must meet its translated copy at the same grid value,
/// whether the second center is explicit, incremental or set before D03.
#[test]
fn gerber_grid_positions_meet_decimal_flash_extents() {
    for (mode, placement) in [
        ("A", "X100000D03*"),
        ("I", "X100000D02*D03*"),
        ("A", "%SFA0.1*%X1000000D03*"),
        ("A", "%OFA0.1*%X0D02*%OFA9*%D03*"),
    ] {
        let data =
            format!("%MOMM*%%FSL{mode}X46Y46*%%ADD10R,0.1X1*%D10*X0Y0D03*{placement}M02*");
        repeated_boundary(&data, 1, "0.15".parse().unwrap(), Real::zero());
    }
}

/// Adjacent repeated regions share their full vertical edge on the
/// command grid. The resulting set and its area survive export and replay.
#[test]
fn gerber_repeated_region_contacts_survive_replay() {
    let data = "%MOMM*%%FSLAX46Y46*%%SRX2Y1I0.3J0*%G36*X0Y0D02*X300000D01*Y1000000D01*X0D01*Y0D01*G37*%SR*%M02*";
    for context in POLICIES {
        let region = image(data, context);
        let replay = import_gerber(&export_gerber(&region).unwrap()).unwrap().0;
        for set in [&region, &replay] {
            assert_eq!(set.boundary_profiles().unwrap().len(), 1);
            assert_eq!(set.filled_area().unwrap(), Some("0.6".parse().unwrap()));
            let joint = Point2::new("0.3".parse().unwrap(), "0.5".parse().unwrap()).into();
            assert_eq!(
                set.classify_point(&joint).unwrap(),
                RegionPointLocation::Inside
            );
        }
    }
}

/// Rounding can move a hole from outside the inscribed disk to inside.
/// Reject the source violation even when the binary64 comparison passes.
#[test]
fn gerber_checks_source_clearance_on_flash() {
    let h = "2.12132034355964258";
    let decimal = h.parse::<Real>().unwrap();
    let projected = Real::try_from(h.parse::<f64>().unwrap()).unwrap();
    assert!(real_order(&(Real::from(2) * &decimal * &decimal), &Real::from(9)).is_gt());
    assert!(real_order(&(Real::from(2) * &projected * &projected), &Real::from(9)).is_lt());
    malformed_aperture(&format!("P,3X4X0X{h}"), "D10*X0Y0D03*");
}

/// Binary64 rounding can hide unequal decimal scales. Such a transform
/// sends a circle to an ellipse even if its projected radii agree.
#[test]
fn gerber_circular_image_requires_equal_decimal_scales() {
    let data = b"%FSLAX46Y46*%%MOMM*%%SFA1.00000000000000001B1*%G75*G36*X1000000Y0D02*G03*I-1000000J0D01*G37*M02*";
    for context in POLICIES {
        assert!(matches!(
            import_gerber_with_context(data, context),
            Err(IoError::Unsupported { detail, .. }) if detail.contains("non-uniform")
        ));
    }
}

/// An arc makes the entire contour sampled, including its initial straight
/// edge. Both ends of the vertical edge share the same projected abscissa.
#[test]
fn gerber_mixed_ring_keeps_projected_joints() {
    let data = "%FSLAX46Y46*%%MOMM*%G75*G36*X300000Y0D02*X300000Y2000000D01*G02*X300000Y0I0J-1000000D01*G37*M02*";
    repeated_boundary(data, 1, Real::try_from(0.3).unwrap(), Real::from(1));
}

/// A displacement of 10⁻¹⁸ mm survives pen projection, yet adding it
/// to a unit radius in binary64 loses the entire stroke extension.
#[test]
fn gerber_short_strokes_retain_both_supports() {
    for tool in ["R,2X1", "C,2", "O,2X1", "P,2X4"] {
        for motion in ["X0Y0D02*X1D01*", "X1Y0D02*X0D01*"] {
            let data = format!(
                "%FSLAX46Y46*%%MOMM*%%ADD10{tool}*%%SFA0.000000000001*%D10*{motion}M02*"
            );
            repeated_boundary(
                &data,
                1,
                "1.000000000000000001".parse().unwrap(),
                Real::zero(),
            );
            repeated_boundary(&data, 1, Real::from(-1), Real::zero());
        }
    }
}

/// The horizontal span is the sum of the command travel and scaled
/// width. Repeating that span joins two rectangles at a full edge.
#[test]
fn gerber_stroke_contacts_survive_repeat_and_export() {
    let source = "%FSLAX46Y46*%%MOMM*%%ADD10R,0.1X0.5*%%LS2*%D10*%SRX2Y1I0.3J0*%X0Y0D02*X100000D01*%SR*%M02*";
    for context in POLICIES {
        let region = image(source, context);
        let replay = import_gerber(&export_gerber(&region).unwrap()).unwrap().0;
        for material in [&region, &replay] {
            assert_eq!(material.filled_area().unwrap(), Some("0.6".parse().unwrap()));
            assert_eq!(material.boundary_profiles().unwrap().len(), 1);
            let joint = Point2::new("0.2".parse().unwrap(), Real::zero()).into();
            assert_eq!(
                material.classify_point(&joint).unwrap(),
                RegionPointLocation::Inside
            );
        }
    }
}

/// A quarter turn exchanges the spans. The diagonal sweep adds
/// 3 × 2 + 2 × 4 to the solid aperture area regardless of direction.
/// A hole only affects a zero-length draw.
#[test]
fn gerber_rotated_stroke_retains_exact_sides() {
    for motion in [
        "X0Y0D02*X3000000Y2000000D01*",
        "X3000000Y2000000D02*X0Y0D01*",
    ] {
        let source =
            format!("%FSLAX46Y46*%%MOMM*%%ADD10R,2X4X1*%%LMX*%%LR90*%D10*{motion}M02*");
        for context in POLICIES {
            let region = image(&source, context);
            assert_eq!(region.filled_area().unwrap(), Some(Real::from(22)));
            for p in [[-2, -1], [2, -1], [5, 1], [5, 3], [1, 3], [-2, 1]] {
                assert_eq!(location(&region, p[0], p[1]), RegionPointLocation::Boundary);
            }
            assert_eq!(location(&region, 0, 0), RegionPointLocation::Inside);
        }
    }
}

/// Projected pen positions remain distinguishable at this offset,
/// but adding a half-width of 0.5 to either in binary64 would erase it.
#[test]
fn gerber_translated_strokes_keep_native_half_widths() {
    let source =
        "%FSLAX46Y46*%%MOMM*%%ADD10R,1X1*%%OFA10000000000000000*%D10*X0Y0D02*X4000000D01*M02*";
    repeated_boundary(
        source,
        1,
        "10000000000000004.5".parse().unwrap(),
        Real::zero(),
    );
}

/// A positive aperture must not disappear into an empty annulus or a
/// doubled arc when binary64 gives the inner and outer the same radius.
#[test]
fn gerber_circular_stroke_rejects_lost_radial_width() {
    for x in ["1000000", "-1000000"] {
        let data = format!(
            "%FSLAX46Y46*%%MOMM*%%ADD10C,1e-18*%D10*G75*X1000000Y0D02*G03*X{x}Y0I-1000000J0D01*M02*"
        );
        for context in POLICIES {
            assert!(matches!(
                import_gerber_with_context(data.as_bytes(), context),
                Err(IoError::UnrepresentableCoordinate {
                    format: "Gerber",
                    field: "circular stroke radii",
                    target: "f64"
                })
            ));
        }
    }
}

/// Rotating a diamond slightly past a quarter turn moves its eastern
/// extreme strictly left. The former vertex must then lie outside.
#[test]
fn gerber_aperture_angles_keep_decimal_residuals() {
    let angle = "90.000000000000001";
    assert_eq!(angle.parse::<f64>().unwrap(), 90.0);
    for (template, rotation) in [
        ("P,2X4".to_string(), format!("%LR{angle}*%")),
        (format!("P,2X4X{angle}"), String::new()),
    ] {
        for (operation, x) in [("X0Y0D03*", 1), ("X0Y0D02*X1000000D01*", 2)] {
            let source =
                format!("%FSLAX46Y46*%%MOMM*%%ADD10{template}*%{rotation}D10*{operation}M02*");
            for context in POLICIES {
                let region = image(&source, context);
                assert_eq!(location(&region, x, 0), RegionPointLocation::Outside);
                assert_eq!(location(&region, x - 1, 0), RegionPointLocation::Inside);
            }
        }
    }
}

/// Decimal clearance is a declaration invariant. A D01 draw ignores
/// the hole for geometry and must still reject the invalid source.
#[test]
fn gerber_checks_polygon_source_clearance_before_stroking() {
    for tail in ["", "D10*X0Y0D02*X1000000D01*"] {
        malformed_aperture("P,3X4X0X2.12132034355964258", tail);
    }
}

/// The radii differ at the origin. Adding the large X offset makes
/// their positive X samples coincide even though both rings span a plane.
#[test]
fn gerber_translated_arc_strokes_reject_pinched_samples() {
    for x in ["1000000", "-1000000"] {
        let source = format!(
            "%FSLAX46Y46*%%MOMM*%%OFA10000000000*%%ADD10C,0.0000001*%D10*G75*X1000000Y0D02*G03*X{x}Y0I-1000000J0D01*M02*"
        );
        for context in POLICIES {
            assert!(matches!(
                import_gerber_with_context(source.as_bytes(), context),
                Err(IoError::UnrepresentableCoordinate {
                    format: "Gerber",
                    field: "circular stroke samples",
                    target: "f64"
                })
            ));
        }
    }
}

/// A well-separated full turn retains a material and a hole. When
/// the radius matches the aperture radius the center becomes interior.
#[test]
fn gerber_circular_stroke_preserves_annulus_and_disk() {
    for (diameter, expected) in [
        (2, RegionPointLocation::Outside),
        (4, RegionPointLocation::Inside),
    ] {
        let data = format!(
            "%FSLAX46Y46*%%MOMM*%%ADD10C,{diameter}*%D10*G75*X2000000Y0D02*G03*I-2000000J0D01*M02*"
        );
        for context in POLICIES {
            let region = image(&data, context);
            assert_eq!(location(&region, 0, 0), expected);
            assert_eq!(location(&region, 2, 0), RegionPointLocation::Inside);
        }
    }
}

/// Two radial arcs of 32 chords and two 24-chord semicircles share
/// four joints. The last cap must not introduce a second closing point.
#[test]
fn gerber_partial_stroke_shares_cap_joints() {
    for (mode, side) in [("G03", 1), ("G02", -1)] {
        let source = format!(
            "%FSLAX46Y46*%%MOMM*%%ADD10C,1*%D10*G75*X2000000Y0D02*{mode}*X-2000000Y0I-2000000J0D01*M02*"
        );
        for context in POLICIES {
            let region = image(&source, context);
            let profiles = region.boundary_profiles().unwrap();
            assert_eq!(profiles.len(), 1);
            let (outer, holes) = profiles[0].linear_contours().unwrap().unwrap();
            assert!(holes.is_empty());
            assert_eq!(outer.segments().len(), 112);
            for (x, y) in [(2, 0), (-2, 0), (0, 2 * side)] {
                assert_eq!(location(&region, x, y), RegionPointLocation::Inside);
            }
            assert_eq!(location(&region, 0, -2 * side), RegionPointLocation::Outside);
            let replay = import_gerber(&export_gerber(&region).unwrap()).unwrap().0;
            assert_eq!(location(&replay, 0, 2 * side), RegionPointLocation::Inside);
        }
    }
}

/// The template and load rotations cancel, with the template angle
/// changing sign under a single mirror. Both placements are diamonds.
#[test]
fn gerber_polygon_stroke_composes_rotations_before_support_selection() {
    for transform in ["%LR-13.1*%", "%LMX*%%LR13.1*%"] {
        let source = format!(
            "%FSLAX46Y46*%%MOMM*%%ADD10P,2X4X13.1*%{transform}D10*X0Y0D02*X1000000Y1000000D01*M02*"
        );
        for context in POLICIES {
            let region = image(&source, context);
            assert_eq!(region.filled_area().unwrap(), Some(Real::from(4)));
            for (x, y) in [(-1, 0), (0, -1), (2, 1), (1, 2)] {
                assert_eq!(location(&region, x, y), RegionPointLocation::Boundary);
            }
        }
    }
}

/// Exercise the provisional policy first, before a strict ring cache
/// entry exists. An optional merge must not discard the two short
/// tangents or disqualify an otherwise exact stroke for strict reuse.
#[test]
fn gerber_short_circular_stroke_keeps_certified_tangents() {
    let step = format!("0.{}1", "0".repeat(169));
    let source =
        format!("%FSLAX46Y46*%%MOMM*%%ADD10C,2*%%SFA{step}*%D10*X0Y0D02*X1000000D01*M02*");
    let edge = Point2::new(Real::one() + step.parse::<Real>().unwrap(), Real::zero()).into();
    for context in [GeometryContext::APPROXIMATE_512, GeometryContext::STRICT] {
        let region = image(&source, context);
        assert_eq!(
            region.classify_point(&edge).unwrap(),
            RegionPointLocation::Boundary
        );
        let profiles = region.boundary_profiles().unwrap();
        let (outer, holes) = profiles[0].linear_contours().unwrap().unwrap();
        assert_eq!(profiles.len(), 1);
        assert!(holes.is_empty());
        assert_eq!(outer.segments().len(), 66);
    }
}
