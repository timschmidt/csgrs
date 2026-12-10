//! Native SVG replay distinguishes malformed real coordinates from a
//! well-formed scalar whose claimed certificate cannot be verified.
#![cfg(feature = "svg")]

use hypercurve::{Real, SvgError, import_svg_document};
use std::fmt::Write;

/// Embed the supplied scalar bytes as the starting x coordinate of one
/// native line. The visible SVG path is valid independently of the extension.
fn document_with_first_coordinate(invalid: &[u8]) -> String {
    let zero = Real::zero().to_bytes();
    let one = Real::one().to_bytes();
    // HCP3, one line, then its two points: (invalid, 0) to (1, 0).
    let mut bytes = b"HCP3\x00\x00\x00\x01\x00".to_vec();
    for coordinate in [invalid, &zero, &one, &zero] {
        bytes.extend_from_slice(&u32::try_from(coordinate.len()).unwrap().to_be_bytes());
        bytes.extend_from_slice(coordinate);
    }
    let mut extension = String::from("3:");
    for byte in bytes {
        write!(&mut extension, "{byte:02x}").unwrap();
    }
    format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="{extension}" d="M0 0 L1 0"/></svg>"#
    )
}

/// An opaque irrational requires a computable payload for exact replay.
#[test]
fn exact_svg_rejects_a_coordinate_without_its_required_scalar_payload() {
    // CBOR for rational=1, class=Irrational, computable=null. The map is
    // syntactically valid but cannot describe an opaque real value.
    let invalid = b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
        \x6bdenominator\x81\x01\x65class\x6aIrrational\x6acomputable\xf6";
    let document = document_with_first_coordinate(invalid);
    let error = import_svg_document(&document).unwrap_err();
    assert!(
        matches!(error, SvgError::MalformedInput(ref detail)
            if detail.contains("invalid exact coordinate") && detail.contains("ParseError")),
        "{error:?}",
    );
}

/// Undefined radicals and reciprocals invalidate the coordinate even when
/// their enclosing expression multiplies by zero.
#[test]
fn exact_svg_rejects_undefined_scalar_graphs_before_publishing_a_path() {
    // CBOR Real records with rational=1 and class=Irrational. The respective
    // graphs include Sqrt(-1), Inverse(0), Inverse(1 + (-1)), and a zero
    // product hiding that last inverse, and Inverse(pi - pi). None denotes
    // a real coordinate.
    for invalid in [
        b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
            \x6bdenominator\x81\x01\x65class\x6aIrrational\x6acomputable\
            \xa1\x68internal\xa1\x64Sqrt\xa1\x68internal\xa1\x63Int\x82\x20\x81\x01"
            .as_slice(),
        b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
            \x6bdenominator\x81\x01\x65class\x6aIrrational\x6acomputable\
            \xa1\x68internal\xa1\x67Inverse\xa1\x68internal\xa1\x63Add\x82\
            \xa1\x68internal\xa1\x68Constant\x62Pi\
            \xa1\x68internal\xa1\x66Negate\xa1\x68internal\xa1\x68Constant\x62Pi"
            .as_slice(),
        b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
            \x6bdenominator\x81\x01\x65class\x6aIrrational\x6acomputable\
            \xa1\x68internal\xa1\x67Inverse\xa1\x68internal\xa1\x63Int\x82\x00\x80"
            .as_slice(),
        b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
            \x6bdenominator\x81\x01\x65class\x6aIrrational\x6acomputable\
            \xa1\x68internal\xa1\x67Inverse\xa1\x68internal\xa1\x63Add\x82\
            \xa1\x68internal\xa1\x63Int\x82\x01\x81\x01\
            \xa1\x68internal\xa1\x63Int\x82\x20\x81\x01"
            .as_slice(),
        b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
            \x6bdenominator\x81\x01\x65class\x6aIrrational\x6acomputable\
            \xa1\x68internal\xa1\x68Multiply\x82\
            \xa1\x68internal\xa1\x63Int\x82\x00\x80\
            \xa1\x68internal\xa1\x67Inverse\xa1\x68internal\xa1\x63Add\x82\
            \xa1\x68internal\xa1\x63Int\x82\x01\x81\x01\
            \xa1\x68internal\xa1\x63Int\x82\x20\x81\x01"
            .as_slice(),
    ] {
        let document = document_with_first_coordinate(invalid);
        let error = import_svg_document(&document).unwrap_err();
        assert!(
            matches!(error, SvgError::MalformedInput(ref detail)
                if detail.contains("invalid exact coordinate") && detail.contains("ParseError")),
            "{error:?}",
        );
    }
}

/// Reject a logarithm with zero argument while decoding the native path.
#[test]
fn exact_svg_rejects_invalid_named_parameters_before_lazy_evaluation() {
    // Class Ln(0), no payload. A fact query used to overflow the stack.
    let invalid = b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
        \x6bdenominator\x81\x01\x65class\xa1\x62Ln\xa3\x64sign\x00\
        \x69numerator\x80\x6bdenominator\x81\x01\x6acomputable\xf6";
    let error = import_svg_document(&document_with_first_coordinate(invalid)).unwrap_err();
    assert!(matches!(error, SvgError::MalformedInput(ref detail)
        if detail.contains("invalid exact coordinate") && detail.contains("ParseError")));
}

/// A conflicting named class and payload retain the scalar verifier's typed
/// unknown-certificate error through the SVG error chain.
#[test]
fn exact_svg_preserves_an_undecided_scalar_certificate() {
    // The Pi tag and E payload do not match structurally. The import proof
    // does not refine this untrusted payload to decide their relationship.
    let unproved = b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
        \x6bdenominator\x81\x01\x65class\x62Pi\x6acomputable\xa1\
        \x68internal\xa1\x68Constant\x61E";
    let error = import_svg_document(&document_with_first_coordinate(unproved)).unwrap_err();
    assert!(matches!(
        error,
        SvgError::Scalar(hyperreal::Problem::UnknownCertificate)
    ));
    let source = std::error::Error::source(&error).unwrap();
    assert_eq!(
        source.downcast_ref::<hyperreal::Problem>(),
        Some(&hyperreal::Problem::UnknownCertificate)
    );
}
