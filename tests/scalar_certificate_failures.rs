//! Check how modeling errors carry predicate requests, scalar certificate
//! failures and domain errors. Inspect the original cause separately from
//! the modeling category. With native SVG import enabled, inconsistent or
//! undefined scalar wires must fail before the model constructor runs.

use csgrs::errors::{ValidationError, ValidationErrorKind};
use hyperreal::Problem;

/// A requested capability is a diagnostic. Even an unsupported predicate
/// stage does not prove a geometric input invalid or a work budget exhausted.
#[test]
fn predicate_refinement_survives_triangulation_curve_and_mesh_wrappers() {
    use std::error::Error;
    let request = hyperlimit::PredicateRefinement {
        needed: hyperlimit::RefinementNeed::Unsupported,
        stage: hyperlimit::Escalation::Exact,
    };
    let triangle = hypertri::Error::PredicateUndecided {
        predicate: "orient2",
        refinement: Some(request),
    };
    let mesh = hypermesh::HypermeshError::PredicateUndecided {
        predicate: "orient2",
        refinement: Some(request),
    };
    for wrapper in [
        ValidationError::from(triangle.clone()),
        ValidationError::from(hypercurve::CurveError::Triangulation(triangle)),
        ValidationError::from(mesh),
    ] {
        assert_eq!(wrapper.kind(), ValidationErrorKind::Undecided);
        assert!(wrapper.to_string().contains("orient2"));
        assert!(wrapper.to_string().contains(&request.to_string()));
        let mut cause = wrapper.source().unwrap();
        while let Some(inner) = cause.source() {
            cause = inner;
        }
        assert_eq!(cause.downcast_ref(), Some(&request));
    }
}

/// Native shape information must remain downcastable through direct, curve,
/// contextual and projected mesh routes. A capability gap has its own code.
#[test]
fn triangulation_diagnostics_survive_every_modeling_route() {
    use hypercurve::{CurveError, CurveOperation2, ExactCurveError};
    use hyperlimit::error::{RingIndexError, SimplexError};
    use hypertri::Error as Tri;
    use std::error::Error;

    let ring = RingIndexError {
        position: 4,
        index: usize::MAX,
        vertex_count: 5,
    };
    let shape = SimplexError::VertexDimension {
        vertex: 2,
        expected: 3,
        actual: 1,
    };
    for (error, kind) in [
        (Tri::InvalidRingIndex(ring), ValidationErrorKind::InvalidInput),
        (Tri::InvalidSimplex(shape), ValidationErrorKind::InvalidInput),
        (
            Tri::InvalidInput {
                reason: "short hole",
            },
            ValidationErrorKind::InvalidInput,
        ),
        (
            Tri::UnsupportedFeature {
                feature: "recovery step",
            },
            ValidationErrorKind::Unsupported,
        ),
        (Tri::NoEarFound, ValidationErrorKind::Geometry),
    ] {
        let curve = CurveError::Triangulation(error.clone());
        let exact = ExactCurveError::Invalid {
            operation: CurveOperation2::Evaluation,
            family: None,
            cause: curve.clone(),
        };
        for wrapper in [
            ValidationError::from(error.clone()),
            ValidationError::from(curve),
            ValidationError::from(exact.clone()),
            ValidationError::from(hypercurve::MarchingSquaresError::Region(exact)),
            ValidationError::from(hypermesh::HypermeshError::Triangulation(error.clone())),
        ] {
            assert_eq!(wrapper.kind(), kind);
            assert!(wrapper.to_string().contains(&error.to_string()), "{wrapper}");
            let mut cause = wrapper.source().unwrap();
            while !cause.is::<Tri>() {
                cause = cause.source().expect("missing triangulation error");
            }
            assert_eq!(cause.downcast_ref(), Some(&error));
            match error {
                Tri::InvalidRingIndex(_) => {
                    assert_eq!(cause.source().unwrap().downcast_ref(), Some(&ring))
                },
                Tri::InvalidSimplex(_) => {
                    assert_eq!(cause.source().unwrap().downcast_ref(), Some(&shape))
                },
                _ => assert!(cause.source().is_none()),
            }
        }
    }
}

/// An inconsistent contact record is a geometry failure. The reason remains
/// available on the native error and in the message sent to JavaScript.
#[test]
fn inconsistent_contact_preserves_its_geometry_failure() {
    use std::error::Error;
    let reason = "intersection references a missing face";
    let native = hypermesh::HypermeshError::SurfaceArrangementFailed { reason };
    let error = ValidationError::from(native.clone());
    assert_eq!(error.kind(), ValidationErrorKind::Geometry);
    assert_eq!(error.kind().as_str(), "geometry_failure");
    assert_eq!(error.source().unwrap().downcast_ref(), Some(&native));
    assert!(error.to_string().contains(reason));
}

/// The solver's field invariant survives both public curve wrappers and retains its modeling category.
#[test]
fn selected_field_invariant_survives_curve_and_modeling_context() {
    use hypercurve::{CurveError, CurveFamily2, CurveOperation2, ExactCurveError};
    use hypersolve::FieldInvariantError;
    use std::error::Error;

    let diagnostic = FieldInvariantError(
        "a recursive projective scalar lost its positive denominator".into(),
    );
    let curve = CurveError::from(diagnostic.clone());
    let exact = ExactCurveError::Invalid {
        operation: CurveOperation2::Evaluation,
        family: Some(CurveFamily2::RationalBezier),
        cause: curve.clone(),
    };
    for wrapper in [
        ValidationError::from(curve),
        ValidationError::from(exact.clone()),
        ValidationError::from(hypercurve::MarchingSquaresError::Region(exact)),
    ] {
        let mut source = wrapper.source().expect("native diagnostic");
        while let Some(inner) = source.source() {
            source = inner;
        }
        assert_eq!(
            source.downcast_ref::<FieldInvariantError>(),
            Some(&diagnostic)
        );
        assert_eq!(wrapper.kind(), ValidationErrorKind::Geometry);
    }
}

/// The modeling boundary exposes the failed scalar through each public conversion.
/// Operation and curve family stay available on a contextual failure.
#[test]
fn scalar_sources_and_categories_survive_curve_and_modeling_wrappers() {
    use hypercurve::{CurveError, CurveFamily2, CurveOperation2, ExactCurveError};
    use std::error::Error;

    for (problem, kind) in [
        (Problem::UnknownZero, ValidationErrorKind::Undecided),
        (Problem::UnknownCertificate, ValidationErrorKind::Undecided),
        (Problem::Cancelled, ValidationErrorKind::ResourceExhausted),
        (Problem::Exhausted, ValidationErrorKind::ResourceExhausted),
        (Problem::DivideByZero, ValidationErrorKind::InvalidInput),
        (Problem::SqrtNegative, ValidationErrorKind::InvalidInput),
        (Problem::Infinity, ValidationErrorKind::InvalidInput),
        (Problem::NotANumber, ValidationErrorKind::InvalidInput),
        (Problem::DimensionMismatch, ValidationErrorKind::InvalidInput),
        (Problem::StructureMismatch, ValidationErrorKind::InvalidInput),
        (Problem::OutOfRange, ValidationErrorKind::Geometry),
    ] {
        let curve = CurveError::from(problem);
        assert_eq!(
            curve.source().and_then(|s| s.downcast_ref::<Problem>()),
            Some(&problem)
        );
        let exact = ExactCurveError::Invalid {
            operation: CurveOperation2::Evaluation,
            family: Some(CurveFamily2::RationalBezier),
            cause: curve.clone(),
        };
        let error = ValidationError::from(exact.clone());
        let native = error
            .source()
            .unwrap()
            .downcast_ref::<ExactCurveError>()
            .unwrap();
        assert_eq!(native, &exact);
        assert_eq!(
            native.source().unwrap().downcast_ref::<CurveError>(),
            Some(&curve)
        );
        let section = hypermesh::HypermeshError::SectionEdgeScalar {
            vertices: [2, 7],
            source: problem,
        };
        let section_error = ValidationError::from(section.clone());
        assert_eq!(section_error.source().unwrap().downcast_ref(), Some(&section));
        let projective = hypermesh::HypermeshError::ProjectiveScalar(problem);
        assert_eq!(
            projective
                .source()
                .unwrap()
                .downcast_ref::<hyperreal::Problem>(),
            Some(&problem)
        );
        for wrapper in [
            ValidationError::from(hypermesh::HypermeshError::Scalar {
                operation: "dihedral angle",
                source: problem,
            }),
            #[cfg(any(feature = "sdf", feature = "metaballs"))]
            ValidationError::from(hypersdf::SdfEvaluationError::Scalar {
                operation: "field construction",
                source: problem,
            }),
            #[cfg(any(feature = "sdf", feature = "metaballs"))]
            ValidationError::SdfSample {
                sample: [1, 2, 3],
                source: hypersdf::SdfEvaluationError::Scalar {
                    operation: "sample construction",
                    source: problem,
                },
            },
            ValidationError::from(projective),
            ValidationError::from(hypermesh::HypermeshError::SegmentPlaneScalar(problem)),
            error,
            ValidationError::from(curve),
            ValidationError::from(problem),
            ValidationError::from(hypertri::Error::Scalar(problem)),
            ValidationError::from(hypermesh::HypermeshError::TriangulationScalar(problem)),
            ValidationError::from(hypermesh::SurfaceNetsError::EdgeInterpolation {
                cell: [0; 3],
                samples: [0, 1],
                source: problem,
            }),
            section_error,
            ValidationError::from(hypercurve::MarchingSquaresError::Scalar(problem)),
            ValidationError::from(hypercurve::MarchingSquaresError::Region(exact)),
        ] {
            assert_eq!(wrapper.kind(), kind);
            let mut cause = wrapper.source().expect("native cause");
            while let Some(inner) = cause.source() {
                cause = inner;
            }
            assert_eq!(cause.downcast_ref::<Problem>(), Some(&problem));
        }
    }
    assert!(CurveError::Real("DivideByZero".into()).source().is_none());
}

#[test]
/// Distinguishes unknown certificates/zero decisions from actual exhaustion and
/// checks their direct and marching-squares modeling classifications/text.
fn scalar_uncertainty_remains_undecided_through_modeling_errors() {
    for problem in [Problem::UnknownCertificate, Problem::UnknownZero] {
        let direct = ValidationError::from(problem);
        assert_eq!(direct.kind(), ValidationErrorKind::Undecided);
        assert_eq!(direct.kind().as_str(), "undecided");
        assert!(matches!(direct, ValidationError::Scalar(source) if source == problem));

        let contour = ValidationError::from(hypercurve::MarchingSquaresError::Scalar(problem));
        assert_eq!(contour.kind(), ValidationErrorKind::Undecided);
        assert!(contour.to_string().contains(&problem.to_string()));
    }
    assert_eq!(
        ValidationError::from(Problem::Exhausted).kind(),
        ValidationErrorKind::ResourceExhausted,
    );
}

#[test]
#[cfg(any(feature = "sdf", feature = "metaballs"))]
/// Checks an authored field error and indexed sample wrapper retain the downcastable scalar cause.
/// Does not invoke a field sampler or assert preservation of the sample coordinates.
fn field_and_sample_errors_preserve_the_undecided_scalar_cause() {
    let source = hypersdf::SdfEvaluationError::Scalar {
        operation: "import exact coordinate",
        source: Problem::UnknownCertificate,
    };
    for error in [
        ValidationError::from(source.clone()),
        ValidationError::SdfSample {
            sample: [1, 2, 3],
            source,
        },
    ] {
        assert_eq!(error.kind(), ValidationErrorKind::Undecided);
        let field = std::error::Error::source(&error).unwrap();
        let scalar = field.source().unwrap();
        assert_eq!(
            scalar.downcast_ref::<Problem>(),
            Some(&Problem::UnknownCertificate),
        );
    }
}

#[test]
#[cfg(feature = "svg-io")]
/// Rejects an unproved Pi/E scalar relationship as undecided before the cube callback executes.
fn an_undecided_import_cannot_publish_a_model() {
    let wire = r#"{"rational":{"sign":1,"numerator":[1],"denominator":[1]},"class":"Pi","computable":{"internal":{"Constant":"E"}}}"#;
    let mut constructed = false;
    let result = csgrs::Real::from_json(wire)
        .map_err(ValidationError::from)
        .and_then(|side| {
            constructed = true;
            csgrs::solid::cube(side)
        });
    assert!(!constructed);
    assert_eq!(result.unwrap_err().kind(), ValidationErrorKind::Undecided);
}

#[test]
#[cfg(feature = "svg-io")]
/// Requires parse failure for inverse-of-`1 + (-1)` wires at both zero and unit outer scale.
/// The constructor guard proves the invalid scalar never reaches cube construction.
fn an_undefined_arithmetic_import_cannot_publish_a_model() {
    // The inner denominator is 1 + (-1), even when the outer scale is zero.
    let graph = r#"{"internal":{"Inverse":{"internal":{"Add":[{"internal":{"Int":[1,[1]]}},{"internal":{"Int":[-1,[1]]}}]}}}}"#;
    for rational in [
        r#"{"sign":0,"numerator":[],"denominator":[1]}"#,
        r#"{"sign":1,"numerator":[1],"denominator":[1]}"#,
    ] {
        let wire =
            format!(r#"{{"rational":{rational},"class":"Irrational","computable":{graph}}}"#);
        let mut constructed = false;
        let result = csgrs::Real::from_json(&wire)
            .map_err(ValidationError::from)
            .and_then(|side| {
                constructed = true;
                csgrs::solid::cube(side)
            });
        assert!(!constructed);
        assert!(matches!(
            result,
            Err(ValidationError::Scalar(Problem::ParseError))
        ));
    }
}

#[test]
#[cfg(feature = "svg-io")]
/// Requires parse failure for inverse-of-`pi - pi`, even behind zero outer scale,
/// and checks that no cube construction callback ran.
fn a_symbolically_undefined_import_cannot_publish_a_model() {
    // pi - pi is zero independently of any numerical refinement.
    let pi = r#"{"internal":{"Constant":"Pi"}}"#;
    let graph = format!(
        r#"{{"internal":{{"Inverse":{{"internal":{{"Add":[{pi},{{"internal":{{"Negate":{pi}}}}}]}}}}}}}}"#
    );
    for rational in [
        r#"{"sign":0,"numerator":[],"denominator":[1]}"#,
        r#"{"sign":1,"numerator":[1],"denominator":[1]}"#,
    ] {
        let wire =
            format!(r#"{{"rational":{rational},"class":"Irrational","computable":{graph}}}"#);
        let mut constructed = false;
        let result = csgrs::Real::from_json(&wire)
            .map_err(ValidationError::from)
            .and_then(|side| {
                constructed = true;
                csgrs::solid::cube(side)
            });
        assert!(!constructed);
        assert!(matches!(
            result,
            Err(ValidationError::Scalar(Problem::ParseError))
        ));
    }
}

#[test]
#[cfg(feature = "svg-io")]
/// Embeds a hand-authored unproved CBOR scalar in an HCP3 native SVG path extension.
/// Requires the SVG/modeling wrapper to retain `UnknownCertificate` and its undecided category.
fn svg_import_retains_the_typed_scalar_failure() {
    use csgrs::io::{IoError, svg::import_svg};
    use std::fmt::Write;

    // CBOR Real: rational=1, Class Pi, expression Constant E. The native
    // importer leaves this relationship unproved; the modeling adapter must
    // retain that outcome instead of converting it to invalid input or text.
    let unproved = b"\xa3\x68rational\xa3\x64sign\x01\x69numerator\x81\x01\
        \x6bdenominator\x81\x01\x65class\x62Pi\x6acomputable\xa1\
        \x68internal\xa1\x68Constant\x61E";
    let zero = csgrs::Real::zero().to_bytes();
    let one = csgrs::Real::one().to_bytes();
    let mut bytes = b"HCP3\x00\x00\x00\x01\x00".to_vec();
    for coordinate in [unproved.as_slice(), &zero, &one, &zero] {
        bytes.extend_from_slice(&u32::try_from(coordinate.len()).unwrap().to_be_bytes());
        bytes.extend_from_slice(coordinate);
    }
    let mut extension = String::from("3:");
    for byte in bytes {
        write!(&mut extension, "{byte:02x}").unwrap();
    }
    let document = format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="{extension}" d="M0 0 L1 0"/></svg>"#,
    );
    let error = import_svg(&document).unwrap_err();
    assert!(matches!(
        error,
        IoError::Construction {
            format: "SVG",
            line: None,
            source: ValidationError::Scalar(Problem::UnknownCertificate),
        },
    ));
    let source = std::error::Error::source(&error).unwrap();
    let source = source.downcast_ref::<ValidationError>().unwrap();
    assert_eq!(source.kind(), ValidationErrorKind::Undecided);
}

/// A missing workspace buffer needs a storage retry even when the predicate
/// reports it as an outstanding request. Preserve the sample and request.
#[cfg(any(feature = "sdf", feature = "metaballs"))]
#[test]
fn field_storage_requests_reach_the_modeling_boundary() {
    use std::error::Error;
    let source = hypersdf::SdfEvaluationError::Undecided {
        operation: "SDF minimum",
        needed: hyperlimit::RefinementNeed::StorageUnavailable,
        stage: hyperlimit::Escalation::Exact,
    };
    for error in [
        ValidationError::from(source.clone()),
        ValidationError::SdfSample {
            sample: [1, 2, 3],
            source: source.clone(),
        },
    ] {
        assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
        assert_eq!(error.source().unwrap().downcast_ref(), Some(&source));
        if let ValidationError::SdfSample { sample, .. } = error {
            assert_eq!(sample, [1, 2, 3]);
        }
    }
}
