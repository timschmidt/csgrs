//! Standard error-chain access to exact exchange diagnostics.
use hyperbrep::{BuildError, GeometryError};
use hyperbrep_io::{part21, step};
use hyperreal::Problem;
use std::error::Error;

/// Syntax rejection through the public reader retains the original Part 21
/// location. A syntax leaf has no further native cause.
#[test]
fn step_reader_exposes_parse_location() {
    let Err(error) = step::StepFile::read(b"ISO-10303-21;?", &step::StepReadOptions::default())
    else {
        panic!("expected a parse failure");
    };
    let source = error
        .source()
        .unwrap()
        .downcast_ref::<part21::Error>()
        .unwrap();
    assert_eq!(source.offset, error.offset);
    assert_eq!(source.offset, b"ISO-10303-21;".len());
    assert!(source.source().is_none());
}

/// Wrapping a native arithmetic failure preserves its concrete type and
/// value through STEP decoding, topology construction and export.
#[test]
fn numerical_causes_survive_exchange_layers() {
    let parse = part21::Error {
        offset: 9,
        kind: part21::ErrorKind::Numeric(Problem::DivideByZero),
    };
    let error = |kind| step::Error {
        entity: Some(7),
        offset: 9,
        kind,
    };
    let geometry = || GeometryError::Numeric(Problem::DivideByZero);
    let build = error(step::ErrorKind::Build(BuildError::Geometry(geometry())));
    let wrapped = error(step::ErrorKind::Syntax(parse));
    let numeric = error(step::ErrorKind::Numeric(Problem::DivideByZero));
    let imported = error(step::ErrorKind::Geometry(geometry()));
    let written = |kind| step::WriteError {
        body: Some(0),
        entity: None,
        kind,
    };
    let exported = written(step::WriteErrorKind::Geometry(geometry()));
    let direct = written(step::WriteErrorKind::Numeric(Problem::DivideByZero));
    let errors: [(&dyn Error, usize); 6] = [
        (&build, 3),
        (&wrapped, 2),
        (&numeric, 1),
        (&imported, 2),
        (&exported, 2),
        (&direct, 1),
    ];
    for (outer, depth) in errors {
        let mut cause = outer;
        for _ in 0..depth {
            cause = cause.source().expect("retained native cause");
        }
        assert_eq!(
            cause.downcast_ref::<Problem>(),
            Some(&Problem::DivideByZero)
        );
        assert!(cause.source().is_none());
    }
    assert!(error(step::ErrorKind::Allocation).source().is_none());
    assert!(
        written(step::WriteErrorKind::NonTerminatingDecimal)
            .source()
            .is_none()
    );
}

/// Exercise the STEP wrappers directly. Neither wrapper should absorb a
/// solver limit or turn a refused workspace into an invalid geometry error.
#[test]
fn polynomial_topology_sources_survive_exchange_layers() {
    use hypercurve::BivariateTopologyError;
    for cause in [
        BivariateTopologyError::DegreeLimit,
        BivariateTopologyError::StorageUnavailable,
    ] {
        let geometry = GeometryError::PolynomialTopology(cause);
        let read = step::Error {
            entity: Some(7),
            offset: 9,
            kind: step::ErrorKind::Geometry(geometry.clone()),
        };
        let write = step::WriteError {
            body: Some(0),
            entity: None,
            kind: step::WriteErrorKind::Geometry(geometry.clone()),
        };
        for outer in [&read as &dyn Error, &write] {
            let inner = outer.source().unwrap();
            assert_eq!(inner.downcast_ref::<GeometryError>(), Some(&geometry));
            let leaf = inner.source().unwrap();
            assert_eq!(leaf.downcast_ref::<BivariateTopologyError>(), Some(&cause));
            assert!(leaf.source().is_none());
            assert!(inner.to_string().contains(&cause.to_string()));
        }
    }
}

/// Exceed the exact rational expansion guard after passing the caller's exponent limit.
/// The outer position is file-relative and the inner one is relative to the number.
#[test]
fn selected_uncertainty_exposes_both_numeric_admission_layers() {
    let text = include_str!("fixtures/faceted-box.step").replace("1.E-7", "1.E-1000002");
    let file = step::StepFile::read(text.as_bytes(), &step::StepReadOptions::default()).unwrap();
    let offset = text.find("1.E-1000002").unwrap();
    let mut limits = step::ImportLimits::default();
    for exponent in [1_000_001, 1_000_002] {
        limits.number.exponent = exponent;
        let error = file.context_units(9003, &limits).unwrap_err();
        assert_eq!((error.entity, error.offset), (Some(9004), offset));
        let source = error
            .source()
            .unwrap()
            .downcast_ref::<part21::Error>()
            .unwrap();
        assert_eq!(source.offset, 0);
        if exponent == 1_000_001 {
            assert_eq!(
                source.kind,
                part21::ErrorKind::Limit {
                    resource: part21::Resource::DecimalExponent,
                    limit: exponent,
                    observed: 1_000_002,
                }
            );
            assert!(source.source().is_none());
        } else {
            assert_eq!(source.kind, part21::ErrorKind::Numeric(Problem::Exhausted));
            assert_eq!(
                source.source().unwrap().downcast_ref::<Problem>(),
                Some(&Problem::Exhausted)
            );
        }
    }
}
