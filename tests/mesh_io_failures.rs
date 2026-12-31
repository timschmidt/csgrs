//! Check native geometry failure categories across mesh format boundaries.

#[cfg(any(feature = "dxf-io", feature = "amf-io", feature = "stl-io"))]
/// Malformed mesh references retain the offending index and position count.
mod references {
    use csgrs::{
        TriangleMesh,
        errors::{ValidationError, ValidationErrorKind},
        io::IoError,
    };
    use hyperlattice::Point3;
    use hypermesh::{HypermeshError, Triangle};
    use std::error::Error;

    /// Reject both an adjacent missing position and the largest addressable index.
    fn check(format: &'static str, export: impl Fn(&TriangleMesh) -> IoError) {
        for index in [1, usize::MAX] {
            let mesh =
                TriangleMesh::new(vec![Point3::origin()], vec![Triangle::new(0, index, 0)]);
            let error = export(&mesh);
            let source = error
                .source()
                .expect("missing position cause")
                .downcast_ref::<ValidationError>()
                .unwrap();
            assert_eq!(source.kind(), ValidationErrorKind::InvalidInput);
            assert_eq!(
                source.source().unwrap().downcast_ref(),
                Some(&HypermeshError::VertexIndexOutOfBounds {
                    index,
                    vertex_count: 1
                })
            );
            assert!(
                matches!(error, IoError::Construction { format: actual, line: None, .. } if actual == format)
            );
        }
    }

    /// A malformed DXF face must not index a missing point during normal calculation.
    #[test]
    #[cfg(feature = "dxf-io")]
    fn dxf_references() {
        check("DXF", |mesh| csgrs::io::dxf::to_dxf(mesh).unwrap_err());
    }

    /// AMF retains the missing position index after projecting the stored points.
    #[test]
    #[cfg(feature = "amf-io")]
    fn amf_references() {
        check("AMF", |mesh| {
            csgrs::io::amf::to_amf(mesh, "broken", "millimeter").unwrap_err()
        });
    }

    /// Both STL encodings must preserve the invalid reference.
    #[test]
    #[cfg(feature = "stl-io")]
    fn stl_references() {
        check("STL", |mesh| {
            csgrs::io::stl::to_stl_ascii(mesh, "broken").unwrap_err()
        });
        check("STL", |mesh| {
            csgrs::io::stl::to_stl_binary(mesh, "broken").unwrap_err()
        });
    }
}

/// The sixth edge meets a non-adjacent segment. Retain the native
/// triangulation failure instead of silently omitting the polygon.
#[test]
#[cfg(feature = "vrml-io")]
fn vrml_reports_ear_failure() {
    use csgrs::{
        errors::ValidationError,
        io::{IoError, vrml},
    };
    let src = br#"#VRML V2.0 utf8
Shape {
 geometry IndexedFaceSet {
  coord Coordinate { point [ 2 1 0, 2 0 0, 1 1 0, 3 1 0, 3 2 0, 0 1 0 ] }
  coordIndex [ 0, 1, 2, 3, 4, 5, -1 ]
 }
}"#;
    let error = vrml::from_vrml(src).unwrap_err();
    assert!(
        matches!(
            error,
            IoError::Construction {
                format: "VRML",
                line: None,
                source: ValidationError::Triangulation(hypertri::Error::NoEarFound),
            }
        ),
        "{error:?}"
    );
}

/// Reject the zero axis during flattening, before testing for an empty scene.
#[test]
#[cfg(feature = "vrml-io")]
fn vrml_zero_axis_preserves_normalization_error() {
    use csgrs::{
        errors::ValidationError,
        io::{IoError, vrml},
    };
    let scene = b"#VRML V2.0 utf8\nTransform { rotation 0 0 0 1 children [] }";
    let error = vrml::from_vrml(scene).unwrap_err();
    assert!(
        matches!(
            error,
            IoError::Construction {
                format: "VRML",
                line: None,
                source: ValidationError::Scalar(hyperreal::Problem::DivideByZero),
            }
        ),
        "{error:?}"
    );
}

/// Native alignment errors retain both row counts and their input category.
#[test]
#[cfg(feature = "attributed")]
fn authored_normal_count_keeps_its_cause() {
    use csgrs::{
        AttributeAlignmentError, AttributedMesh,
        errors::{ValidationError, ValidationErrorKind},
    };
    use std::error::Error;
    let error = AttributedMesh::<()>::with_authored_normals(
        csgrs::solid::empty(),
        vec![],
        Some(vec![hyperlattice::Vector3::x()]),
    )
    .unwrap_err();
    let failure = ValidationError::from(error);
    assert_eq!(failure.kind(), ValidationErrorKind::InvalidInput);
    assert_eq!(
        failure.source().unwrap().downcast_ref(),
        Some(&AttributeAlignmentError::AuthoredNormals {
            expected: 0,
            actual: 1
        })
    );
}

/// A UTF-8 byte order mark belongs to the header. It cannot become
/// a scene node or prevent the first shape from being read.
#[test]
#[cfg(feature = "vrml-io")]
fn vrml_marked_header() {
    use csgrs::{GeometryCertainty, GeometryContext, io::vrml};
    use hyperlattice::Point3;
    let body = "Shape { geometry IndexedFaceSet { coord Coordinate { point [0 0 0, 2 0 0, 0 3 0] } coordIndex [0 1 2 -1] } }";
    for prefix in ["", "\u{feff}"] {
        let document = format!("{prefix}#VRML V2.0 utf8\r\n{body}");
        for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let result = vrml::from_vrml_with_context(document.as_bytes(), context).unwrap();
            assert_eq!(result.certainty, GeometryCertainty::Certified);
            assert_eq!(result.value.shape_count, 1);
            let mesh = result.value.mesh;
            assert_eq!(
                &mesh.positions[..],
                &[
                    Point3::origin(),
                    Point3::new(2.into(), 0.into(), 0.into()),
                    Point3::new(0.into(), 3.into(), 0.into())
                ]
            );
            assert_eq!(mesh.triangles.len(), 1);
            assert_eq!(mesh.triangles[0].indices(), [0, 1, 2]);
        }
    }
    for header in [
        "\u{feff}#VRML V1.0 ascii",
        "\u{feff}\u{feff}#VRML V2.0 utf8",
    ] {
        let document = format!("{header}\n{body}");
        assert!(matches!(
            vrml::from_vrml(document.as_bytes()),
            Err(csgrs::io::IoError::Unsupported { format: "VRML", .. })
        ));
    }
}
