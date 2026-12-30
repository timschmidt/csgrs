//! Structural quotas precede exact scalar and geometry reconstruction.

use hyperbrep::{
    ArchiveLimitExceeded, ArchiveLimits, ArchiveResource, Curve3, ModelBuilder, PersistenceError,
    Point3, RawModel, Real, builder,
};
use serde_json::{Value, json};

#[path = "support/archive_quota_inputs.rs"]
mod archive_quota_inputs;

/// Produce the current empty archive through the public model builder and encoder.
fn empty() -> Value {
    serde_json::from_str(&ModelBuilder::new().finish().unwrap().to_json().unwrap()).unwrap()
}

/// Make an array with a known entry count and deliberately invalid scalar values.
fn bad_array(n: usize) -> Value {
    json!(vec!["not an exact scalar"; n])
}

/// Compare the reported structural charge with the chosen resource cap and expected
/// observed value.
fn rejected(raw: &Value, limits: &ArchiveLimits, resource: ArchiveResource, observed: usize) {
    let allowance = match resource {
        ArchiveResource::Records => limits.records,
        ArchiveResource::DependencyDepth => limits.dependency_depth,
        ArchiveResource::Degree => limits.degree,
        ArchiveResource::GeometryElements => limits.geometry_elements,
        ArchiveResource::TopologyReferences => limits.topology_references,
        _ => unreachable!("structural quota test"),
    };
    assert_eq!(
        RawModel::from_json(&raw.to_string(), limits).unwrap_err(),
        PersistenceError::ResourceLimit(ArchiveLimitExceeded {
            resource,
            limit: allowance,
            observed,
        })
    );
}

/// Require the actual benchmark inputs to reach each advertised structural quota.
#[test]
fn benchmark_records_reach_their_structural_limits() {
    let inputs = archive_quota_inputs::structural_inputs(&empty());
    let limits = ArchiveLimits {
        geometry_elements: 64,
        topology_references: 64,
        ..ArchiveLimits::default()
    };
    for (input, (resource, limit, observed)) in inputs.iter().zip([
        (ArchiveResource::Degree, limits.degree, 300),
        (ArchiveResource::GeometryElements, 64, 128),
        (ArchiveResource::TopologyReferences, 64, 128),
    ]) {
        assert_eq!(
            RawModel::from_json(input, &limits).unwrap_err(),
            PersistenceError::ResourceLimit(ArchiveLimitExceeded {
                resource,
                limit,
                observed
            })
        );
    }
}

/// Check the inclusive 100-record and 30-reference budgets against a cuboid of exact
/// volume 24.
#[test]
fn cuboid_exact_record_and_reference_boundaries_preserve_bytes_and_volume() {
    // 8 vertices, 12 curves, 24 pcurves, 6 surfaces, 12 edges, 24 uses,
    // 6 wires, 6 faces, 1 shell, 1 solid. Variable lists: 24 uses + 6 faces.
    let model =
        builder::cuboid(Point3::origin(), Point3::new(2.into(), 3.into(), 4.into())).unwrap();
    let json = model.model().to_json().unwrap();
    let raw: Value = serde_json::from_str(&json).unwrap();
    let limits = ArchiveLimits {
        records: 100,
        degree: 0,
        geometry_elements: 0,
        topology_references: 30,
        ..ArchiveLimits::default()
    };
    rejected(
        &raw,
        &ArchiveLimits {
            records: 99,
            ..limits
        },
        ArchiveResource::Records,
        100,
    );
    rejected(
        &raw,
        &ArchiveLimits {
            topology_references: 29,
            ..limits
        },
        ArchiveResource::TopologyReferences,
        30,
    );
    let loaded = RawModel::from_json(&json, &limits)
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(loaded.to_json().unwrap(), json);
    assert_eq!(
        loaded.solids().next().unwrap().volume().unwrap(),
        Real::from(24)
    );
}

/// Reload a quadratic rational spline at its exact degree and element caps after each
/// smaller allowance fails.
#[test]
fn a_valid_nurbs_retries_after_degree_and_geometry_exhaustion() {
    let mut builder = ModelBuilder::new();
    builder
        .curve(
            Curve3::nurbs(
                2,
                vec![
                    Point3::origin(),
                    Point3::new(1.into(), 2.into(), 0.into()),
                    Point3::new(2.into(), 0.into(), 0.into()),
                ],
                [1, 2, 1].map(Real::from).to_vec(),
                [2, 2, 2, 5, 5, 5].map(Real::from).to_vec(),
            )
            .unwrap(),
        )
        .unwrap();
    let json = builder.finish().unwrap().to_json().unwrap();
    let raw: Value = serde_json::from_str(&json).unwrap();
    let limits = ArchiveLimits {
        records: 1,
        degree: 2,
        geometry_elements: 12,
        ..ArchiveLimits::default()
    };
    rejected(
        &raw,
        &ArchiveLimits {
            degree: 1,
            ..limits
        },
        ArchiveResource::Degree,
        2,
    );
    rejected(
        &raw,
        &ArchiveLimits {
            geometry_elements: 11,
            ..limits
        },
        ArchiveResource::GeometryElements,
        12,
    );
    let replay = RawModel::from_json(&json, &limits)
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), json);
}

/// Check degree and storage charges for the listed curve, pcurve and surface shapes
/// before scalar decoding.
#[test]
fn every_spline_storage_family_is_admitted_before_its_invalid_scalars() {
    let lattice = json!([bad_array(4), bad_array(4), bad_array(4)]);
    for (arena, geometry, degree, elements) in [
        (
            "curves",
            json!({"RationalBezier":{"control_points":bad_array(5),"weights":bad_array(5)}}),
            4,
            10,
        ),
        (
            "curves",
            json!({"Nurbs":{"degree":11,"control_points":bad_array(3),"weights":bad_array(3),"knots":bad_array(7)}}),
            11,
            13,
        ),
        (
            "pcurves",
            json!({"RationalBezier":{"homogeneous_controls":bad_array(4)}}),
            3,
            4,
        ),
        (
            "pcurves",
            json!({"RationalQuadraticBezier":{"control_points":bad_array(3),"weights":bad_array(3)}}),
            2,
            6,
        ),
        (
            "pcurves",
            json!({"Nurbs":{"degree":5,"homogeneous_controls":bad_array(6),"knots":bad_array(12)}}),
            5,
            18,
        ),
        (
            "surfaces",
            json!({"RationalBezier":{"control_points":lattice,"weights":lattice}}),
            3,
            30,
        ),
        (
            "surfaces",
            json!({"Nurbs":{"u_degree":3,"v_degree":9,"control_points":lattice,"weights":lattice,"u_knots":bad_array(8),"v_knots":bad_array(9)}}),
            9,
            47,
        ),
    ] {
        let mut raw = empty();
        raw[arena] = json!([geometry]);
        let limits = ArchiveLimits {
            degree,
            geometry_elements: elements,
            ..ArchiveLimits::default()
        };
        rejected(
            &raw,
            &ArchiveLimits {
                degree: degree - 1,
                ..limits
            },
            ArchiveResource::Degree,
            degree,
        );
        rejected(
            &raw,
            &ArchiveLimits {
                geometry_elements: elements - 1,
                ..limits
            },
            ArchiveResource::GeometryElements,
            elements,
        );
        // The admitted shape still has deliberately invalid scalar payloads:
        // full schema/scalar validation must run, never publish a trusted model.
        assert!(matches!(
            RawModel::from_json(&raw.to_string(), &limits),
            Err(PersistenceError::Json(_))
        ));
    }
}

/// Check variable-length reference lists in wires, faces, shells and solids before
/// decoding their indices.
#[test]
fn topology_lists_are_charged_before_index_decoding() {
    for (arena, record) in [
        ("wires", json!({"edge_uses":bad_array(3)})),
        ("faces", json!({"inner":bad_array(3)})),
        ("shells", bad_array(3)),
        ("solids", json!({"voids":bad_array(3)})),
    ] {
        let mut raw = empty();
        raw[arena] = json!([record]);
        rejected(
            &raw,
            &ArchiveLimits {
                topology_references: 2,
                ..ArchiveLimits::default()
            },
            ArchiveResource::TopologyReferences,
            3,
        );
        assert!(matches!(
            RawModel::from_json(&raw.to_string(), &ArchiveLimits::default()),
            Err(PersistenceError::Json(_))
        ));
    }
}

/// Check that model curves, selected graph sources, polynomial roots and inline sweep
/// profiles share the archive budget.
#[test]
fn detached_sources_roots_and_inline_profiles_share_one_total() {
    for surface in ["Extrusion", "Revolution"] {
        let bezier =
            json!({"RationalBezier":{"control_points":bad_array(2),"weights":bad_array(2)}});
        let mut raw = empty();
        raw["curves"] = json!([bezier]);
        raw["selection"]["point_sources"] = json!([{"Nurbs":{"degree":1,"control_points":bad_array(2),"weights":bad_array(2),"knots":bad_array(4)}}]);
        raw["selection"]["pcurve_sources"] =
            json!([{"RationalBezier":{"homogeneous_controls":bad_array(2)}}]);
        raw["selection"]["parameters"] = json!([{"Root":{"polynomial":bad_array(3)}}]);
        raw["surfaces"] = json!([{surface:{"profile":bezier}}]);
        // 4 + 8 + 2 + 3 + 4 entries; six records include the inline profile.
        rejected(
            &raw,
            &ArchiveLimits {
                records: 5,
                ..ArchiveLimits::default()
            },
            ArchiveResource::Records,
            6,
        );
        rejected(
            &raw,
            &ArchiveLimits {
                geometry_elements: 20,
                ..ArchiveLimits::default()
            },
            ArchiveResource::GeometryElements,
            21,
        );
        rejected(
            &raw,
            &ArchiveLimits {
                degree: 1,
                ..ArchiveLimits::default()
            },
            ArchiveResource::Degree,
            2,
        );
    }
}

/// Check that empty rows count as geometry entries and that a declared degree is checked
/// even with empty control arrays.
#[test]
fn empty_tensor_rows_and_declared_extreme_degree_cannot_bypass_admission() {
    let mut raw = empty();
    raw["surfaces"] = json!([{"RationalBezier":{"control_points":[[],[],[],[]],"weights":[]}}]);
    rejected(
        &raw,
        &ArchiveLimits {
            geometry_elements: 3,
            ..ArchiveLimits::default()
        },
        ArchiveResource::GeometryElements,
        4,
    );
    raw["surfaces"] = json!([]);
    raw["curves"] =
        json!([{"Nurbs":{"degree":usize::MAX,"control_points":[],"weights":[],"knots":[]}}]);
    rejected(
        &raw,
        &ArchiveLimits::default(),
        ArchiveResource::Degree,
        usize::MAX,
    );
}

/// Check that each arena and selected graph table charges the first entry before reading
/// its shape.
#[test]
fn every_arena_record_is_charged_before_payload_decoding() {
    for arena in [
        "vertices",
        "curves",
        "pcurves",
        "surfaces",
        "edges",
        "edge_uses",
        "wires",
        "faces",
        "shells",
        "solids",
    ] {
        let mut raw = empty();
        raw[arena] = json!(["invalid record"]);
        rejected(
            &raw,
            &ArchiveLimits {
                records: 0,
                ..ArchiveLimits::default()
            },
            ArchiveResource::Records,
            1,
        );
    }
    for arena in [
        "parameters",
        "point_sources",
        "pcurve_sources",
        "polynomial_sources",
    ] {
        let mut raw = empty();
        raw["selection"][arena] = json!(["invalid record"]);
        rejected(
            &raw,
            &ArchiveLimits {
                records: 0,
                ..ArchiveLimits::default()
            },
            ArchiveResource::Records,
            1,
        );
    }
}

/// The live format follows the writer. The historical assessment follows its
/// pinned archive reference even when a new format ships.
#[test]
fn archive_documentation_distinguishes_live_and_pinned_versions() {
    let current = empty()["version"].as_u64().unwrap();
    let contract = include_str!("../docs/SELECTED_ARCHIVE.md");
    assert!(
        contract
            .lines()
            .next()
            .unwrap()
            .ends_with(&format!("version {current}"))
    );

    let plan = include_str!("../docs/CURVE_SURFACE_CLOSURE_PLAN.md");
    let pinned = plan
        .lines()
        .find_map(|line| line.strip_prefix("- [R10 Selected geometry archive version "))
        .unwrap()
        .split_once(']')
        .unwrap()
        .0
        .parse::<u64>()
        .unwrap();
    let assessment = plan
        .lines()
        .find(|line| line.starts_with("| Native persistence |"))
        .unwrap();
    assert!(
        assessment.contains(&format!("Version {pinned} ")),
        "{assessment}"
    );
}

/// Check old and current versions in both field orders, plus duplicate and missing
/// version diagnostics.
#[test]
fn version_admission_is_independent_of_field_order_and_rejects_ambiguity() {
    let limits = ArchiveLimits::default();
    for (raw, version) in [
        (r#"{"version":8,"curves":["obsolete record"]}"#, 8),
        (r#"{"curves":["obsolete record"],"version":8}"#, 8),
        (r#"{"version":9,"curves":["obsolete record"]}"#, 9),
        (r#"{"curves":["obsolete record"],"version":9}"#, 9),
    ] {
        assert_eq!(
            RawModel::from_json(raw, &limits).unwrap_err(),
            PersistenceError::UnsupportedVersion(version)
        );
    }
    let raw = empty();
    let version = raw["version"].as_u64().unwrap();
    for (first, second) in [
        (version, version),
        (version, 9),
        (9, version),
        (9, 9),
        (9, 8),
        (8, 9),
    ] {
        let duplicate = format!(r#"{{"version":{first},"version":{second}}}"#);
        assert!(matches!(
            RawModel::from_json(&duplicate, &limits),
            Err(PersistenceError::Json(_))
        ));
    }
    assert!(matches!(
        RawModel::from_json(r#"{"curves":[]}"#, &limits),
        Err(PersistenceError::Json(_))
    ));
    let canonical = raw.to_string();
    // The independent Value serializer orders keys lexically (version late).
    // Our encoder writes version first; both must admit the same exact model.
    let first = format!("{{\"version\":{version},{}", &canonical[1..]);
    let first = first.replacen(&format!(",\"version\":{version}"), "", 1);
    for input in [&canonical, &first] {
        let model = RawModel::from_json(input, &limits)
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(
            model.to_json().unwrap(),
            RawModel::from_json(&canonical, &limits)
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap()
        );
    }
}

/// Reject invalid topology slots without losing their family or the supplied host index.
/// On wide hosts an index beyond the compact ID range must never alias its last slot.
#[test]
fn topology_reference_errors_preserve_the_original_index() {
    use hyperbrep::{BuildError, EntityKind};

    let model =
        builder::cuboid(Point3::origin(), Point3::new(2.into(), 3.into(), 4.into())).unwrap();
    let source: Value = serde_json::from_str(&model.model().to_json().unwrap()).unwrap();
    for index in [u32::MAX as usize, usize::MAX] {
        for (path, kind) in [
            ("/edges/0/start", EntityKind::Vertex),
            ("/edges/0/end", EntityKind::Vertex),
            ("/edges/0/curve", EntityKind::Curve3),
            ("/edge_uses/0/edge", EntityKind::Edge),
            ("/edge_uses/0/pcurve", EntityKind::Pcurve),
            ("/wires/0/edge_uses/0", EntityKind::EdgeUse),
            ("/faces/0/surface", EntityKind::Surface),
            ("/faces/0/outer", EntityKind::Wire),
            ("/faces/0/inner", EntityKind::Wire),
            ("/shells/0/0", EntityKind::Face),
            ("/solids/0/outer", EntityKind::Shell),
            ("/solids/0/voids", EntityKind::Shell),
        ] {
            let mut raw = source.clone();
            let slot = raw.pointer_mut(path).unwrap();
            *slot = if slot.is_array() {
                json!([index])
            } else {
                json!(index)
            };
            let imported =
                RawModel::from_json(&raw.to_string(), &ArchiveLimits::default()).unwrap();
            assert_eq!(
                imported.validate().err(),
                Some(PersistenceError::Build(BuildError::InvalidReference {
                    kind,
                    index,
                })),
                "{path}"
            );
        }
    }
}

/// A non-object cannot supply an archive version, even if Serde could read a
/// one-field struct positionally.
#[test]
fn archive_version_requires_an_object() {
    for input in ["[8]", "[16]", "[17]", "[18]"] {
        assert!(
            matches!(
                RawModel::from_json(input, &ArchiveLimits::default()),
                Err(PersistenceError::Json(_))
            ),
            "{input}"
        );
    }
}

/// Only a complete envelope can identify an unsupported version. Exercise
/// both the main pass and recovery when an obsolete record comes first.
#[test]
fn archive_version_requires_the_end_of_the_input() {
    let limits = ArchiveLimits::default();
    for (input, version) in [
        (r#"{"version":16,"curves":["obsolete"]}"#, 16),
        (r#"{"curves":["obsolete"],"version":16}"#, 16),
        (r#"{"version":18}"#, 18),
    ] {
        assert_eq!(
            RawModel::from_json(&format!("{input} \n\t"), &limits).unwrap_err(),
            PersistenceError::UnsupportedVersion(version),
        );
        for tail in [" false", "{}", "]"] {
            let error = RawModel::from_json(&format!("{input}{tail}"), &limits).unwrap_err();
            assert!(
                matches!(error, PersistenceError::Json(_)),
                "{input}{tail}: {error:?}"
            );
        }
    }
}

/// A recovered version supersedes a record refusal only if the entire
/// envelope identifies a different schema. Syntax limits always run first.
#[test]
fn archive_version_recovery_preserves_resource_diagnostics() {
    let input = r#"{"curves":[null],"version":16}"#;
    let limits = ArchiveLimits {
        records: 0,
        ..Default::default()
    };
    assert_eq!(
        RawModel::from_json(input, &limits).unwrap_err(),
        PersistenceError::UnsupportedVersion(16)
    );
    assert_eq!(
        RawModel::from_json(&format!("{input} []"), &limits).unwrap_err(),
        PersistenceError::ResourceLimit(ArchiveLimitExceeded {
            resource: ArchiveResource::Records,
            limit: 0,
            observed: 1
        })
    );
    assert_eq!(
        RawModel::from_json(
            input,
            &ArchiveLimits {
                tokens: 0,
                ..limits
            }
        )
        .unwrap_err(),
        PersistenceError::ResourceLimit(ArchiveLimitExceeded {
            resource: ArchiveResource::Tokens,
            limit: 0,
            observed: 1
        })
    );
}

/// Native syntax, unsupported tags and impossible byte counts retain distinct
/// causes even when a point needs the curve's depth before charging its source.
#[test]
fn native_admission_preserves_the_inspector_error_and_source() {
    use hypercurve::{Curve2, SvgError};
    use std::error::Error;

    for definition in [
        "4:zz",
        "4:4843503400000001ff", // HCP4, one unknown definition
        "4:48435034ffffffff",   // HCP4, impossible definition count
    ] {
        let cause =
            Curve2::inspect_native_parallel_fidelity_definition(definition, definition.len())
                .unwrap_err();
        assert!(matches!(
            (definition, &cause),
            ("4:zz", SvgError::MalformedInput(_))
                | ("4:4843503400000001ff", SvgError::Unsupported(_))
                | ("4:48435034ffffffff", SvgError::SizeOverflow { .. })
        ));
        let curve = json!({"ParallelFidelity":{"definition":definition,"verification_depth":1}});
        let mut direct = empty();
        direct["pcurves"] = json!([curve]);
        let mut detached = empty();
        detached["selection"]["pcurve_sources"] = json!([curve]);
        let mut nested = empty();
        nested["selection"]["parameters"] = json!([{"PlanarPoint":{
            "ChordDisplacement":{"source":curve}
        }}]);
        for raw in [direct, detached, nested] {
            let limits = ArchiveLimits {
                dependency_depth: 0,
                ..Default::default()
            };
            let error = RawModel::from_json(&raw.to_string(), &limits).unwrap_err();
            assert_eq!(error, PersistenceError::NativeCurve(cause.clone()));
            assert_eq!(
                error.source().unwrap().downcast_ref::<SvgError>(),
                Some(&cause)
            );
        }
    }
}

/// A valid obsolete envelope wins over a native failure. A prior record
/// refusal and an incorrectly typed JSON field keep their own diagnostics.
#[test]
fn native_admission_respects_version_recovery_and_record_order() {
    let limits = ArchiveLimits::default();
    let curves = r#""pcurves":[{"ParallelFidelity":{"definition":"4:zz","verification_depth":1}}]"#;
    for input in [
        format!(r#"{{"version":16,{curves}}}"#),
        format!(r#"{{{curves},"version":16}}"#),
    ] {
        assert_eq!(
            RawModel::from_json(&input, &limits).unwrap_err(),
            PersistenceError::UnsupportedVersion(16)
        );
    }
    let mut raw = empty();
    raw["pcurves"] = json!([{"ParallelFidelity":{"definition":"4:zz","verification_depth":1}}]);
    rejected(
        &raw,
        &ArchiveLimits {
            records: 0,
            ..limits
        },
        ArchiveResource::Records,
        1,
    );
    raw["pcurves"][0]["ParallelFidelity"]["definition"] = json!(false);
    assert!(matches!(
        RawModel::from_json(&raw.to_string(), &limits),
        Err(PersistenceError::Json(_))
    ));
}

/// A reversed offset has depth three. Its enclosing displacement adds
/// one. Retry the original pcurve with escaped JSON and check its proof.
#[test]
fn native_admission_counts_nested_depth_and_retries_the_original_offset() {
    use hypercurve::{
        BezierParallelVerificationOptions, Curve2, CurveParallelFidelityMetric2, CurvePath2,
        LineSeg2, Point2,
    };

    let path = CurvePath2::try_new(
        (0..32)
            .map(|x| {
                Curve2::try_from(
                    LineSeg2::try_new(Point2::from_values(x, 0), Point2::from_values(x + 1, 0))
                        .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let options = BezierParallelVerificationOptions::try_new(1.into(), 12).unwrap();
    let offset = path
        .approximate_parallel_blend2d_certified(2.into(), &options)
        .unwrap();
    let last = offset.path().curves().last().unwrap().reversed().unwrap();
    let mut builder = ModelBuilder::new();
    builder.pcurve(hyperbrep::Pcurve::new(last)).unwrap();
    let original = builder.finish().unwrap().to_json().unwrap();
    let raw: Value = serde_json::from_str(&original).unwrap();
    let limits = ArchiveLimits {
        dependency_depth: 3,
        ..Default::default()
    };
    let mut nested = empty();
    nested["selection"]["parameters"] = json!([{"PlanarPoint":{
        "ChordDisplacement":{"source":raw["pcurves"][0]}
    }}]);
    rejected(&nested, &limits, ArchiveResource::DependencyDepth, 4);

    let escaped = original.replacen(r#""4:"#, r#""\u0034:"#, 1);
    assert_ne!(escaped, original);
    let replay = RawModel::from_json(&escaped, &limits)
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), original);
    let curve = replay.pcurves().next().unwrap().geometry().curve();
    let proof = curve.parallel_fidelity().unwrap();
    assert_eq!(proof.metric(), CurveParallelFidelityMetric2::ExactImage);
    assert_eq!(proof.error_bound(), Real::from(0));
    assert_eq!(proof.source_curve_index(), 31);
    assert_eq!(proof.source_path().curves().len(), 32);
    assert!(
        curve
            .start()
            .coincides_with(&Point2::from_values(32, 2).into())
            .unwrap()
    );
    assert!(
        curve
            .end()
            .coincides_with(&Point2::from_values(31, 2).into())
            .unwrap()
    );
}

/// Lift the reversed last offset of 32 independently authored chords.
/// Check the full source graph charge and retain its point chart on retry.
#[test]
fn chord_parallel_spatial_image_retains_the_finite_source() {
    use hyperbrep::Vector3;
    use hypercurve::{
        BezierParallelVerificationOptions, Curve2, CurveParallelFidelityMetric2, CurvePath2, Point2,
    };

    let point = |x, y| Point2::from_values(x, y).into();
    let path = CurvePath2::try_new(
        (0..32)
            .map(|x| Curve2::try_line(point(x, 0), point(x + 1, 0)).unwrap())
            .collect(),
    )
    .unwrap();
    let options = BezierParallelVerificationOptions::try_new(1.into(), 12).unwrap();
    let offset = path
        .approximate_parallel_blend2d_certified(2.into(), &options)
        .unwrap();
    let last = offset.path().curves().last().unwrap().reversed().unwrap();
    let wire = last.to_native_parallel_fidelity_definition().unwrap();
    let shape = Curve2::inspect_native_parallel_fidelity_definition(&wire, wire.len()).unwrap();
    // Two coordinate leaves, support and range, five endpoint/support
    // references and one construction reference per source. Four further
    // definitions and four references bind and reverse the output.
    assert_eq!(shape.records, 32 * 10 + 8);
    assert_eq!(
        (
            shape.degree,
            shape.geometry_elements,
            shape.dependency_depth
        ),
        (0, 0, 3)
    );
    let image = Curve3::planar_image(
        last,
        Point3::origin(),
        Vector3::new([1.into(), 0.into(), 0.into()]),
        Vector3::new([0.into(), 1.into(), 0.into()]),
    )
    .unwrap();
    let mut builder = ModelBuilder::new();
    builder.curve(image).unwrap();
    let original = builder.finish().unwrap().to_json().unwrap();
    assert!(original.contains(&wire));
    let raw = serde_json::from_str(&original).unwrap();
    rejected(
        &raw,
        &ArchiveLimits {
            dependency_depth: 2,
            ..Default::default()
        },
        ArchiveResource::DependencyDepth,
        3,
    );
    let model = RawModel::from_json(&original, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.to_json().unwrap(), original);
    let source = model
        .curves()
        .next()
        .unwrap()
        .geometry()
        .planar_geometry()
        .unwrap()
        .source;
    assert!(source.start().coincides_with(&point(32, 2)).unwrap());
    assert!(source.end().coincides_with(&point(31, 2)).unwrap());
    let receipt = source.parallel_fidelity().unwrap();
    assert_eq!(receipt.metric(), CurveParallelFidelityMetric2::ExactImage);
    assert_eq!(receipt.error_bound(), Real::from(0));
    assert_eq!(receipt.source_curve_index(), 31);
    assert_eq!(receipt.source_path().curves().len(), 32);
    assert!(receipt.source_curve().geometry().is_none());
    assert!(
        receipt
            .source_curve()
            .start()
            .coincides_with(&point(31, 0))
            .unwrap()
    );
    assert!(
        receipt
            .source_curve()
            .end()
            .coincides_with(&point(32, 0))
            .unwrap()
    );
}

/// Locate (1,0) on the oriented chord between (4,0) and (0,0), then use
/// its point-order parameter to evaluate the same chord in a spatial frame.
fn chord_location() -> Value {
    let r = Real::from;
    let mut raw = empty();
    raw["selection"]["parameters"] = json!([
        {"PlanarPoint":{"Coordinates":[r(1),r(0)]}},
        {"Chord":[{"Coordinates":[r(4),r(0)]},{"Coordinates":[r(0),r(0)]}]},
        {"PointOnChord":{"chord":1,"point":{"Reference":0}}}
    ]);
    raw["curves"] = json!([{"PlanarImage":{
        "source":{"ChordReference":1},
        "origin":[r(0),r(0),r(3)],"u":[r(2),r(0),r(0)],"v":[r(0),r(1),r(0)],
        "source_chart":[r(1),r(0)]
    }}]);
    raw["vertices"] = json!([{"CurveImage":{"source":{"Model":0},"parameter":{"Selected":2}}}]);
    raw
}

/// The chord contributes one level and its location another. Count the
/// query point reference once and recover the oriented parameter on retry.
#[test]
fn chord_location_retries_at_inclusive_depth_and_record_limits() {
    let mut raw = chord_location();
    let limits = ArchiveLimits {
        // One point, chord and endpoints, location and query, curve, source and vertex.
        records: 9,
        dependency_depth: 2,
        ..Default::default()
    };
    for reversed in [false, true] {
        if reversed {
            raw["selection"]["parameters"][1]["Chord"]
                .as_array_mut()
                .unwrap()
                .reverse();
        }
        rejected(
            &raw,
            &ArchiveLimits {
                records: 8,
                ..limits
            },
            ArchiveResource::Records,
            9,
        );
        rejected(
            &raw,
            &ArchiveLimits {
                dependency_depth: 1,
                ..limits
            },
            ArchiveResource::DependencyDepth,
            2,
        );
        let model = RawModel::from_json(&raw.to_string(), &limits)
            .unwrap()
            .validate()
            .unwrap();
        let text = model.to_json().unwrap();
        // Export also interns the two inline endpoint definitions.
        let encoded: Value = serde_json::from_str(&text).unwrap();
        let selector = usize::try_from(
            encoded["vertices"][0]["CurveImage"]["parameter"]["Selected"]
                .as_u64()
                .unwrap(),
        )
        .unwrap();
        let location = &encoded["selection"]["parameters"][selector]["PointOnChord"];
        assert!(location["point"]["Reference"].is_u64());
        assert_eq!(
            location["chord"],
            encoded["curves"][0]["PlanarImage"]["source"]["ChordReference"]
        );
        rejected(
            &encoded,
            &ArchiveLimits {
                records: 10,
                ..limits
            },
            ArchiveResource::Records,
            11,
        );
        let normalized = ArchiveLimits {
            records: 11,
            ..limits
        };
        let replay = RawModel::from_json(&text, &normalized)
            .unwrap()
            .validate()
            .unwrap();
        let expected = Point3::new(2.into(), 0.into(), 3.into()).into();
        for result in [&model, &replay] {
            assert_eq!(result.counts().vertices, 1);
            assert!(
                result
                    .vertices()
                    .next()
                    .unwrap()
                    .point()
                    .coincides_with(&expected)
                    .unwrap()
            );
            assert_eq!(result.to_json().unwrap(), text);
        }
    }
}

/// A deep query point can dominate the chord's own depth. Both limits
/// apply to unused selections before the malformed coordinate is decoded.
#[test]
fn chord_location_charges_the_query_before_decoding_scalars() {
    let mut raw = chord_location();
    raw["vertices"] = json!([]);
    raw["curves"] = json!([]);
    let parameters = &mut raw["selection"]["parameters"];
    let r = Real::from;
    let identity = |source: Value| {
        json!({"Similarity":{
            "source":source,
            "coefficients":[r(1),r(0),r(0),r(1),r(0),r(0)]
        }})
    };
    parameters[2]["PointOnChord"]["point"] = identity(identity(json!({"Reference":0})));
    let limits = ArchiveLimits {
        records: 8,
        dependency_depth: 3,
        ..Default::default()
    };
    let mut invalid = raw.clone();
    invalid["selection"]["parameters"][0]["PlanarPoint"]["Coordinates"][0] = json!("invalid");
    for input in [&invalid, &raw] {
        rejected(
            input,
            &ArchiveLimits {
                records: 7,
                ..limits
            },
            ArchiveResource::Records,
            8,
        );
        rejected(
            input,
            &ArchiveLimits {
                dependency_depth: 2,
                ..limits
            },
            ArchiveResource::DependencyDepth,
            3,
        );
    }
    assert!(matches!(
        RawModel::from_json(&invalid.to_string(), &limits),
        Err(PersistenceError::Json(_))
    ));
    RawModel::from_json(&raw.to_string(), &limits)
        .unwrap()
        .validate()
        .unwrap();
}

/// Replay must resolve both inputs to their declared kinds and find the
/// point on the finite segment, including when no vertex consumes the query.
#[test]
fn unused_chord_location_rechecks_references_incidence_and_range() {
    use hyperbrep::{BuildError, GeometryError};
    let mut raw = chord_location();
    raw["vertices"] = json!([]);
    raw["curves"] = json!([]);
    let validate = |input: &Value| {
        RawModel::from_json(&input.to_string(), &ArchiveLimits::default())
            .unwrap()
            .validate()
    };
    validate(&raw).unwrap();
    for (path, kind, indices) in [
        ("/chord", "chord", [0, 2, 3]),
        ("/point/Reference", "planar point", [1, 2, 3]),
    ] {
        for index in indices {
            let mut forged = raw.clone();
            *forged["selection"]["parameters"][2]["PointOnChord"]
                .pointer_mut(path)
                .unwrap() = json!(index);
            assert_eq!(
                validate(&forged).err(),
                Some(PersistenceError::InvalidReference { kind, index })
            );
        }
    }
    for (x, y) in [(1, 1), (-1, 0), (5, 0)] {
        raw["selection"]["parameters"][0]["PlanarPoint"]["Coordinates"] =
            json!([Real::from(x), Real::from(y)]);
        assert_eq!(
            validate(&raw).err(),
            Some(PersistenceError::Build(BuildError::Geometry(
                GeometryError::PointNotOnCurve
            )))
        );
    }
}

/// A point-order selector cannot supply a scalar parameter on an
/// independent line, even when both segments have rational endpoints.
#[test]
fn chord_location_rejects_an_unrelated_scalar_chart() {
    let mut raw = chord_location();
    let r = Real::from;
    raw["curves"] = json!([{"Line":{"start":[r(0),r(0),r(0)],"end":[r(8),r(0),r(0)]}}]);
    assert!(matches!(
        RawModel::from_json(&raw.to_string(), &ArchiveLimits::default())
            .unwrap()
            .validate(),
        Err(PersistenceError::Build(hyperbrep::BuildError::Geometry(
            hyperbrep::GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                cause: hypercurve::CurveError::Topology(_),
                ..
            })
        )))
    ));
}
