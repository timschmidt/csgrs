//! Public STEP admission tests for selected source locations, schemas and text directives.

use hyperbrep::{OperationContext, WorkBudget};
use hyperbrep_io::step::{Error, ErrorKind, ImportLimits, Resource, StepFile, StepReadOptions};

/// Independent polygon fixture with selected representation #502.
const BOX: &str = include_str!("fixtures/faceted-box.step");
/// Import a selected representation and extract its typed mapping failure.
fn rejected(source: &str, representation: u64, limits: &ImportLimits) -> Error {
    StepFile::read(source.as_bytes(), &StepReadOptions::default())
        .unwrap()
        .import_representation(
            representation,
            limits,
            &OperationContext::strict(WorkBudget {
                refinements: 10_000,
                promotions: 1000,
            }),
        )
        .result
        .unwrap()
        .unwrap_err()
}

/// Require the failing source entity for malformed topology, context metadata and point attributes.
#[test]
fn wrong_topology_and_attribute_types_report_source_entities() {
    for (old, new, entity) in [
        ("('boxes',(#501)", "('boxes',(#501,#501)", 502),
        (
            "CLOSED_SHELL('',(#106,#116",
            "CLOSED_SHELL('',(#106,#106,#116",
            500,
        ),
        ("FACE_SURFACE('',(#105)", "FACE_SURFACE('',(#105,#105)", 106),
        (
            "POLY_LOOP('',(#1,#5,#8,#4))",
            "POLY_LOOP('',(#1,#5,#8,#1))",
            104,
        ),
        ("POLY_LOOP('',(#1,#5,#8,#4))", "POLY_LOOP('',(#1,#5))", 104),
        (
            "#105=FACE_OUTER_BOUND('',#104,.T.)",
            "#105=FACE_OUTER_BOUND('',#104,.U.)",
            105,
        ),
        (
            "#105=FACE_OUTER_BOUND('',#104,.T.)",
            "#105=FACE_BOUND('',#104,.T.)",
            106,
        ),
        (
            "#1=CARTESIAN_POINT('',(0.,0.,0.))",
            "#1=CARTESIAN_POINT('',(0.,0.))",
            1,
        ),
        (
            "#1=CARTESIAN_POINT('',(0.,0.,0.))",
            "#1=CARTESIAN_POINT('',(0.,0.,$))",
            1,
        ),
        (
            "#1=CARTESIAN_POINT('',(0.,0.,0.))",
            "#1=CARTESIAN_POINT('',(0.,0.,0.),'extra')",
            1,
        ),
        (
            "GEOMETRIC_REPRESENTATION_CONTEXT(3)",
            "GEOMETRIC_REPRESENTATION_CONTEXT(3.)",
            9003,
        ),
        (
            "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#9004))",
            "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(())",
            9003,
        ),
        (
            "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#9004))",
            "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#9004,#9004))",
            9003,
        ),
        ("LENGTH_MEASURE(1.E-7)", "LENGTH_MEASURE(-1.E-7)", 9004),
    ] {
        let changed = BOX.replace(old, new);
        assert_ne!(changed, BOX);
        let error = rejected(&changed, 502, &ImportLimits::default());
        assert_eq!(error.entity, Some(entity), "{error:?}");
        assert!(
            matches!(error.kind, ErrorKind::Invalid(_) | ErrorKind::Expected(_)),
            "{error:?}"
        );
        assert!(error.offset > 0);
    }
    let missing = BOX.replace(
        "#104=POLY_LOOP('',(#1,#5,#8,#4));",
        "#104=POLY_LOOP('',(#99999,#5,#8,#4));",
    );
    let error = rejected(&missing, 502, &ImportLimits::default());
    assert_eq!(error.entity, Some(104));
    assert_eq!(&missing[error.offset..error.offset + 6], "#99999");
    assert!(matches!(error.kind, ErrorKind::MissingEntity(99999)));
}

/// Only the reference consumed by the selected mapping can locate a missing target.
/// Raw records and other attributes can refer to the same missing instance.
#[test]
fn missing_target_is_located_at_the_consumed_reference() {
    let text = BOX
        .replace("DATA;", "DATA;\n#99100=UNUSED(#99999);")
        .replace(
            "#104=POLY_LOOP('',(#1,#5,#8,#4));",
            "#104=POLY_LOOP('',(#99999,#5,#8,#4));",
        );
    let error = rejected(&text, 502, &ImportLimits::default());
    assert!(matches!(error.kind, ErrorKind::MissingEntity(99999)));
    assert_eq!(error.entity, Some(104));
    assert_eq!(error.offset, text.rfind("#99999").unwrap());

    // The context is read before the item list, although it occurs second in the text.
    let shared = BOX.replace("(#501),#9003", "(#99999),#99999");
    let error = rejected(&shared, 502, &ImportLimits::default());
    assert!(matches!(error.kind, ErrorKind::MissingEntity(99999)));
    assert_eq!(
        (error.entity, error.offset),
        (Some(502), shared.rfind("#99999").unwrap())
    );

    let exhausted = rejected(
        &shared,
        502,
        &ImportLimits {
            entity_visits: 1,
            ..ImportLimits::default()
        },
    );
    assert!(matches!(
        exhausted.kind,
        ErrorKind::Limit {
            resource: Resource::EntityVisits,
            limit: 1,
            observed: 2
        }
    ));
    assert_eq!(
        (exhausted.entity, exhausted.offset),
        (Some(502), shared.rfind("#99999").unwrap())
    );
    let direct = rejected(&shared, 99999, &ImportLimits::default());
    assert!(matches!(direct.kind, ErrorKind::MissingEntity(99999)));
    assert_eq!((direct.entity, direct.offset), (None, 0));

    let file = StepFile::read(text.as_bytes(), &StepReadOptions::default()).unwrap();
    let error = file
        .context_units(99999, &ImportLimits::default())
        .unwrap_err();
    assert!(matches!(error.kind, ErrorKind::MissingEntity(99999)));
    assert_eq!((error.entity, error.offset), (None, 0));
}

/// Reversing a face bound changes which oriented edge gets resolved first. Retain the
/// reference from that edge even when an earlier edge names the same missing definition.
#[test]
fn missing_directed_edge_follows_reversed_bound_order() {
    let source = include_str!("fixtures/spline-extrusion.step")
        .replace("#40,.F.);", "#99999,.F.);")
        .replace("#41,.F.);", "#99999,.F.);")
        .replace(
            "#73=FACE_OUTER_BOUND('',#72,.T.)",
            "#73=FACE_OUTER_BOUND('',#72,.F.)",
        );
    let error = rejected(&source, 96, &ImportLimits::default());
    assert!(
        matches!(error.kind, ErrorKind::MissingEntity(99999)),
        "{error:?}"
    );
    let expected =
        source.find("#71=ORIENTED_EDGE('',*,*,").unwrap() + "#71=ORIENTED_EDGE('',*,*,".len();
    assert_eq!((error.entity, error.offset), (Some(71), expected));
}

/// Exercise required header records, schema selection, named sections and the decoded-text limit.
#[test]
fn header_admission_and_schema_scope_are_explicit() {
    for source in [
        BOX.replace(
            "FILE_DESCRIPTION(('Independently authored polygonal boxes'),'2;1');",
            "",
        ),
        BOX.replace("('HyperBRep tests')", "()"),
        BOX.replace("'2;1'", "'2;2'"),
        BOX.replace(
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));",
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));",
        ),
        BOX.replace(
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));",
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN','AUTOMOTIVE_DESIGN'));",
        ),
        BOX.replace("DATA;", "DATA('part',('UNDECLARED'));"),
    ] {
        assert!(StepFile::read(source.as_bytes(), &StepReadOptions::default()).is_err());
    }
    let error = StepFile::read(
        BOX.as_bytes(),
        &StepReadOptions {
            header_text_bytes: 0,
            ..StepReadOptions::default()
        },
    )
    .unwrap_err();
    assert!(matches!(
        error.kind,
        ErrorKind::Limit {
            resource: Resource::DecodedTextBytes,
            ..
        }
    ));
    let named = BOX.replace("DATA;", "DATA('part',('AUTOMOTIVE_DESIGN'));");
    assert!(StepFile::read(named.as_bytes(), &StepReadOptions::default()).is_ok());
    let unknown = BOX.replace("'AUTOMOTIVE_DESIGN'", "'UNKNOWN_SCHEMA'");
    assert!(matches!(
        rejected(&unknown, 502, &ImportLimits::default()).kind,
        ErrorKind::Unsupported(_)
    ));
    for schema in [
        "CONFIG_CONTROL_DESIGN",
        "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
    ] {
        let source = BOX.replace("AUTOMOTIVE_DESIGN", schema);
        assert!(
            StepFile::read(source.as_bytes(), &StepReadOptions::default())
                .unwrap()
                .import_representation(
                    502,
                    &ImportLimits::default(),
                    &OperationContext::strict(WorkBudget {
                        refinements: 10_000,
                        promotions: 1000
                    })
                )
                .result
                .unwrap()
                .is_ok()
        );
    }
}

/// Check that physical layout controls preserve valid directive content and malformed encodings still fail.
#[test]
fn physical_controls_inside_text_directives_and_print_layout_do_not_change_content() {
    for (token, expected) in [
        (r"\X2\03A9\X0\", "Ω"),
        (r"\X4\0001F642\X0\", "🙂"),
        (r"\PA\\S\d", "ä"),
        (r"\X\0A", "\n"),
        (r"\N\\F\", ""),
    ] {
        let physical = token
            .chars()
            .map(|character| format!("{character}\r\n\t"))
            .collect::<String>();
        let source = BOX.replace("'boxes.step'", &format!("'a{physical}b'"));
        let file = StepFile::read(source.as_bytes(), &StepReadOptions::default()).unwrap();
        assert_eq!(file.header().name, format!("a{expected}b"));
        assert_eq!(file.syntax().source(), source);
    }
    for token in [
        r"\X2\123\X0\",
        r"\X4\FFFFFFFF\X0\",
        r"\X2\D800\X0\",
        r"\PJ\",
        r"\N",
    ] {
        let source = BOX.replace("'boxes.step'", &format!("'{token}'"));
        assert!(StepFile::read(source.as_bytes(), &StepReadOptions::default()).is_err());
    }
}

/// A missing spline control belongs to the control aggregate, even when a raw record names it first.
#[test]
fn missing_spline_control_points_to_its_authored_slot() {
    let source = include_str!("fixtures/spline-extrusion.step")
        .replace("DATA;", "DATA;\n#99100=UNUSED(#99999);")
        .replace("(#10,#11,#12)", "(#10,#99999,#12)");
    let error = rejected(&source, 96, &ImportLimits::default());
    assert!(matches!(error.kind, ErrorKind::MissingEntity(99999)));
    assert_eq!(
        (error.entity, error.offset),
        (Some(30), source.rfind("#99999").unwrap())
    );
}

/// Exhaust the shared context budget at a cached unit and at its uncertainty value.
/// The ASCII token follows a multibyte character and an earlier reference to the same unit.
#[test]
fn context_limits_locate_the_refused_token_and_retry_exactly() {
    let source = BOX
        .replace("boxes.step", "µ.step")
        .replace("1.E-7),#9000", "1.E-7),#009000");
    let file = StepFile::read(source.as_bytes(), &StepReadOptions::default()).unwrap();
    let mut limits = ImportLimits {
        entity_visits: 5,
        scalars: 2,
        ..ImportLimits::default()
    };
    let error = file.context_units(9003, &limits).unwrap_err();
    assert!(matches!(
        error.kind,
        ErrorKind::Limit {
            resource: Resource::EntityVisits,
            limit: 5,
            observed: 6
        }
    ));
    assert_eq!(
        (error.entity, error.offset),
        (Some(9004), source.find("#009000").unwrap())
    );

    limits.entity_visits = 6;
    let units = file.context_units(9003, &limits).unwrap();
    assert_eq!(units.uncertainties.len(), 1);
    assert_eq!(units.uncertainties[0].source, 9004);
    assert_eq!(
        &units.uncertainties[0].value_in_si * hyperreal::Real::from(10_000_000_000u64),
        hyperreal::Real::one()
    );
}

/// A refusal occurs before conversion. Retain the scalar token even if its type is invalid.
#[test]
fn scalar_limits_locate_the_refused_value_before_decoding() {
    for token in ["1.E-7", "$"] {
        let source = BOX.replace("1.E-7", token);
        let file = StepFile::read(source.as_bytes(), &StepReadOptions::default()).unwrap();
        let limits = ImportLimits {
            scalars: 1,
            ..ImportLimits::default()
        };
        let error = file.context_units(9003, &limits).unwrap_err();
        assert!(matches!(
            error.kind,
            ErrorKind::Limit {
                resource: Resource::Scalars,
                limit: 1,
                observed: 2
            }
        ));
        let offset = source.find("LENGTH_MEASURE(").unwrap() + "LENGTH_MEASURE(".len();
        assert_eq!((error.entity, error.offset), (Some(9004), offset));
        assert_eq!(&source[offset..offset + token.len()], token);
    }
}

/// Pin the visit count and original reference when dispatch looks up the same
/// body, support or spatial curve again. Several records share the same support.
#[test]
fn repeated_lookups_preserve_the_consumed_reference() {
    let spline = include_str!("fixtures/spline-extrusion.step");
    let cylinder = include_str!("fixtures/supplied-cylinder.step");
    let cone = include_str!("fixtures/cone-unit-line.step");
    for (source, selection, visits, owner, token) in [
        (BOX, 502, 8, 502, "#501"),
        (spline, 96, 6, 96, "#95"),
        (spline, 96, 10, 74, "#55"),
        (spline, 96, 25, 40, "#30"),
        (spline, 96, 26, 40, "#30"),
        (cylinder, 10, 26, 200, "#24"),
        (cylinder, 10, 33, 201, "#45"),
        (cone, 60, 26, 39, "#12"),
        (cone, 60, 27, 39, "#12"),
    ] {
        let limits = ImportLimits {
            entity_visits: visits,
            ..ImportLimits::default()
        };
        let error = rejected(source, selection, &limits);
        assert!(
            matches!(error.kind, ErrorKind::Limit {resource: Resource::EntityVisits, limit, observed} if limit == visits && observed == visits + 1),
            "{error:?}"
        );
        let start = source.find(&format!("#{owner}=")).unwrap();
        let record = source[start..].split_once(';').unwrap().0;
        let expected = start + record.find(token).unwrap();
        assert_eq!(
            (error.entity, error.offset),
            (Some(owner), expected),
            "{selection} after {visits} visits"
        );
    }
}

/// A direct selection has an ID but no referring token. The budget precedes lookup.
#[test]
fn direct_visit_refusal_preserves_the_requested_id() {
    for id in [502, 99999] {
        let error = rejected(
            BOX,
            id,
            &ImportLimits {
                entity_visits: 0,
                ..ImportLimits::default()
            },
        );
        assert!(matches!(
            error.kind,
            ErrorKind::Limit {
                resource: Resource::EntityVisits,
                limit: 0,
                observed: 1
            }
        ));
        assert_eq!((error.entity, error.offset), (Some(id), 0));
    }
}

/// Select one cache allocation on this test thread without affecting other imports.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// The first plane reads point #1 before the polygon uses it. Cache storage failure
/// belongs to the definition even with an earlier reference and a padded spelling.
#[test]
fn refused_point_cache_reports_the_definition_and_allows_retry() {
    use hyperbrep::{Point3, Real};
    use std::collections::HashMap;

    let source = BOX
        .replace("DATA;", "DATA;\n#9900=UNUSED('µ',#1);")
        .replace("#1=CARTESIAN_POINT", "#0001=CARTESIAN_POINT");
    let file = StepFile::read(source.as_bytes(), &StepReadOptions::default()).unwrap();
    let context = OperationContext::strict(WorkBudget {
        refinements: 10_000,
        promotions: 1_000,
    });
    let import = || {
        file.import_representation(502, &ImportLimits::default(), &context)
            .result
            .unwrap()
    };
    // Derive the first bucket allocation from the same key and point types on this target.
    let mut empty = HashMap::<u64, Point3>::new();
    let (reservation, layout) = test_allocation::try_refuse(None, 0, || empty.try_reserve(1));
    assert!(reservation.is_err());
    let failure = test_allocation::refuse(Some(layout.unwrap()), 0, import).unwrap_err();
    assert!(matches!(failure.kind, ErrorKind::Allocation), "{failure:?}");
    assert_eq!(
        (failure.entity, failure.offset),
        (Some(1), source.find("#0001=").unwrap())
    );

    let retry = import().unwrap();
    assert!(retry.interpreted_entities().contains(&1));
    assert!(retry.retained_entities().contains(&9900));
    let body = &retry.bodies()[0];
    assert_eq!(body.vertices().len(), 8);
    assert_eq!(
        body.solid().volume().unwrap() * Real::from(1_000_000_000),
        Real::from(24)
    );
}

/// Include a decoy token in a multibyte comment. Find the marked byte in the
/// original string, then remove the marker before testing the reader.
fn header_failure(marked: &str) -> ErrorKind {
    let text = marked.replace("HEADER;", "HEADER;/* µ FILE_NAME ENDSEC DATA 'part' */");
    let offset = text.find('|').unwrap();
    let source = text.replacen('|', "", 1);
    let error = StepFile::read(source.as_bytes(), &StepReadOptions::default()).unwrap_err();
    assert_eq!((error.entity, error.offset), (None, offset), "{error:?}");
    error.kind
}

/// Missing attributes refer to their record, and an absent trailing record
/// refers to the closing delimiter. A present invalid value has its own span.
#[test]
fn header_records_and_attributes_keep_physical_locations() {
    assert!(matches!(
        header_failure(&BOX.replace("FILE_NAME(", "|OTHER(")),
        ErrorKind::Expected("FILE_NAME")
    ));
    assert!(matches!(
        header_failure(
            &BOX.replace("FILE_NAME(", "|FILE_NAME(")
                .replace(",'test','');", ",'test');")
        ),
        ErrorKind::Expected("another attribute")
    ));
    assert!(matches!(
        header_failure(&BOX.replace("FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\n", "|")),
        ErrorKind::Expected("FILE_SCHEMA")
    ));
    assert!(matches!(
        header_failure(&BOX.replace("'2;1'", "|'2;2'")),
        ErrorKind::Unsupported("Part 21 implementation level")
    ));
}

/// Preserve the second occurrence, including collisions after decoding a control sequence.
#[test]
fn duplicate_records_and_decoded_names_point_to_the_offending_occurrence() {
    assert!(matches!(
        header_failure(&BOX.replace("ENDSEC;\nDATA;", "|FILE_NAME();ENDSEC;\nDATA;")),
        ErrorKind::Invalid("duplicate standard HEADER record")
    ));
    assert!(matches!(
        header_failure(&BOX.replace("'AUTOMOTIVE_DESIGN'", r"'A',|'\X\41'")),
        ErrorKind::Invalid("empty or duplicate schema name")
    ));
    assert!(matches!(
        header_failure(&BOX.replace(
            "DATA;",
            "DATA('part',('AUTOMOTIVE_DESIGN'));ENDSEC;DATA(|'part',('AUTOMOTIVE_DESIGN'));"
        )),
        ErrorKind::Invalid("empty or duplicate DATA section name")
    ));
}

/// Distinguish an absent DATA argument, an unrecognized schema, and an extra value.
#[test]
fn data_declaration_errors_select_the_first_bad_argument() {
    for (marked, expected) in [
        ("DATA|();", "DATA section name"),
        ("DATA|('part');", "DATA schema list"),
    ] {
        assert!(
            matches!(header_failure(&BOX.replace("DATA;", marked)), ErrorKind::Expected(name) if name==expected)
        );
    }
    for marked in [
        "DATA('part',(|'OTHER'));",
        "DATA('part',('AUTOMOTIVE_DESIGN',|'OTHER'));",
        "DATA('part',('AUTOMOTIVE_DESIGN'),|$);",
    ] {
        assert!(matches!(
            header_failure(&BOX.replace("DATA;", marked)),
            ErrorKind::Invalid("DATA must name exactly one declared schema")
        ));
    }
    assert!(matches!(
        header_failure(&BOX.replace("DATA;", "DATA('part',('AUTOMOTIVE_DESIGN'));ENDSEC;|DATA;")),
        ErrorKind::Invalid("unnamed DATA requires one section and one schema")
    ));
}

/// Unsupported schemas are retained by reading. Selecting a representation
/// locates the first unsupported declaration even if a named DATA list repeats it.
#[test]
fn selected_schema_refusal_locates_the_header_literal() {
    let source = BOX
        .replace(
            "'AUTOMOTIVE_DESIGN'",
            "'AUTOMOTIVE_DESIGN','UNKNOWN','OTHER'",
        )
        .replace("DATA;", "DATA('µ',('UNKNOWN'));");
    let error = rejected(&source, 502, &ImportLimits::default());
    assert!(matches!(error.kind, ErrorKind::Unsupported(_)));
    assert_eq!(
        (error.entity, error.offset),
        (Some(502), source.find("'UNKNOWN'").unwrap())
    );
}
