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
