//! Exact exchange of an independently authored rational quintic prism in metres or millimetres.

use hyperbrep::*;
use hyperbrep_io::step::*;

/// Part 21 input with two degree-five edges, positive weights and a knot interval of [2, 4].
const INDEPENDENT: &str = include_str!("../fixtures/quintic-extrusion.step");

/// Build a fixture ratio from small integers with a known nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Use strict predicates with finite solver refinement and promotion allowances.
fn context() -> OperationContext {
    OperationContext::strict(WorkBudget {
        refinements: 100_000,
        promotions: 10_000,
    })
}
/// Require an exact zero rational normal form for the difference of two fixture scalars.
fn equal(a: &Real, b: &Real) {
    assert!((a - b).exact_rational_normal_form().unwrap().is_zero());
}
/// Decode and validate a native archive and require byte-identical reserialization.
fn replay(model: &Model) -> Model {
    let text = model.to_json().unwrap();
    let cold = RawModel::from_json(&text, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), text);
    cold
}
/// On native targets, write optional fixture artifacts under HYPERBREP_MEASUREMENT_EXPORT_DIR.
fn save(name: &str, text: &str) {
    #[cfg(not(target_arch = "wasm32"))]
    if let Ok(directory) = std::env::var("HYPERBREP_MEASUREMENT_EXPORT_DIR") {
        let directory = std::path::Path::new(&directory);
        std::fs::create_dir_all(directory).unwrap();
        std::fs::write(directory.join(name), text).unwrap();
    }
    #[cfg(target_arch = "wasm32")]
    let _ = (name, text);
}
/// Check one closed solid, paired edge uses and section membership at half height.
/// The exact midpoint of the rational Bernstein profile and two displaced points
/// distinguish the retained side. The volume query must report unsupported measurement.
fn verify(model: &Model, scale: &Real) {
    assert_eq!(model.solids().count(), 1);
    let solid = model.solids().next().unwrap();
    assert_eq!(
        solid.volume(),
        Err(QueryError::Geometry(GeometryError::UnsupportedMeasurement))
    );
    for edge in model.edges() {
        let uses = edge.uses().collect::<Vec<_>>();
        assert_eq!(uses.len(), 2);
        assert_ne!(uses[0].direction(), uses[1].direction());
    }
    // Exact Bernstein evaluation, independent of the STEP reader: t=1/2.
    let gap: Real = "1e-12".parse().unwrap();
    for (x, y, expected) in [
        (q(22, 107), q(-412, 107), SolidPointLocation::Boundary),
        (q(22, 107), q(-412, 107) + &gap, SolidPointLocation::Inside),
        (q(22, 107), q(-412, 107) - &gap, SolidPointLocation::Outside),
        (0.into(), 0.into(), SolidPointLocation::Inside),
        (0.into(), 4.into(), SolidPointLocation::Boundary),
        (0.into(), Real::from(4) + &gap, SolidPointLocation::Outside),
        (3.into(), 1.into(), SolidPointLocation::Outside),
    ] {
        assert_eq!(
            solid
                .classify_point(&Point3::new(x * scale, y * scale, q(3, 2) * scale))
                .unwrap(),
            expected
        );
    }
}
/// Select SI metres or millimetres. For decreasing source traversal, reverse both
/// splines’ control and weight sequences, their edge senses and the swept face sense.
fn variant(reverse: bool, milli: bool) -> String {
    let mut text = INDEPENDENT.to_owned();
    if milli {
        text = text.replace("SI_UNIT($,.METRE.)", "SI_UNIT(.MILLI.,.METRE.)");
    }
    if reverse {
        text = text
            .replace(
                "(#10,#110,#111,#112,#113,#12)",
                "(#12,#113,#112,#111,#110,#10)",
            )
            .replace(
                "(#13,#114,#115,#116,#117,#15)",
                "(#15,#117,#116,#115,#114,#13)",
            )
            .replace("(1.,2.,3.,4.,5.,1.)", "(1.,5.,4.,3.,2.,1.)")
            .replace(
                "EDGE_CURVE('',#20,#21,#30,.T.)",
                "EDGE_CURVE('',#20,#21,#30,.F.)",
            )
            .replace(
                "EDGE_CURVE('',#22,#23,#31,.T.)",
                "EDGE_CURVE('',#22,#23,#31,.F.)",
            )
            .replace(
                "ADVANCED_FACE('',(#85),#60,.T.)",
                "ADVANCED_FACE('',(#85),#60,.F.)",
            );
    }
    text
}
/// Import shape representation 96 under strict predicates with default exchange limits.
fn import(text: &str) -> ImportedRepresentation {
    StepFile::read(text.as_bytes(), &StepReadOptions::default())
        .unwrap()
        .import_representation(96, &ImportLimits::default(), &context())
        .result
        .unwrap()
        .unwrap()
}

/// Require the identified spline edge, its sole source parameter map and all six
/// spatial controls in topological order. Return the model-bound edge for matching
/// the subsequent export. The profile has endpoint ordinates 4 and interior
/// ordinates -4, with a constant height on each rim.
fn check_rim<'a>(
    body: &'a ImportedBody,
    edge_id: u64,
    curve_id: u64,
    height: i32,
    reverse: bool,
    scale: &Real,
) -> EdgeRef<'a> {
    let source = body
        .explicit_edges()
        .find(|edge| edge.source == edge_id)
        .unwrap_or_else(|| panic!("missing quintic EDGE_CURVE #{edge_id}"));
    assert_eq!((source.geometry, source.master), (curve_id, curve_id));
    let [chart] = source.parameters else {
        panic!("expected one chart for #{edge_id}")
    };
    assert_eq!(chart.curve, curve_id);
    let (start, end) = if reverse { (4, 2) } else { (2, 4) };
    equal(&chart.start, &Real::from(start));
    equal(&chart.end, &Real::from(end));
    let curve = source.edge.curve();
    let spline = curve.nurbs_geometry().unwrap();
    assert_eq!(spline.degree, 5);
    assert_eq!(spline.control_points.len(), 6);
    assert_eq!(
        spline.knots,
        [vec![Real::from(2); 6], vec![Real::from(4); 6]].concat()
    );
    assert_eq!(spline.weights, &[1, 2, 3, 4, 5, 1].map(Real::from));
    for (index, control) in spline.control_points.iter().enumerate() {
        let x = q(-10 + 4 * i32::try_from(index).unwrap(), 5);
        let y = Real::from(if index == 0 || index == 5 { 4 } else { -4 });
        equal(&control.x, &(x * scale));
        equal(&control.y, &(y * scale));
        equal(&control.z, &(Real::from(height) * scale));
    }
    source.edge
}

/// Exercise four combinations of source traversal and unit through STEP and native replay,
/// exact control and chart checks, an axial slice, and reunion of the resulting pieces.
pub fn independent_quintic_step_admits_and_replays_without_measurement() {
    for reverse in [false, true] {
        for milli in [false, true] {
            let text = variant(reverse, milli);
            let scale = if milli { q(1, 1000) } else { Real::one() };
            save(&format!("quintic-{reverse}-{milli}-input.step"), &text);
            let imported = import(&text);
            assert_eq!(imported.bodies().len(), 1);
            let body = &imported.bodies()[0];
            verify(body.model(), &scale);
            verify(&replay(body.model()), &scale);
            save(
                &format!("quintic-{reverse}-{milli}-native.json"),
                &body.model().to_json().unwrap(),
            );
            let mut ids: Vec<_> = body.explicit_edges().map(|edge| edge.source).collect();
            ids.sort_unstable();
            assert_eq!(ids, [40, 41, 42, 43, 44, 45]);
            let rims = [
                (check_rim(body, 40, 30, 0, reverse, &scale), 0),
                (check_rim(body, 42, 31, 3, reverse, &scale), 3),
            ];
            let options = StepWriteOptions::new("quintic.step", "2026-10-18T00:00:00");
            let bodies = [StepBody {
                solid: body.solid(),
                name: "quintic",
            }];
            let output = write_advanced(&bodies, &options, &context())
                .result
                .unwrap()
                .unwrap();
            assert_eq!(
                output.text(),
                write_advanced(&bodies, &options, &context())
                    .result
                    .unwrap()
                    .unwrap()
                    .text()
            );
            save(
                &format!("quintic-{reverse}-{milli}-output.step"),
                output.text(),
            );
            let file =
                StepFile::read(output.text().as_bytes(), &StepReadOptions::default()).unwrap();
            let again = file
                .import_representation(
                    output.representation(),
                    &ImportLimits::default(),
                    &context(),
                )
                .result
                .unwrap()
                .unwrap();
            assert_eq!(output.bodies().len(), 1);
            assert_eq!(again.bodies().len(), 1);
            for (edge, height) in rims {
                let written = output.bodies()[0]
                    .edges()
                    .iter()
                    .find(|item| item.source == edge)
                    .unwrap();
                equal(&written.parameter_start, &Real::from(2));
                equal(&written.parameter_end, &Real::from(4));
                check_rim(
                    &again.bodies()[0],
                    written.entity,
                    written.geometry,
                    height,
                    false,
                    &scale,
                );
            }
            let original = BodySet::from_solid(body.solid());
            let cold = replay(again.bodies()[0].model());
            verify(&cold, &scale);
            let selected = BodySet::from_solid(cold.solids().next().unwrap());
            assert!(
                boolean::difference(&selected, &original)
                    .unwrap()
                    .is_empty()
            );
            let cutter = selected
                .transformed(&Matrix4::from_row_major([
                    1.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    1.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    q(1, 3),
                    scale.clone(),
                    0.into(),
                    0.into(),
                    0.into(),
                    1.into(),
                ]))
                .unwrap();
            let middle = boolean::intersection(&selected, &cutter).unwrap();
            let ends = boolean::difference(&selected, &cutter).unwrap();
            assert_eq!(ends.len(), 2);
            let restored = boolean::union(&middle, &ends).unwrap();
            verify(&replay(restored.model()), &scale);
            assert!(
                boolean::difference(&restored, &selected)
                    .unwrap()
                    .is_empty()
            );
            assert!(
                boolean::difference(&selected, &restored)
                    .unwrap()
                    .is_empty()
            );
        }
    }
}

/// Check the source records and typed failures for three malformed inputs and a knot
/// limit of eleven. Retry the same parsed document with the default allowance.
pub fn malformed_quintic_step_and_budget_failure_cannot_publish_geometry() {
    for (entity, text) in [
        (
            73,
            INDEPENDENT.replace(
                "ADVANCED_FACE('',(#73),#55,.F.)",
                "ADVANCED_FACE('',(#73),#55,.T.)",
            ),
        ),
        (72, INDEPENDENT.replace("(-0.4,-4.,0.)", "(-0.4,-4.,1.)")),
        (
            30,
            INDEPENDENT.replace("(1.,2.,3.,4.,5.,1.)", "(1.,2.,0.,4.,5.,1.)"),
        ),
    ] {
        assert_ne!(text, INDEPENDENT);
        let file = StepFile::read(text.as_bytes(), &StepReadOptions::default()).unwrap();
        let result = file.import_representation(96, &ImportLimits::default(), &context());
        let error = result.result.unwrap().unwrap_err();
        assert_eq!(error.entity, Some(entity));
        assert!(
            file.syntax()
                .entity(entity)
                .unwrap()
                .span()
                .contains(&error.offset)
        );
        assert!(
            matches!(
                (entity, &error.kind),
                (
                    73,
                    ErrorKind::Invalid("declared outer bound has inner orientation")
                ) | (
                    72,
                    ErrorKind::Invalid("spline is not contained in face plane")
                ) | (30, ErrorKind::Geometry(GeometryError::InvalidWeight))
            ),
            "{error:?}"
        );
    }
    let file = StepFile::read(INDEPENDENT.as_bytes(), &StepReadOptions::default()).unwrap();
    let limits = ImportLimits {
        spline_knots: 11,
        ..ImportLimits::default()
    };
    let error = file
        .import_representation(96, &limits, &context())
        .result
        .unwrap()
        .unwrap_err();
    assert!(matches!(
        error.kind,
        ErrorKind::Limit {
            resource: Resource::SplineKnots,
            limit: 11,
            observed: 12
        }
    ));
    assert_eq!(error.entity, Some(30));
    // Reuse after a rejected import must re-run the complete native admission.
    let retry = file
        .import_representation(96, &ImportLimits::default(), &context())
        .result
        .unwrap()
        .unwrap();
    assert_eq!(retry.bodies().len(), 1);
    verify(retry.bodies()[0].model(), &Real::one());
}
