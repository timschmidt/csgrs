//! Exact plane-section fixtures in Bézier and native knot charts and their native BRep replay checks.

use hyperbrep::*;
use hypercurve::{Curve2, RationalMap2};
use std::cmp::Ordering;

/// Shared power-to-Bernstein construction and plane-section oracles.
#[path = "tensor_fixture.rs"]
mod tensor_fixture;
use tensor_fixture::{binomial, branches, circle, one, plane, polynomial, q, tensor, x, y};
/// At each section endpoint check both surface images, plane incidence when applicable, and a finite point box.
fn check_correspondence(section: &SurfaceIntersectionCurve, first: &Surface, second: &Surface) {
    let source = section.second_pcurve().materialize().unwrap();
    assert!(source.curve().polynomial_branch().is_some());
    let samples = [
        section.curve().domain().start().clone(),
        section.curve().domain().end().clone(),
    ];
    for parameter in samples {
        let spatial = section.curve().point_at(&parameter).unwrap();
        let a = first
            .point_at(&section.first_pcurve().point_at(&parameter).unwrap())
            .unwrap();
        let b = second
            .point_at(&section.second_pcurve().point_at(&parameter).unwrap())
            .unwrap();
        assert!(spatial.coincides_with(&a).unwrap());
        assert!(spatial.coincides_with(&b).unwrap());
        if let Some((u, v)) = first.plane_directions() {
            let normal = u.cross(v);
            let origin = first.plane_origin().unwrap();
            let rhs = &normal[0] * &origin.x + &normal[1] * &origin.y + &normal[2] * &origin.z;
            assert_eq!(
                spatial.compare_linear_form(&normal, &rhs).unwrap(),
                Ordering::Equal
            );
        }
        spatial.bounds().unwrap();
    }
}
/// Write the native archive under its fixture tag when the evidence directory is configured.
fn artifact(tag: &str, archive: &str) {
    if let Some(directory) = std::env::var_os("HYPERBREP_PLANE_TENSOR_ARTIFACT_DIR") {
        std::fs::create_dir_all(&directory).unwrap();
        std::fs::write(
            std::path::Path::new(&directory).join(format!("{tag}.json")),
            archive,
        )
        .unwrap();
    }
}

/// Rebuild every edge in archive order and validate both complete surface images with their recorded affine parameter maps.
fn revalidate_recorded_images(model: &Model, correspondences: &[(Real, Real)], label: &str) {
    let mut builder = ModelBuilder::new();
    let surfaces = model
        .surfaces()
        .map(|surface| builder.surface(surface.geometry().clone()).unwrap())
        .collect::<Vec<_>>();
    let pcurves = model
        .pcurves()
        .map(|pcurve| builder.pcurve(pcurve.geometry().clone()).unwrap())
        .collect::<Vec<_>>();
    for (index, curve) in model.curves().enumerate() {
        let curve = curve.geometry();
        let start = builder
            .vertex(curve.point_at(curve.domain().start()).unwrap())
            .unwrap();
        let end = builder
            .vertex(curve.point_at(curve.domain().end()).unwrap())
            .unwrap();
        let domain = curve.domain().clone();
        let curve = builder.curve(curve.clone()).unwrap();
        let edge = builder.edge(&start, &end, &curve, domain).unwrap();
        for operand in 0..2 {
            let (scale, offset) = &correspondences[2 * index + operand];
            builder
                .validate_edge_image(
                    &edge,
                    Direction::Forward,
                    &pcurves[2 * index + operand],
                    ParameterCorrespondence::affine(scale.clone(), offset.clone()).unwrap(),
                    &surfaces[1 - operand],
                )
                .unwrap_or_else(|error| {
                    panic!("{label}: branch {index}, operand {operand}: {error:?}")
                });
        }
    }
    builder.finish().unwrap();
}

/// Store both images per section, replay and validate them, then repeat after a nonsingular affine map.
/// Return the first restored model so callers can exercise its original geometry.
fn model_and_replay(sections: &[SurfaceIntersectionCurve], surface: &Surface, tag: &str) -> Model {
    let mut builder = ModelBuilder::new();
    let mut correspondences = Vec::new();
    let support = builder.surface(surface.clone()).unwrap();
    let cap = builder.surface(plane()).unwrap();
    for section in sections {
        let curve = section.curve();
        let a = builder
            .vertex(curve.point_at(curve.domain().start()).unwrap())
            .unwrap();
        let b = builder
            .vertex(curve.point_at(curve.domain().end()).unwrap())
            .unwrap();
        let domain = curve.domain().clone();
        let source = builder.curve(curve.clone()).unwrap();
        let edge = builder.edge(&a, &b, &source, domain).unwrap();
        for (operand, (pcurve, surface)) in [
            (section.first_pcurve(), &cap),
            (section.second_pcurve(), &support),
        ]
        .into_iter()
        .enumerate()
        {
            let materialized = pcurve.materialize().unwrap();
            let (scale, offset) = materialized.correspondence().affine_coefficients().unwrap();
            correspondences.push((scale.clone(), offset.clone()));
            let pcurve = builder
                .pcurve(Pcurve::new(materialized.curve().clone()))
                .unwrap();
            builder
                .validate_edge_image(
                    &edge,
                    Direction::Forward,
                    &pcurve,
                    ParameterCorrespondence::affine(scale.clone(), offset.clone()).unwrap(),
                    surface,
                )
                .unwrap_or_else(|error| panic!("{tag} operand {operand}: {error:?}"));
        }
    }
    let model = builder.finish().unwrap();
    let archive = model.to_json().unwrap();
    artifact(tag, &archive);
    let restored = RawModel::from_json(&archive, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(restored.to_json().unwrap(), archive);
    for (a, b) in model.curves().zip(restored.curves()) {
        let (a, b) = (a.geometry(), b.geometry());
        for t in [a.domain().start(), a.domain().end()] {
            assert!(
                a.point_at(t)
                    .unwrap()
                    .coincides_with(&b.point_at(t).unwrap())
                    .unwrap()
            );
        }
    }
    revalidate_recorded_images(&restored, &correspondences, &format!("{tag}-replay"));
    let transform = Matrix4::from_row_major([
        1.into(),
        1.into(),
        0.into(),
        2.into(),
        0.into(),
        2.into(),
        0.into(),
        (-1).into(),
        1.into(),
        0.into(),
        1.into(),
        3.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ]);
    let transformed = restored.transformed(&transform).unwrap();
    let archive = transformed.to_json().unwrap();
    artifact(&format!("{tag}-affine"), &archive);
    let transformed = RawModel::from_json(&archive, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(transformed.to_json().unwrap(), archive);
    for (source, image) in restored.curves().zip(transformed.curves()) {
        for t in [
            source.geometry().domain().start(),
            source.geometry().domain().end(),
        ] {
            let expected = source
                .geometry()
                .point_at(t)
                .unwrap()
                .transformed(&transform)
                .unwrap();
            assert!(
                expected
                    .coincides_with(&image.geometry().point_at(t).unwrap())
                    .unwrap()
            );
        }
    }
    revalidate_recorded_images(
        &transformed,
        &correspondences,
        &format!("{tag}-affine-replay"),
    );
    restored
}

/// Check all four cardinal points on the patch and on the two returned
/// half-circles, including their common endpoints and both UV images.
pub fn original_full_interior_loop() {
    // z=(u-1/2)^2+(v-1/2)^2-1/16. Its zero set is a complete
    // radius-1/4 circle strictly inside [0,1]^2, with no boundary seed.
    let a = [Real::zero(), q(-1, 2), Real::zero()];
    let controls = (0..3)
        .map(|v| {
            (0..3)
                .map(|u| Point3::new(q(u as i32, 2), q(v as i32, 2), q(7, 16) + &a[u] + &a[v]))
                .collect()
        })
        .collect();
    let surface = Surface::rational_bezier(controls, vec![vec![Real::one(); 3]; 3]).unwrap();
    let plane = Surface::plane(
        Point3::new(0.into(), 0.into(), 0.into()),
        Vector3::new([1.into(), 0.into(), 0.into()]),
        Vector3::new([0.into(), 1.into(), 0.into()]),
    )
    .unwrap();
    for (u, v) in [
        (q(1, 4), q(1, 2)),
        (q(3, 4), q(1, 2)),
        (q(1, 2), q(1, 4)),
        (q(1, 2), q(3, 4)),
    ] {
        let point = surface
            .point_at(&hypercurve::Point2::new(u, v).into())
            .unwrap();
        assert!(
            point
                .try_coordinates()
                .expect("represented original hard case")
                .z
                .exact_rational_normal_form()
                .unwrap()
                .is_zero()
        );
    }
    let section = plane.intersect_surface(&surface);
    println!("complete interior circle plane section: {section:?}");
    assert!(
        section.is_ok(),
        "an interior-loop section needs a complete surface intersection result"
    );
    let halves = branches(section.unwrap());
    assert_eq!(halves.len(), 2);
    for (arc, middle) in halves.iter().zip([q(1, 4), q(3, 4)]) {
        assert_eq!(arc.polynomial_contact_exponent(), Some(1));
        check_correspondence(arc, &plane, &surface);
        for (x, y) in [(q(1, 4), q(1, 2)), (q(1, 2), middle), (q(3, 4), q(1, 2))] {
            check_height_section(arc, &plane, &surface, x.clone(), x, y);
        }
    }
}

/// Require both circle branches and verify both surface images after reversal, restriction and archive replay.
pub fn full_loops_and_nonlinear_weighted_images() {
    for weighted in [false, true] {
        let nx = if weighted {
            polynomial(vec![
                vec![0.into(), 0.into(), q(1, 32)],
                vec![1.into()],
                vec![q(1, 16)],
            ])
        } else {
            x()
        };
        let ny = if weighted {
            polynomial(vec![vec![0.into(), 1.into()], vec![0.into(), q(1, 32)]])
        } else {
            y()
        };
        let weight = if weighted {
            polynomial(vec![vec![1.into()], vec![q(1, 8)]])
        } else {
            one()
        };
        let surface = tensor([nx, ny, circle()], weight);
        let sections = branches(plane().intersect_surface(&surface).unwrap());
        assert_eq!(
            sections.len(),
            2,
            "both halves of the complete interior loop"
        );
        for (branch, section) in sections.iter().enumerate() {
            check_correspondence(section, &plane(), &surface);
            let reversed = section.reversed().unwrap();
            check_correspondence(&reversed, &plane(), &surface);
            model_and_replay(
                &[reversed],
                &surface,
                &format!(
                    "{}-reversed-{branch}",
                    if weighted { "weighted" } else { "plain" }
                ),
            );
            let range = ParameterRange::new(
                section.curve().domain().start().clone(),
                Parameter::from(q(1, 2)),
            )
            .unwrap();
            let restricted = section.restrict_source(range).unwrap();
            check_correspondence(&restricted, &plane(), &surface);
            model_and_replay(
                &[restricted],
                &surface,
                &format!(
                    "{}-restricted-{branch}",
                    if weighted { "weighted" } else { "plain" }
                ),
            );
            let middle = section.curve().point_at(&Parameter::from(q(1, 2))).unwrap();
            let uv = section
                .second_pcurve()
                .point_at(&Parameter::from(q(1, 2)))
                .unwrap();
            assert_eq!(
                uv.affine_form(1.into(), 0.into(), 0.into())
                    .compare_to_real(&q(1, 2))
                    .unwrap(),
                Ordering::Equal
            );
            assert!(
                middle
                    .coincides_with(&surface.point_at(&uv).unwrap())
                    .unwrap()
            );
        }
        model_and_replay(
            &sections,
            &surface,
            if weighted {
                "nonlinear-weighted-loop"
            } else {
                "interior-loop"
            },
        );
    }
}

/// Count the branches of a cubic, cusp and node, then check rational and selected algebraic isolated contacts.
pub fn noncircular_singular_and_isolated_sections() {
    let equations = [
        polynomial(vec![
            vec![q(-1, 8), 0.into(), 0.into(), 1.into()],
            vec![q(-1, 8)],
        ]),
        polynomial(vec![
            vec![q(3, 8), (-1).into(), 1.into()],
            vec![q(-3, 4)],
            vec![q(3, 2)],
            vec![(-1).into()],
        ]),
        polynomial(vec![
            vec![0.into(), (-1).into(), 1.into()],
            vec![1.into()],
            vec![(-1).into()],
        ]),
    ];
    for (index, equation) in equations.into_iter().enumerate() {
        let surface = tensor([x(), y(), equation], one());
        let sections = branches(plane().intersect_surface(&surface).unwrap());
        assert_eq!(
            sections.len(),
            [1, 2, 4][index],
            "complete cubic, cusp or crossing-node graph"
        );
        for section in &sections {
            check_correspondence(section, &plane(), &surface);
        }
        model_and_replay(&sections, &surface, &format!("noncircular-{index}"));
    }
    let point_equation = polynomial(vec![
        vec![q(1, 2), (-1).into(), 1.into()],
        vec![(-1).into()],
        vec![1.into()],
    ]);
    let surface = tensor([x(), y(), point_equation], one());
    let SurfaceSurfaceIntersection::Point(point) = plane().intersect_surface(&surface).unwrap()
    else {
        panic!("complete isolated contact");
    };
    assert!(
        point
            .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
            .unwrap()
    );
    let algebraic = polynomial(vec![
        vec![q(1, 2), (-1).into(), 1.into()],
        vec![],
        vec![(-1).into()],
        vec![],
        vec![1.into()],
    ]);
    let surface = tensor([x(), y(), algebraic], one());
    let SurfaceSurfaceIntersection::Point(point) = plane().intersect_surface(&surface).unwrap()
    else {
        panic!("complete nonrational isolated contact");
    };
    assert!(
        point.try_coordinates().is_none(),
        "the selected source must remain authoritative"
    );
    let expected = Point3::new(q(1, 2).sqrt().unwrap(), q(1, 2), 0.into());
    assert!(point.coincides_with(&expected.into()).unwrap());
    let mut builder = ModelBuilder::new();
    builder.vertex(*point).unwrap();
    let archive = builder.finish().unwrap().to_json().unwrap();
    artifact("isolated-selected", &archive);
    let model = RawModel::from_json(&archive, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.to_json().unwrap(), archive);
}

/// Reject an original denominator zero after cancellation and exercise degree and version guards on native input.
pub fn rational_image_poles_and_replay_guards() {
    let surface = tensor([x(), y(), circle()], one());
    let sections = branches(plane().intersect_surface(&surface).unwrap());
    let materialized = sections[0].second_pcurve().materialize().unwrap();
    let source: &Curve2 = materialized.curve();
    let denominator = polynomial(vec![vec![q(-1, 2)], vec![1.into()]]);
    let map = RationalMap2::new([denominator.clone(), denominator.clone()], denominator);
    assert!(
        source.rational_image(&map).is_err(),
        "a cancellable pole still invalidates a whole image"
    );
    assert!(
        source
            .point_at(&q(1, 2).into())
            .unwrap()
            .rational_image(&map)
            .is_err()
    );
    let model = model_and_replay(&sections, &surface, "guard-source");
    let mut raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    raw["pcurves"][0]["PolynomialBranch"]["maps"][0]["denominator"] =
        serde_json::to_value(vec![vec![Real::zero()]]).unwrap();
    assert!(matches!(
        RawModel::from_json(
            &serde_json::to_string(&raw).unwrap(),
            &ArchiveLimits::default()
        )
        .and_then(RawModel::validate),
        Err(PersistenceError::Build(BuildError::Geometry(
            GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                cause: hypercurve::CurveError::ZeroRationalPointDenominator,
                ..
            })
        )))
    ));
    let mut raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    raw["pcurves"][0]["PolynomialBranch"]["maps"][0]["numerators"][0] = serde_json::json!(
        (0..258)
            .map(|_| vec!["malformed scalar"])
            .collect::<Vec<_>>()
    );
    assert!(
        matches!(RawModel::from_json(&serde_json::to_string(&raw).unwrap(),&ArchiveLimits::default()),Err(PersistenceError::ResourceLimit(limit)) if limit.resource==ArchiveResource::Degree && limit.observed==257)
    );
    let mut raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    raw["version"] = 13.into();
    assert!(matches!(
        RawModel::from_json(
            &serde_json::to_string(&raw).unwrap(),
            &ArchiveLimits::default()
        ),
        Err(PersistenceError::UnsupportedVersion(13))
    ));
}

/// Exercise a folded projection, retry a denied intersection under both policies and reject an interior image mismatch.
pub fn image_refusal_budget_and_recovery() {
    let folded = polynomial(vec![vec![q(1, 4)], vec![(-1).into()], vec![1.into()]]);
    let surface = tensor([folded, y(), circle()], one());
    assert!(
        plane().intersect_surface(&surface).is_err(),
        "folded projection needs its own image events"
    );
    let surface = tensor([x(), y(), circle()], one());
    let denied =
        OperationContext::strict(WorkBudget::ZERO).evaluate(|| plane().intersect_surface(&surface));
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let sections = branches(plane().intersect_surface(&surface).unwrap());
            assert_eq!(sections.len(), 2);
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
    }

    // Agreement at both projection-event endpoints is insufficient: this
    // surface adds (u-1/4)(u-3/4) to z, which is nonzero inside each branch.
    let bumped = tensor(
        [
            x(),
            y(),
            hypersolve::bivariate_arithmetic::bivariate_add(
                &circle(),
                &polynomial(vec![vec![q(3, 16)], vec![(-1).into()], vec![1.into()]]),
            ),
        ],
        one(),
    );
    for section in branches(plane().intersect_surface(&surface).unwrap()) {
        for parameter in [
            section.curve().domain().start(),
            section.curve().domain().end(),
        ] {
            let uv = section.second_pcurve().point_at(parameter).unwrap();
            assert!(
                section
                    .curve()
                    .point_at(parameter)
                    .unwrap()
                    .coincides_with(&bumped.point_at(&uv).unwrap())
                    .unwrap()
            );
        }
        let middle = Parameter::from(q(1, 2));
        let uv = section.second_pcurve().point_at(&middle).unwrap();
        assert!(
            !section
                .curve()
                .point_at(&middle)
                .unwrap()
                .coincides_with(&bumped.point_at(&uv).unwrap())
                .unwrap()
        );
        let mut builder = ModelBuilder::new();
        let curve = section.curve();
        let start = builder
            .vertex(curve.point_at(curve.domain().start()).unwrap())
            .unwrap();
        let end = builder
            .vertex(curve.point_at(curve.domain().end()).unwrap())
            .unwrap();
        let source = builder.curve(curve.clone()).unwrap();
        let edge = builder
            .edge(&start, &end, &source, curve.domain().clone())
            .unwrap();
        let materialized = section.second_pcurve().materialize().unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(materialized.curve().clone()))
            .unwrap();
        let support = builder.surface(bumped.clone()).unwrap();
        let (scale, offset) = materialized.correspondence().affine_coefficients().unwrap();
        assert!(matches!(
            builder.validate_edge_image(
                &edge,
                Direction::Forward,
                &pcurve,
                ParameterCorrespondence::affine(scale.clone(), offset.clone()).unwrap(),
                &support,
            ),
            Err(BuildError::EdgeUseSupportMismatch
                | BuildError::Geometry(GeometryError::UnrepresentableParameter))
        ));
    }
}

/// Distinguish an isolated center, two concentric loops and the two branches of a radius-10⁻¹² loop.
pub fn disconnected_mixed_and_near_coincident_sections() {
    use hypersolve::bivariate_arithmetic::bivariate_multiply;
    let norm = polynomial(vec![
        vec![q(1, 2), (-1).into(), 1.into()],
        vec![(-1).into()],
        vec![1.into()],
    ]);
    let mixed = tensor([x(), y(), bivariate_multiply(&circle(), &norm)], one());
    let SurfaceSurfaceIntersection::Components(components) =
        plane().intersect_surface(&mixed).unwrap()
    else {
        panic!("isolated center and complete circle");
    };
    assert_eq!(components.points().len(), 1);
    assert!(
        components.points()[0]
            .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
            .unwrap()
    );
    assert_eq!(components.surface_curves().len(), 4);
    assert!(components.curves().is_empty());
    for section in components.surface_curves() {
        check_correspondence(section, &plane(), &mixed);
    }
    model_and_replay(components.surface_curves(), &mixed, "mixed-circle-point");
    let small = polynomial(vec![
        vec![q(31, 64), (-1).into(), 1.into()],
        vec![(-1).into()],
        vec![1.into()],
    ]);
    let disconnected = tensor([x(), y(), bivariate_multiply(&circle(), &small)], one());
    let sections = branches(plane().intersect_surface(&disconnected).unwrap());
    assert_eq!(
        sections.len(),
        8,
        "both complete concentric loops split at all projection events"
    );
    model_and_replay(&sections, &disconnected, "disconnected-loops");
    let epsilon = (Real::one() / Real::from(1_000_000_000_000_u64)).unwrap();
    let tiny = polynomial(vec![
        vec![q(1, 2) - &epsilon * &epsilon, (-1).into(), 1.into()],
        vec![(-1).into()],
        vec![1.into()],
    ]);
    let surface = tensor([x(), y(), tiny], one());
    let sections = branches(plane().intersect_surface(&surface).unwrap());
    assert_eq!(sections.len(), 2);
    let points = sections
        .iter()
        .map(|section| section.curve().point_at(&Parameter::from(q(1, 2))).unwrap())
        .collect::<Vec<_>>();
    assert!(!points[0].coincides_with(&points[1]).unwrap());
    for (point, expected) in points.iter().zip([q(1, 2) - &epsilon, q(1, 2) + &epsilon]) {
        assert_eq!(
            point.compare_linear_form(&Vector3::y(), &expected).unwrap(),
            Ordering::Equal
        );
    }
    model_and_replay(&sections, &surface, "tiny-interior-loop");
}

/// Check disjoint and contained patches, boundary contacts, repeated horizontal sections and a vertical component.
pub fn empty_contained_boundary_and_solver_frontier() {
    use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};
    for value in [-1, 1] {
        let surface = tensor([x(), y(), polynomial(vec![vec![value.into()]])], one());
        assert!(matches!(
            plane().intersect_surface(&surface).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
    }
    let surface = tensor([x(), y(), polynomial(Vec::new())], one());
    assert!(matches!(
        plane().intersect_surface(&surface).unwrap(),
        SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second)
    ));
    assert!(matches!(
        surface.intersect_surface(&plane()).unwrap(),
        SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::First)
    ));
    let surface = tensor(
        [
            x(),
            y(),
            polynomial(vec![
                vec![0.into(), 0.into(), 1.into()],
                vec![],
                vec![1.into()],
            ]),
        ],
        one(),
    );
    let SurfaceSurfaceIntersection::Point(point) = plane().intersect_surface(&surface).unwrap()
    else {
        panic!("boundary tangency is an isolated point");
    };
    assert!(point.coincides_with(&Point3::origin().into()).unwrap());
    // Preserve the original z=v boundary-section fixture as exact success,
    // together with its upper-boundary counterpart z=v-1.
    for (equation, ordinate, tag) in [
        (y(), Real::zero(), "lower-boundary-section"),
        (
            polynomial(vec![vec![(-1).into(), 1.into()]]),
            Real::one(),
            "upper-boundary-section",
        ),
        (
            polynomial(vec![vec![q(1, 4), (-1).into(), 1.into()]]),
            q(1, 2),
            "repeated-tangent-section",
        ),
        (
            polynomial(vec![vec![q(-1, 8), q(3, 4), q(-3, 2), 1.into()]]),
            q(1, 2),
            "repeated-cubic-section",
        ),
    ] {
        let surface = tensor([x(), y(), equation], one());
        let sections = branches(plane().intersect_surface(&surface).unwrap());
        assert_eq!(sections.len(), 1);
        let section = &sections[0];
        let exponent = match tag {
            "repeated-tangent-section" => 2,
            "repeated-cubic-section" => 3,
            _ => 1,
        };
        assert_eq!(section.polynomial_contact_exponent(), Some(exponent));
        let swapped = branches(surface.intersect_surface(&plane()).unwrap());
        assert_eq!(swapped[0].polynomial_contact_exponent(), Some(exponent));
        let materialized = section.second_pcurve().materialize().unwrap();
        assert_eq!(
            materialized
                .curve()
                .polynomial_branch()
                .unwrap()
                .defining_exponent(),
            exponent
        );
        if exponent > 1 {
            // F=(v-1/2)^m keeps its sign for even m and changes sign for odd m.
            // Neither higher-order contact is a transverse intersection.
            for (v, odd_side) in [(q(1, 4), Ordering::Less), (q(3, 4), Ordering::Greater)] {
                let point = surface
                    .point_at(&hypercurve::Point2::new(q(1, 2), v).into())
                    .unwrap();
                let expected = if exponent % 2 == 0 {
                    Ordering::Greater
                } else {
                    odd_side
                };
                assert_eq!(
                    point
                        .compare_linear_form(&Vector3::z(), &Real::zero())
                        .unwrap(),
                    expected
                );
            }
        }
        check_correspondence(section, &plane(), &surface);
        let restricted = section
            .subcurve(&q(1, 4), &q(3, 4))
            .unwrap()
            .reversed()
            .unwrap();
        assert_eq!(restricted.polynomial_contact_exponent(), Some(exponent));
        check_correspondence(&restricted, &plane(), &surface);
        let restored = model_and_replay(&[restricted], &surface, tag);
        for pcurve in restored.pcurves() {
            assert_eq!(
                pcurve
                    .geometry()
                    .curve()
                    .polynomial_branch()
                    .unwrap()
                    .defining_exponent(),
                exponent
            );
        }
        let cutting = Surface::plane(
            Point3::new(q(1, 2), 0.into(), 0.into()),
            Vector3::y(),
            Vector3::z(),
        )
        .unwrap();
        for curve in restored.curves() {
            let CurveSurfaceIntersection::Points(contacts) =
                cutting.intersect_curve(curve.geometry()).unwrap()
            else {
                panic!("the replayed boundary section has one transverse contact");
            };
            assert_eq!(contacts.len(), 1);
            assert!(
                contacts[0]
                    .point
                    .coincides_with(&Point3::new(q(1, 2), ordinate.clone(), 0.into()).into())
                    .unwrap()
            );
            assert!(
                contacts[0]
                    .point
                    .coincides_with(&curve.geometry().point_at(&contacts[0].parameter).unwrap())
                    .unwrap()
            );
        }
    }
    // S(u, v) = (u, v, u - 1/2) meets z = 0 along the vertical component
    // u = 1/2, formerly a typed blocker: now the exact iso-segment from
    // (1/2, 0, 0) to (1/2, 1, 0) through (1/2, 1/2, 0).
    let equation = polynomial(vec![vec![q(-1, 2)], vec![1.into()]]);
    // Keep the original vertical-section input. R06 now certifies its whole
    // interval at the solver and retains its exchanged native chart downstream.
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [Real::zero(), Real::one()],
            second: [Real::zero(), Real::one()],
        },
        Default::default(),
    )
    .unwrap();
    assert!(!topology.is_empty());
    assert_eq!(topology.equation(), &equation);
    assert_eq!(topology.vertical_components().len(), 1);
    assert_eq!(topology.vertical_components()[0].defining_exponent(), 1);
    let surface = tensor([x(), y(), equation], one());
    let sections = branches(plane().intersect_surface(&surface).unwrap());
    assert_eq!(sections.len(), 1);
    assert_eq!(sections[0].polynomial_contact_exponent(), Some(1));
    check_correspondence(&sections[0], &plane(), &surface);
    let model = model_and_replay(&sections, &surface, "vertical-section");
    let cutting = Surface::plane(
        Point3::new(0.into(), q(1, 2), 0.into()),
        Vector3::x(),
        Vector3::z(),
    )
    .unwrap();
    for curve in model.curves() {
        let CurveSurfaceIntersection::Points(contacts) =
            cutting.intersect_curve(curve.geometry()).unwrap()
        else {
            panic!("one transverse recut after vertical replay")
        };
        assert_eq!(contacts.len(), 1);
        assert!(
            contacts[0]
                .point
                .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
                .unwrap()
        );
    }
    let curve = sections[0].curve();
    let ends = [curve.start().unwrap(), curve.end().unwrap()];
    for expected in [
        Point3::new(q(1, 2), 0.into(), 0.into()),
        Point3::new(q(1, 2), 1.into(), 0.into()),
    ] {
        assert!(ends.iter().any(|end| {
            GeometricPoint3::from(end.clone())
                .coincides_with(&expected.clone().into())
                .unwrap()
        }));
    }
    assert!(
        curve
            .point_at(&Parameter::from(q(1, 2)))
            .unwrap()
            .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
            .unwrap()
    );
}

/// Revalidate both images of a double horizontal section and intersect the reloaded edge with a transverse plane.
pub fn repeated_section_native_replay_is_cold() {
    /// Select stdin or an external archive path for this fixture in the receiving process.
    const INPUT: &str = "HYPERBREP_MULTIPLICITY_REPLAY_INPUT";
    /// Verify the horizontal double section, its two pcurves and the exact recut after decoding.
    fn consume(text: &str) {
        let model = RawModel::from_json(text, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(model.to_json().unwrap(), text);
        assert_eq!(model.curves().count(), 1);
        let pcurves = model.pcurves().collect::<Vec<_>>();
        assert_eq!(pcurves.len(), 2);
        for pcurve in pcurves {
            let branch = pcurve.geometry().curve().polynomial_branch().unwrap();
            assert_eq!(branch.defining_exponent(), 2);
            let factors = branch.topology().repeated_factorization().unwrap();
            assert_eq!(factors.factors().len(), 1);
            assert_eq!(factors.factors()[0].exponent(), 2);
        }
        // This untrimmed section retains the original u parameter on [0,1].
        revalidate_recorded_images(
            &model,
            &[(1.into(), 0.into()), (1.into(), 0.into())],
            "cold-repeated-section",
        );
        let cutting = Surface::plane(
            Point3::new(q(1, 2), 0.into(), 0.into()),
            Vector3::y(),
            Vector3::z(),
        )
        .unwrap();
        for curve in model.curves() {
            let CurveSurfaceIntersection::Points(contacts) =
                cutting.intersect_curve(curve.geometry()).unwrap()
            else {
                panic!("one transverse plane contact after cold replay");
            };
            assert_eq!(contacts.len(), 1);
            assert!(
                contacts[0]
                    .point
                    .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
                    .unwrap()
            );
        }
    }
    super::model_replay::in_both(
        "repeated_section_native_replay_is_cold",
        INPUT,
        || {
            let surface = tensor(
                [
                    x(),
                    y(),
                    polynomial(vec![vec![q(1, 4), (-1).into(), 1.into()]]),
                ],
                one(),
            );
            let sections = branches(plane().intersect_surface(&surface).unwrap());
            assert_eq!(sections.len(), 1);
            assert_eq!(sections[0].polynomial_contact_exponent(), Some(2));
            let model = model_and_replay(&sections, &surface, "repeated-section-cold-source");
            model.to_json().unwrap()
        },
        consume,
    );
}

/// Reload a double vertical section, revalidate its two parameter curves and recut it at the exact midpoint.
pub fn vertical_section_native_replay_is_cold() {
    /// Select stdin or an external archive path for this fixture in the receiving process.
    const INPUT: &str = "HYPERBREP_VERTICAL_REPLAY_INPUT";
    /// Verify the vertical double section, its two pcurves and the exact recut after decoding.
    fn consume(text: &str) {
        let model = RawModel::from_json(text, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(model.to_json().unwrap(), text);
        assert_eq!(model.curves().count(), 1);
        assert_eq!(model.pcurves().count(), 2);
        for pcurve in model.pcurves() {
            assert_eq!(
                pcurve
                    .geometry()
                    .curve()
                    .polynomial_branch()
                    .unwrap()
                    .defining_exponent(),
                2
            );
        }
        revalidate_recorded_images(
            &model,
            &[(1.into(), 0.into()), (1.into(), 0.into())],
            "cold-vertical-section",
        );
        let cutting = Surface::plane(
            Point3::new(0.into(), q(1, 2), 0.into()),
            Vector3::x(),
            Vector3::z(),
        )
        .unwrap();
        for curve in model.curves() {
            let CurveSurfaceIntersection::Points(contacts) =
                cutting.intersect_curve(curve.geometry()).unwrap()
            else {
                panic!("one vertical-section recut")
            };
            assert_eq!(contacts.len(), 1);
            assert!(
                contacts[0]
                    .point
                    .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
                    .unwrap()
            );
        }
    }
    super::model_replay::in_both(
        "vertical_section_native_replay_is_cold",
        INPUT,
        || {
            let surface = tensor(
                [
                    x(),
                    y(),
                    polynomial(vec![vec![q(1, 4)], vec![(-1).into()], vec![1.into()]]),
                ],
                one(),
            );
            let sections = branches(plane().intersect_surface(&surface).unwrap());
            assert_eq!(sections.len(), 1);
            assert_eq!(sections[0].polynomial_contact_exponent(), Some(2));
            let model = model_and_replay(&sections, &surface, "vertical-section-cold-source");
            model.to_json().unwrap()
        },
        consume,
    );
}

/// Check factor order on a minimal translated patch and the same rational
/// profile in a shifted knot chart. The weighted height numerator alone
/// specifies the root order, even when the weight varies along the profile.
pub fn translated_ruling_factor_order() {
    for (heights, exponent) in [
        (vec![1, -1, 1], 2),
        (vec![-1, 1], 1),
        (vec![-1, 0, 1], 1),
        (vec![-1, 1, -1, 1], 3),
        (vec![3, -1, -1, 3], 2),
        (vec![1, -1, 1, -1, 1], 4),
    ] {
        let n = heights.len() - 1;
        let weights: Vec<i32> = (0..=n)
            .map(|i| if n > 2 && i > 0 && i < n { 2 } else { 1 })
            .collect();
        let rows: Vec<Vec<_>> = (0..2)
            .map(|y| {
                heights
                    .iter()
                    .enumerate()
                    .map(|(i, h)| Point3::new(Real::from(i as u32), y.into(), q(*h, weights[i])))
                    .collect()
            })
            .collect();
        let weights = vec![weights.into_iter().map(Real::from).collect::<Vec<_>>(); 2];
        let bezier = Surface::rational_bezier(rows.clone(), weights.clone()).unwrap();
        let knots = [vec![Real::from(2); n + 1], vec![Real::from(5); n + 1]].concat();
        let spline = Surface::nurbs(
            n,
            1,
            rows,
            weights,
            knots,
            [-3, -3, 3, 3].map(Real::from).to_vec(),
        )
        .unwrap();
        for surface in [bezier, spline] {
            for (first, second) in [(&plane(), &surface), (&surface, &plane())] {
                let sections = branches(first.intersect_surface(second).unwrap());
                assert_eq!(sections.len(), 1);
                let section = &sections[0];
                assert_eq!(section.polynomial_contact_exponent(), Some(exponent));
                let domain = section.curve().domain();
                let start = domain.start().try_real().unwrap();
                let width = domain.end().try_real().unwrap() - start;
                let piece = section
                    .subcurve(&(start + &width * q(1, 4)), &(start + &width * q(3, 4)))
                    .unwrap()
                    .reversed()
                    .unwrap();
                assert_eq!(piece.polynomial_contact_exponent(), Some(exponent));
                for (t, y) in [
                    (piece.curve().domain().start(), q(3, 4)),
                    (piece.curve().domain().end(), q(1, 4)),
                ] {
                    let expected = Point3::new(q(n as i32, 2), y, 0.into()).into();
                    for point in [
                        piece.curve().point_at(t).unwrap(),
                        first
                            .point_at(&piece.first_pcurve().point_at(t).unwrap())
                            .unwrap(),
                        second
                            .point_at(&piece.second_pcurve().point_at(t).unwrap())
                            .unwrap(),
                    ] {
                        assert!(
                            point.coincides_with(&expected).unwrap(),
                            "degree {n}, order {exponent}: {point:?} vs {expected:?}"
                        );
                    }
                }
            }
        }
    }
}

/// At the shared knot the two quadratic spans have heights (1−t)² and 2t in
/// local coordinates. The common ruling has no single polynomial exponent.
pub fn ruling_at_piecewise_knot() {
    let rows = (0..=1)
        .map(|y| {
            [1, 0, 0, 1, 2]
                .into_iter()
                .enumerate()
                .map(|(i, h)| Point3::new((i as u32).into(), y.into(), h.into()))
                .collect()
        })
        .collect();
    let patch = Surface::nurbs(
        2,
        1,
        rows,
        vec![vec![Real::one(); 5]; 2],
        [0, 0, 0, 1, 1, 2, 2, 2].map(Real::from).to_vec(),
        [0, 0, 1, 1].map(Real::from).to_vec(),
    )
    .unwrap();
    let sections = branches(plane().intersect_surface(&patch).unwrap());
    assert_eq!(sections.len(), 1);
    assert_eq!(sections[0].polynomial_contact_exponent(), None);
    let midpoint = sections[0].curve().point_at(&q(1, 2).into()).unwrap();
    assert!(
        midpoint
            .coincides_with(&Point3::new(2.into(), q(1, 2), 0.into()).into())
            .unwrap()
    );
}

/// Revalidate the native operands and recover order four against the oblique
/// plane z=x+3 in both processes. A transverse recut checks the selected line.
pub fn quartic_ruling_native_replay() {
    super::model_replay::in_both(
        "quartic_ruling_native_replay",
        "HYPERBREP_QUARTIC_RULING_INPUT",
        || {
            let plane = Surface::plane(
                Point3::new(0.into(), 0.into(), 3.into()),
                Vector3::new([1.into(), 0.into(), 1.into()]),
                Vector3::y(),
            )
            .unwrap();
            let rows = (0..=1)
                .map(|y| {
                    (0..=4)
                        .map(|i| {
                            let h = if i % 2 == 0 { 1 } else { -1 };
                            Point3::new(i.into(), y.into(), (i + 3 + h).into())
                        })
                        .collect()
                })
                .collect();
            let patch = Surface::rational_bezier(rows, vec![vec![Real::one(); 5]; 2]).unwrap();
            let mut builder = ModelBuilder::new();
            builder.surface(plane).unwrap();
            builder.surface(patch).unwrap();
            builder.finish().unwrap().to_json().unwrap()
        },
        |archive| {
            let model = RawModel::from_json(archive, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            let mut surfaces = model.surfaces();
            let first = surfaces.next().unwrap();
            let second = surfaces.next().unwrap();
            let pieces = branches(
                first
                    .geometry()
                    .intersect_surface(second.geometry())
                    .unwrap(),
            );
            assert_eq!(pieces.len(), 1);
            assert_eq!(pieces[0].polynomial_contact_exponent(), Some(4));
            let cutting = Surface::plane(
                Point3::new(0.into(), q(1, 4), 0.into()),
                Vector3::x(),
                Vector3::z(),
            )
            .unwrap();
            let CurveSurfaceIntersection::Points(cuts) =
                cutting.intersect_curve(pieces[0].curve()).unwrap()
            else {
                panic!("one transverse cut")
            };
            assert_eq!(cuts.len(), 1);
            assert_eq!(cuts[0].kind, CurveSurfaceContactKind::Simple);
            assert!(
                cuts[0]
                    .point
                    .coincides_with(&Point3::new(2.into(), q(1, 4), 5.into()).into())
                    .unwrap()
            );
        },
    );
}

/// Control rows for the unit-square patch (x,y,(5x³−1)²), including its original degree-six numerator.
fn double_ruling_controls() -> Vec<Vec<Point3>> {
    // The degree-six Bernstein controls of (5u³−1)² come from the constant
    // term, -10*C(i,3)/C(6,3), and the degree-six monomial at the last control.
    (0..=1)
        .map(|y| {
            (0..=6)
                .map(|i| {
                    let z = Real::one() - q(if i >= 3 { binomial(i, 3) } else { 0 }, 2)
                        + Real::from(if i == 6 { 25 } else { 0 });
                    Point3::new(q(i as i32, 6), y.into(), z)
                })
                .collect()
        })
        .collect()
}

/// The positive cube root of 1/5 selects a double ruling. Its exact spatial
/// abscissa and both pcurve images remain usable without scalar coordinates.
pub fn selected_double_ruling() {
    let patch =
        Surface::rational_bezier(double_ruling_controls(), vec![vec![Real::one(); 7]; 2]).unwrap();
    let cutting = plane();
    let denied =
        OperationContext::strict(WorkBudget::ZERO).evaluate(|| cutting.intersect_surface(&patch));
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    let sections = branches(cutting.intersect_surface(&patch).unwrap());
    assert_eq!(sections.len(), 1);
    let section = &sections[0];
    assert_eq!(section.polynomial_contact_exponent(), Some(2));
    for t in [
        section.curve().domain().start(),
        section.curve().domain().end(),
    ] {
        let point = section.curve().point_at(t).unwrap();
        let uv = section.second_pcurve().point_at(t).unwrap();
        let x_cubed = polynomial(vec![vec![], vec![], vec![], vec![Real::one()]]);
        assert_eq!(
            uv.rational_form(x_cubed, one())
                .unwrap()
                .compare_to_real(&q(1, 5))
                .unwrap(),
            Ordering::Equal
        );
        assert!(point.coincides_with(&patch.point_at(&uv).unwrap()).unwrap());
        assert!(
            point
                .coincides_with(
                    &cutting
                        .point_at(&section.first_pcurve().point_at(t).unwrap())
                        .unwrap()
                )
                .unwrap()
        );
    }
    let replay = model_and_replay(&sections, &patch, "selected-double-ruling");
    for pcurve in replay.pcurves() {
        assert_eq!(
            pcurve
                .geometry()
                .curve()
                .polynomial_branch()
                .unwrap()
                .defining_exponent(),
            2
        );
    }
}

/// Reuse the degree-six control net on the authored, nonunit NURBS chart.
fn shifted_nurbs_patch() -> Surface {
    Surface::nurbs(
        6,
        1,
        double_ruling_controls(),
        vec![vec![Real::one(); 7]; 2],
        [vec![2.into(); 7], vec![5.into(); 7]].concat(),
        [-3, -3, 3, 3].map(Real::from).to_vec(),
    )
    .unwrap()
}

/// Select and replay a double ruling on the clamped chart `[2,5] × [−3,3]`.
/// Its constant knot coordinate satisfies (u−2)³=27/5.
pub fn shifted_nurbs_double_ruling() {
    let patch = shifted_nurbs_patch();
    let plane = plane();
    let denied =
        OperationContext::strict(WorkBudget::ZERO).evaluate(|| plane.intersect_surface(&patch));
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    let sections = branches(plane.intersect_surface(&patch).unwrap());
    assert_eq!(sections.len(), 1);
    let section = &sections[0];
    assert_eq!(section.polynomial_contact_exponent(), Some(2));
    let midpoint = Real::zero().into();
    for (t, v) in [
        (section.curve().domain().start(), -3),
        (&midpoint, 0),
        (section.curve().domain().end(), 3),
    ] {
        let uv = section.second_pcurve().point_at(t).unwrap();
        assert_eq!(
            uv.rational_form(y(), one())
                .unwrap()
                .compare_to_real(&Real::from(v))
                .unwrap(),
            Ordering::Equal
        );
        let shifted_cube = polynomial(vec![
            vec![(-8).into()],
            vec![12.into()],
            vec![(-6).into()],
            vec![1.into()],
        ]);
        assert_eq!(
            uv.rational_form(shifted_cube, one())
                .unwrap()
                .compare_to_real(&q(27, 5))
                .unwrap(),
            Ordering::Equal
        );
        let point = section.curve().point_at(t).unwrap();
        assert!(point.coincides_with(&patch.point_at(&uv).unwrap()).unwrap());
        assert!(
            point
                .coincides_with(
                    &plane
                        .point_at(&section.first_pcurve().point_at(t).unwrap())
                        .unwrap()
                )
                .unwrap()
        );
    }
    model_and_replay(&sections, &patch, "shifted-nurbs-double-ruling");

    // Add 2s(1-s) to the height, where s=(v+3)/6. Both original
    // endpoints still lie on the patch, but the bowed patch is half a unit above the cutting plane at the midpoint.
    let mut rows = double_ruling_controls();
    let middle = rows[0]
        .iter()
        .map(|point| Point3::new(point.x.clone(), q(1, 2), &point.z + Real::one()))
        .collect();
    rows.insert(1, middle);
    let bowed = Surface::nurbs(
        6,
        2,
        rows,
        vec![vec![Real::one(); 7]; 3],
        [vec![2.into(); 7], vec![5.into(); 7]].concat(),
        [-3, -3, -3, 3, 3, 3].map(Real::from).to_vec(),
    )
    .unwrap();
    let curve = section.curve();
    let mut builder = ModelBuilder::new();
    let endpoints = [curve.domain().start(), curve.domain().end()].map(|t| {
        let point = curve.point_at(t).unwrap();
        let uv = section.second_pcurve().point_at(t).unwrap();
        assert!(point.coincides_with(&bowed.point_at(&uv).unwrap()).unwrap());
        builder.vertex(point).unwrap()
    });
    let uv = section.second_pcurve().point_at(&midpoint).unwrap();
    assert_eq!(
        bowed
            .point_at(&uv)
            .unwrap()
            .compare_linear_form(&Vector3::z(), &q(1, 2))
            .unwrap(),
        Ordering::Equal
    );
    let spatial = builder.curve(curve.clone()).unwrap();
    let edge = builder
        .edge(
            &endpoints[0],
            &endpoints[1],
            &spatial,
            curve.domain().clone(),
        )
        .unwrap();
    let segment = section.second_pcurve().materialize().unwrap();
    let pcurve = builder
        .pcurve(Pcurve::new(segment.curve().clone()))
        .unwrap();
    let (scale, offset) = segment.correspondence().affine_coefficients().unwrap();
    let correspondence = ParameterCorrespondence::affine(scale.clone(), offset.clone()).unwrap();
    let surface = builder.surface(bowed).unwrap();
    assert!(matches!(
        builder.validate_edge_image(&edge, Direction::Forward, &pcurve, correspondence, &surface),
        Err(BuildError::UnsupportedEdgeUseAgreement { .. })
    ));
}
/// Re-intersect the two decoded surfaces with their operand order reversed.
/// Compare the rebuilt spatial and UV selections to the stored ruling.
pub fn shifted_nurbs_double_ruling_cold_replay() {
    super::model_replay::in_both(
        "shifted_nurbs_double_ruling_cold_replay",
        "HYPERBREP_SHIFTED_RULING_INPUT",
        || {
            let surface = shifted_nurbs_patch();
            let sections = branches(plane().intersect_surface(&surface).unwrap());
            model_and_replay(&sections, &surface, "shifted-nurbs-cold")
                .to_json()
                .unwrap()
        },
        verify_shifted_ruling,
    );
}

/// Intersect the decoded operands in reverse order and compare the original edge and knot coordinate at v = 1.
fn verify_shifted_ruling(archive: &str) {
    let model = RawModel::from_json(archive, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    let surfaces: Vec<_> = model.surfaces().collect();
    assert_eq!(surfaces.len(), 2);
    let sections = branches(
        surfaces[0]
            .geometry()
            .intersect_surface(surfaces[1].geometry())
            .unwrap(),
    );
    let [section] = sections.as_slice() else {
        panic!("one double ruling after replay")
    };
    assert_eq!(section.polynomial_contact_exponent(), Some(2));
    assert_eq!(model.curves().count(), 1);
    assert_eq!(model.pcurves().count(), 2);
    revalidate_recorded_images(
        &model,
        &[(1.into(), 0.into()), (1.into(), 0.into())],
        "shifted-nurbs-cold",
    );
    let stored = model.curves().next().unwrap();
    let v = Real::one().into();
    let point = section.curve().point_at(&v).unwrap();
    assert_eq!(
        point.compare_linear_form(&Vector3::y(), &q(2, 3)).unwrap(),
        Ordering::Equal
    );
    assert!(
        point
            .coincides_with(&stored.geometry().point_at(&v).unwrap())
            .unwrap()
    );
    let stored_uv = model.pcurves().nth(1).unwrap();
    assert!(
        section
            .first_pcurve()
            .point_at(&v)
            .unwrap()
            .coincides_with(&stored_uv.curve().point_at(&Real::one().into()).unwrap())
            .unwrap()
    );
}

/// Insert the midpoint knot into the degree-six patch without changing its physical image.
fn knot_inserted_patch() -> Surface {
    let rows = double_ruling_controls()
        .into_iter()
        .map(|row| {
            let mut inserted = vec![row[0].clone()];
            inserted.extend(row.windows(2).map(|pair| {
                Point3::new(
                    (&pair[0].x + &pair[1].x) * q(1, 2),
                    pair[0].y.clone(),
                    (&pair[0].z + &pair[1].z) * q(1, 2),
                )
            }));
            inserted.push(row[6].clone());
            inserted
        })
        .collect();
    Surface::nurbs(
        6,
        1,
        rows,
        vec![vec![Real::one(); 8]; 2],
        [vec![2.into(); 7], vec![q(7, 2)], vec![5.into(); 7]].concat(),
        [-3, -3, 3, 3].map(Real::from).to_vec(),
    )
    .unwrap()
}

/// Retain the double root and verify the two exact images across archive and affine replay.
pub fn multi_span_nurbs_double_ruling() {
    super::model_replay::in_both(
        "multi_span_nurbs_double_ruling",
        "HYPERBREP_TWO_SPAN_RULING_INPUT",
        || {
            let patch = knot_inserted_patch();
            let sections = branches(plane().intersect_surface(&patch).unwrap());
            assert_eq!(sections.len(), 1);
            assert_eq!(sections[0].polynomial_contact_exponent(), Some(2));
            let uv = sections[0]
                .second_pcurve()
                .point_at(&Real::one().into())
                .unwrap();
            let cube = polynomial(vec![
                vec![(-8).into()],
                vec![12.into()],
                vec![(-6).into()],
                vec![1.into()],
            ]);
            assert_eq!(
                uv.rational_form(cube, one())
                    .unwrap()
                    .compare_to_real(&q(27, 5))
                    .unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                uv.rational_form(y(), one())
                    .unwrap()
                    .compare_to_real(&Real::one())
                    .unwrap(),
                Ordering::Equal
            );
            model_and_replay(&sections, &patch, "two-span-ruling")
                .to_json()
                .unwrap()
        },
        verify_shifted_ruling,
    );
}

/// Join two different degree-seven Bernstein profiles with a C⁰ knot at 7/2.
/// The heights are (1−t)(5t³−1) and t(5t³−1)² in their respective local charts.
fn piecewise_ruling_patch(transpose: bool) -> Surface {
    let degree = 7_usize;
    let left = [-1, 1, 0, 5, -5];
    let right = [0, 1, 0, 0, -10, 0, 0, 25];
    let mut rows = vec![Vec::new(), Vec::new()];
    for (piece, power) in [left.as_slice(), right.as_slice()].into_iter().enumerate() {
        for i in usize::from(piece != 0)..=degree {
            let z = power.iter().enumerate().take(i + 1).fold(
                Real::zero(),
                |value, (k, coefficient)| {
                    value + Real::from(*coefficient) * q(binomial(i, k), binomial(degree, k))
                },
            );
            for (y, row) in rows.iter_mut().enumerate() {
                row.push(Point3::new(
                    q((piece * degree + i) as i32, 14),
                    (y as i32).into(),
                    z.clone(),
                ));
            }
        }
    }
    let profile = [vec![2.into(); 8], vec![q(7, 2); 7], vec![5.into(); 8]].concat();
    let axis = [-3, -3, 3, 3].map(Real::from).to_vec();
    if transpose {
        let cols = (0..rows[0].len())
            .map(|i| vec![rows[0][i].clone(), rows[1][i].clone()])
            .collect();
        Surface::nurbs(1, degree, cols, vec![vec![1.into(); 2]; 15], axis, profile).unwrap()
    } else {
        Surface::nurbs(degree, 1, rows, vec![vec![1.into(); 15]; 2], profile, axis).unwrap()
    }
}

/// Distinguish both selected roots and the shared knot for either profile axis.
/// The independent spatial abscissae satisfy (2x)³=1/5, x=1/2 and (2x−1)³=1/5.
pub fn piecewise_nurbs_rulings() {
    for transpose in [false, true] {
        let surface = piecewise_ruling_patch(transpose);
        let plane = plane();
        let denied = OperationContext::strict(WorkBudget::ZERO)
            .evaluate(|| plane.intersect_surface(&surface));
        assert_eq!(denied.result.unwrap_err().limit(), 0);
        let sections = branches(plane.intersect_surface(&surface).unwrap());
        assert_eq!(sections.len(), 3);
        for (section, order) in sections.iter().zip([Some(1), None, Some(2)]) {
            assert_eq!(section.polynomial_contact_exponent(), order);
            let t = section.curve().domain().start();
            let uv = section.first_pcurve().point_at(t).unwrap();
            let cube = match order {
                Some(1) => polynomial(vec![vec![], vec![], vec![], vec![8.into()]]),
                Some(2) => polynomial(vec![
                    vec![(-1).into()],
                    vec![6.into()],
                    vec![(-12).into()],
                    vec![8.into()],
                ]),
                _ => x(),
            };
            let expected = if order.is_some() { q(1, 5) } else { q(1, 2) };
            assert_eq!(
                uv.rational_form(cube, one())
                    .unwrap()
                    .compare_to_real(&expected)
                    .unwrap(),
                Ordering::Equal
            );
            let spatial = section.curve().point_at(t).unwrap();
            assert!(
                spatial
                    .coincides_with(
                        &surface
                            .point_at(&section.second_pcurve().point_at(t).unwrap())
                            .unwrap()
                    )
                    .unwrap()
            );
        }
        model_and_replay(
            &sections,
            &surface,
            if transpose {
                "piecewise-v-profile"
            } else {
                "piecewise-u-profile"
            },
        );
    }
}

/// Reflect either axis and change the sign of the height numerator
/// u + v − 3uv. Its zeros on the unit square are the origin and the
/// graph u = v/(3v−1) for 1/2 ≤ v ≤ 1, separated by a pole at v = 1/3.
pub fn bilinear_corner_and_branch() {
    let plane = plane();
    for corner in 0..4 {
        for weighted in [false, true] {
            let (a, b) = if weighted { (2, 3) } else { (1, 1) };
            let sign = if weighted { -1 } else { 1 };
            let mut points = vec![
                vec![
                    Point3::origin(),
                    Point3::new(1.into(), 0.into(), q(sign, a)),
                ],
                vec![
                    Point3::new(0.into(), 1.into(), q(sign, b)),
                    Point3::new(1.into(), 1.into(), q(-sign, a * b)),
                ],
            ];
            let mut weights = vec![vec![1.into(), a.into()], vec![b.into(), (a * b).into()]];
            if corner & 1 != 0 {
                for row in &mut points {
                    row.reverse();
                }
                for row in &mut weights {
                    row.reverse();
                }
            }
            if corner & 2 != 0 {
                points.reverse();
                weights.reverse();
            }
            for spline in [false, true] {
                let patch = if spline {
                    Surface::nurbs(
                        1,
                        1,
                        points.clone(),
                        weights.clone(),
                        [2, 2, 5, 5].map(Real::from).to_vec(),
                        [-3, -3, 7, 7].map(Real::from).to_vec(),
                    )
                    .unwrap()
                } else {
                    Surface::rational_bezier(points.clone(), weights.clone()).unwrap()
                };
                for swapped in [false, true] {
                    let result = if swapped {
                        patch.intersect_surface(&plane)
                    } else {
                        plane.intersect_surface(&patch)
                    }
                    .unwrap();
                    let SurfaceSurfaceIntersection::Components(parts) = result else {
                        panic!(
                            "missing isolated corner {corner} or separate branch (weighted={weighted}, spline={spline}, swapped={swapped})"
                        );
                    };
                    assert!(parts.curves().is_empty());
                    assert_eq!(parts.points().len(), 1);
                    assert!(
                        parts.points()[0]
                            .coincides_with(&Point3::origin().into())
                            .unwrap()
                    );
                    assert_eq!(parts.surface_curves().len(), 1);
                    let trace = &parts.surface_curves()[0];
                    let (cap, chart) = if swapped {
                        (trace.second_pcurve(), trace.first_pcurve())
                    } else {
                        (trace.first_pcurve(), trace.second_pcurve())
                    };
                    for k in 0..=2 {
                        let t = q(k, 2).into();
                        let v = if corner & 2 != 0 {
                            q(4 - k, 4)
                        } else {
                            q(2 + k, 4)
                        };
                        let u = (&v / (Real::from(3) * &v - Real::one())).unwrap();
                        // The tensor weights separate as [1,a] × [1,b].
                        let x =
                            (Real::from(a) * &u / (Real::one() + Real::from(a - 1) * &u)).unwrap();
                        let y =
                            (Real::from(b) * &v / (Real::one() + Real::from(b - 1) * &v)).unwrap();
                        let expected = Point3::new(x, y, Real::zero()).into();
                        let u = if corner & 1 != 0 { Real::one() - u } else { u };
                        let v = if corner & 2 != 0 { Real::one() - v } else { v };
                        let (u, v) = if spline {
                            (
                                Real::from(2) + Real::from(3) * u,
                                Real::from(-3) + Real::from(10) * v,
                            )
                        } else {
                            (u, v)
                        };
                        let uv = chart.point_at(&t).unwrap();
                        assert!(
                            uv.coincides_with(&hypercurve::Point2::new(u, v).into())
                                .unwrap()
                        );
                        for actual in [
                            trace.curve().point_at(&t).unwrap(),
                            patch.point_at(&uv).unwrap(),
                            plane.point_at(&cap.point_at(&t).unwrap()).unwrap(),
                        ] {
                            assert!(actual.coincides_with(&expected).unwrap());
                        }
                    }
                    if !swapped && weighted && corner == 0 {
                        model_and_replay(
                            parts.surface_curves(),
                            &patch,
                            if spline {
                                "mixed-bilinear-nurbs"
                            } else {
                                "mixed-bilinear-bezier"
                            },
                        );
                    }
                }
            }
        }
    }
}

/// With P11 = (−1/2,−1/2,−1) the separate UV visit (2/3,2/3)
/// returns to the origin. A nonzero x displacement separates the images.
pub fn folded_bilinear_corner() {
    let plane = plane();
    for separate in [false, true] {
        let dx = if separate {
            q(1, 1_000_000) * q(1, 1_000_000)
        } else {
            Real::zero()
        };
        let patch = Surface::rational_bezier(
            vec![
                vec![Point3::origin(), Point3::new(1.into(), 0.into(), 1.into())],
                vec![
                    Point3::new(0.into(), 1.into(), 1.into()),
                    Point3::new(q(-1, 2) + &dx, q(-1, 2), (-1).into()),
                ],
            ],
            vec![vec![Real::one(); 2]; 2],
        )
        .unwrap();
        let section = match plane.intersect_surface(&patch).unwrap() {
            SurfaceSurfaceIntersection::Components(parts) if separate => {
                assert_eq!(parts.points().len(), 1);
                assert!(
                    parts.points()[0]
                        .coincides_with(&Point3::origin().into())
                        .unwrap()
                );
                assert_eq!(parts.surface_curves().len(), 1);
                parts.surface_curves()[0].clone()
            }
            SurfaceSurfaceIntersection::Curve(curve) if !separate => *curve,
            _ => panic!("wrong spatial isolation for separate={separate}"),
        };
        let point = section.curve().point_at(&q(1, 3).into()).unwrap();
        assert!(
            point
                .coincides_with(&Point3::new(q(4, 9) * dx, Real::zero(), Real::zero()).into())
                .unwrap()
        );
    }
}

/// Equal weights along a ruling make the patch a translation surface.
/// In either axis the plane contains every ruling, including the boundary.
pub fn contained_translated_nurbs() {
    let plane = plane();
    for (a, b) in [(1, 1), (1, 3), (2, 1)] {
        let patch = Surface::nurbs(
            1,
            1,
            vec![
                vec![Point3::origin(), Point3::new(1.into(), 0.into(), 0.into())],
                vec![
                    Point3::new(0.into(), 1.into(), 0.into()),
                    Point3::new(1.into(), 1.into(), 0.into()),
                ],
            ],
            vec![vec![1.into(), a.into()], vec![b.into(), (a * b).into()]],
            [2, 2, 5, 5].map(Real::from).to_vec(),
            [-3, -3, 7, 7].map(Real::from).to_vec(),
        )
        .unwrap();
        assert!(matches!(
            plane.intersect_surface(&patch).unwrap(),
            SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second)
        ));
        assert!(matches!(
            patch.intersect_surface(&plane).unwrap(),
            SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::First)
        ));
    }
}

/// The zero controls lie at opposite corners. Their UV visits are
/// distinct even when the two spatial positions coincide exactly.
pub fn opposite_bilinear_corners() {
    for same in [true, false] {
        let delta = if same {
            Real::zero()
        } else {
            q(1, 1_000_000) * q(1, 1_000_000)
        };
        let other = Point3::new(delta, Real::zero(), Real::zero());
        let patch = Surface::rational_bezier(
            vec![
                vec![Point3::origin(), Point3::new(1.into(), 0.into(), 1.into())],
                vec![Point3::new(0.into(), 1.into(), 1.into()), other.clone()],
            ],
            vec![vec![1.into(), 2.into()], vec![3.into(), 5.into()]],
        )
        .unwrap();
        for result in [
            plane().intersect_surface(&patch),
            patch.intersect_surface(&plane()),
        ] {
            match result.unwrap() {
                SurfaceSurfaceIntersection::Point(p) if same => {
                    assert!(p.coincides_with(&Point3::origin().into()).unwrap())
                }
                SurfaceSurfaceIntersection::Points(points) if !same => {
                    assert_eq!(points.len(), 2);
                    assert!(points[0].coincides_with(&Point3::origin().into()).unwrap());
                    assert!(points[1].coincides_with(&other.clone().into()).unwrap());
                }
                _ => panic!("wrong count for opposite corners (same={same})"),
            }
        }
    }
}

/// Profiles translated along (1,0,1) or (1,0,−1) meet the plane when
/// u = f(v) or u = 1−f(v). Heights store Bernstein coefficients of −f.
/// On the first quadratic, recut a restored graph at v = 3/4 and u = 3/8.
/// Shift both native spline axes and exchange the free and ruling axes.
pub fn clipped_translation_contacts() {
    let cutting = plane();
    // f = v((n+1)v−n) has an isolated endpoint and a closed graph
    // from n/(n+1) to 1. The cubic has an isolated double contact at 1/2.
    for (heights, isolated, start) in [
        (vec![0.into(), q(1, 2), (-1).into()], Real::zero(), q(1, 2)),
        (vec![0.into(), 1.into(), (-1).into()], Real::zero(), q(2, 3)),
        (vec![0.into(), q(3, 2), (-1).into()], Real::zero(), q(3, 4)),
        // f(v) = (2v−1)²(4v−3).
        (
            vec![3.into(), q(-7, 3), q(5, 3), (-1).into()],
            q(1, 2),
            q(3, 4),
        ),
    ] {
        let degree = heights.len() - 1;
        for upper in [false, true] {
            let edge = Real::from(i32::from(upper));
            let other = Real::one() - &edge;
            for transpose in [false, true] {
                let (cols, rows) = if transpose {
                    (degree + 1, 2)
                } else {
                    (2, degree + 1)
                };
                let points = (0..rows)
                    .map(|row| {
                        (0..cols)
                            .map(|col| {
                                let (i, j) = if transpose { (col, row) } else { (row, col) };
                                Point3::new(
                                    Real::from(j as i32),
                                    q(i as i32, degree as i32),
                                    &heights[i]
                                        + Real::from((if upper { 1 - j } else { j }) as i32),
                                )
                            })
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>();
                let weights = vec![vec![Real::one(); cols]; rows];
                let knots =
                    |count| [vec![Real::from(2); count], vec![Real::from(5); count]].concat();
                for spline in [false, true] {
                    let patch = if spline {
                        Surface::nurbs(
                            cols - 1,
                            rows - 1,
                            points.clone(),
                            weights.clone(),
                            knots(cols),
                            knots(rows),
                        )
                        .unwrap()
                    } else {
                        Surface::rational_bezier(points.clone(), weights.clone()).unwrap()
                    };
                    for swapped in [false, true] {
                        let result = if swapped {
                            patch.intersect_surface(&cutting)
                        } else {
                            cutting.intersect_surface(&patch)
                        }
                        .unwrap();
                        let SurfaceSurfaceIntersection::Components(parts) = result else {
                            panic!(
                                "missing isolated point or trace for degree {degree}, upper={upper}, transpose={transpose}, spline={spline}"
                            );
                        };
                        assert!(parts.curves().is_empty());
                        assert_eq!(parts.points().len(), 1);
                        let expected =
                            Point3::new(edge.clone(), isolated.clone(), Real::zero()).into();
                        assert!(parts.points()[0].coincides_with(&expected).unwrap());
                        assert_eq!(parts.surface_curves().len(), 1);
                        if !swapped && !transpose && !upper && start == q(1, 2) {
                            let restored = model_and_replay(
                                parts.surface_curves(),
                                &patch,
                                if spline {
                                    "clipped-graph-nurbs"
                                } else {
                                    "clipped-graph-bezier"
                                },
                            );
                            let transverse = Surface::plane(
                                Point3::new(0.into(), q(3, 4), 0.into()),
                                Vector3::x(),
                                Vector3::z(),
                            )
                            .unwrap();
                            let CurveSurfaceIntersection::Points(hits) = transverse
                                .intersect_curve(restored.curves().next().unwrap().geometry())
                                .unwrap()
                            else {
                                panic!("one transverse visit required")
                            };
                            assert_eq!(hits.len(), 1);
                            assert!(
                                hits[0]
                                    .point
                                    .coincides_with(&Point3::new(q(3, 8), q(3, 4), 0.into()).into())
                                    .unwrap()
                            );
                        }
                        let trace = &parts.surface_curves()[0];
                        let (cap, chart) = if swapped {
                            (trace.second_pcurve(), trace.first_pcurve())
                        } else {
                            (trace.first_pcurve(), trace.second_pcurve())
                        };
                        for (t, x, y) in [
                            (trace.curve().domain().start(), edge.clone(), start.clone()),
                            (trace.curve().domain().end(), other.clone(), Real::one()),
                        ] {
                            let expected = Point3::new(x, y, Real::zero()).into();
                            for actual in [
                                trace.curve().point_at(t).unwrap(),
                                patch.point_at(&chart.point_at(t).unwrap()).unwrap(),
                                cutting.point_at(&cap.point_at(t).unwrap()).unwrap(),
                            ] {
                                assert!(actual.coincides_with(&expected).unwrap());
                            }
                        }
                    }
                }
            }
        }
    }
}

/// For u + (2v−1)² = 0 only the point at v = 1/2 lies inside.
/// Replacing the square by 2v(1−v) leaves two isolated endpoints.
pub fn translated_point_sections() {
    for (height, expected) in [([1, -1, 1], vec![1]), ([0, 1, 0], vec![0, 2])] {
        let patch = Surface::rational_bezier(
            height
                .into_iter()
                .enumerate()
                .map(|(i, h)| {
                    [0, 1]
                        .map(|j| {
                            Point3::new(Real::from(j), Real::from(i as i32), Real::from(h + j))
                        })
                        .to_vec()
                })
                .collect(),
            vec![vec![Real::one(); 2]; 3],
        )
        .unwrap();
        let pts = match plane().intersect_surface(&patch).unwrap() {
            SurfaceSurfaceIntersection::Point(p) => vec![*p],
            SurfaceSurfaceIntersection::Points(pts) => pts,
            _ => panic!("only isolated contacts expected"),
        };
        assert_eq!(pts.len(), expected.len());
        for y in expected {
            let p = Point3::new(0.into(), Real::from(y), 0.into()).into();
            assert!(pts.iter().any(|hit| hit.coincides_with(&p).unwrap()));
        }
    }
}

/// A folded profile revisits its isolated parameter on the retained
/// graph at v = 1/2. Adding a tiny slope separates the two images.
pub fn translated_contact_revisit() {
    for separate in [false, true] {
        let delta = if separate {
            q(1, 1_000_000) * q(1, 1_000_000)
        } else {
            Real::zero()
        };
        // x=u, y=v(2v−1)+δv, z=u−v(2v−1). At the two roots
        // of v(2v−1) both x and z vanish.
        let patch = Surface::rational_bezier(
            [Real::zero(), q(-1, 2), Real::one()]
                .into_iter()
                .enumerate()
                .map(|(i, h)| {
                    [0, 1]
                        .map(|x| {
                            Point3::new(
                                Real::from(x),
                                &h + &delta * q(i as i32, 2),
                                Real::from(x) - &h,
                            )
                        })
                        .to_vec()
                })
                .collect(),
            vec![vec![Real::one(); 2]; 3],
        )
        .unwrap();
        let curve = match plane().intersect_surface(&patch).unwrap() {
            SurfaceSurfaceIntersection::Curve(c) if !separate => *c,
            SurfaceSurfaceIntersection::Components(parts) if separate => {
                assert_eq!(parts.points().len(), 1);
                assert!(
                    parts.points()[0]
                        .coincides_with(&Point3::origin().into())
                        .unwrap()
                );
                assert_eq!(parts.surface_curves().len(), 1);
                parts.surface_curves()[0].clone()
            }
            _ => panic!("wrong number of spatial components (separate={separate})"),
        };
        assert!(
            curve.curve().start().unwrap()
                == Point3::new(Real::zero(), delta * q(1, 2), Real::zero())
        );
    }
}

/// The piecewise linear graph touches its lower bound at knot 3,
/// lies outside on both adjacent spans, then reenters at 9/2.
pub fn translated_knot_contact() {
    let patch = Surface::nurbs(
        1,
        1,
        [1, 0, 1, -1]
            .into_iter()
            .enumerate()
            .map(|(i, h)| {
                [0, 1]
                    .map(|x| Point3::new(Real::from(x), Real::from(i as i32), Real::from(h + x)))
                    .to_vec()
            })
            .collect(),
        vec![vec![Real::one(); 2]; 4],
        [-2, -2, 7, 7].map(Real::from).to_vec(),
        [2, 2, 3, 4, 5, 5].map(Real::from).to_vec(),
    )
    .unwrap();
    let SurfaceSurfaceIntersection::Components(parts) = plane().intersect_surface(&patch).unwrap()
    else {
        panic!("isolated knot and separate interval required")
    };
    assert_eq!(parts.points().len(), 1);
    assert!(
        parts.points()[0]
            .coincides_with(&Point3::new(0.into(), 1.into(), 0.into()).into())
            .unwrap()
    );
    assert_eq!(parts.surface_curves().len(), 1);
    let trace = &parts.surface_curves()[0];
    for (t, u, y) in [(q(9, 2), -2, q(5, 2)), (Real::from(5), 7, Real::from(3))] {
        let uv = trace.second_pcurve().point_at(&t.clone().into()).unwrap();
        assert!(
            uv.coincides_with(&hypercurve::Point2::new(Real::from(u), t.clone()).into())
                .unwrap()
        );
        let expected = Point3::new(
            if u == -2 { Real::zero() } else { Real::one() },
            y,
            Real::zero(),
        )
        .into();
        assert!(
            patch
                .point_at(&uv)
                .unwrap()
                .coincides_with(&expected)
                .unwrap()
        );
        assert!(
            trace
                .curve()
                .point_at(&t.into())
                .unwrap()
                .coincides_with(&expected)
                .unwrap()
        );
    }
}

/// Independently clip each segment of `x = r(y)` to `[0,1]`. With integer
/// heights from −1 to 2 the nonzero slopes have magnitude 1, 2 or 3,
/// so every cut is exact in sixths. Join adjacent closed intervals before
/// separating isolated points from traces. The y coordinate is injective.
pub fn translated_linear_profile_grid() {
    let cutting = plane();
    for code in 0..256 {
        let r: [i32; 4] = std::array::from_fn(|i| ((code >> (2 * i)) & 3) - 1);
        let patch = Surface::nurbs(
            1,
            1,
            r.into_iter()
                .enumerate()
                .map(|(i, height)| {
                    [0, 1]
                        .map(|x| Point3::new(x.into(), Real::from(i as i32), (x - height).into()))
                        .to_vec()
                })
                .collect(),
            vec![vec![Real::one(); 2]; 4],
            [-2, -2, 7, 7].map(Real::from).to_vec(),
            [2, 2, 3, 4, 5, 5].map(Real::from).to_vec(),
        )
        .unwrap();
        let mut intervals: Vec<(Point3, Point3)> = Vec::new();
        for (i, pair) in r.windows(2).enumerate() {
            let (a, b) = (pair[0], pair[1]);
            if a.min(b) > 1 || a.max(b) < 0 {
                continue;
            }
            let endpoint = |height: i32, offset| {
                let x = height.clamp(0, 1);
                let t = if a == b {
                    offset
                } else {
                    6 * (x - a) / (b - a)
                };
                Point3::new(x.into(), q(6 * i as i32 + t, 6), Real::zero())
            };
            let start = endpoint(a, 0);
            let end = endpoint(b, 6);
            if let Some((_, previous)) = intervals.last_mut()
                && *previous == start
            {
                *previous = end;
            } else {
                intervals.push((start, end));
            }
        }
        use SurfaceSurfaceIntersection as Hit;
        let (points, curves) = match cutting.intersect_surface(&patch) {
            Ok(Hit::None) => (vec![], vec![]),
            Ok(Hit::Point(p)) => (vec![*p], vec![]),
            Ok(Hit::Points(ps)) => (ps, vec![]),
            Ok(Hit::Curve(c)) => (vec![], vec![*c]),
            Ok(Hit::Curves(cs)) => (vec![], cs),
            Ok(Hit::Components(parts)) => {
                assert!(parts.curves().is_empty());
                (parts.points().to_vec(), parts.surface_curves().to_vec())
            }
            other => panic!("unexpected section for {r:?}: {other:?}"),
        };
        assert_eq!(points.len() + curves.len(), intervals.len(), "{r:?}");
        for (start, end) in intervals {
            if start == end {
                let expected = start.into();
                assert!(
                    points.iter().any(|p| p.coincides_with(&expected).unwrap()),
                    "{r:?}"
                );
            } else {
                assert!(
                    curves
                        .iter()
                        .any(|c| c.curve().start().unwrap() == start
                            && c.curve().end().unwrap() == end),
                    "{r:?}"
                );
            }
        }
    }
}

/// Build (u,v,F(u,v)) on the unit square from the four corner heights,
/// in increasing u within each row and increasing v between rows.
fn bilinear_height_patch([a, b, c, d]: [Real; 4]) -> Surface {
    Surface::rational_bezier(
        vec![
            vec![
                Point3::new(0.into(), 0.into(), a),
                Point3::new(1.into(), 0.into(), b),
            ],
            vec![
                Point3::new(0.into(), 1.into(), c),
                Point3::new(1.into(), 1.into(), d),
            ],
        ],
        vec![vec![1.into(); 2]; 2],
    )
    .unwrap()
}

/// Check the predicted patch coordinates and the three spatial images
/// at a common parameter on a horizontal section of a height graph.
fn check_height_section(
    section: &SurfaceIntersectionCurve,
    plane: &Surface,
    patch: &Surface,
    t: Real,
    u: Real,
    v: Real,
) {
    let t = t.into();
    let expected = Point3::new(u.clone(), v.clone(), Real::zero()).into();
    let uv = section.second_pcurve().point_at(&t).unwrap();
    assert!(
        uv.coincides_with(&hypercurve::Point2::new(u, v).into())
            .unwrap()
    );
    for point in [
        section.curve().point_at(&t).unwrap(),
        patch.point_at(&uv).unwrap(),
        plane
            .point_at(&section.first_pcurve().point_at(&t).unwrap())
            .unwrap(),
    ] {
        assert!(point.coincides_with(&expected).unwrap());
    }
}

/// With a = √2 the two edge residuals are (2+a)v−a and 5v−1.
/// Their difference stays positive, so precisely 1/5 ≤ v ≤ a/(a+2)
/// survives. The graph runs from u = 1 to u = 0. Nine parameters
/// suffice to compare the quartic image against the rational formula
/// after clearing the positive denominators.
fn bilinear_radical_archive() -> String {
    let a = Real::from(2).sqrt().unwrap();
    let patch = bilinear_height_patch([-&a, (-1).into(), 2.into(), 4.into()]);
    let plane = plane();
    let SurfaceSurfaceIntersection::Curve(section) = plane.intersect_surface(&patch).unwrap()
    else {
        panic!("expected one clipped section");
    };
    assert_eq!(section.curve().kind(), Curve3Kind::RationalBezier);
    let start = q(1, 5);
    let end = &a - Real::one();
    for k in 0..=8 {
        let t = q(k, 8);
        let v = &start + (&end - &start) * &t;
        let numerator = &a - (&a + Real::from(2)) * &v;
        let u = (&numerator / (&numerator + Real::from(5) * &v - Real::one())).unwrap();
        check_height_section(&section, &plane, &patch, t, u, v);
    }
    model_and_replay(&[*section], &patch, "bilinear-radical")
        .to_json()
        .unwrap()
}

/// Replay the unit parameter maps without producer caches. At v = 1/3
/// the plane equation reduces to 2√2 u = 2√2 − 2, giving one contact.
pub fn bilinear_radical_cuts() {
    super::model_replay::in_child(
        "bilinear_radical_cuts",
        "HYPERBREP_BILINEAR_RADICAL_INPUT",
        bilinear_radical_archive,
        |text| {
            let model = RawModel::from_json(text, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(model.to_json().unwrap(), text);
            assert_eq!(model.curves().count(), 1);
            assert_eq!(model.pcurves().count(), 2);
            revalidate_recorded_images(
                &model,
                &[(1.into(), 0.into()), (1.into(), 0.into())],
                "cold-bilinear",
            );
            let cutting = Surface::plane(
                Point3::new(0.into(), q(1, 3), 0.into()),
                Vector3::x(),
                Vector3::z(),
            )
            .unwrap();
            let curve = model.curves().next().unwrap();
            let CurveSurfaceIntersection::Points(hits) =
                cutting.intersect_curve(curve.geometry()).unwrap()
            else {
                panic!("expected one transverse contact after replay");
            };
            assert_eq!(hits.len(), 1);
            let x = Real::one() - q(1, 2).sqrt().unwrap();
            assert!(
                hits[0]
                    .point
                    .coincides_with(&Point3::new(x, q(1, 3), Real::zero()).into())
                    .unwrap()
            );
        },
    );
}

/// The height u(±√2(1−v)+v) vanishes along the whole edge u = 0.
/// The minus sign adds exactly one transverse ruling at v = 2−√2.
/// Both traces are affine in the free coordinate, so their endpoints
/// determine the entire parameterized images.
pub fn bilinear_radical_edge() {
    let a = Real::from(2).sqrt().unwrap();
    let plane = plane();
    for crossing in [false, true] {
        let height = if crossing { -&a } else { a.clone() };
        let patch = bilinear_height_patch([Real::zero(), height, Real::zero(), Real::one()]);
        let sections = branches(plane.intersect_surface(&patch).unwrap());
        assert_eq!(sections.len(), if crossing { 2 } else { 1 });
        for (index, section) in sections.iter().enumerate() {
            for t in [Real::zero(), Real::one()] {
                let (u, v) = if crossing && index == 0 {
                    (t.clone(), Real::from(2) - &a)
                } else {
                    (Real::zero(), t.clone())
                };
                check_height_section(section, &plane, &patch, t, u, v);
            }
        }
    }
}

/// Build the twelve clipped graphs that lost plane-image proofs after decoding.
/// For 1 < a < 2 the height increases strictly with u at every v. The
/// two opposite edges u = 1 and u = 0 therefore determine the exact
/// start and end of the increasing v chart. Each graph has one branch.
fn repeated_control_archives() -> String {
    let plane = plane();
    let mut archives = Vec::new();
    for degree in [3, 5, 7, 0] {
        let a = if degree == 0 {
            Real::pi() - Real::from(2)
        } else {
            Real::from(2).root_n(degree).unwrap()
        };
        let slope = &a + Real::from(2);
        for (index, (heights, start, end)) in [
            (
                [-&a, (-1).into(), 2.into(), 4.into()],
                q(1, 5),
                (&a / &slope).unwrap(),
            ),
            (
                [(-2).into(), (-1).into(), a.clone(), 2.into()],
                q(1, 3),
                (Real::from(2) / &slope).unwrap(),
            ),
            (
                [-&a, (-1).into(), Real::from(2) - &a, 3.into()],
                q(1, 4),
                &a * q(1, 2),
            ),
        ]
        .into_iter()
        .enumerate()
        {
            let patch = bilinear_height_patch(heights);
            let tag = format!("bilinear-repeated-{degree}-{index}");
            let SurfaceSurfaceIntersection::Curve(section) =
                plane.intersect_surface(&patch).unwrap()
            else {
                panic!("{tag} expected one clipped section");
            };
            check_height_section(&section, &plane, &patch, Real::zero(), Real::one(), start);
            check_height_section(&section, &plane, &patch, Real::one(), Real::zero(), end);
            let model = model_and_replay(&[*section], &patch, &tag);
            archives.push(model.to_json().unwrap());
        }
    }
    serde_json::to_string(&archives).unwrap()
}

/// Validate both images again without producer caches, retaining the
/// original model bytes and requiring the unit correspondence on each use.
pub fn bilinear_repeated_controls() {
    super::model_replay::in_child(
        "bilinear_repeated_controls",
        "HYPERBREP_BILINEAR_REPEATED_INPUT",
        repeated_control_archives,
        |text| {
            let archives: [String; 12] = serde_json::from_str(text).unwrap();
            for archive in archives {
                let model = RawModel::from_json(&archive, &ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
                assert_eq!(model.to_json().unwrap(), archive);
                assert_eq!(model.curves().count(), 1);
                assert_eq!(model.pcurves().count(), 2);
                revalidate_recorded_images(
                    &model,
                    &[(1.into(), 0.into()), (1.into(), 0.into())],
                    "cold-repeated",
                );
            }
        },
    );
}

/// Nonlinear sections in one clamped, shifted tensor cell.
#[path = "single_span_sections.rs"]
pub(super) mod single_span;
