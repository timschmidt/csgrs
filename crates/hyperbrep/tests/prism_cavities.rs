//! Strict cavity separation through edits, exact queries and native replay.

use hyperbrep::*;

/// Counterclockwise square of side `w` with integer lower left corner.
fn profile(x: i64, y: i64, w: i64) -> Vec<Point2> {
    [(x, y), (x + w, y), (x + w, y + w), (x, y + w)]
        .map(|(x, y)| Point2::new(x.into(), y.into()))
        .to_vec()
}

/// A box with one or two square bores closed off at heights 2 and 8.
/// The second bore leaves a gap of two units in the x direction.
fn source(pair: bool, width: i64) -> Model {
    let mut cavities = vec![builder::ExtrusionVoid {
        profile: profile(2, 2, 2),
        z_min: 2.into(),
        z_max: 8.into(),
    }];
    if pair {
        cavities.push(builder::ExtrusionVoid {
            profile: profile(6, 2, 2),
            z_min: 2.into(),
            z_max: 8.into(),
        });
    }
    builder::extrude_with_voids(&profile(0, 0, width), 0.into(), 10.into(), &cavities)
        .unwrap()
        .model()
        .clone()
}

/// Unit determinant shear fixing z = 8 and shifting z = 2 by `dx`.
fn shear(dx: Real) -> Matrix4 {
    let s = (-dx / Real::from(6)).unwrap();
    let offset = -(&s * Real::from(8));
    Matrix4::from_row_major([
        1.into(),
        0.into(),
        s,
        offset,
        0.into(),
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
        1.into(),
    ])
}

/// Convert a plane's unit square to a constant-weight tensor patch
/// without changing either spatial axis or any trim parameters.
fn tensor_wall(plane: &Surface) -> Surface {
    let origin = plane.plane_origin().unwrap();
    let (u, v) = plane.plane_directions().unwrap();
    let net = [0, 1]
        .map(|j| {
            [0, 1]
                .map(|i| origin.clone() + u.clone() * Real::from(i) + v.clone() * Real::from(j))
                .to_vec()
        })
        .to_vec();
    Surface::rational_bezier(net, vec![vec![Real::one(); 2]; 2]).unwrap()
}

/// Shear just the first cavity. Each square cavity contributes eight vertices,
/// twelve lines and six surfaces in builder order. The affine map keeps
/// all local trim coordinates intact. Optionally encode the first outer
/// wall as a bilinear patch over the very same unit square.
fn edited(model: &Model, dx: Real, tensor: bool) -> Result<Model, EditError> {
    let moved = model.transformed(&shear(dx)).unwrap();
    let sides = model.solids().next().unwrap().outer().faces().len() - 2;
    let mut edit = model.edit();
    for (v, new) in model
        .vertices()
        .zip(moved.vertices())
        .skip(2 * sides)
        .take(8)
    {
        edit.replace_vertex(v, new.point().clone())?;
    }
    for (c, new) in model.curves().zip(moved.curves()).skip(3 * sides).take(12) {
        edit.replace_curve(c, new.geometry().clone())?;
    }
    for (s, new) in model
        .surfaces()
        .zip(moved.surfaces())
        .skip(sides + 2)
        .take(6)
    {
        edit.replace_surface(s, new.geometry().clone())?;
    }
    if tensor {
        let side = model.surfaces().nth(2).unwrap();
        edit.replace_surface(side, tensor_wall(side.geometry()))?;
    }
    edit.commit()
}

/// The lower rim touches at −2 and crosses at −3 while the top
/// remains strictly inside. A positive sub-ulp gap is admissible.
#[test]
fn wall_contact_depends_on_the_whole_cavity() {
    let body = source(false, 10);
    let gap = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    for tensor in [false, true] {
        edited(&body, Real::from(-2) + &gap, tensor).unwrap();
        for dx in [Real::from(-2), Real::from(-3), Real::from(-2) - &gap] {
            assert!(
                matches!(edited(&body, dx, tensor), Err(EditError::Validation(report))
                    if matches!(report.errors(), [BuildError::VoidShellOutside(_)]))
            );
        }
    }
}

/// Both caps can be disjoint while the cavity interiors overlap at z = 5.
/// Smaller shears touch or cross only near the lower cap.
#[test]
fn cavity_pairs_need_contact_checks_between_caps() {
    let body = source(true, 14);
    for tensor in [false, true] {
        for dx in [2, 3, 8] {
            assert!(
                matches!(edited(&body, dx.into(), tensor), Err(EditError::Validation(report))
                    if matches!(report.errors(), [BuildError::IntersectingVoidShells { .. }])),
                "dx={dx}, tensor={tensor}"
            );
        }
    }
}

/// Splice exact sheared cavity data into an otherwise valid archive.
/// Cold replay must identify the escaping shell or the intersecting
/// pair during solid construction, before final model validation.
#[test]
fn replay_rechecks_cavity_separation() {
    for (pair, dx) in [(false, -3), (true, 3)] {
        let model = edited(&source(pair, 10), Real::zero(), true).unwrap();
        let archive =
            |m: &Model| serde_json::from_str::<serde_json::Value>(&m.to_json().unwrap()).unwrap();
        let mut data = archive(&model);
        let moved = archive(&model.transformed(&shear(dx.into())).unwrap());
        for (key, n) in [("vertices", 8), ("curves", 12), ("surfaces", 6)] {
            for index in n..2 * n {
                data[key][index] = moved[key][index].clone();
            }
        }
        let raw = RawModel::from_json(&data.to_string(), &ArchiveLimits::default()).unwrap();
        match (pair, raw.validate().unwrap_err()) {
            (false, PersistenceError::Build(BuildError::VoidShellOutside(shell))) => {
                assert_eq!(shell.index(), 1);
            }
            (
                true,
                PersistenceError::Build(BuildError::IntersectingVoidShells { first, second }),
            ) => {
                assert_eq!((first.index(), second.index()), (1, 2));
            }
            (pair, error) => panic!("unexpected replay failure for pair={pair}: {error:?}"),
        }
    }
}

/// A shear preserves the two volumes of 24. At height five the first
/// cavity spans x in [3/2,7/2]. Exercise the tensor wall in its own chart
/// and check the replayed model under another global shear.
#[test]
fn tilted_cavities_retain_material_queries() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let receipt = hypercurve::evaluate_under(policy, || {
            let body = edited(&source(true, 10), (-1).into(), true).unwrap();
            let text = body.to_json().unwrap();
            let cold = RawModel::from_json(&text, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(text, cold.to_json().unwrap());
            let tilted = cold.transformed(&shear(6.into())).unwrap();
            for (m, shift) in [(&body, 0), (&cold, 0), (&tilted, 3)] {
                let s = m.solids().next().unwrap();
                assert_eq!(s.volume().unwrap(), Real::from(952));
                use SolidPointLocation::{Boundary, Inside, Outside};
                for (x, y, loc) in [
                    (0, 3, Boundary),
                    (1, 3, Inside),
                    (2, 3, Outside),
                    (3, 3, Outside),
                    (4, 3, Inside),
                    (7, 3, Outside),
                    (4, 0, Boundary),
                    (11, 0, Outside),
                ] {
                    assert_eq!(
                        s.classify_point(&Point3::new((x + shift).into(), y.into(), 5.into()))
                            .unwrap(),
                        loc
                    );
                }
            }
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// The notch removes `[5,7]` × `[1,10]`. All eight vertices of the
/// cavity and both complete rims stay in material, yet at z = 5 the
/// section `[5,7]` × `[2,4]` lies entirely within the notch.
#[test]
fn a_concave_wall_can_cut_a_generator_between_inside_vertices() {
    let outline = [
        (0, 0),
        (10, 0),
        (10, 10),
        (7, 10),
        (7, 1),
        (5, 1),
        (5, 10),
        (0, 10),
    ]
    .map(|(x, y)| Point2::new(x.into(), y.into()));
    let cavity = builder::ExtrusionVoid {
        profile: profile(2, 2, 2),
        z_min: 2.into(),
        z_max: 8.into(),
    };
    let body = builder::extrude_with_voids(&outline, 0.into(), 10.into(), &[cavity]).unwrap();
    for tensor in [false, true] {
        edited(body.model(), Real::zero(), tensor).unwrap();
        assert!(
            matches!(edited(body.model(), 6.into(), tensor), Err(EditError::Validation(report))
            if matches!(report.errors(), [BuildError::VoidShellOutside(_)]))
        );
    }
}

/// Revalidate oblique caps with a tensor wall on both the exterior
/// and the first cavity. Neither has a horizontal supporting plane.
/// The unimodular map (x,y,z) ↦ (x,y,z+x+y) carries a point on
/// the inward wall from (3,2,5) to (3,2,10).
#[test]
fn oblique_caps_preserve_inward_tensor_charts() {
    let model = edited(&source(true, 10), (-1).into(), true).unwrap();
    let side = model.surfaces().nth(8).unwrap();
    let mut edit = model.edit();
    edit.replace_surface(side, tensor_wall(side.geometry()))
        .unwrap();
    let map = Matrix4::from_row_major([
        1.into(),
        0.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        1.into(),
        1.into(),
        0.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ]);
    let body = edit.commit().unwrap().transformed(&map).unwrap();
    let text = body.to_json().unwrap();
    let cold = RawModel::from_json(&text, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), text);
    let solid = cold.solids().next().unwrap();
    assert_eq!(solid.volume().unwrap(), Real::from(952));
    for (y, location) in [
        (1, SolidPointLocation::Inside),
        (2, SolidPointLocation::Boundary),
        (3, SolidPointLocation::Outside),
    ] {
        assert_eq!(
            solid
                .classify_point(&Point3::new(3.into(), y.into(), (8 + y).into()))
                .unwrap(),
            location
        );
    }
}
