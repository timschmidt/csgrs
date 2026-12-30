//! Exact ring torus tilings with shared meridians and doubly periodic seams.
use hyperbrep::*;
use hypercurve::{CircularArc2, Curve2, LineSeg2, Point2 as UV};

/// Sweep one major arc per column and a complete minor circle per edge.
/// Each column spans a positive number of quarter turns. Stop at π for a
/// half-ring with two disk caps, or return to zero for a full ring.
/// Separate vertices on repeated orbits let a connected double cover pass
/// the local incidence checks.
fn ring_shell(
    widths: &[i32],
    lifts: &[(i32, i32)],
) -> Result<(ModelBuilder, ShellKey), BuildError> {
    assert_eq!(widths.len(), lifts.len());
    let mut builder = ModelBuilder::new();
    let surface = builder.surface(
        Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            3.into(),
            1.into(),
        )
        .unwrap(),
    )?;
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let mut angle = Real::zero();
    let mut columns = Vec::new();
    let half = widths.iter().sum::<i32>() == 2;
    for steps in widths.iter().copied().chain(half.then_some(0)) {
        let radial = Vector3::x() * angle.clone().cos() + Vector3::y() * angle.clone().sin();
        let vertex = builder.vertex((Point3::origin() + radial.clone() * Real::from(4)).into())?;
        let meridian = builder.curve(
            Curve3::circle_arc(
                Point3::origin() + radial.clone() * Real::from(3),
                radial,
                Vector3::z(),
                1.into(),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
        )?;
        let edge = builder.edge(
            &vertex,
            &vertex,
            &meridian,
            ParameterDomain::new(Real::zero(), Real::tau())
                .unwrap()
                .into(),
        )?;
        columns.push((angle.clone(), vertex, edge));
        angle += &quarter * Real::from(steps);
    }
    let mut faces = Vec::new();
    for (i, &(du, dv)) in lifts.iter().enumerate() {
        let (a, start, left) = &columns[i];
        let (_, end, right) = &columns[(i + 1) % columns.len()];
        let width = &quarter * Real::from(widths[i]);
        let b = a + &width;
        let curve = builder.curve(
            Curve3::circle_arc(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                4.into(),
                a.clone(),
                b.clone(),
            )
            .unwrap(),
        )?;
        let arc = builder.edge(
            start,
            end,
            &curve,
            ParameterDomain::new(a.clone(), b.clone()).unwrap().into(),
        )?;
        let u = a + Real::tau() * Real::from(du);
        let v = Real::tau() * Real::from(dv);
        let corners = [
            UV::new(u.clone(), v.clone()),
            UV::new(&u + &width, v.clone()),
            UV::new(&u + &width, &v + Real::tau()),
            UV::new(u, &v + Real::tau()),
        ];
        let mut uses = Vec::new();
        for (j, (edge, direction, scale, offset)) in [
            (&arc, Direction::Forward, width.clone(), a.clone()),
            (right, Direction::Forward, Real::tau(), Real::zero()),
            (&arc, Direction::Reversed, -width, b),
            (left, Direction::Reversed, -Real::tau(), Real::tau()),
        ]
        .into_iter()
        .enumerate()
        {
            let line = LineSeg2::try_new(corners[j].clone(), corners[(j + 1) % 4].clone()).unwrap();
            let pcurve = builder.pcurve(Pcurve::new(Curve2::try_from(line).unwrap()))?;
            uses.push(builder.edge_use(
                edge,
                direction,
                &pcurve,
                ParameterCorrespondence::affine(scale, offset).unwrap(),
            )?);
        }
        let wire = builder.wire(&uses)?;
        faces.push(builder.face(&surface, Orientation::Forward, &wire, &[])?);
    }
    if half {
        for (column, sign, direction) in [
            (0, 1, Direction::Forward),
            (widths.len(), -1, Direction::Reversed),
        ] {
            let start = UV::new(Real::from(sign), Real::zero());
            let arc = CircularArc2::try_from_center(
                start.clone(),
                start,
                UV::new(Real::zero(), Real::zero()),
                false,
            )
            .unwrap();
            let pcurve = builder.pcurve(Pcurve::new(Curve2::try_from(arc).unwrap()))?;
            let usage = builder.edge_use(
                &columns[column].2,
                direction,
                &pcurve,
                ParameterCorrespondence::angular_sweep(),
            )?;
            let wire = builder.wire(&[usage])?;
            let disk = builder.surface(
                Surface::plane(
                    Point3::new(Real::from(3 * sign), 0.into(), 0.into()),
                    Vector3::x(),
                    Vector3::z(),
                )
                .unwrap(),
            )?;
            faces.push(builder.face(&disk, Orientation::Forward, &wire, &[])?);
        }
    }
    let shell = builder.shell(&faces)?;
    Ok((builder, shell))
}

/// Request solid admission separately from building the connected sheet.
fn ring(widths: &[i32], lifts: &[(i32, i32)]) -> Result<Model, BuildError> {
    let (mut builder, shell) = ring_shell(widths, lifts)?;
    builder.solid(&shell, &[])?;
    Ok(builder.finish().unwrap())
}

/// Check the two radii by volume, area and membership on both sides of the tube.
fn check(model: &Model) {
    let solid = model.solids().next().unwrap();
    assert_eq!(
        solid.volume().unwrap(),
        Real::from(6) * Real::pi() * Real::pi()
    );
    let area = model
        .faces()
        .map(|f| f.area().unwrap())
        .fold(Real::zero(), |a, b| a + b);
    assert_eq!(area, Real::from(12) * Real::pi() * Real::pi());
    use SolidPointLocation::*;
    for (x, z, location) in [
        (0, 0, Outside),
        (2, 0, Boundary),
        (3, 0, Inside),
        (4, 0, Boundary),
        (3, 1, Boundary),
        (3, 2, Outside),
    ] {
        assert_eq!(
            solid
                .classify_point(&Point3::new(x.into(), 0.into(), z.into()))
                .unwrap(),
            location
        );
    }
    let text = model.to_json().unwrap();
    let replay = RawModel::from_json(&text, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replay.to_json().unwrap(), text);
    assert_eq!(
        replay.solids().next().unwrap().volume().unwrap(),
        solid.volume().unwrap()
    );
}

/// Two full circles and a single shared vertex bound one doubly periodic face.
#[test]
fn one_patch_torus_survives_seam_splits() {
    let model = ring(&[4], &[(0, 0)]).unwrap();
    assert_eq!(model.counts().vertices, 1);
    assert_eq!(model.counts().faces, 1);
    assert_eq!(model.counts().edges, 2);
    check(&model);
    for edge in model.edges() {
        let split = edge.split(Real::pi().into()).unwrap().into_model();
        check(&split);
    }
}

/// Preserve each chart through independent longitude and minor-angle shifts.
#[test]
fn independent_turns_on_both_torus_axes() {
    for lifts in [[(0, 0), (0, 0)], [(0, 0), (3, 0)], [(7, -23), (-17, 31)]] {
        check(&ring(&[1, 3], &lifts).unwrap());
    }
}

/// Each complete turn covers the same open cells. Local incidence
/// remains valid even after the two column seams are identified in space.
#[test]
fn reject_double_torus_cover() {
    for lifts in [[(0, 0), (0, 0)], [(0, 0), (-1, 0)], [(3, -1), (-7, 9)]] {
        let error = ring(&[4, 4], &lifts).unwrap_err();
        assert!(
            matches!(error, BuildError::SelfIntersectingSolidShell(id) if id.index()==0),
            "{error:?}"
        );
    }
}

/// Unequal columns traverse two and three periods. A repeated open
/// patch survives seam splitting. Refusal leaves the sheet unclaimed,
/// and an archive asking for that solid must fail for the same reason.
#[test]
fn repeated_torus_patches_reject_solid_claims_on_replay() {
    for widths in [[3, 3, 2].as_slice(), &[1, 4, 3, 4]] {
        let lifts = [(3, -1), (-7, 9), (20, -15), (-5, 5)];
        let (mut builder, shell) = ring_shell(widths, &lifts[..widths.len()]).unwrap();
        let error = builder.solid(&shell, &[]).unwrap_err();
        assert!(
            matches!(error, BuildError::SelfIntersectingSolidShell(id) if id.index()==0),
            "{error:?}"
        );
        assert_eq!(builder.solid(&shell, &[]).unwrap_err(), error);
        let sheet = builder.finish().unwrap();
        assert_eq!(sheet.counts().solids, 0);
        let text = sheet.to_json().unwrap();
        let limits = ArchiveLimits::default();
        let replay = RawModel::from_json(&text, &limits)
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replay.to_json().unwrap(), text);
        let mut raw: serde_json::Value = serde_json::from_str(&text).unwrap();
        raw["solids"] = serde_json::json!([{"outer":0,"voids":[]}]);
        assert_eq!(
            RawModel::from_json(&raw.to_string(), &limits)
                .unwrap()
                .validate()
                .unwrap_err(),
            PersistenceError::Build(error)
        );
    }
}

/// A regular four-column grid remains complete when each minor circle
/// starts at a different representative of the same seam.
#[test]
fn independent_minor_circle_turns() {
    check(&ring(&[1, 1, 1, 1], &[(0, 0); 4]).unwrap());
    check(&ring(&[1, 1, 1, 1], &[(0, -3), (0, 0), (0, 9), (0, 2)]).unwrap());
}

/// A regular four-column grid remains complete across longitude shifts.
#[test]
fn independent_major_circle_turns() {
    check(&ring(&[1, 1, 1, 1], &[(2, 0), (-7, 0), (0, 0), (3, 0)]).unwrap());
}

/// The outward disk normals select y ≥ 0. A single half-turn column
/// and two quarter turns must describe the same half of the tube.
#[test]
fn half_torus_accepts_one_antipodal_column() {
    for widths in [&[1, 1][..], &[2][..]] {
        let model = ring(widths, &vec![(0, 0); widths.len()])
            .unwrap_or_else(|err| panic!("{widths:?}: {err:?}"));
        let text = model.to_json().unwrap();
        let replay = RawModel::from_json(&text, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replay.to_json().unwrap(), text);
        let solid = replay.solids().next().unwrap();
        assert_eq!(
            solid.volume().unwrap(),
            Real::from(3) * Real::pi() * Real::pi()
        );
        use SolidPointLocation::*;
        for (x, y, expected) in [
            (0, 3, Inside),
            (0, -3, Outside),
            (3, 0, Boundary),
            (-3, 0, Boundary),
            (0, 0, Outside),
        ] {
            assert_eq!(
                solid
                    .classify_point(&Point3::new(x.into(), y.into(), 0.into()))
                    .unwrap(),
                expected
            );
        }
    }
}
