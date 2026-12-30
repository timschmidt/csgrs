//! Check admission and area of one forward triangular sheet in the xy plane.
//! Use the first six bytes as three ordered pairs shifted into `[-128, 127]`.
//! Ignore shorter inputs and any suffix. Repeated points, collinearity and
//! clockwise traversal must fail before a model is published.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

use hyperbrep::{
    BuildError, Curve3, Direction, GeometryError, Model, ModelBuilder, Orientation,
    ParameterCorrespondence, ParameterDomain, Pcurve, Point3, Real, Surface, Vector3,
};
use hypercurve::{Curve2, LineSeg2, Point2};
#[cfg(not(test))]
use libfuzzer_sys::fuzz_target;

#[cfg(not(test))]
fuzz_target!(|bytes: &[u8]| exercise(bytes));

/// Check the signed double area independently in byte coordinates. Translation
/// cancels in differences and each product has magnitude at most `255²`.
fn exercise(bytes: &[u8]) {
    let Some(input) = bytes.first_chunk::<6>() else {
        return;
    };
    let [ax, ay, bx, by, cx, cy] = input.map(i32::from);
    let twice_area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    let result = triangle(input);
    if twice_area <= 0 {
        assert!(
            result.is_err(),
            "invalid forward triangle accepted: {input:?}"
        );
        return;
    }
    let model = result.expect("a counterclockwise triangle must form a sheet");
    assert_eq!(model.counts().faces, 1);
    assert_eq!(model.counts().solids, 0);
    let area = model.faces().next().unwrap().area().unwrap();
    assert_eq!(area * Real::from(2), Real::from(twice_area));
}

/// Stage a cyclic wire with matching unit line charts. A failed construction
/// returns its typed cause. Once the single face belongs to a shell, every
/// staged entity must have an owner and publication must succeed.
fn triangle(bytes: &[u8; 6]) -> Result<Model, BuildError> {
    let coordinate = |index: usize| Real::from(i32::from(bytes[index]) - 128);
    let points = [
        Point3::new(coordinate(0), coordinate(1), Real::zero()),
        Point3::new(coordinate(2), coordinate(3), Real::zero()),
        Point3::new(coordinate(4), coordinate(5), Real::zero()),
    ];
    let parameters = points
        .iter()
        .map(|point| Point2::new(point.x.clone(), point.y.clone()))
        .collect::<Vec<_>>();
    let mut builder = ModelBuilder::new();
    let vertices = points
        .iter()
        .cloned()
        .map(|point| builder.vertex(point.into()))
        .collect::<Result<Vec<_>, _>>()?;
    let mut edge_uses = Vec::new();
    for index in 0..3 {
        let next = (index + 1) % 3;
        let curve = builder.curve(Curve3::line(points[index].clone(), points[next].clone())?)?;
        let edge = builder.edge(
            &vertices[index],
            &vertices[next],
            &curve,
            ParameterDomain::unit().into(),
        )?;
        let line = LineSeg2::try_new(parameters[index].clone(), parameters[next].clone())
            .map_err(GeometryError::from)?;
        let pcurve = builder.pcurve(Pcurve::new(Curve2::try_from(line).unwrap()))?;
        edge_uses.push(builder.edge_use(
            &edge,
            Direction::Forward,
            &pcurve,
            ParameterCorrespondence::identity(),
        )?);
    }
    let wire = builder.wire(&edge_uses)?;
    let surface = builder.surface(Surface::plane(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )?)?;
    let face = builder.face(&surface, Orientation::Forward, &wire, &[])?;
    builder.shell(&[face])?;
    Ok(builder.finish().expect("all triangle records are owned"))
}

/// Exercise extreme signed coordinates, reversed and degenerate inputs, and
/// a determinant of one from two nearly parallel long edges.
#[test]
fn forward_triangle_admission_and_area() {
    for bytes in [
        [0, 0, 255, 0, 0, 255],
        [0, 0, 0, 255, 255, 0],
        [0, 0, 1, 1, 2, 2],
        [1, 1, 1, 1, 1, 2],
        [0, 0, 254, 253, 255, 254],
    ] {
        exercise(&bytes);
    }
}
