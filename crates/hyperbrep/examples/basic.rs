//! Build a 2 × 3 × 5 cuboid and measure the selected solid.

use hyperbrep::{Point3, Real, builder};

/// Print the six-face model’s exact volume. Propagate construction and measurement errors.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let bodies = builder::cuboid(
        Point3::origin(),
        Point3::new(Real::from(2), Real::from(3), Real::from(5)),
    )?;
    let model = bodies.model();
    let volume = bodies.bodies().next().expect("one cuboid").volume()?;
    println!("faces: {}, exact volume: {volume}", model.counts().faces);
    assert_eq!(model.counts().faces, 6);
    assert_eq!(volume, Real::from(30));
    Ok(())
}
