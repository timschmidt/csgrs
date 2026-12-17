//! Regularize restrictions of a common translation sweep.

use super::*;
use crate::Vector3;
use crate::topology::TranslationSection;

/// Displacements of the polygon vertices from one candidate corner
/// trajectory. Cap partitions can split straight edges. Merge only
/// codirected collinear runs for this comparison, including across the
/// loop seam. Reconstruction still has the original certified contour.
fn section_loop(
    section: &TranslationSection<'_>,
    contour: &Contour2,
) -> Result<Vec<Vector3>, GeometryError> {
    Ok(contour
        .merge_adjacent_collinear_lines()?
        .segments()
        .iter()
        .map(|edge| {
            section.offset.clone()
                + section.u.clone() * edge.start().x()
                + section.v.clone() * edge.start().y()
        })
        .collect())
}

/// Match one complete oriented polygon up to the choice of initial vertex.
/// An unresolved coordinate comparison is never evidence of equality.
fn same_loop(first: &[Vector3], second: &[Vector3]) -> Result<bool, GeometryError> {
    if first.len() != second.len() {
        return Ok(false);
    }
    'start: for i in 0..second.len() {
        for (a, b) in first.iter().zip(second[i..].iter().chain(&second[..i])) {
            if !vectors_exactly_equal(a, b)? {
                continue 'start;
            }
        }
        return Ok(true);
    }
    Ok(false)
}

/// Match the exterior separately from a bijection of through-holes.
/// Different frame origins and bases may encode the same spatial section.
fn same_section(
    a: &TranslationSection<'_>,
    b: &TranslationSection<'_>,
) -> Result<bool, GeometryError> {
    if a.holes.len() != b.holes.len()
        || !same_loop(&section_loop(a, a.profile)?, &section_loop(b, b.profile)?)?
    {
        return Ok(false);
    }
    let mut remaining = b
        .holes
        .iter()
        .map(|hole| section_loop(b, hole))
        .collect::<Result<Vec<_>, _>>()?;
    'hole: for hole in a.holes {
        let ring = section_loop(a, hole)?;
        for (i, candidate) in remaining.iter().enumerate() {
            if same_loop(&ring, candidate)? {
                remaining.swap_remove(i);
                continue 'hole;
            }
        }
        return Ok(false);
    }
    Ok(true)
}

/// Positive transverse speed on the full source makes the section and
/// parameter a one-to-one coordinate system, even across gaps between
/// trims. Reduce regularized Booleans to interval operations only after
/// matching both restricted motions and complete polygonal sections.
/// Reuse intact selections and rebuild each new positive span in the
/// original chart. Predicate and validation failures propagate.
pub(super) fn sweep_interval_boolean(
    first: &ArenaModel,
    first_id: SolidId,
    second: &ArenaModel,
    second_id: SolidId,
    operation: BooleanOp,
) -> Result<Option<ArenaBooleanResult>, BooleanError> {
    let (Some(wall), Some(_)) = (first.sweep_wall(first_id), second.sweep_wall(second_id)) else {
        return Ok(None);
    };
    let source = wall.iso_curve(crate::SurfaceIsoAxis::V, &Real::zero())?;
    let Some(b) = second
        .translation_section(second_id, &source)
        .map_err(ConstructionError::from)?
    else {
        return Ok(None);
    };
    let Some(a) = first
        .translation_section(first_id, &source)
        .map_err(ConstructionError::from)?
    else {
        return Ok(None);
    };
    let Some(motion) = source.rational_bezier_geometry() else {
        return Ok(None);
    };
    if !same_section(&a, &b)?
        || crate::topology::certified_sweep_progress(
            motion.control_points,
            motion.weights,
            &a.u.cross(&a.v),
        )?
        .is_none()
    {
        return Ok(None);
    }
    let (lo, hi) = &a.bounds;
    let (other_lo, other_hi) = &b.bounds;
    let start = exact_max(lo, other_lo)?;
    let end = exact_min(hi, other_hi)?;
    let overlap = exact_order(&start, &end)?;
    let left = || (first.clone(), first_id);
    let right = || (second.clone(), second_id);
    let span = |start: Real, end: Real| -> Result<_, BooleanError> {
        for (bounds, model, id) in [(&a.bounds, first, first_id), (&b.bounds, second, second_id)] {
            if exact_order(&start, &bounds.0)? == Ordering::Equal
                && exact_order(&end, &bounds.1)? == Ordering::Equal
            {
                return Ok((model.clone(), id));
            }
        }
        Ok(crate::construction::sweep_translation_interval(
            &a, &source, start, end,
        )?)
    };
    let component = match operation {
        BooleanOp::Union if overlap == Ordering::Greater => {
            return Ok(Some(merge_owned_solids(vec![left(), right()])?));
        }
        BooleanOp::Union => span(exact_min(lo, other_lo)?, exact_max(hi, other_hi)?)?,
        BooleanOp::Intersection if overlap != Ordering::Less => {
            return Ok(Some(ArenaBooleanResult::Empty));
        }
        BooleanOp::Intersection => span(start, end)?,
        BooleanOp::Difference if overlap != Ordering::Less => left(),
        BooleanOp::Difference => match (
            exact_order(lo, &start)? == Ordering::Less,
            exact_order(&end, hi)? == Ordering::Less,
        ) {
            (false, false) => return Ok(Some(ArenaBooleanResult::Empty)),
            (true, false) => span(lo.clone(), start)?,
            (false, true) => span(end, hi.clone())?,
            (true, true) => {
                return Ok(Some(merge_owned_solids(vec![
                    span(lo.clone(), start)?,
                    span(end, hi.clone())?,
                ])?));
            }
        },
        BooleanOp::Xor => unreachable!("solid XOR uses two directed differences"),
    };
    let (model, solid) = component;
    Ok(Some(ArenaBooleanResult::Solid { model, solid }))
}

/// Guard the interval specialization independently of general graph support.
#[cfg(test)]
mod tests {
    use super::*;

    /// The same caps can bound different paths. Matching exterior motion
    /// and equal area can also hide a displaced bore.
    #[test]
    fn shared_cap_sweep_requires_motion_and_all_holes() {
        let square = |x: i32, width: i32| {
            [
                (x, x),
                (x + width, x),
                (x + width, x + width),
                (x, x + width),
            ]
            .map(|(x, y)| crate::Point2::new(x.into(), y.into()))
            .to_vec()
        };
        let sweep = |bow: i32, hole: i32| {
            let path = Curve3::rational_bezier(
                vec![
                    Point3::origin(),
                    Point3::new(bow.into(), 0.into(), 1.into()),
                    Point3::new(0.into(), 0.into(), 2.into()),
                ],
                vec![Real::one(); 3],
            )
            .unwrap();
            crate::construction::sweep_curve_region(
                &square(0, 5),
                &[square(hole, 1)],
                Vector3::x(),
                Vector3::y(),
                path,
            )
            .unwrap()
        };
        let (model, id) = sweep(1, 1);
        for (other, other_id) in [sweep(-1, 1), sweep(1, 3)] {
            assert!(
                sweep_interval_boolean(&model, id, &other, other_id, BooleanOp::Difference)
                    .unwrap()
                    .is_none()
            );
        }
        let (copy, copy_id) = sweep(1, 1);
        assert!(matches!(
            sweep_interval_boolean(&model, id, &copy, copy_id, BooleanOp::Difference).unwrap(),
            Some(ArenaBooleanResult::Empty)
        ));
    }
}
