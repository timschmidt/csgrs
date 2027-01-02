//! Two-span clamped spline checks shared by the fuzz driver and fixed seeds.

use hypercurve::{
    Curve2, ExactCurveResult, HomogeneousControl2, NurbsCurve2, Point2, PolynomialSplineCurve2,
    PredicatePolicy, Real, SplinePeriodicity2, evaluate_under,
};

/// Each nonempty knot interval supplies one native piece, even when two
/// controls coincide. Check the original parameter ranges before taking
/// the local Bézier geometries. Signed weights can block promotion.
fn check_fragments(curve: Curve2) -> ExactCurveResult<()> {
    let fragments = curve.native_bezier_fragments()?;
    assert_eq!(fragments.len(), 2);
    for (fragment, start) in fragments.iter().zip([0, 1]) {
        assert_eq!(
            fragment.parameter_range(),
            (&Real::from(start), &Real::from(start + 1))
        );
        let _ = fragment.curve();
    }
    Ok(())
}

/// A single interior knot has multiplicity one, below both tested degrees.
/// Check that refinement adds a control and that inverse Boehm refinement
/// returns every original homogeneous coefficient and knot.
fn check_refinement(spline: &NurbsCurve2) -> ExactCurveResult<()> {
    let refined = spline.insert_knot(Real::one())?;
    assert_eq!(
        refined.homogeneous_controls().len(),
        spline.homogeneous_controls().len() + 1
    );
    let restored = refined
        .remove_knot(Real::one())?
        .expect("inserted knot must be removable");
    assert_eq!(restored.degree(), spline.degree());
    assert_eq!(restored.knots(), spline.knots());
    assert_eq!(
        restored.homogeneous_controls(),
        spline.homogeneous_controls()
    );
    Ok(())
}

/// The low bit chooses degree two or three. Read degree plus two centered
/// byte pairs and reuse the input prefix for weights. Short inputs return
/// `None`. Require exact polynomial and positive-weight spans, returning
/// the positive-weight source for further checks. For homogeneous controls
/// the bytes give numerators directly and interior weights range from −3
/// through 3. Allow errors for that family, including poles at a span end.
pub(crate) fn check_splines(data: &[u8]) -> Option<NurbsCurve2> {
    let degree = 2 + usize::from(data.first()? & 1);
    let count = degree + 2;
    let coordinates = data.get(1..1 + 2 * count)?;
    Some(
        evaluate_under(PredicatePolicy::STRICT, || {
            let controls = coordinates
                .as_chunks::<2>()
                .0
                .iter()
                .map(|pair| {
                    Point2::new(
                        Real::from(i32::from(pair[0]) - 128),
                        Real::from(i32::from(pair[1]) - 128),
                    )
                })
                .collect::<Vec<_>>();
            let mut knots = vec![Real::zero(); degree + 1];
            knots.push(Real::one());
            knots.extend(std::iter::repeat_n(Real::from(2), degree + 1));
            let polynomial =
                PolynomialSplineCurve2::try_new(degree, controls.clone(), knots.clone())
                    .expect("clamped polynomial spline");
            check_fragments(Curve2::try_from(polynomial).unwrap()).unwrap();

            let weights = data[..count]
                .iter()
                .map(|byte| Real::from(i32::from(byte % 7) + 1))
                .collect();
            let authored = NurbsCurve2::try_new(degree, controls.clone(), weights, knots.clone())
                .expect("positive weights");
            check_fragments(Curve2::try_from(authored.clone()).unwrap()).unwrap();
            check_refinement(&authored).unwrap();

            let homogeneous = controls
                .iter()
                .enumerate()
                .map(|(index, point)| {
                    let weight = if index == 0 || index + 1 == count {
                        Real::one()
                    } else {
                        Real::from(i32::from(data[index] % 7) - 3)
                    };
                    HomogeneousControl2::new(point.x().clone(), point.y().clone(), weight)
                })
                .collect();
            if let Ok(spline) = NurbsCurve2::from_homogeneous_controls(
                degree,
                homogeneous,
                knots,
                SplinePeriodicity2::NonPeriodic,
            ) {
                let _ = check_fragments(Curve2::try_from(spline.clone()).unwrap());
                let _ = check_refinement(&spline);
            }
            authored
        })
        .certified()
        .expect("strict spline operations must be certified"),
    )
}
