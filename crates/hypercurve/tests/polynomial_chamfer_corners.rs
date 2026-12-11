//! Exact chord setbacks retain selected implicit supports and their point evidence.

#[cfg(feature = "svg")]
#[path = "support/svg_replay.rs"]
mod svg_replay;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Curve2, CurveCornerMode2, CurveCornerNoSolution2,
    CurveCornerSolutions2, CurveParameter2, CurveParameterRange2, CurvePath2, CurvePoint2,
    CurvePointRationalForm2, ExactCurveError, Point2, PolynomialCurveSet2, Real, Similarity2,
    UncertaintyReason,
};
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial};
use std::cmp::Ordering;

/// Build an exact rational setback or coordinate from an integer ratio.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Interpret integer rows as ascending y coefficients grouped by ascending x degree.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}
/// Evaluate a polynomial on the correlated coordinates of a point, retaining its field.
fn form(point: &CurvePoint2, numerator: BivariatePolynomial) -> CurvePointRationalForm2 {
    point.rational_form(numerator, polynomial(&[&[1]])).unwrap()
}
/// Compute squared chord length from exact coordinate differences in the selected fields.
fn distance_squared(first: &CurvePoint2, second: &CurvePoint2) -> CurvePointRationalForm2 {
    let dx = form(first, polynomial(&[&[], &[1]]))
        .subtract(&form(second, polynomial(&[&[], &[1]])))
        .unwrap();
    let dy = form(first, polynomial(&[&[0, 1]]))
        .subtract(&form(second, polynomial(&[&[0, 1]])))
        .unwrap();
    dx.multiply(&dx)
        .unwrap()
        .add(&dy.multiply(&dy).unwrap())
        .unwrap()
}
/// Attach a horizontal outgoing line to the upper branch of y² = 1 + x³ at a rational or selected cubic endpoint.
fn source(algebraic: bool) -> CurvePath2 {
    let equation = polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]);
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 0.into()],
            second: [(-1).into(), 1.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    let set =
        PolynomialCurveSet2::from_topology(topology, AlgebraicFiberRootIsolationConfig::default())
            .unwrap();
    let end: CurveParameter2 = if algebraic {
        BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                BezierParameterPolynomial::try_new_power_basis(vec![
                    q(3, 4),
                    0.into(),
                    0.into(),
                    1.into(),
                ])
                .unwrap(),
                BezierParameterInterval::try_new((-1).into(), q(-1, 2)).unwrap(),
            )
            .unwrap(),
        )
        .into()
    } else {
        Real::zero().into()
    };
    let branch = set.curves()[1]
        .restrict_source(CurveParameterRange2::try_new(Real::from(-1).into(), end).unwrap())
        .unwrap();
    let line = Curve2::try_line(
        branch.end(),
        Point2::new(1.into(), if algebraic { q(1, 2) } else { 1.into() }).into(),
    )
    .unwrap();
    CurvePath2::try_new(vec![branch, line]).unwrap()
}
/// Require the trim-only corner edit to yield exactly one path for the two chord setbacks.
fn unique(source: &CurvePath2, first: Real, second: Real) -> CurvePath2 {
    match source
        .chamfer_vertex_by_setbacks(1, first, second, CurveCornerMode2::TrimOnly)
        .unwrap()
    {
        CurveCornerSolutions2::Unique(result) => result,
        other => panic!("one finite chord-setback solution expected: {other:?}"),
    }
}
/// Check traversal, original support, both setbacks, cut incidence and connectivity of the three retained pieces.
fn verify(source: &CurvePath2, result: &CurvePath2, reversed: bool, setback: &Real) {
    assert_eq!(result.curves().len(), 3);
    let index = if reversed { 2 } else { 0 };
    let original = &source.curves()[if reversed { 1 } else { 0 }];
    let retained = &result.curves()[index];
    assert_eq!(
        original.polynomial_branch().unwrap().topology().equation(),
        retained.polynomial_branch().unwrap().topology().equation()
    );
    let corner = if reversed {
        original.start()
    } else {
        original.end()
    };
    let cut = if reversed {
        retained.start()
    } else {
        retained.end()
    };
    assert_eq!(
        distance_squared(&cut, &corner)
            .compare_to_real(&(setback * setback))
            .unwrap(),
        Ordering::Equal
    );
    let parameter = if reversed {
        retained.parameter_endpoints().0
    } else {
        retained.parameter_endpoints().1
    };
    assert_eq!(
        parameter
            .compare(original.parameter_domain().start())
            .unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        parameter
            .compare(original.parameter_domain().end())
            .unwrap(),
        Ordering::Less
    );
    assert!(
        original
            .point_at(parameter)
            .unwrap()
            .coincides_with(&cut)
            .unwrap()
    );
    assert_eq!(result.curves()[1].family(), hypercurve::CurveFamily2::Line);
    let line_cut = if reversed {
        result.curves()[0].end()
    } else {
        result.curves()[2].start()
    };
    assert_eq!(
        distance_squared(&line_cut, &corner)
            .compare_to_real(&(setback * setback))
            .unwrap(),
        Ordering::Equal
    );
    for pair in result.curves().windows(2) {
        assert!(pair[0].end().coincides_with(&pair[1].start()).unwrap());
    }
    assert!(result.start().coincides_with(&source.start()).unwrap());
    assert!(result.end().coincides_with(&source.end()).unwrap());
}

/// Check both source corner types under reversal and a rotated, scaled translation.
#[test]
fn polynomial_chamfer_retains_algebraic_cuts_through_reversal_and_similarity() {
    let transform = Similarity2::try_from_real_affine(
        0.into(),
        (-2).into(),
        2.into(),
        0.into(),
        1.into(),
        3.into(),
    )
    .unwrap();
    for algebraic in [false, true] {
        for moved in [false, true] {
            let original = source(algebraic);
            let original = if moved {
                original.transform_similarity(&transform).unwrap()
            } else {
                original
            };
            for reversed in [false, true] {
                let original = if reversed {
                    original.reversed().unwrap()
                } else {
                    original.clone()
                };
                let setback = if moved { q(1, 32) } else { q(1, 64) };
                let result = unique(&original, setback.clone(), setback.clone());
                verify(&original, &result, reversed, &setback);
                if !moved {
                    let cut = if reversed {
                        result.curves()[2].start()
                    } else {
                        result.curves()[0].end()
                    };
                    assert_eq!(
                        form(&cut, polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]))
                            .compare_to_real(&Real::zero())
                            .unwrap(),
                        Ordering::Equal
                    );
                }
            }
        }
    }
}

/// Distinguish a one-sided zero setback, two zero setbacks, an out-of-domain cut, negative input and unsupported extension.
#[test]
fn polynomial_chamfer_preserves_zero_invalid_empty_and_extension_outcomes() {
    let original = source(true);
    let result = unique(&original, 0.into(), q(1, 64));
    assert!(
        result.curves()[0]
            .end()
            .coincides_with(&original.curves()[0].end())
            .unwrap()
    );
    assert_eq!(
        original
            .chamfer_vertex_by_setbacks(1, 0.into(), 0.into(), CurveCornerMode2::TrimOnly)
            .unwrap()
            .no_solution_reason(),
        Some(CurveCornerNoSolution2::ZeroDesignValue)
    );
    assert_eq!(
        original
            .chamfer_vertex_by_setbacks(1, 4.into(), q(1, 64), CurveCornerMode2::TrimOnly)
            .unwrap()
            .no_solution_reason(),
        Some(CurveCornerNoSolution2::OutsideTrimDomain)
    );
    assert!(matches!(
        original.chamfer_vertex_by_setbacks(1, (-1).into(), q(1, 64), CurveCornerMode2::TrimOnly),
        Err(ExactCurveError::Invalid { .. })
    ));
    assert!(
        matches!(original.chamfer_vertex_by_setbacks(1, q(1, 64), q(1, 64), CurveCornerMode2::TrimOrExtend), Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::Unsupported)
    );
}

/// Check the reimported source and trimmed path together, including the implicit cut relation.
#[cfg(feature = "svg")]
#[test]
fn polynomial_chamfer_replays_in_a_fresh_process_and_reuses_selected_cuts() {
    use hypercurve::{CurveRegion2, SvgGeometry2, export_svg_document, import_svg_document};
    /// Optional saved fixture path for diagnostic replay outside the parent harness.
    const INPUT: &str = "HYPERCURVE_POLYNOMIAL_CHAMFER_REPLAY";
    /// Verify the geometric relations and deterministic re-export of this saved document.
    fn replay(text: &str) {
        let geometry = import_svg_document(text).unwrap();
        verify(&geometry.paths()[0], &geometry.paths()[1], false, &q(1, 64));
        let cut = geometry.paths()[1].curves()[0].end();
        assert_eq!(
            form(&cut, polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]))
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(export_svg_document(&geometry).unwrap(), text);
    }
    if let Some(path) = std::env::var_os(INPUT) {
        replay(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "polynomial_chamfer_replays_in_a_fresh_process_and_reuses_selected_cuts",
        || {
            let original = source(true);
            let result = unique(&original, q(1, 64), q(1, 64));
            let text = export_svg_document(&SvgGeometry2::new(
                CurveRegion2::empty(),
                vec![],
                vec![original, result],
            ))
            .unwrap();
            replay(&text);
            text
        },
        replay,
    );
}

/// Isolate three distinct setback solutions on a cubic graph and check each against its defining circle.
#[test]
fn polynomial_chamfer_enumerates_multiple_finite_cuts() {
    // y=8x(2x+1)(x+1) leaves and re-enters the radius-3/4 disk.
    let equation = polynomial(&[&[0, 1], &[-8], &[-24], &[-16]]);
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 0.into()],
            second: [(-2).into(), 2.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    let set =
        PolynomialCurveSet2::from_topology(topology, AlgebraicFiberRootIsolationConfig::default())
            .unwrap();
    assert_eq!(set.curves().len(), 1);
    let branch = set.curves()[0].clone();
    let corner = branch.end();
    let path = CurvePath2::try_new(vec![
        branch,
        Curve2::try_line(corner.clone(), Point2::from_values(1, 0).into()).unwrap(),
    ])
    .unwrap();
    let solutions = path
        .chamfer_vertex_by_setbacks(1, q(3, 4), q(1, 64), CurveCornerMode2::TrimOnly)
        .unwrap();
    assert_eq!(solutions.candidate_count(), 3);
    let mut counts = [0; 3];
    for candidate in solutions.solutions() {
        let point = candidate.curves()[0].end();
        assert_eq!(
            form(&point, equation.clone())
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            distance_squared(&point, &corner)
                .compare_to_real(&q(9, 16))
                .unwrap(),
            Ordering::Equal
        );
        let x = form(&point, polynomial(&[&[], &[1]]));
        for (index, (lower, upper)) in [
            (q(-3, 4), q(-1, 2)),
            (q(-1, 2), q(-1, 4)),
            (q(-1, 4), Real::zero()),
        ]
        .into_iter()
        .enumerate()
        {
            if x.compare_to_real(&lower).unwrap() == Ordering::Greater
                && x.compare_to_real(&upper).unwrap() == Ordering::Less
            {
                counts[index] += 1;
            }
        }
    }
    assert_eq!(counts, [1, 1, 1]);
}

/// Recut the first edit and check support, setback and forward progress along its generated chord.
#[test]
fn polynomial_chamfer_consumes_its_generated_chord_in_a_second_edit() {
    let first = unique(&source(true), q(1, 64), q(1, 64));
    let corner = first.curves()[0].end();
    let second = unique(&first, q(1, 512), q(1, 512));
    assert_eq!(second.curves().len(), 4);
    for pair in second.curves().windows(2) {
        assert!(pair[0].end().coincides_with(&pair[1].start()).unwrap());
    }
    assert!(
        second.curves()[0]
            .start()
            .coincides_with(&first.curves()[0].start())
            .unwrap()
    );
    assert!(
        second.curves()[3]
            .end()
            .coincides_with(&first.curves()[2].end())
            .unwrap()
    );
    let retained = &second.curves()[0];
    let cut = retained.end();
    assert_eq!(
        form(&cut, polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]))
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        distance_squared(&cut, &corner)
            .compare_to_real(&(&q(1, 512) * &q(1, 512)))
            .unwrap(),
        Ordering::Equal
    );
    assert!(
        first.curves()[0]
            .point_at(retained.parameter_endpoints().1)
            .unwrap()
            .coincides_with(&cut)
            .unwrap()
    );
    let generated_cut = second.curves()[1].end();
    let chord = &first.curves()[1];
    let x = polynomial(&[&[], &[1]]);
    let y = polynomial(&[&[0, 1]]);
    let dx = form(&chord.end(), x.clone())
        .subtract(&form(&chord.start(), x.clone()))
        .unwrap();
    let dy = form(&chord.end(), y.clone())
        .subtract(&form(&chord.start(), y.clone()))
        .unwrap();
    let vx = form(&generated_cut, x.clone())
        .subtract(&form(&chord.start(), x))
        .unwrap();
    let vy = form(&generated_cut, y.clone())
        .subtract(&form(&chord.start(), y))
        .unwrap();
    assert_eq!(
        dx.multiply(&vy)
            .unwrap()
            .subtract(&dy.multiply(&vx).unwrap())
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        distance_squared(&generated_cut, &corner)
            .compare_to_real(&(&q(1, 512) * &q(1, 512)))
            .unwrap(),
        Ordering::Equal
    );
    let progress = dx
        .multiply(&vx)
        .unwrap()
        .add(&dy.multiply(&vy).unwrap())
        .unwrap();
    assert_eq!(
        progress.compare_to_real(&Real::zero()).unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        progress
            .compare(&distance_squared(&chord.start(), &chord.end()))
            .unwrap(),
        Ordering::Less
    );
}

/// Check the algebraic corner and its cut as endpoints of a separately serialized line.
#[cfg(feature = "svg")]
#[test]
fn polynomial_chamfer_cut_points_replay_in_a_fresh_process() {
    use hypercurve::{CurveRegion2, SvgGeometry2, export_svg_document, import_svg_document};
    /// Optional saved fixture path for diagnostic replay outside the parent harness.
    const INPUT: &str = "HYPERCURVE_POLYNOMIAL_CHAMFER_POINT_REPLAY";
    /// Verify the geometric relations and deterministic re-export of this saved document.
    fn replay(text: &str) {
        let geometry = import_svg_document(text).unwrap();
        let line = &geometry.paths()[0].curves()[0];
        let center = line.start();
        let cut = line.end();
        assert_eq!(
            form(&center, polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]))
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            form(&center, polynomial(&[&[0, 1]]))
                .compare_to_real(&q(1, 2))
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            form(&center, polynomial(&[&[], &[1]]))
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Less
        );
        assert_eq!(
            form(&cut, polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]))
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            distance_squared(&cut, &center)
                .compare_to_real(&q(1, 4096))
                .unwrap(),
            Ordering::Equal
        );
        let original = source(true);
        let parameter = form(&cut, polynomial(&[&[], &[1]])).parameter().unwrap();
        assert_eq!(
            parameter
                .compare(original.curves()[0].parameter_domain().start())
                .unwrap(),
            Ordering::Greater
        );
        assert_eq!(
            parameter
                .compare(original.curves()[0].parameter_domain().end())
                .unwrap(),
            Ordering::Less
        );
        assert!(
            original.curves()[0]
                .point_at(&parameter)
                .unwrap()
                .coincides_with(&cut)
                .unwrap()
        );
        assert_eq!(export_svg_document(&geometry).unwrap(), text);
    }
    if let Some(path) = std::env::var_os(INPUT) {
        replay(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "polynomial_chamfer_cut_points_replay_in_a_fresh_process",
        || {
            let original = source(true);
            let result = unique(&original, q(1, 64), q(1, 64));
            let chord =
                Curve2::try_line(original.curves()[0].end(), result.curves()[0].end()).unwrap();
            let text = export_svg_document(&SvgGeometry2::new(
                CurveRegion2::empty(),
                vec![],
                vec![CurvePath2::try_new(vec![chord]).unwrap()],
            ))
            .unwrap();
            replay(&text);
            text
        },
        replay,
    );
}

/// Check the shared vertical tangent against an independently rebuilt lower branch under both traversals and reflection.
#[test]
fn generated_polynomial_trim_reuses_independent_slab_incidence() {
    let edited = unique(&source(true), q(1, 64), q(1, 64));
    let upper = &edited.curves()[0];
    let selected = upper.polynomial_branch().unwrap();
    let independent = PolynomialCurveSet2::from_topology(
        selected.topology().clone(),
        selected.evaluation_config(),
    )
    .unwrap();
    let lower = &independent.curves()[0];
    assert!(!selected.shares_source(lower.polynomial_branch().unwrap()));
    let reflection = Similarity2::try_from_real_affine(
        0.into(),
        2.into(),
        2.into(),
        0.into(),
        3.into(),
        1.into(),
    )
    .unwrap();
    for reflected in [false, true] {
        for reverse_upper in [false, true] {
            for reverse_lower in [false, true] {
                let mut upper = upper.clone();
                let mut lower = lower.clone();
                let mut expected = CurvePoint2::from(Point2::from_values(-1, 0));
                if reflected {
                    upper = upper.transform_similarity(&reflection).unwrap();
                    lower = lower.transform_similarity(&reflection).unwrap();
                    expected = hypercurve::CurvePointDefinition2::Similarity {
                        source: expected,
                        transform: reflection.clone(),
                    }
                    .into_point()
                    .unwrap();
                }
                if reverse_upper {
                    upper = upper.reversed().unwrap();
                }
                if reverse_lower {
                    lower = lower.reversed().unwrap();
                }
                for swapped in [false, true] {
                    let (a, b) = if swapped {
                        (&lower, &upper)
                    } else {
                        (&upper, &lower)
                    };
                    let topology = a.intersection_topology(b).unwrap();
                    let result = topology.result();
                    assert!(result.is_complete() && result.overlaps().is_empty());
                    assert_eq!(result.contacts().len(), 1);
                    assert_eq!((topology.first().len(), topology.second().len()), (1, 1));
                    let contact = &result.contacts()[0];
                    assert!(contact.point().coincides_with(&expected).unwrap());
                    // F_y=0 but F_x=-3 at (-1,0): one smooth vertical
                    // tangent on the original support, not a singular node.
                    assert_eq!(
                        contact.tangent_cross_sign(),
                        Some(hyperreal::RealSign::Zero)
                    );
                    assert!(!contact.is_certified_transverse());
                    for (curve, location) in [(a, contact.first()), (b, contact.second())] {
                        assert!(
                            curve
                                .point_at(&location.parameter().unwrap())
                                .unwrap()
                                .coincides_with(contact.point())
                                .unwrap()
                        );
                    }
                }
            }
        }
    }
}

/// Read back the isolated trimmed span and verify its endpoints on the original directed branch.
#[cfg(feature = "svg")]
#[test]
fn trimmed_polynomial_svg_replays_without_an_untrimmed_viewport() {
    use hypercurve::{CurveRegion2, SvgGeometry2, export_svg_document, import_svg_document};
    /// Optional saved fixture path for diagnostic replay outside the parent harness.
    const INPUT: &str = "HYPERCURVE_TRIMMED_POLYNOMIAL_SVG_REPLAY";
    /// Verify the geometric relations and deterministic re-export of this saved document.
    fn replay(text: &str) {
        let geometry = import_svg_document(text).unwrap();
        let curve = &geometry.paths()[0].curves()[0];
        assert!(curve.polynomial_branch().is_some());
        let original = source(true);
        let branch = &original.curves()[0];
        assert!(curve.start().coincides_with(&branch.start()).unwrap());
        assert_eq!(
            distance_squared(&curve.end(), &branch.end())
                .compare_to_real(&q(1, 4096))
                .unwrap(),
            Ordering::Equal
        );
        let cut = curve.parameter_endpoints().1;
        assert_eq!(
            cut.compare(branch.parameter_domain().start()).unwrap(),
            Ordering::Greater
        );
        assert_eq!(
            cut.compare(branch.parameter_domain().end()).unwrap(),
            Ordering::Less
        );
        assert!(
            branch
                .point_at(cut)
                .unwrap()
                .coincides_with(&curve.end())
                .unwrap()
        );
        assert_eq!(
            form(&curve.end(), polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]))
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(export_svg_document(&geometry).unwrap(), text);
    }
    if let Some(path) = std::env::var_os(INPUT) {
        replay(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "trimmed_polynomial_svg_replays_without_an_untrimmed_viewport",
        || {
            let chamfer = unique(&source(true), q(1, 64), q(1, 64));
            let path = CurvePath2::try_new(vec![chamfer.curves()[0].clone()]).unwrap();
            let text = export_svg_document(&SvgGeometry2::new(
                CurveRegion2::empty(),
                vec![],
                vec![path],
            ))
            .unwrap();
            replay(&text);
            text
        },
        replay,
    );
}

/// Chamfer an implicit line after the guarded rational similarity
/// (x,y) ↦ (1 + 2x, 3 − 2y). Half a world unit cuts at source x = 3/4.
/// The resulting branch must retain the original denominator for further use.
#[test]
fn polynomial_chamfer_reuses_a_guarded_rational_similarity() {
    let topology = decompose_bivariate_curve(
        &polynomial(&[&[0, 1]]),
        &BivariateCurveDomain {
            first: [0.into(), 1.into()],
            second: [(-1).into(), 1.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    let source =
        PolynomialCurveSet2::from_topology(topology, AlgebraicFiberRootIsolationConfig::default())
            .unwrap();
    let map = hypercurve::RationalMap2::new(
        [
            polynomial(&[&[1], &[3], &[2]]),
            polynomial(&[&[3, -2], &[3, -2]]),
        ],
        polynomial(&[&[1], &[1]]),
    );
    let mapped = source.curves()[0].rational_image(&map).unwrap();
    let line = Curve2::try_line(mapped.end(), Point2::new(3.into(), 5.into()).into()).unwrap();
    let path = CurvePath2::try_new(vec![mapped.clone(), line]).unwrap();
    let cut = unique(&path, q(1, 2), q(1, 2));
    let [before, chord, after] = cut.curves() else {
        panic!("two trimmed supports and their connecting chord")
    };
    assert_eq!(
        before.polynomial_branch().unwrap().rational_maps(),
        std::slice::from_ref(&map)
    );
    assert_eq!(
        before
            .parameter_endpoints()
            .1
            .compare(&q(3, 4).into())
            .unwrap(),
        Ordering::Equal
    );
    let a: CurvePoint2 = Point2::new(q(5, 2), 3.into()).into();
    let b: CurvePoint2 = Point2::new(3.into(), q(7, 2)).into();
    assert!(
        mapped
            .point_at(before.parameter_endpoints().1)
            .unwrap()
            .coincides_with(&a)
            .unwrap()
    );
    assert!(before.end().coincides_with(&a).unwrap());
    assert!(chord.start().coincides_with(&a).unwrap());
    assert!(chord.end().coincides_with(&b).unwrap());
    assert!(after.start().coincides_with(&b).unwrap());
}
