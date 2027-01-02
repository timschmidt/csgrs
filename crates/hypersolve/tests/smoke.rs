//! Integration witnesses for sketch lowering, candidate replay and solver diagnostics.
//! Fixtures compare source-constraint handles, exact residuals and replay statuses through
//! the public API. Numerical solver fixtures also inspect their reported proposal backend.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
#[path = "support/sketch_comparison.rs"]
mod sketch_comparison;
include!("support/hidden_positive.rs");

use fixture_order::real_order;

use hyperreal::{Rational, Real, SymbolicDependencyMask};
use hypersolve::jacobian::{symbolic_jacobian, symbolic_jacobian_with_analysis};
use hypersolve::{
    ActiveSetAffineRegenerationStatus, BatchCandidateStatus, BatchPredicateScheduleConfig,
    BatchPredicateScheduleError, CandidateCertificationConfig, CandidateResidualBall,
    CertifiedCandidateStatus, Constraint, ConstraintKind, ConvergenceReason, DenseLinearBackend,
    DirectAffineSystemStatus, DomainCheckKind, DomainCheckStatus, DraggedParameterWeight,
    ExactAffineRankStatus, ExactBranchStatus, Expr, ExprDegree, FailedConstraintRemovalStatus,
    FailedConstraintStatus, IntervalBoxCertificationPackage, IntervalBoxCertificationStatus,
    LinearAdapterKind, LinearAdapterPrecision, LinearBackend, MultivariateQuadraticKrawczykStatus,
    Problem, ProposalEngineKind, RootIsolationStatus, RootMultiplicityStatus, SketchArcEndpoint,
    SketchArcLengthSweep, SketchArcPointSweep, SketchArcTangencyBranch, SketchCircleTangencyBranch,
    SketchConstraintKind, SketchConstructionCertificateStatus, SketchDegeneracyKind,
    SketchDegeneracyStatus, SketchEntityDomain, SketchEntityDomainKind, SketchEntityDomainStatus,
    SketchEntityHandle, SketchEntityKind, SketchFailedConstraintStatus, SketchGeneratedRowStatus,
    SketchLineEndpoint, SketchParameterDomain, SketchParameterDomainKind,
    SketchParameterDomainStatus, SketchResidualFormKind, SketchResidualFormRole,
    SketchResidualFormsStatus, SketchResidualStrategy, SketchRoundTripMetadata,
    SketchRoundTripRole, SketchSolveProblem, SketchTangentOrientation, SketchUnitToleranceStatus,
    SketchWorkplaneFrameStatus, SolverBlock, SolverBlockRowKind, SolverConfig, SolverPoint2,
    SolverState, SparseLinearSystem, SparseResidualBatchStatus, SparseResidualTerm, SymbolId,
    VariableBall, analyze_exact_affine_rank, apply_equality_substitution_classes,
    apply_ordered_substitutions, audit_sketch_unit_tolerances, certify_affine_interval_candidate,
    certify_affine_krawczyk_box, certify_candidate, certify_candidate_batch,
    certify_candidate_domains, certify_candidate_with_config,
    certify_candidate_with_residual_balls, certify_direct_univariate_quadratic_roots,
    certify_interval_box_candidate, certify_multivariate_quadratic_interval_candidate,
    certify_multivariate_quadratic_krawczyk_box, certify_quadratic_interval_candidate,
    certify_sketch_construction, certify_univariate_quadratic_alpha,
    certify_univariate_quadratic_krawczyk_box, context_from_problem, diagnose_failed_constraints,
    diagnose_failed_constraints_from_certification, diagnose_sketch_failed_constraints,
    eliminate_affine_rows_with_substitution_classes,
    enumerate_direct_univariate_quadratic_branches, equality_substitution_classes,
    evaluate_residuals, facts_depend_on_symbol, find_equality_substitutions,
    isolate_univariate_polynomial_roots, lift_sketch_point2_to_workplane3,
    point_coincidence_equations, preflight_sketch_degeneracies, preflight_sketch_entity_domains,
    preflight_sketch_parameter_domains, project_sketch_point3_to_workplane2,
    regenerate_active_set_affine_candidate, replay_sketch_compatibility_fixture,
    replay_sparse_linear_residual_batch, report_lossy_adapter_only_candidate, run_proposal,
    schedule_candidate_batch_predicates, search_failed_constraint_minimal_removals,
    search_failed_constraint_pair_removals, search_failed_constraint_set_removals,
    search_failed_constraint_single_removals, sketch_angle_builders, sketch_compatibility_fixtures,
    sketch_distance_builders, sketch_incidence_builders, sketch_objective_builders,
    sketch_orientation_builders, sketch_range_builders, sketch_symmetry_builders,
    sketch_tangency_builders, sketch_workplane_frame, solve_direct_affine_equalities,
    solve_direct_affine_system, solve_direct_univariate_quadratic_equalities,
    squared_distance_equation, tangent_nonnegative_dot_constraint, tangent_parallel_equation,
    validate_equality_substitutions,
};

/// Embed an integer fixture coordinate or coefficient as an exact rational scalar.
fn real(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Import the exact binary value of a finite floating-point solver setting.
fn edge_real(value: f64) -> Real {
    Real::try_from(value).unwrap()
}

/// Match each retained form to the corresponding row across the entire sketch.
/// Diagnostics and proposals must never shift a later proof's solver index.
/// Extraction can reuse lowering internally, so the fixtures still need their
/// own geometric expectations for the expressions and candidate verdicts.
#[track_caller]
fn lower_and_check_forms(sketch: &SketchSolveProblem) -> hypersolve::SketchLoweringReport {
    use SketchGeneratedRowStatus as Row;
    use SketchResidualFormsStatus as Status;

    let lowered = sketch.lower_to_problem();
    let mut remaining = lowered.rows.as_slice();
    let mut next_index = 0;
    for source in sketch.constraints() {
        let report = sketch.residual_forms_for_constraint(source.handle);
        assert_eq!(report.constraint, source.handle);
        let count = remaining
            .iter()
            .take_while(|row| row.constraint == source.handle)
            .count();
        assert_ne!(count, 0, "missing source rows for {}", source.name);
        let (rows, rest) = remaining.split_at(count);
        remaining = rest;
        match report.status {
            Status::Generated => {
                assert!(report.diagnostics.is_empty());
                let mut rows = rows.iter();
                for form in report.forms {
                    let Some(expected) = sketch_comparison::comparison(form.kind) else {
                        assert_eq!(form.role, SketchResidualFormRole::ProposalOnly);
                        assert!(form.strategy.is_none());
                        continue;
                    };
                    assert_eq!(form.role, SketchResidualFormRole::ExactProof);
                    assert!(form.strategy.is_some());
                    let row = rows.next().expect("proof without a source row");
                    assert_eq!(row.status, Row::Generated);
                    assert_eq!(row.strategy, form.strategy);
                    assert_eq!(row.residual_index, Some(next_index));
                    let solver = &lowered.problem.constraints[next_index];
                    assert_eq!(solver.name, row.name);
                    assert_eq!(solver.active, source.active);
                    let weight = match &source.kind {
                        SketchConstraintKind::StayNearParameter { weight, .. } => weight,
                        _ => &Real::one(),
                    };
                    assert_eq!(&solver.weight, weight);
                    assert_eq!(solver.kind, expected, "{:?}", form.kind);
                    assert_eq!(solver.residual, form.residual, "{:?}", form.kind);
                    next_index += 1;
                }
                assert!(rows.next().is_none(), "extra row for {}", source.name);
            }
            Status::ReferenceOnly => {
                assert!(report.forms.is_empty() && report.diagnostics.is_empty());
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].status, Row::ReferenceOnly);
                assert!(rows[0].residual_index.is_none());
            }
            Status::InvalidInputs | Status::UnresolvedExactBound => {
                assert!(report.forms.is_empty());
                assert_eq!(report.diagnostics, rows);
                for row in rows {
                    assert!(row.residual_index.is_none());
                    match report.status {
                        Status::UnresolvedExactBound => {
                            assert_eq!(row.status, Row::UnresolvedExactBound)
                        }
                        _ => assert!(matches!(
                            row.status,
                            Row::MissingEntity(_)
                                | Row::WrongEntityKind { .. }
                                | Row::MissingParameter(_)
                                | Row::InvalidExactBound
                        )),
                    }
                }
            }
            Status::MissingConstraint(handle) => panic!("lost source {handle:?}"),
        }
    }
    assert!(remaining.is_empty());
    assert_eq!(next_index, lowered.problem.constraints.len());
    lowered
}

/// Reference constraints skip handle lookup. An unresolved ratio also consumes
/// no solver index, while an inactive soft objective occupies a slot skipped
/// during replay. The upper bound must still report its original solver index.
#[test]
fn sketch_diagnostics_and_inactive_rows_preserve_replay_indices() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(1), real(2));
    let b = sketch.add_point2d("b", real(1), real(4));
    let line = sketch.add_line_segment2("line", a, b);
    let parameter = sketch.add_parameter("t", real(3));
    sketch.add_vertical("vertical", line);
    sketch.add_constraint(
        "reference",
        SketchConstraintKind::Vertical {
            line: SketchEntityHandle(999),
        },
        true,
        true,
    );
    sketch.add_length_ratio_lines2("ratio", line, line, hidden_positive(), real(1));
    sketch.add_constraint(
        "inactive",
        SketchConstraintKind::StayNearParameter {
            parameter,
            target: real(0),
            weight: real(7),
        },
        false,
        false,
    );
    sketch.add_parameter_range("limit", parameter, None, Some(real(2)));

    let lowered = lower_and_check_forms(&sketch);
    assert_eq!(lowered.rows.len(), 5);
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::UnresolvedExactBound
    );
    assert_eq!(lowered.problem.constraints.len(), 3);
    let replay = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert_eq!(replay.rows.len(), 2);
    assert_eq!(replay.rows[0].constraint_index, 0);
    assert_eq!(replay.rows[0].signed_residual, Some(real(0)));
    assert_eq!(replay.rows[1].constraint_index, 2);
    assert_eq!(replay.rows[1].signed_residual, Some(real(1)));
    assert!(matches!(
        replay.rows[1].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// A 3–4–5 triangle satisfies the distance, horizontal and circle rows. Its last two
/// vertices share x but differ by −4 in the ordered y coincidence residual.
#[test]
fn sketch_problem_lowers_semantic_constraints_to_exact_replay_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(3), real(4));
    let c = sketch.add_point2d("c", real(3), real(0));
    let distance = sketch.add_distance("five", real(5));
    let line = sketch.add_line_segment2("base", a, c);
    let circle = sketch.add_circle2("circle", a, distance);

    let coincidence = sketch.add_points_coincident("c equals b", c, b);
    let length = sketch.add_point_point_distance("a b length", a, b, distance);
    let horizontal = sketch.add_horizontal("base horizontal", line);
    let incidence = sketch.add_point_on_circle("b on circle", b, circle);

    let report = lower_and_check_forms(&sketch);

    assert!(report.all_generated());
    assert_eq!(report.problem.variables.len(), 7);
    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(
        report
            .rows
            .iter()
            .map(|row| row.constraint)
            .collect::<Vec<_>>(),
        vec![
            coincidence,
            coincidence,
            length,
            horizontal,
            incidence,
            incidence
        ]
    );
    assert_eq!(
        report.rows[2].strategy,
        Some(SketchResidualStrategy::SquaredDistance)
    );
    assert_eq!(
        report.rows[4].strategy,
        Some(SketchResidualStrategy::SquaredIncidence)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert_eq!(certification.certified_satisfied_rows, 5);
    assert_eq!(certification.rows[1].signed_residual, Some(real(-4)));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedViolation {
            sign: hyperreal::RealSign::Negative,
            ..
        }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
}

/// A reference dimension, a missing point and a distance used as a line each produce
/// their own report row without adding any executable constraints.
#[test]
fn sketch_lowering_reports_bad_handles_and_reference_rows() {
    let mut sketch = SketchSolveProblem::new();
    let point = sketch.add_point2d("p", real(0), real(0));
    let distance = sketch.add_distance("d", real(1));
    sketch.add_constraint(
        "reference distance",
        SketchConstraintKind::PointPointDistance {
            a: point,
            b: point,
            distance,
        },
        true,
        true,
    );
    sketch.add_points_coincident("missing point", point, SketchEntityHandle(999));
    sketch.add_horizontal("wrong entity", distance);

    let report = lower_and_check_forms(&sketch);

    assert_eq!(report.problem.constraints.len(), 0);
    assert_eq!(report.rows.len(), 3);
    assert_eq!(
        report.rows[0].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );
    assert_eq!(
        report.rows[1].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert!(matches!(
        report.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind { .. }
    ));
}

/// A workplane, planar cubic, circular arc and normal retain their entity kinds and
/// parameters before any driving constraint has requested a residual.
#[test]
fn sketch_retains_extended_solvespace_entity_carriers_without_forcing_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point2d("p0", real(0), real(0));
    let p1 = sketch.add_point2d("p1", real(1), real(0));
    let p2 = sketch.add_point2d("p2", real(2), real(1));
    let p3 = sketch.add_point2d("p3", real(3), real(1));
    let radius = sketch.add_distance("radius", real(1));
    let cubic = sketch.add_cubic2("cubic", p0, p1, p2, p3);
    let arc = sketch.add_arc_of_circle2("arc", p0, p1, p2, radius);
    let normal2 = sketch.add_normal2d("direction", real(1), real(0));

    assert!(matches!(
        &sketch.entities()[workplane.0 as usize].kind,
        SketchEntityKind::Workplane(_)
    ));
    assert!(matches!(
        &sketch.entities()[cubic.0 as usize].kind,
        SketchEntityKind::Cubic2(_)
    ));
    assert!(matches!(
        &sketch.entities()[arc.0 as usize].kind,
        SketchEntityKind::ArcOfCircle2(_)
    ));
    assert!(matches!(
        &sketch.entities()[normal2.0 as usize].kind,
        SketchEntityKind::Normal2D(_)
    ));

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.variables.len(), sketch.parameters().len());
    assert_eq!(lowered.problem.constraints.len(), 0);
    assert!(lowered.rows.is_empty());
}

/// Follow each builder handle through lowering and exact replay on a radius-five
/// horizontal segment with its far endpoint on the circle.
#[test]
fn sketch_family_builders_report_strategy_and_lower_to_matching_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(5), real(0));
    let distance = sketch.add_distance("five", real(5));
    let line = sketch.add_line_segment2("line", a, b);
    let circle = sketch.add_circle2("circle", a, distance);

    let coincident = sketch_incidence_builders::points_coincident(&mut sketch, "same", a, a);
    let length =
        sketch_distance_builders::point_point_distance(&mut sketch, "length", a, b, distance);
    let horizontal = sketch_orientation_builders::horizontal(&mut sketch, "horizontal", line);
    let incidence = sketch_incidence_builders::point_on_circle(&mut sketch, "on circle", b, circle);

    assert_eq!(
        coincident.family,
        hypersolve::SketchConstraintFamily::Incidence
    );
    assert_eq!(length.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        horizontal.family,
        hypersolve::SketchConstraintFamily::Orientation
    );
    assert_eq!(incidence.strategy, SketchResidualStrategy::SquaredIncidence);

    let lowered = lower_and_check_forms(&sketch);

    assert!(lowered.all_generated());
    assert_eq!(
        lowered
            .rows
            .iter()
            .map(|row| row.constraint)
            .collect::<Vec<_>>(),
        vec![
            coincident.handle,
            coincident.handle,
            length.handle,
            horizontal.handle,
            incidence.handle,
            incidence.handle,
        ]
    );
    assert_eq!(
        lowered.rows[2].strategy,
        Some(SketchResidualStrategy::SquaredDistance)
    );
    assert_eq!(
        lowered.rows[3].strategy,
        Some(SketchResidualStrategy::CoordinateEquality)
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert!(certification.all_satisfied());
}

/// A 3–4–5 displacement satisfies both forms at +5. At −5 the squared proof still
/// vanishes while the signed square-root proposal evaluates to ten.
#[test]
fn sketch_distance_constraints_retain_exact_and_proposal_residual_forms() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(3), real(4));
    let distance = sketch.add_distance("five", real(5));
    let length =
        sketch_distance_builders::point_point_distance(&mut sketch, "length", a, b, distance);

    let forms = sketch.residual_forms_for_constraint(length.handle);

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::SquaredDistancePolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0].strategy,
        Some(SketchResidualStrategy::SquaredDistance)
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::TrueDistanceProposal
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ProposalOnly);
    assert_eq!(forms.forms[1].strategy, None);

    let lowered = lower_and_check_forms(&sketch);
    let mut context = context_from_problem(&lowered.problem);
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
    assert_eq!(
        forms.forms[1]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
    let target = lowered
        .problem
        .variables
        .iter()
        .find(|v| v.name == "five.value")
        .unwrap();
    context.bind(target.symbol, real(-5));
    assert!(certify_candidate(&lowered.problem.analyze(), &context).all_satisfied());
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(0)
    );
    assert_eq!(
        forms.forms[1]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(10)
    );
}

/// Check both signed proposals at their retained positions for a point three units above a horizontal line.
#[test]
fn sketch_point_line_distance_constraints_retain_signed_distance_forms() {
    let mut sketch = SketchSolveProblem::new();
    let start = sketch.add_point2d("start", real(0), real(0));
    let end = sketch.add_point2d("end", real(5), real(0));
    let above = sketch.add_point2d("above", real(2), real(3));
    let line = sketch.add_line_segment2("line", start, end);
    let distance = sketch.add_distance("distance", real(3));
    let relation = sketch_distance_builders::point_line_distance2(
        &mut sketch,
        "point line distance",
        above,
        line,
        distance,
    );

    let forms = sketch.residual_forms_for_constraint(relation.handle);

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 5);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::SquaredPointLineDistancePolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0].strategy,
        Some(SketchResidualStrategy::SquaredPointLineDistance)
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::PointLineSignedDistancePositiveProposal
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ProposalOnly);
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::PointLineSignedDistanceNegativeProposal
    );
    assert_eq!(forms.forms[2].role, SketchResidualFormRole::ProposalOnly);

    let context = context_from_problem(&lower_and_check_forms(&sketch).problem);
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
    assert_eq!(
        forms.forms[1]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(-30)
    );
    assert_eq!(
        forms.forms[2]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
}

/// At (3, 4) on a radius-five circle, both the squared equation and the radial proposal
/// vanish. The third form carries the nonnegative-radius obligation.
#[test]
fn sketch_point_on_circle_constraints_retain_exact_and_radial_forms() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let point = sketch.add_point2d("point", real(3), real(4));
    let radius = sketch.add_distance("radius", real(5));
    let circle = sketch.add_circle2("circle", center, radius);
    let relation =
        sketch_incidence_builders::point_on_circle(&mut sketch, "point on circle", point, circle);

    let forms = sketch.residual_forms_for_constraint(relation.handle);

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::SquaredCircleIncidencePolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0].strategy,
        Some(SketchResidualStrategy::SquaredIncidence)
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::CircleRadialDistanceProposal
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ProposalOnly);
    assert_eq!(forms.forms[1].strategy, None);

    let context = context_from_problem(&lower_and_check_forms(&sketch).problem);
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
    assert_eq!(
        forms.forms[1]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
    let guard = &forms.forms[2];
    assert_eq!(guard.kind, SketchResidualFormKind::NonnegativeCircleRadius);
    assert_eq!(guard.role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        guard.residual.eval_real(context.bindings()).unwrap(),
        real(5)
    );
}

/// A unit vertical displacement gives determinant −6 against direction
/// (6, 3). Check the squared-length guard and the wrong line type as well.
#[test]
fn sketch_point_on_line_replays_unnormalized_collinearity_rows() {
    let mut sketch = SketchSolveProblem::new();
    let start = sketch.add_point2d("start", real(1), real(2));
    let end = sketch.add_point2d("end", real(7), real(5));
    let line = sketch.add_line_segment2("line", start, end);
    let point = sketch.add_point2d("point", real(5), real(4));
    let off_line = sketch.add_point2d("off line", real(5), real(5));
    let distance = sketch.add_distance("not a line", real(3));
    let valid =
        sketch_incidence_builders::point_on_line2(&mut sketch, "point on line", point, line);
    sketch.add_point_on_line2("off line", off_line, line);
    let wrong = sketch.add_point_on_line2("wrong line kind", point, distance);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Incidence);
    assert_eq!(valid.strategy, SketchResidualStrategy::PointLineIncidence);

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(lowered.rows.len(), 5);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::PointLineIncidence)
    );
    assert_eq!(
        lowered.rows[4].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: distance,
            expected: "2D line segment",
        }
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(certification.rows[2].signed_residual, Some(real(-6)));
    assert_eq!(certification.rows[3].signed_residual, Some(real(-45)));
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::PointLineIncidencePolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0].strategy,
        Some(SketchResidualStrategy::PointLineIncidence)
    );

    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::PositiveDirectionLengthSquared
    );
    assert_eq!(
        forms.forms[1].strategy,
        Some(SketchResidualStrategy::PointLineIncidence)
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[1].residual,
        lowered.problem.constraints[1].residual
    );
    assert_eq!(
        lowered.problem.constraints[1].kind,
        hypersolve::ConstraintKind::GreaterThan
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Equally spaced collinear controls put the planar cubic at (3, 0) at parameter ½.
/// Each Bernstein coordinate contributes a separate exact incidence equation.
#[test]
fn sketch_point_on_cubic_constraints_retain_exact_bernstein_rows() {
    let mut sketch = SketchSolveProblem::new();
    let p0 = sketch.add_point2d("p0", real(0), real(0));
    let p1 = sketch.add_point2d("p1", real(2), real(0));
    let p2 = sketch.add_point2d("p2", real(4), real(0));
    let p3 = sketch.add_point2d("p3", real(6), real(0));
    let cubic = sketch.add_cubic2("cubic", p0, p1, p2, p3);
    let point = sketch.add_point2d("point", real(3), real(0));
    let parameter = sketch.add_parameter(
        "t",
        Real::new(Rational::fraction(1, 2).expect("nonzero denominator")),
    );
    sketch.add_parameter_domain(
        parameter,
        SketchParameterDomain::Bounded {
            lower: Some(real(0)),
            upper: Some(real(1)),
        },
    );
    let relation = sketch_incidence_builders::point_on_cubic2(
        &mut sketch,
        "point on cubic",
        point,
        cubic,
        parameter,
    );

    let lowered = lower_and_check_forms(&sketch);
    let forms = sketch.residual_forms_for_constraint(relation.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(
        relation.family,
        hypersolve::SketchConstraintFamily::Incidence
    );
    assert_eq!(
        relation.strategy,
        SketchResidualStrategy::CubicBezierIncidence
    );
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 2);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::CubicBezierIncidence)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 2);
    assert!(forms.forms.iter().all(|form| {
        form.kind == SketchResidualFormKind::CubicBezierIncidencePolynomial
            && form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::CubicBezierIncidence)
    }));
    for form in &forms.forms {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
}

/// In a translated XY frame, query height drops out of incidence with a planar cubic.
/// A unit y displacement violates the second coordinate and a point cannot serve as a cubic.
#[test]
fn sketch_projected_point_on_cubic_replays_workplane_and_bernstein_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point2d("p0", real(0), real(0));
    let p1 = sketch.add_point2d("p1", real(2), real(0));
    let p2 = sketch.add_point2d("p2", real(4), real(0));
    let p3 = sketch.add_point2d("p3", real(6), real(0));
    let cubic = sketch.add_cubic2("cubic", p0, p1, p2, p3);
    let point = sketch.add_point3d("point", real(4), real(2), real(99));
    let off_curve = sketch.add_point3d("off curve", real(4), real(3), real(99));
    let parameter = sketch.add_parameter(
        "t",
        Real::new(Rational::fraction(1, 2).expect("nonzero denominator")),
    );
    let valid = sketch_incidence_builders::projected_point_on_cubic3(
        &mut sketch,
        "projected point on cubic",
        workplane,
        point,
        cubic,
        parameter,
    );
    sketch.add_projected_point_on_cubic3(
        "off projected cubic",
        workplane,
        off_curve,
        cubic,
        parameter,
    );
    let wrong = sketch.add_projected_point_on_cubic3(
        "wrong projected cubic",
        workplane,
        point,
        point,
        parameter,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Incidence);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedCubicBezierIncidence
    );

    let lowered = lower_and_check_forms(&sketch);
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 7);
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: point,
            expected: "2D cubic Bezier",
        }
    );
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..3].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ProjectedCubicBezierIncidence)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(
        certification.rows[..3]
            .iter()
            .all(|row| { matches!(row.status, CertifiedCandidateStatus::CertifiedZero { .. }) })
    );
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert!(forms.forms[1..].iter().all(|form| {
        form.kind == SketchResidualFormKind::ProjectedCubicBezierIncidencePolynomial
            && form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::ProjectedCubicBezierIncidence)
    }));
    for form in &forms.forms {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Different control heights project to a straight cubic in the XY frame. Check both
/// midpoint coordinates, the displaced query and the invalid spatial cubic handle.
#[test]
fn sketch_projected_point_on_cubic_curve3_replays_projected_control_net_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point3d("p0", real(1), real(2), real(3));
    let p1 = sketch.add_point3d("p1", real(3), real(2), real(9));
    let p2 = sketch.add_point3d("p2", real(5), real(2), real(-4));
    let p3 = sketch.add_point3d("p3", real(7), real(2), real(11));
    let cubic = sketch.add_cubic3("cubic3", p0, p1, p2, p3);
    let point = sketch.add_point3d("point", real(4), real(2), real(99));
    let off_curve = sketch.add_point3d("off curve", real(4), real(3), real(99));
    let parameter = sketch.add_parameter(
        "t",
        Real::new(Rational::fraction(1, 2).expect("nonzero denominator")),
    );
    let valid = sketch_incidence_builders::projected_point_on_cubic_curve3(
        &mut sketch,
        "projected point on 3D cubic",
        workplane,
        point,
        cubic,
        parameter,
    );
    sketch.add_projected_point_on_cubic_curve3(
        "off projected 3D cubic",
        workplane,
        off_curve,
        cubic,
        parameter,
    );
    let wrong = sketch.add_projected_point_on_cubic_curve3(
        "wrong projected 3D cubic",
        workplane,
        point,
        point,
        parameter,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Incidence);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedCubicCurveIncidence
    );

    let lowered = lower_and_check_forms(&sketch);
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 7);
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: point,
            expected: "3D cubic Bezier",
        }
    );
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..3].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveIncidence)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(
        certification.rows[..3]
            .iter()
            .all(|row| matches!(row.status, CertifiedCandidateStatus::CertifiedZero { .. }))
    );
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert!(forms.forms[1..].iter().all(|form| {
        form.kind == SketchResidualFormKind::ProjectedCubicCurveIncidencePolynomial
            && form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveIncidence)
    }));
    for form in &forms.forms {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// At the last cubic control the velocity is (3, 3). The line from that control in
/// direction (1, 1) has tangent dot product six. Reversing it violates the orientation row.
#[test]
fn sketch_cubic_line_tangent_lowers_exact_derivative_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let p0 = sketch.add_point2d("p0", real(0), real(0));
    let p1 = sketch.add_point2d("p1", real(1), real(1));
    let p2 = sketch.add_point2d("p2", real(2), real(2));
    let p3 = sketch.add_point2d("p3", real(3), real(3));
    let cubic = sketch.add_cubic2("cubic", p0, p1, p2, p3);
    let parameter = sketch.add_parameter("t", real(1));
    let tangent_end = sketch.add_point2d("tangent end", real(4), real(4));
    let tangent = sketch.add_line_segment2("tangent", p3, tangent_end);
    let opposite_end = sketch.add_point2d("opposite end", real(2), real(2));
    let opposite = sketch.add_line_segment2("opposite", p3, opposite_end);
    let valid = sketch_tangency_builders::cubic_line_tangent2(
        &mut sketch,
        "cubic tangent",
        cubic,
        parameter,
        tangent,
        SketchLineEndpoint::Start,
    );
    sketch.add_cubic_line_tangent2(
        "opposite cubic tangent",
        cubic,
        parameter,
        opposite,
        SketchLineEndpoint::Start,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(valid.strategy, SketchResidualStrategy::CubicLineTangent);

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 8);
    assert_eq!(lowered.rows.len(), 8);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::CubicLineTangent)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[7].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::CubicLineTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::CubicLineTangentCrossProductPredicate
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::CubicLineTangentDotProductPredicate
    );
    for form in &forms.forms[..3] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[3]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(6)
    );
}

/// The spatial line projects onto the midpoint of a planar cubic with velocity (6, 0).
/// Reversing the line preserves the projected incidence and reverses the tangent sign.
#[test]
fn sketch_projected_cubic_line_tangent_replays_workplane_endpoint_and_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point2d("p0", real(0), real(0));
    let p1 = sketch.add_point2d("p1", real(2), real(0));
    let p2 = sketch.add_point2d("p2", real(4), real(0));
    let p3 = sketch.add_point2d("p3", real(6), real(0));
    let cubic = sketch.add_cubic2("cubic", p0, p1, p2, p3);
    let parameter = sketch.add_parameter(
        "t",
        Real::new(Rational::fraction(1, 2).expect("nonzero denominator")),
    );
    let line_start = sketch.add_point3d("line start", real(4), real(2), real(99));
    let line_end = sketch.add_point3d("line end", real(10), real(2), real(-7));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let reversed_end = sketch.add_point3d("reversed end", real(-2), real(2), real(8));
    let reversed = sketch.add_line_segment3("reversed", line_start, reversed_end);
    let valid = sketch_tangency_builders::projected_cubic_line_tangent3(
        &mut sketch,
        "projected cubic line tangent",
        workplane,
        cubic,
        parameter,
        line,
        SketchLineEndpoint::Start,
    );
    sketch.add_projected_cubic_line_tangent3(
        "reversed projected cubic line tangent",
        workplane,
        cubic,
        parameter,
        reversed,
        SketchLineEndpoint::Start,
    );
    let wrong = sketch.add_projected_cubic_line_tangent3(
        "wrong projected cubic line tangent kind",
        workplane,
        cubic,
        parameter,
        p3,
        SketchLineEndpoint::Start,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedCubicLineTangent
    );

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 10);
    assert_eq!(lowered.rows.len(), 11);
    assert!(lowered.rows[..10].iter().all(|row| {
        (row.strategy == Some(SketchResidualStrategy::ProjectedCubicLineTangent)
            || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p3,
            expected: "3D line segment",
        }
    );
    assert!(certification.rows[..5].iter().all(|row| matches!(
        row.status,
        CertifiedCandidateStatus::CertifiedZero { .. }
            | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    )));
    assert!(matches!(
        certification.rows[9].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 5);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCubicLineTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ProjectedCubicLineTangentCrossProductPredicate
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedCubicLineTangentDotProductPredicate
    );
    assert!(forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && (form.strategy == Some(SketchResidualStrategy::ProjectedCubicLineTangent)
                || form.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
    }));
    for form in &forms.forms[..4] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[4]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(36)
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Vary the heights of all four spatial controls. Their projected cubic has midpoint
/// velocity (6, 0) and tangent dot product 36 with the projected line.
#[test]
fn sketch_projected_cubic_curve_line_tangent_replays_projected_control_net_and_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point3d("p0", real(1), real(2), real(3));
    let p1 = sketch.add_point3d("p1", real(3), real(2), real(7));
    let p2 = sketch.add_point3d("p2", real(5), real(2), real(-5));
    let p3 = sketch.add_point3d("p3", real(7), real(2), real(11));
    let cubic = sketch.add_cubic3("cubic3", p0, p1, p2, p3);
    let parameter = sketch.add_parameter(
        "t",
        Real::new(Rational::fraction(1, 2).expect("nonzero denominator")),
    );
    let line_start = sketch.add_point3d("line start", real(4), real(2), real(99));
    let line_end = sketch.add_point3d("line end", real(10), real(2), real(-7));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let reversed_end = sketch.add_point3d("reversed end", real(-2), real(2), real(8));
    let reversed = sketch.add_line_segment3("reversed", line_start, reversed_end);
    let wrong_cubic = sketch.add_cubic2("wrong cubic2", p0, p1, p2, p3);
    let valid = sketch_tangency_builders::projected_cubic_curve_line_tangent3(
        &mut sketch,
        "projected 3D cubic line tangent",
        workplane,
        cubic,
        parameter,
        line,
        SketchLineEndpoint::Start,
    );
    sketch.add_projected_cubic_curve_line_tangent3(
        "reversed projected 3D cubic line tangent",
        workplane,
        cubic,
        parameter,
        reversed,
        SketchLineEndpoint::Start,
    );
    let wrong = sketch.add_projected_cubic_curve_line_tangent3(
        "wrong projected 3D cubic line tangent kind",
        workplane,
        wrong_cubic,
        parameter,
        line,
        SketchLineEndpoint::Start,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedCubicCurveLineTangent
    );

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 10);
    assert_eq!(lowered.rows.len(), 11);
    assert!(lowered.rows[..10].iter().all(|row| {
        (row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveLineTangent)
            || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: wrong_cubic,
            expected: "3D cubic Bezier",
        }
    );
    assert!(certification.rows[..5].iter().all(|row| {
        matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
                | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
        )
    }));
    assert!(matches!(
        certification.rows[9].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 5);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCubicCurveLineTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ProjectedCubicCurveLineTangentCrossProductPredicate
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedCubicCurveLineTangentDotProductPredicate
    );
    assert!(forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && (form.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveLineTangent)
                || form.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
    }));
    for form in &forms.forms[..4] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }

    assert_eq!(
        forms.forms[4]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(36)
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// The projected endpoint velocities are (3, 0) and (6, 0), giving positive dot product
/// 18. Reversing the second projected velocity violates the orientation inequality.
#[test]
fn sketch_projected_cubic_curve_cubic_curve_tangent_replays_projected_control_nets_and_branch_rows()
{
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a0 = sketch.add_point3d("a0", real(1), real(2), real(3));
    let a1 = sketch.add_point3d("a1", real(2), real(2), real(7));
    let a2 = sketch.add_point3d("a2", real(3), real(2), real(-5));
    let a3 = sketch.add_point3d("a3", real(4), real(2), real(11));
    let first = sketch.add_cubic3("first cubic3", a0, a1, a2, a3);
    let b0 = sketch.add_point3d("b0", real(4), real(2), real(-9));
    let b1 = sketch.add_point3d("b1", real(6), real(2), real(13));
    let b2 = sketch.add_point3d("b2", real(8), real(2), real(-15));
    let b3 = sketch.add_point3d("b3", real(10), real(2), real(17));
    let second = sketch.add_cubic3("second cubic3", b0, b1, b2, b3);
    let r0 = sketch.add_point3d("r0", real(4), real(2), real(19));
    let r1 = sketch.add_point3d("r1", real(2), real(2), real(-21));
    let r2 = sketch.add_point3d("r2", real(0), real(2), real(23));
    let r3 = sketch.add_point3d("r3", real(-2), real(2), real(-25));
    let reversed = sketch.add_cubic3("reversed cubic3", r0, r1, r2, r3);
    let wrong_second = sketch.add_cubic2("wrong cubic2", b0, b1, b2, b3);
    let first_t = sketch.add_parameter("first t", real(1));
    let second_t = sketch.add_parameter("second t", real(0));
    let valid = sketch_tangency_builders::projected_cubic_curve_cubic_curve_tangent3(
        &mut sketch,
        "projected 3D cubic/cubic tangent",
        workplane,
        first,
        first_t,
        second,
        second_t,
    );
    sketch.add_projected_cubic_curve_cubic_curve_tangent3(
        "reversed projected 3D cubic/cubic tangent",
        workplane,
        first,
        first_t,
        reversed,
        second_t,
    );
    let wrong = sketch.add_projected_cubic_curve_cubic_curve_tangent3(
        "wrong projected 3D cubic/cubic tangent kind",
        workplane,
        first,
        first_t,
        wrong_second,
        second_t,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent
    );

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 10);
    assert_eq!(lowered.rows.len(), 11);
    assert!(lowered.rows[..10].iter().all(|row| {
        (row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent)
            || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: wrong_second,
            expected: "3D cubic Bezier",
        }
    );
    assert!(certification.rows[..5].iter().all(|row| {
        matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
                | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
        )
    }));
    assert!(matches!(
        certification.rows[9].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 5);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveTangentPointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveTangentCrossProductPredicate
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveTangentDotProductPredicate
    );
    assert!(forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && (form.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent)
                || form.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
    }));
    for form in &forms.forms[..4] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }

    assert_eq!(
        forms.forms[4]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(18)
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// These projected straight cubics have matching endpoint position, velocity and zero
/// acceleration. Raising the second curve’s third control by one changes its y acceleration by six.
#[test]
fn sketch_projected_cubic_curve_cubic_curve_c2_replays_projected_second_derivative_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a0 = sketch.add_point3d("a0", real(1), real(2), real(3));
    let a1 = sketch.add_point3d("a1", real(2), real(2), real(7));
    let a2 = sketch.add_point3d("a2", real(3), real(2), real(-5));
    let a3 = sketch.add_point3d("a3", real(4), real(2), real(11));
    let first = sketch.add_cubic3("first cubic3", a0, a1, a2, a3);
    let b0 = sketch.add_point3d("b0", real(4), real(2), real(-9));
    let b1 = sketch.add_point3d("b1", real(5), real(2), real(13));
    let b2 = sketch.add_point3d("b2", real(6), real(2), real(-15));
    let b3 = sketch.add_point3d("b3", real(7), real(2), real(17));
    let second = sketch.add_cubic3("second cubic3", b0, b1, b2, b3);
    let v0 = sketch.add_point3d("v0", real(4), real(2), real(19));
    let v1 = sketch.add_point3d("v1", real(5), real(2), real(-21));
    let v2 = sketch.add_point3d("v2", real(6), real(3), real(23));
    let v3 = sketch.add_point3d("v3", real(7), real(2), real(-25));
    let second_derivative_miss = sketch.add_cubic3("second derivative miss", v0, v1, v2, v3);
    let wrong_second = sketch.add_cubic2("wrong cubic2", b0, b1, b2, b3);
    let first_t = sketch.add_parameter("first t", real(1));
    let second_t = sketch.add_parameter("second t", real(0));
    let valid = sketch_tangency_builders::projected_cubic_curve_cubic_curve_c2_continuity3(
        &mut sketch,
        "projected 3D cubic/cubic c2",
        workplane,
        first,
        first_t,
        second,
        second_t,
    );
    sketch.add_projected_cubic_curve_cubic_curve_c2_continuity3(
        "projected 3D cubic/cubic second derivative miss",
        workplane,
        first,
        first_t,
        second_derivative_miss,
        second_t,
    );
    let wrong = sketch.add_projected_cubic_curve_cubic_curve_c2_continuity3(
        "wrong projected 3D cubic/cubic c2 kind",
        workplane,
        first,
        first_t,
        wrong_second,
        second_t,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity
    );

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 14);
    assert_eq!(lowered.rows.len(), 15);
    assert!(lowered.rows[..14].iter().all(|row| {
        (row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity)
            || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: wrong_second,
            expected: "3D cubic Bezier",
        }
    );
    assert!(
        certification.rows[..7]
            .iter()
            .all(|row| { matches!(row.status, CertifiedCandidateStatus::CertifiedZero { .. }) })
    );
    assert!(matches!(
        certification.rows[13].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveC2PointPolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveC2FirstDerivativePolynomial
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveC2SecondDerivativePolynomial
    );
    assert!(forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && (form.strategy
                == Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity)
                || form.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
    }));
    for form in &forms.forms {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Both projected jets have velocity (3, 6) and acceleration (0, 6). Their curvature
/// numerators are both 18. Moving one control preserves the tangent but changes curvature.
#[test]
fn sketch_projected_cubic_curve_cubic_curve_g2_replays_projected_curvature_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a0 = sketch.add_point3d("a0", real(1), real(2), real(3));
    let a1 = sketch.add_point3d("a1", real(2), real(2), real(7));
    let a2 = sketch.add_point3d("a2", real(3), real(3), real(-5));
    let a3 = sketch.add_point3d("a3", real(4), real(5), real(11));
    let first = sketch.add_cubic3("first cubic3", a0, a1, a2, a3);
    let b0 = sketch.add_point3d("b0", real(4), real(5), real(-9));
    let b1 = sketch.add_point3d("b1", real(5), real(7), real(13));
    let b2 = sketch.add_point3d("b2", real(6), real(10), real(-15));
    let b3 = sketch.add_point3d("b3", real(7), real(14), real(17));
    let second = sketch.add_cubic3("second cubic3", b0, b1, b2, b3);
    let v0 = sketch.add_point3d("v0", real(4), real(5), real(19));
    let v1 = sketch.add_point3d("v1", real(5), real(7), real(-21));
    let v2 = sketch.add_point3d("v2", real(6), real(11), real(23));
    let v3 = sketch.add_point3d("v3", real(7), real(14), real(-25));
    let curvature_miss = sketch.add_cubic3("curvature miss", v0, v1, v2, v3);
    let wrong_second = sketch.add_cubic2("wrong cubic2", b0, b1, b2, b3);
    let first_t = sketch.add_parameter("first t", real(1));
    let second_t = sketch.add_parameter("second t", real(0));
    let valid = sketch_tangency_builders::projected_cubic_curve_cubic_curve_g2_continuity3(
        &mut sketch,
        "projected 3D cubic/cubic g2",
        workplane,
        first,
        first_t,
        second,
        second_t,
    );
    sketch.add_projected_cubic_curve_cubic_curve_g2_continuity3(
        "projected 3D cubic/cubic curvature miss",
        workplane,
        first,
        first_t,
        curvature_miss,
        second_t,
    );
    let wrong = sketch.add_projected_cubic_curve_cubic_curve_g2_continuity3(
        "wrong projected 3D cubic/cubic g2 kind",
        workplane,
        first,
        first_t,
        wrong_second,
        second_t,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity
    );

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 14);
    assert_eq!(lowered.rows.len(), 15);
    assert!(lowered.rows[..14].iter().all(|row| {
        (row.strategy == Some(SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity)
            || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: wrong_second,
            expected: "3D cubic Bezier",
        }
    );
    assert!(certification.rows[..7].iter().all(|row| {
        matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
                | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
        )
    }));
    assert!(matches!(
        certification.rows[12].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2PointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2TangentCrossProductPredicate
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2CurvatureMagnitudePolynomial
    );
    assert_eq!(
        forms.forms[6].kind,
        SketchResidualFormKind::ProjectedCubicCurveCubicCurveG2CurvatureSignPredicate
    );
    for form in [
        &forms.forms[0],
        &forms.forms[1],
        &forms.forms[2],
        &forms.forms[3],
        &forms.forms[5],
    ] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[4]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(45)
    );
    assert_eq!(
        forms.forms[6]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(324)
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Two diagonal cubics meet with velocities (3, 3) at their selected parameters.
/// Reversing the second velocity preserves the common tangent line and violates orientation.
#[test]
fn sketch_cubic_cubic_tangent_lowers_exact_derivative_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a0 = sketch.add_point2d("a0", real(0), real(0));
    let a1 = sketch.add_point2d("a1", real(1), real(1));
    let a2 = sketch.add_point2d("a2", real(2), real(2));
    let join = sketch.add_point2d("join", real(3), real(3));
    let b1 = sketch.add_point2d("b1", real(4), real(4));
    let b2 = sketch.add_point2d("b2", real(5), real(5));
    let b3 = sketch.add_point2d("b3", real(6), real(6));
    let reverse1 = sketch.add_point2d("reverse1", real(2), real(2));
    let reverse2 = sketch.add_point2d("reverse2", real(1), real(1));
    let reverse3 = sketch.add_point2d("reverse3", real(0), real(0));
    let first = sketch.add_cubic2("first", a0, a1, a2, join);
    let second = sketch.add_cubic2("second", join, b1, b2, b3);
    let opposite = sketch.add_cubic2("opposite", join, reverse1, reverse2, reverse3);
    let t_end = sketch.add_parameter("t_end", real(1));
    let t_start = sketch.add_parameter("t_start", real(0));
    let valid = sketch_tangency_builders::cubic_cubic_tangent2(
        &mut sketch,
        "cubic cubic tangent",
        first,
        t_end,
        second,
        t_start,
    );
    sketch.add_cubic_cubic_tangent2("opposite cubic tangent", first, t_end, opposite, t_start);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(valid.strategy, SketchResidualStrategy::CubicCubicTangent);

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 8);
    assert_eq!(lowered.rows.len(), 8);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::CubicCubicTangent)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[7].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::CubicCubicTangentPointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::CubicCubicTangentCrossProductPredicate
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::CubicCubicTangentDotProductPredicate
    );
    for form in &forms.forms[..3] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[3]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(18)
    );
}

/// The initial radius (5, 0) and velocity (0, 6) give determinant 30.
/// Reversing the velocity violates the counterclockwise branch.
#[test]
fn sketch_arc_cubic_tangent_lowers_exact_derivative_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let p1 = sketch.add_point2d("p1", real(5), real(2));
    let p2 = sketch.add_point2d("p2", real(5), real(4));
    let p3 = sketch.add_point2d("p3", real(5), real(6));
    let bad_p1 = sketch.add_point2d("bad p1", real(5), real(-2));
    let bad_p2 = sketch.add_point2d("bad p2", real(5), real(-4));
    let bad_p3 = sketch.add_point2d("bad p3", real(5), real(-6));
    let cubic = sketch.add_cubic2("cubic", start, p1, p2, p3);
    let bad_cubic = sketch.add_cubic2("bad cubic", start, bad_p1, bad_p2, bad_p3);
    let t0 = sketch.add_parameter("t0", real(0));
    let valid = sketch_tangency_builders::arc_cubic_tangent2(
        &mut sketch,
        "arc cubic tangent",
        arc,
        SketchArcEndpoint::Start,
        cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_cubic_tangent2(
        "bad arc cubic tangent",
        arc,
        SketchArcEndpoint::Start,
        bad_cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(valid.strategy, SketchResidualStrategy::ArcCubicTangent);

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 12);
    assert_eq!(lowered.rows.len(), 12);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ArcCubicTangent)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    for row in &certification.rows[..4] {
        assert!(matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
        ));
    }
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[10].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 6);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::ArcCubicTangentEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ArcCubicTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ArcCubicTangentRadiusPerpendicularPolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ArcCubicTangentOrientationPredicate
    );
    for form in &forms.forms[..4] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[4]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(30)
    );
    assert_eq!(
        forms.forms[5]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(5)
    );
}

/// The projected cubic starts at the arc endpoint with planar velocity (0, 6).
/// Its oriented radial determinant is 30 despite the spatial control heights.
#[test]
fn sketch_projected_arc_cubic_curve_tangent_replays_projected_control_net_and_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let p0 = sketch.add_point3d("p0", real(6), real(2), real(3));
    let p1 = sketch.add_point3d("p1", real(6), real(4), real(7));
    let p2 = sketch.add_point3d("p2", real(6), real(6), real(-5));
    let p3 = sketch.add_point3d("p3", real(6), real(8), real(11));
    let cubic = sketch.add_cubic3("cubic3", p0, p1, p2, p3);
    let bad_p1 = sketch.add_point3d("bad p1", real(6), real(0), real(13));
    let bad_p2 = sketch.add_point3d("bad p2", real(6), real(-2), real(17));
    let bad_p3 = sketch.add_point3d("bad p3", real(6), real(-4), real(19));
    let bad_cubic = sketch.add_cubic3("bad cubic3", p0, bad_p1, bad_p2, bad_p3);
    let wrong_cubic = sketch.add_cubic2("wrong cubic2", start, p1, p2, p3);
    let t0 = sketch.add_parameter("t0", real(0));
    let valid = sketch_tangency_builders::projected_arc_cubic_curve_tangent3(
        &mut sketch,
        "projected arc cubic tangent",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_projected_arc_cubic_curve_tangent3(
        "bad projected arc cubic tangent",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        bad_cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );
    let wrong = sketch.add_projected_arc_cubic_curve_tangent3(
        "wrong projected arc cubic tangent kind",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        wrong_cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedArcCubicCurveTangent
    );

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 14);
    assert_eq!(lowered.rows.len(), 15);
    assert!(lowered.rows[..14].iter().all(|row| {
        (row.strategy == Some(SketchResidualStrategy::ProjectedArcCubicCurveTangent)
            || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: wrong_cubic,
            expected: "3D cubic Bezier",
        }
    );
    assert!(certification.rows[..7].iter().all(|row| {
        matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
                | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
        )
    }));
    assert!(matches!(
        certification.rows[12].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveTangentEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveTangentRadiusPerpendicularPolynomial
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveTangentOrientationPredicate
    );
    for form in &forms.forms[..5] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[5]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(30)
    );
    assert_eq!(
        forms.forms[6]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        real(5)
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// The projected cubic starts on the radius-five circle with velocity (0, 30).
/// Moving its third projected control one unit radially changes the contact
/// residual by 30. Supplying a planar cubic instead yields a kind diagnostic.
#[test]
fn sketch_projected_arc_cubic_curve_second_order_contact_replays_projected_circle_jet_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let p0 = sketch.add_point3d("p0", real(6), real(2), real(3));
    let p1 = sketch.add_point3d("p1", real(6), real(12), real(7));
    let p2 = sketch.add_point3d("p2", real(-24), real(22), real(-5));
    let p3 = sketch.add_point3d("p3", real(-54), real(32), real(11));
    let cubic = sketch.add_cubic3("cubic3", p0, p1, p2, p3);
    let bad_p2 = sketch.add_point3d("bad p2", real(-23), real(22), real(17));
    let bad_cubic = sketch.add_cubic3("bad cubic3", p0, p1, bad_p2, p3);
    let wrong_cubic = sketch.add_cubic2("wrong cubic2", start, p1, p2, p3);
    let t0 = sketch.add_parameter("t0", real(0));
    let valid = sketch_tangency_builders::projected_arc_cubic_curve_second_order_contact3(
        &mut sketch,
        "projected arc cubic second order contact",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_projected_arc_cubic_curve_second_order_contact3(
        "bad projected arc cubic second order contact",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        bad_cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );
    let wrong = sketch.add_projected_arc_cubic_curve_second_order_contact3(
        "wrong projected arc cubic second order contact kind",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        wrong_cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact
    );

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 16);
    assert_eq!(lowered.rows.len(), 17);
    assert!(lowered.rows[..16].iter().all(|row| {
        (row.strategy == Some(SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact)
            || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion))
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: wrong_cubic,
            expected: "3D cubic Bezier",
        }
    );
    assert!(certification.rows[..8].iter().all(|row| {
        matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
                | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
        )
    }));
    assert!(matches!(
        certification.rows[14].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(certification.certified_violation_rows, 1);
    assert_eq!(
        certification.certified_satisfied_rows,
        certification.rows.len() - 1
    );
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 8);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderRadiusPerpendicularPolynomial
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderOrientationPredicate
    );
    assert_eq!(
        forms.forms[6].kind,
        SketchResidualFormKind::ProjectedArcCubicCurveSecondOrderContactPolynomial
    );
    for form in &forms.forms[..5] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[6]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Both straight endpoint jets have velocity (3, 0). Raising the second curve’s
/// third control gives it nonzero curvature and violates the magnitude equation.
#[test]
fn sketch_cubic_cubic_g2_lowers_exact_curvature_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a0 = sketch.add_point2d("a0", real(0), real(0));
    let a1 = sketch.add_point2d("a1", real(1), real(0));
    let a2 = sketch.add_point2d("a2", real(2), real(0));
    let join = sketch.add_point2d("join", real(3), real(0));
    let b1 = sketch.add_point2d("b1", real(4), real(0));
    let b2 = sketch.add_point2d("b2", real(5), real(0));
    let b3 = sketch.add_point2d("b3", real(6), real(0));
    let bad_b2 = sketch.add_point2d("bad b2", real(5), real(1));
    let first = sketch.add_cubic2("first", a0, a1, a2, join);
    let second = sketch.add_cubic2("second", join, b1, b2, b3);
    let bad_second = sketch.add_cubic2("bad second", join, b1, bad_b2, b3);
    let t_end = sketch.add_parameter("t_end", real(1));
    let t_start = sketch.add_parameter("t_start", real(0));
    let valid = sketch_tangency_builders::cubic_cubic_g2_continuity2(
        &mut sketch,
        "cubic cubic g2",
        first,
        t_end,
        second,
        t_start,
    );
    sketch.add_cubic_cubic_g2_continuity2("bad cubic g2", first, t_end, bad_second, t_start);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::CubicCubicG2Continuity
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 12);
    assert_eq!(lowered.rows.len(), 12);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::CubicCubicG2Continuity)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    for row in &certification.rows[..6] {
        assert!(matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
                | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
        ));
    }
    assert!(matches!(
        certification.rows[10].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert_eq!(certification.certified_violation_rows, 1);
    assert_eq!(
        certification.certified_satisfied_rows,
        certification.rows.len() - 1
    );
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 6);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::CubicCubicG2PointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::CubicCubicG2TangentCrossProductPredicate
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::CubicCubicG2CurvatureMagnitudePolynomial
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::CubicCubicG2CurvatureSignPredicate
    );
    for form in [
        &forms.forms[0],
        &forms.forms[1],
        &forms.forms[2],
        &forms.forms[4],
        &forms.forms[5],
    ] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[3]
            .residual
            .eval_real(context.bindings())
            .unwrap()
            .structural_facts()
            .sign,
        Some(hyperreal::RealSign::Positive)
    );
}

/// At (5, 0), the cubic needs radial acceleration −180 to stay on the circle
/// through second order. The straight comparison cubic has the same tangent.
#[test]
fn sketch_arc_cubic_second_order_contact_lowers_exact_curvature_row() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let p1 = sketch.add_point2d("p1", real(5), real(10));
    let p2 = sketch.add_point2d("p2", real(-25), real(20));
    let p3 = sketch.add_point2d("p3", real(-55), real(30));
    let bad_p2 = sketch.add_point2d("bad p2", real(5), real(20));
    let bad_p3 = sketch.add_point2d("bad p3", real(5), real(30));
    let cubic = sketch.add_cubic2("cubic", start, p1, p2, p3);
    let bad_cubic = sketch.add_cubic2("bad cubic", start, p1, bad_p2, bad_p3);
    let t0 = sketch.add_parameter("t0", real(0));
    let valid = sketch_tangency_builders::arc_cubic_second_order_contact2(
        &mut sketch,
        "arc cubic second order",
        arc,
        SketchArcEndpoint::Start,
        cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_cubic_second_order_contact2(
        "tangent only",
        arc,
        SketchArcEndpoint::Start,
        bad_cubic,
        t0,
        SketchTangentOrientation::CounterClockwise,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ArcCubicSecondOrderContact
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 14);
    assert_eq!(lowered.rows.len(), 14);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ArcCubicSecondOrderContact)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    for row in &certification.rows[..4] {
        assert!(matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
        ));
    }
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[12].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert_eq!(certification.certified_violation_rows, 1);
    assert_eq!(
        certification.certified_satisfied_rows,
        certification.rows.len() - 1
    );
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::ArcCubicSecondOrderEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ArcCubicSecondOrderRadiusPerpendicularPolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ArcCubicSecondOrderOrientationPredicate
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ArcCubicSecondOrderContactPolynomial
    );
    for form in &forms.forms[..4] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[4]
            .residual
            .eval_real(context.bindings())
            .unwrap()
            .structural_facts()
            .sign,
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(
        forms.forms[5]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
}

/// The two radius-five circles touch at (5, 0) with opposite radii. Requesting
/// the other branch fails its sign row. A perpendicular radius has nonzero cross
/// product and zero dot product, violating both tangency guards.
#[test]
fn sketch_arc_arc_tangent_lowers_exact_radius_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let first_center = sketch.add_point2d("first center", real(0), real(0));
    let shared = sketch.add_point2d("shared", real(5), real(0));
    let first_end = sketch.add_point2d("first end", real(0), real(5));
    let first_radius = sketch.add_distance("first radius", real(5));
    let first =
        sketch.add_arc_of_circle2("first arc", first_center, shared, first_end, first_radius);
    let second_center = sketch.add_point2d("second center", real(10), real(0));
    let second_end = sketch.add_point2d("second end", real(10), real(5));
    let second_radius = sketch.add_distance("second radius", real(5));
    let second = sketch.add_arc_of_circle2(
        "second arc",
        second_center,
        shared,
        second_end,
        second_radius,
    );
    let skew_center = sketch.add_point2d("skew center", real(5), real(5));
    let skew_end = sketch.add_point2d("skew end", real(10), real(5));
    let skew = sketch.add_arc_of_circle2("skew arc", skew_center, shared, skew_end, second_radius);
    let valid = sketch_tangency_builders::arc_arc_tangent2(
        &mut sketch,
        "arc arc tangent",
        first,
        SketchArcEndpoint::Start,
        second,
        SketchArcEndpoint::Start,
        SketchArcTangencyBranch::OppositeRadiusDirection,
    );
    sketch.add_arc_arc_tangent2(
        "wrong branch",
        first,
        SketchArcEndpoint::Start,
        second,
        SketchArcEndpoint::Start,
        SketchArcTangencyBranch::SameRadiusDirection,
    );
    sketch.add_arc_arc_tangent2(
        "skew radius",
        first,
        SketchArcEndpoint::Start,
        skew,
        SketchArcEndpoint::Start,
        SketchArcTangencyBranch::OppositeRadiusDirection,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(valid.strategy, SketchResidualStrategy::ArcArcTangent);

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 24);
    assert_eq!(lowered.rows.len(), 24);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ArcArcTangent)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    for row in &certification.rows[..5] {
        assert!(matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
        ));
    }
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[13].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[20].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(certification.rows[21].status.is_certified_violation());
    assert_eq!(certification.certified_violation_rows, 3);
    assert_eq!(
        certification.certified_satisfied_rows,
        certification.rows.len() - 3
    );
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 8);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::ArcArcTangentEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ArcArcTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ArcArcTangentRadiusCrossProductPredicate
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ArcArcTangentRadiusBranchPredicate
    );
    for form in &forms.forms[..5] {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    assert_eq!(
        forms.forms[5]
            .residual
            .eval_real(context.bindings())
            .unwrap()
            .structural_facts()
            .sign,
        Some(hyperreal::RealSign::Positive)
    );
}

/// The cubics meet with equal velocities. Raising the second curve’s third
/// control by one leaves position and velocity fixed and adds six to its y acceleration.
#[test]
fn sketch_cubic_cubic_c2_lowers_exact_second_derivative_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a0 = sketch.add_point2d("a0", real(0), real(0));
    let a1 = sketch.add_point2d("a1", real(1), real(0));
    let a2 = sketch.add_point2d("a2", real(2), real(0));
    let join = sketch.add_point2d("join", real(3), real(0));
    let b1 = sketch.add_point2d("b1", real(4), real(0));
    let b2 = sketch.add_point2d("b2", real(5), real(0));
    let b3 = sketch.add_point2d("b3", real(6), real(0));
    let bad_b2 = sketch.add_point2d("bad b2", real(5), real(1));
    let first = sketch.add_cubic2("first", a0, a1, a2, join);
    let second = sketch.add_cubic2("second", join, b1, b2, b3);
    let bad_second = sketch.add_cubic2("bad second", join, b1, bad_b2, b3);
    let t_end = sketch.add_parameter("t_end", real(1));
    let t_start = sketch.add_parameter("t_start", real(0));
    let valid = sketch_tangency_builders::cubic_cubic_c2_continuity2(
        &mut sketch,
        "cubic c2",
        first,
        t_end,
        second,
        t_start,
    );
    sketch.add_cubic_cubic_c2_continuity2("bad cubic c2", first, t_end, bad_second, t_start);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::CubicCubicC2Continuity
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    let context = context_from_problem(&lowered.problem);

    assert_eq!(lowered.problem.constraints.len(), 12);
    assert_eq!(lowered.rows.len(), 12);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::CubicCubicC2Continuity)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    for row in &certification.rows[..6] {
        assert!(matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
        ));
    }
    assert!(matches!(
        certification.rows[11].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert_eq!(certification.certified_violation_rows, 1);
    assert_eq!(
        certification.certified_satisfied_rows,
        certification.rows.len() - 1
    );
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 6);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::CubicCubicC2PointPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::CubicCubicC2FirstDerivativePolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::CubicCubicC2SecondDerivativePolynomial
    );
    for form in &forms.forms {
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
}

/// Translation preserves the angle with cosine 3/5. Its squared-cosine equation
/// is a proof row, while its inverse-cosine difference is exposed as a proposal.
#[test]
fn sketch_equal_angle_constraints_retain_exact_and_proposal_residual_forms() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let x = sketch.add_point2d("x", real(5), real(0));
    let diagonal = sketch.add_point2d("diagonal", real(3), real(4));
    let other_origin = sketch.add_point2d("other origin", real(10), real(0));
    let other_x = sketch.add_point2d("other x", real(15), real(0));
    let other_diagonal = sketch.add_point2d("other diagonal", real(13), real(4));
    let line_x = sketch.add_line_segment2("x", origin, x);
    let line_diagonal = sketch.add_line_segment2("diagonal", origin, diagonal);
    let other_line_x = sketch.add_line_segment2("other x", other_origin, other_x);
    let other_line_diagonal =
        sketch.add_line_segment2("other diagonal", other_origin, other_diagonal);
    let angle = sketch_angle_builders::equal_angle_lines2(
        &mut sketch,
        "equal angle",
        line_x,
        line_diagonal,
        other_line_x,
        other_line_diagonal,
    );

    let forms = sketch.residual_forms_for_constraint(angle.handle);

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::SquaredCosineAnglePolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0].strategy,
        Some(SketchResidualStrategy::SquaredCosineAngleEquality)
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::TrueAngleProposal
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ProposalOnly);
    assert_eq!(forms.forms[1].strategy, None);

    let context = context_from_problem(&lower_and_check_forms(&sketch).problem);
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
}

/// The two left quarter turns have angle vectors (0, 16) and (0, 36).
/// Their determinant vanishes and their dot product selects the same branch.
#[test]
fn sketch_oriented_angle_constraints_retain_exact_branch_residual_forms() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let x = sketch.add_point2d("x", real(4), real(0));
    let y = sketch.add_point2d("y", real(0), real(4));
    let shifted_origin = sketch.add_point2d("shifted origin", real(10), real(2));
    let shifted_x = sketch.add_point2d("shifted x", real(16), real(2));
    let shifted_y = sketch.add_point2d("shifted y", real(10), real(8));
    let first_a = sketch.add_line_segment2("first a", origin, x);
    let first_b = sketch.add_line_segment2("first b", origin, y);
    let second_a = sketch.add_line_segment2("second a", shifted_origin, shifted_x);
    let second_b = sketch.add_line_segment2("second b", shifted_origin, shifted_y);
    let angle = sketch_angle_builders::equal_oriented_angle_lines2(
        &mut sketch,
        "oriented angle",
        first_a,
        first_b,
        second_a,
        second_b,
    );

    let forms = sketch.residual_forms_for_constraint(angle.handle);
    let context = context_from_problem(&lower_and_check_forms(&sketch).problem);

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::OrientedAngleVectorCollinearityPolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0].strategy,
        Some(SketchResidualStrategy::OrientedAngleEquality)
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::OrientedAngleSameBranchPredicate
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[1].strategy,
        Some(SketchResidualStrategy::OrientedAngleEquality)
    );
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
    let branch = forms.forms[1]
        .residual
        .eval_real(context.bindings())
        .unwrap();
    assert_eq!(
        branch.structural_facts().sign,
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(branch, real(576));
}

/// Directions (3, 4) and (6, 8) have zero cross product and dot product 50,
/// the two proof forms for same-direction tangency of the supplied segments.
#[test]
fn sketch_tangent_constraints_retain_exact_predicate_residual_forms() {
    let mut sketch = SketchSolveProblem::new();
    let candidate_start = sketch.add_point2d("candidate start", real(0), real(0));
    let candidate_end = sketch.add_point2d("candidate end", real(3), real(4));
    let target_start = sketch.add_point2d("target start", real(2), real(1));
    let target_end = sketch.add_point2d("target end", real(8), real(9));
    let candidate = sketch.add_line_segment2("candidate tangent", candidate_start, candidate_end);
    let target = sketch.add_line_segment2("target tangent", target_start, target_end);
    let tangent = sketch_tangency_builders::tangent_same_direction_lines2(
        &mut sketch,
        "same tangent",
        candidate,
        target,
    );

    let forms = sketch.residual_forms_for_constraint(tangent.handle);

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert!(forms.diagnostics.is_empty());
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::TangentCrossProductPredicate
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0].strategy,
        Some(SketchResidualStrategy::TangentSameDirection)
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::TangentDotProductPredicate
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[1].strategy,
        Some(SketchResidualStrategy::TangentSameDirection)
    );

    let context = context_from_problem(&lower_and_check_forms(&sketch).problem);
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );
    let dot = forms.forms[1]
        .residual
        .eval_real(context.bindings())
        .unwrap();
    assert_eq!(
        dot.structural_facts().sign,
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(dot, real(50));
}

/// Distinguish invalid entity types on single and multiple row constraints
/// and an absent constraint handle. Invalid typed inputs must leave diagnostics and no proof forms.
#[test]
fn sketch_residual_form_reports_reject_invalid_inputs_and_missing_handles() {
    let mut sketch = SketchSolveProblem::new();
    let point = sketch.add_point2d("point", real(0), real(0));
    let distance = sketch.add_distance("distance", real(1));
    let horizontal = sketch.add_horizontal("wrong carrier", distance);
    let bad = sketch_distance_builders::point_point_distance(
        &mut sketch,
        "bad",
        point,
        distance,
        distance,
    );
    let bad_angle = sketch_angle_builders::equal_angle_lines2(
        &mut sketch,
        "bad angle",
        point,
        point,
        point,
        point,
    );
    let bad_tangent = sketch_tangency_builders::tangent_same_direction_lines2(
        &mut sketch,
        "bad tangent",
        point,
        point,
    );

    let horizontal_forms = sketch.residual_forms_for_constraint(horizontal);
    assert_eq!(
        horizontal_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(horizontal_forms.forms.is_empty());
    assert_eq!(horizontal_forms.diagnostics.len(), 1);
    assert_eq!(
        horizontal_forms.diagnostics[0].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: distance,
            expected: "2D line segment",
        }
    );

    let bad_forms = sketch.residual_forms_for_constraint(bad.handle);
    assert_eq!(bad_forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert!(bad_forms.forms.is_empty());
    assert!(!bad_forms.diagnostics.is_empty());
    let bad_point_line =
        sketch.add_point_line_distance2("bad point line", point, distance, distance);
    let bad_point_line_forms = sketch.residual_forms_for_constraint(bad_point_line);
    assert_eq!(
        bad_point_line_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_point_line_forms.forms.is_empty());
    assert!(!bad_point_line_forms.diagnostics.is_empty());
    let bad_circle = sketch.add_point_on_circle("bad circle", point, distance);
    let bad_circle_forms = sketch.residual_forms_for_constraint(bad_circle);
    assert_eq!(
        bad_circle_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_circle_forms.forms.is_empty());
    assert!(!bad_circle_forms.diagnostics.is_empty());
    let t = sketch.add_parameter("t", real(0));
    let bad_cubic = sketch.add_point_on_cubic2("bad cubic", point, distance, t);
    let bad_cubic_forms = sketch.residual_forms_for_constraint(bad_cubic);
    assert_eq!(
        bad_cubic_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_cubic_forms.forms.is_empty());
    assert!(!bad_cubic_forms.diagnostics.is_empty());
    let bad_cubic_tangent = sketch.add_cubic_line_tangent2(
        "bad cubic tangent",
        distance,
        t,
        distance,
        SketchLineEndpoint::Start,
    );
    let bad_cubic_tangent_forms = sketch.residual_forms_for_constraint(bad_cubic_tangent);
    assert_eq!(
        bad_cubic_tangent_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_cubic_tangent_forms.forms.is_empty());
    assert!(!bad_cubic_tangent_forms.diagnostics.is_empty());
    let bad_cubic_cubic_tangent =
        sketch.add_cubic_cubic_tangent2("bad cubic cubic", distance, t, distance, t);
    let bad_cubic_cubic_tangent_forms =
        sketch.residual_forms_for_constraint(bad_cubic_cubic_tangent);
    assert_eq!(
        bad_cubic_cubic_tangent_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_cubic_cubic_tangent_forms.forms.is_empty());
    assert!(!bad_cubic_cubic_tangent_forms.diagnostics.is_empty());
    let bad_cubic_g2 = sketch.add_cubic_cubic_g2_continuity2("bad g2", distance, t, distance, t);
    let bad_cubic_g2_forms = sketch.residual_forms_for_constraint(bad_cubic_g2);
    assert_eq!(
        bad_cubic_g2_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_cubic_g2_forms.forms.is_empty());
    assert!(!bad_cubic_g2_forms.diagnostics.is_empty());
    let bad_arc_cubic_tangent = sketch.add_arc_cubic_tangent2(
        "bad arc cubic",
        distance,
        SketchArcEndpoint::Start,
        distance,
        t,
        SketchTangentOrientation::CounterClockwise,
    );
    let bad_arc_cubic_tangent_forms = sketch.residual_forms_for_constraint(bad_arc_cubic_tangent);
    assert_eq!(
        bad_arc_cubic_tangent_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_arc_cubic_tangent_forms.forms.is_empty());
    assert!(!bad_arc_cubic_tangent_forms.diagnostics.is_empty());
    let bad_arc_arc_tangent = sketch.add_arc_arc_tangent2(
        "bad arc arc",
        distance,
        SketchArcEndpoint::Start,
        distance,
        SketchArcEndpoint::Start,
        SketchArcTangencyBranch::SameRadiusDirection,
    );
    let bad_arc_arc_tangent_forms = sketch.residual_forms_for_constraint(bad_arc_arc_tangent);
    assert_eq!(
        bad_arc_arc_tangent_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_arc_arc_tangent_forms.forms.is_empty());
    assert!(!bad_arc_arc_tangent_forms.diagnostics.is_empty());
    let bad_arc_cubic_second = sketch.add_arc_cubic_second_order_contact2(
        "bad arc cubic second",
        distance,
        SketchArcEndpoint::Start,
        distance,
        t,
        SketchTangentOrientation::CounterClockwise,
    );
    let bad_arc_cubic_second_forms = sketch.residual_forms_for_constraint(bad_arc_cubic_second);
    assert_eq!(
        bad_arc_cubic_second_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_arc_cubic_second_forms.forms.is_empty());
    assert!(!bad_arc_cubic_second_forms.diagnostics.is_empty());
    let bad_cubic_c2 = sketch.add_cubic_cubic_c2_continuity2("bad c2", distance, t, distance, t);
    let bad_cubic_c2_forms = sketch.residual_forms_for_constraint(bad_cubic_c2);
    assert_eq!(
        bad_cubic_c2_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_cubic_c2_forms.forms.is_empty());
    assert!(!bad_cubic_c2_forms.diagnostics.is_empty());
    let bad_angle_forms = sketch.residual_forms_for_constraint(bad_angle.handle);
    assert_eq!(
        bad_angle_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_angle_forms.forms.is_empty());
    assert!(!bad_angle_forms.diagnostics.is_empty());
    let bad_tangent_forms = sketch.residual_forms_for_constraint(bad_tangent.handle);
    assert_eq!(
        bad_tangent_forms.status,
        SketchResidualFormsStatus::InvalidInputs
    );
    assert!(bad_tangent_forms.forms.is_empty());
    assert!(!bad_tangent_forms.diagnostics.is_empty());
    assert_eq!(
        sketch
            .residual_forms_for_constraint(hypersolve::SketchConstraintHandle(999))
            .status,
        SketchResidualFormsStatus::MissingConstraint(hypersolve::SketchConstraintHandle(999))
    );
}

/// The entity-only fixture must exercise all twelve public carriers, including the spatial curves.
#[test]
fn compatibility_entity_catalog_includes_spatial_curves() {
    let fixture = sketch_compatibility_fixtures()
        .into_iter()
        .find(|f| f.kind == hypersolve::SketchCompatibilityFixtureKind::EntityCoverage)
        .unwrap();
    /// List expected carriers once for both the exhaustive match and the coverage assertion.
    macro_rules! check_carriers {
        ($($kind:ident),+) => {{
            let present: std::collections::BTreeSet<_> = fixture.sketch.entities().iter()
                .map(|entity| match &entity.kind {
                    $(hypersolve::SketchEntityKind::$kind(_) => stringify!($kind)),+
                }).collect();
            assert_eq!(present, std::collections::BTreeSet::from([$(stringify!($kind)),+]));
        }};
    }
    check_carriers!(
        Point2D,
        Point3D,
        Distance,
        Normal2D,
        Normal3D,
        LineSegment2,
        LineSegment3,
        Cubic2,
        Cubic3,
        Circle2,
        ArcOfCircle2,
        Workplane
    );
}

/// Replay both endpoints of the catalog arc against its own center and radius.
#[test]
fn compatibility_entity_catalog_arc_is_on_its_circle() {
    let mut fixture = sketch_compatibility_fixtures()
        .into_iter()
        .find(|f| f.kind == hypersolve::SketchCompatibilityFixtureKind::EntityCoverage)
        .unwrap();
    let arc = fixture
        .sketch
        .entities()
        .iter()
        .find_map(|e| match &e.kind {
            hypersolve::SketchEntityKind::ArcOfCircle2(arc) => Some(arc.clone()),
            _ => None,
        })
        .unwrap();
    let circle = fixture
        .sketch
        .add_circle2("support", arc.center, arc.radius);
    fixture
        .sketch
        .add_point_on_circle("start on circle", arc.start, circle);
    fixture
        .sketch
        .add_point_on_circle("end on circle", arc.end, circle);
    assert!(replay_sketch_compatibility_fixture(&fixture).is_certified_fixture(4));
}

/// Check all six catalog source labels and require each initial candidate to pass replay
/// with the fixture's declared row count, name and family.
#[test]
fn sketch_compatibility_fixtures_are_license_clean_and_exactly_certified() {
    let fixtures = sketch_compatibility_fixtures();

    assert_eq!(fixtures.len(), 6);
    assert!(fixtures.iter().all(|fixture| {
        fixture.source.starts_with("Hyper-authored")
            && !fixture.source.to_ascii_lowercase().contains("copied")
    }));

    for fixture in &fixtures {
        let replay = replay_sketch_compatibility_fixture(fixture);
        assert_eq!(replay.name, fixture.name);
        assert_eq!(replay.kind, fixture.kind);
        assert!(replay.is_certified_fixture(fixture.expected_generated_rows));
    }
}

/// A certificate for a subset qualifies only while that subset is the complete active problem.
#[test]
fn fixture_replay_requires_each_active_source_row() {
    let fixture = sketch_compatibility_fixtures()
        .into_iter()
        .find(|fixture| {
            fixture.kind == hypersolve::SketchCompatibilityFixtureKind::Free3DPointCoincidence
        })
        .unwrap();
    let expected = fixture.expected_generated_rows;
    let mut replay = replay_sketch_compatibility_fixture(&fixture);
    let problem = &mut replay.lowering.problem;
    problem.constraints[0].active = false;
    replay.certification = certify_candidate(&problem.analyze(), &context_from_problem(problem));
    assert!(replay.is_certified_fixture(expected));

    replay.lowering.problem.constraints[0].active = true;
    assert!(!replay.is_certified_fixture(expected));
    let duplicate = replay.certification.rows[0].clone();
    replay.certification.rows.insert(0, duplicate);
    replay.certification.certified_satisfied_rows += 1;
    assert!(!replay.is_certified_fixture(expected));

    let mut complete = replay_sketch_compatibility_fixture(&fixture);
    complete.certification.rows[0].status = hypersolve::CertifiedCandidateStatus::BoundedUnknown {
        min_precision: -512,
    };
    assert!(!complete.is_certified_fixture(expected));
    let mut misindexed = replay_sketch_compatibility_fixture(&fixture);
    misindexed.lowering.rows[0].residual_index = None;
    assert!(!misindexed.is_certified_fixture(expected));
}

/// Replace editor annotations and verify that a reference dimension stays out of candidate replay.
#[test]
fn sketch_round_trip_metadata_preserves_editor_fields_without_forcing_proof_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(5), real(0));
    let distance = sketch.add_distance("displayed distance", real(5));
    let constraint = sketch.add_point_point_distance("reference length", a, b, distance);

    assert!(sketch.set_entity_metadata(
        a,
        SketchRoundTripMetadata {
            display_label: Some("construction origin".to_owned()),
            comment: Some("imported construction point".to_owned()),
            role: SketchRoundTripRole::Construction,
            ..SketchRoundTripMetadata::default()
        },
    ));
    assert!(sketch.set_parameter_metadata(
        sketch.parameters()[0].handle,
        SketchRoundTripMetadata {
            source_unit: Some("mm".to_owned()),
            display_label: Some("a.x".to_owned()),
            ..SketchRoundTripMetadata::default()
        },
    ));
    assert!(sketch.set_constraint_metadata(
        constraint,
        SketchRoundTripMetadata {
            source_unit: Some("mm".to_owned()),
            display_label: Some("5.000 mm".to_owned()),
            comment: Some("display/reference dimension".to_owned()),
            role: SketchRoundTripRole::ReferenceDimension,
            lossy_adapter_label: Some("SolveSpace-compatible UI dimension".to_owned()),
            ..SketchRoundTripMetadata::default()
        },
    ));
    assert!(!sketch.set_constraint_metadata(
        hypersolve::SketchConstraintHandle(999),
        SketchRoundTripMetadata::default(),
    ));

    assert_eq!(
        sketch.entities()[a.0 as usize].metadata.role,
        SketchRoundTripRole::Construction
    );
    assert_eq!(
        sketch.parameters()[0].metadata.source_unit.as_deref(),
        Some("mm")
    );
    assert!(sketch.constraints()[constraint.0 as usize].reference);
    assert_eq!(
        sketch.constraints()[constraint.0 as usize]
            .metadata
            .lossy_adapter_label
            .as_deref(),
        Some("SolveSpace-compatible UI dimension")
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 1);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );

    assert!(sketch.set_constraint_metadata(constraint, SketchRoundTripMetadata::default()));
    assert!(sketch.constraints()[constraint.0 as usize].reference);
    assert_eq!(
        sketch.residual_forms_for_constraint(constraint).status,
        SketchResidualFormsStatus::ReferenceOnly
    );
    assert!(
        lower_and_check_forms(&sketch)
            .problem
            .constraints
            .is_empty()
    );
}

/// Trace units and declared tolerances back to their parameter, entity or constraint.
/// Check the separate diagnostics for a missing unit and a negative tolerance.
#[test]
fn sketch_unit_tolerance_audit_keeps_tolerances_explicit_and_report_bearing() {
    let mut sketch = SketchSolveProblem::new();
    let parameter = sketch.add_parameter("width", real(10));
    let point = sketch.add_point2d("p", real(0), real(0));
    let distance = sketch.add_distance("d", real(5));
    let constraint = sketch.add_point_point_distance("dimension", point, point, distance);

    assert!(sketch.set_parameter_metadata(
        parameter,
        SketchRoundTripMetadata {
            source_unit: Some("mm".to_owned()),
            declared_tolerance: Some(real(1)),
            display_label: Some("width".to_owned()),
            ..SketchRoundTripMetadata::default()
        },
    ));
    assert!(sketch.set_entity_metadata(
        point,
        SketchRoundTripMetadata {
            source_unit: Some("mm".to_owned()),
            ..SketchRoundTripMetadata::default()
        },
    ));
    assert!(sketch.set_constraint_metadata(
        constraint,
        SketchRoundTripMetadata {
            declared_tolerance: Some(real(0)),
            display_label: Some("missing unit tolerance".to_owned()),
            ..SketchRoundTripMetadata::default()
        },
    ));
    assert!(sketch.set_parameter_metadata(
        sketch.parameters()[1].handle,
        SketchRoundTripMetadata {
            source_unit: Some("mm".to_owned()),
            declared_tolerance: Some(real(-1)),
            ..SketchRoundTripMetadata::default()
        },
    ));

    let report = audit_sketch_unit_tolerances(&sketch);

    assert_eq!(
        report.object_count,
        sketch.parameters().len() + sketch.entities().len() + sketch.constraints().len()
    );
    assert_eq!(report.certified_declared_tolerances, 1);
    assert_eq!(report.invalid_declarations, 2);
    assert!(report.has_invalid_declaration());
    assert!(report.rows.iter().any(|row| {
        row.parameter == Some(parameter)
            && row.source_unit.as_deref() == Some("mm")
            && row.declared_tolerance == Some(real(1))
            && row.status == SketchUnitToleranceStatus::CertifiedDeclaredTolerance
    }));
    assert!(report.rows.iter().any(|row| {
        row.entity == Some(point) && row.status == SketchUnitToleranceStatus::UnitOnly
    }));
    assert!(report.rows.iter().any(|row| {
        row.constraint == Some(constraint)
            && row.status == SketchUnitToleranceStatus::ToleranceWithoutUnit
    }));
    assert!(
        report.rows.iter().any(|row| {
            row.status == SketchUnitToleranceStatus::CertifiedInvalidNegativeTolerance
        })
    );
}

/// Replay a bounded and ordered parameter at its stay-near target. Check both inequality
/// directions, the source strategies and the retained weight of the soft row.
#[test]
fn sketch_range_and_soft_objective_builders_lower_to_exact_row_kinds() {
    let mut sketch = SketchSolveProblem::new();
    let parameter = sketch.add_parameter("t", real(3));
    let lower_parameter = sketch.add_parameter("lower", real(1));
    let range = sketch_range_builders::parameter_range(
        &mut sketch,
        "bounded t",
        parameter,
        Some(real(1)),
        Some(real(5)),
    );
    let ordering = sketch_range_builders::parameter_ordering(
        &mut sketch,
        "nondecreasing",
        lower_parameter,
        parameter,
    );
    let objective = sketch_objective_builders::stay_near_parameter(
        &mut sketch,
        "stay near",
        parameter,
        real(3),
        real(7),
    );

    assert_eq!(range.family, hypersolve::SketchConstraintFamily::Range);
    assert_eq!(ordering.family, hypersolve::SketchConstraintFamily::Range);
    assert_eq!(ordering.strategy, SketchResidualStrategy::ParameterOrdering);
    assert_eq!(
        objective.family,
        hypersolve::SketchConstraintFamily::Objective
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(lowered.rows.len(), 4);
    assert_eq!(
        lowered.problem.constraints[0].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(
        lowered.problem.constraints[1].kind,
        ConstraintKind::LessOrEqual
    );
    assert_eq!(
        lowered.problem.constraints[2].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(lowered.problem.constraints[3].kind, ConstraintKind::Soft);
    assert_eq!(lowered.problem.constraints[3].weight, real(7));
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::ParameterRange)
    );
    assert_eq!(
        lowered.rows[2].strategy,
        Some(SketchResidualStrategy::ParameterOrdering)
    );
    assert_eq!(
        lowered.rows[3].strategy,
        Some(SketchResidualStrategy::SoftObjective)
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert!(certification.all_satisfied());
}

/// Replaying 5 ≤ 1 yields a certified violation. A stale upper handle produces a lowering
/// diagnostic and contributes no residual to that replay.
#[test]
fn sketch_parameter_ordering_reports_violations_and_stale_parameters_explicitly() {
    let mut sketch = SketchSolveProblem::new();
    let high = sketch.add_parameter("high", real(5));
    let low = sketch.add_parameter("low", real(1));
    sketch.add_parameter_ordering("violated", high, low);
    sketch.add_parameter_ordering("stale", high, hypersolve::SketchParameterHandle(999));

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 1);
    assert_eq!(lowered.rows.len(), 2);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::ParameterOrdering)
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::MissingParameter(hypersolve::SketchParameterHandle(999))
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// A gap of four satisfies a minimum of three and violates five. A negative minimum
/// and a missing upper parameter each fail during lowering.
#[test]
fn sketch_parameter_margins_validate_exact_inputs_and_replay_candidates() {
    let mut sketch = SketchSolveProblem::new();
    let low = sketch.add_parameter("low", real(1));
    let high = sketch.add_parameter("high", real(5));
    let valid = sketch_range_builders::parameter_margin(
        &mut sketch,
        "clearance margin",
        low,
        high,
        real(3),
    );
    sketch.add_parameter_margin("violated margin", low, high, real(5));
    sketch.add_parameter_margin("negative margin", low, high, real(-1));
    sketch.add_parameter_margin(
        "stale margin",
        low,
        hypersolve::SketchParameterHandle(999),
        real(1),
    );

    assert_eq!(valid.strategy, SketchResidualStrategy::ParameterMargin);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 2);
    assert_eq!(lowered.rows.len(), 4);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::ParameterMargin)
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::MissingParameter(hypersolve::SketchParameterHandle(999))
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// Omitting both bounds leaves a reference-only row. A supplied bound on a missing
/// parameter records its stale handle. Neither case emits a solver constraint.
#[test]
fn sketch_parameter_ranges_report_empty_ranges_and_stale_parameters_explicitly() {
    let mut sketch = SketchSolveProblem::new();
    let parameter = sketch.add_parameter("t", real(0));
    sketch.add_parameter_range("empty", parameter, None, None);
    sketch.add_parameter_range(
        "stale",
        hypersolve::SketchParameterHandle(999),
        Some(real(0)),
        None,
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 2);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::MissingParameter(hypersolve::SketchParameterHandle(999))
    );
}

/// Check source strategies and exact decisions for parallel, perpendicular and slanted segments.
#[test]
fn sketch_line_orientation_relations_lower_to_exact_dot_and_cross_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let x_axis = sketch.add_point2d("x axis", real(3), real(0));
    let x_parallel_start = sketch.add_point2d("parallel start", real(0), real(2));
    let x_parallel_end = sketch.add_point2d("parallel end", real(5), real(2));
    let y_axis = sketch.add_point2d("y axis", real(0), real(4));
    let diagonal = sketch.add_point2d("diagonal", real(1), real(1));
    let horizontal = sketch.add_line_segment2("horizontal", origin, x_axis);
    let parallel = sketch.add_line_segment2("parallel", x_parallel_start, x_parallel_end);
    let vertical = sketch.add_line_segment2("vertical", origin, y_axis);
    let slanted = sketch.add_line_segment2("slanted", origin, diagonal);
    let parallel_report = sketch_orientation_builders::parallel_lines2(
        &mut sketch,
        "parallel lines",
        horizontal,
        parallel,
    );
    let perpendicular_report = sketch_orientation_builders::perpendicular_lines2(
        &mut sketch,
        "perpendicular lines",
        horizontal,
        vertical,
    );
    sketch.add_parallel_lines2("violated parallel", horizontal, slanted);

    assert_eq!(
        parallel_report.family,
        hypersolve::SketchConstraintFamily::Orientation
    );
    assert_eq!(
        parallel_report.strategy,
        SketchResidualStrategy::DirectionCrossProduct
    );
    assert_eq!(
        perpendicular_report.strategy,
        SketchResidualStrategy::DirectionDotProduct
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 9);
    assert_eq!(lowered.rows.len(), 9);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::DirectionCrossProduct)
    );
    assert_eq!(
        lowered.rows[3].strategy,
        Some(SketchResidualStrategy::DirectionDotProduct)
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[6].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// A missing line handle and a point used as a line each leave a distinct diagnostic
/// and contribute no parallel or perpendicular residual.
#[test]
fn sketch_line_orientation_relations_report_stale_and_wrong_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let line = sketch.add_line_segment2("line", p, q);
    sketch.add_parallel_lines2("missing line", line, SketchEntityHandle(999));
    sketch.add_perpendicular_lines2("wrong family", line, p);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 2);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
}

/// Check that reversing a parallel segment violates the planar orientation row.
#[test]
fn sketch_same_direction_relations_lower_to_parallel_and_orientation_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a0 = sketch.add_point2d("a0", real(0), real(0));
    let a1 = sketch.add_point2d("a1", real(3), real(0));
    let b0 = sketch.add_point2d("b0", real(1), real(2));
    let b1 = sketch.add_point2d("b1", real(5), real(2));
    let c0 = sketch.add_point2d("c0", real(5), real(4));
    let c1 = sketch.add_point2d("c1", real(1), real(4));
    let same_a = sketch.add_line_segment2("same a", a0, a1);
    let same_b = sketch.add_line_segment2("same b", b0, b1);
    let reversed = sketch.add_line_segment2("reversed", c0, c1);
    let same_report = sketch_orientation_builders::same_direction_lines2(
        &mut sketch,
        "same direction",
        same_a,
        same_b,
    );
    sketch.add_same_direction_lines2("opposite direction", same_a, reversed);

    assert_eq!(
        same_report.strategy,
        SketchResidualStrategy::DirectionSameOrientation
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(lowered.rows.len(), 4);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::DirectionSameOrientation)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation {
            sign: hyperreal::RealSign::Positive,
            ..
        }
    ));
}

/// Reject a missing second line and a point in its place before emitting the cross
/// product or orientation guard.
#[test]
fn sketch_same_direction_relations_report_stale_and_wrong_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let line = sketch.add_line_segment2("line", p, q);
    sketch.add_same_direction_lines2("missing line", line, SketchEntityHandle(999));
    sketch.add_same_direction_lines2("wrong family", line, p);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 2);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
}

/// Parallel directions pass the cross-product test even on different lines.
/// Reversing one direction violates the strict dot-product guard.
#[test]
fn sketch_tangent_same_direction_relations_lower_to_g1_predicate_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a0 = sketch.add_point2d("candidate start", real(0), real(0));
    let a1 = sketch.add_point2d("candidate end", real(3), real(4));
    let b0 = sketch.add_point2d("target start", real(2), real(1));
    let b1 = sketch.add_point2d("target end", real(8), real(9));
    let c0 = sketch.add_point2d("reverse start", real(8), real(9));
    let c1 = sketch.add_point2d("reverse end", real(2), real(1));
    let candidate = sketch.add_line_segment2("candidate tangent", a0, a1);
    let target = sketch.add_line_segment2("target tangent", b0, b1);
    let reversed = sketch.add_line_segment2("reversed tangent", c0, c1);
    let report = sketch_tangency_builders::tangent_same_direction_lines2(
        &mut sketch,
        "same tangent",
        candidate,
        target,
    );
    sketch.add_tangent_same_direction_lines2("opposite tangent", candidate, reversed);

    assert_eq!(report.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(
        report.strategy,
        SketchResidualStrategy::TangentSameDirection
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(lowered.rows.len(), 4);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::TangentSameDirection)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// Trace the missing line, wrong carrier and malformed planar segment to their handles.
/// Only the valid self-tangent control generates its two rows.
#[test]
fn sketch_tangent_same_direction_relations_report_stale_wrong_and_non_2d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let point3 = sketch.add_point3d("point3", real(1), real(0), real(0));
    let line = sketch.add_line_segment2("line", p, q);
    let non_2d = sketch.add_line_segment2("non 2d", point3, q);
    sketch.add_tangent_same_direction_lines2("missing tangent", line, SketchEntityHandle(999));
    sketch.add_tangent_same_direction_lines2("wrong tangent family", line, p);
    sketch.add_tangent_same_direction_lines2("non 2d tangent", line, non_2d);
    sketch.add_tangent_same_direction_lines2("valid control", line, line);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 2);
    assert_eq!(lowered.rows.len(), 5);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: non_2d,
            expected: "2D line segment"
        }
    );
    assert_eq!(lowered.rows[3].status, SketchGeneratedRowStatus::Generated);
    assert_eq!(lowered.rows[4].status, SketchGeneratedRowStatus::Generated);
}

/// Check both orientation branches, a radial line and the form order for arc start contact.
#[test]
fn sketch_arc_line_tangent_relations_lower_endpoint_radius_and_orientation_rows() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let tangent_end = sketch.add_point2d("tangent end", real(5), real(3));
    let tangent = sketch.add_line_segment2("tangent", start, tangent_end);
    let radial_end = sketch.add_point2d("radial end", real(8), real(0));
    let radial = sketch.add_line_segment2("radial", start, radial_end);
    let clockwise_end = sketch.add_point2d("clockwise end", real(5), real(-3));
    let clockwise = sketch.add_line_segment2("clockwise", start, clockwise_end);
    let valid = sketch_tangency_builders::arc_line_tangent2(
        &mut sketch,
        "arc line tangent",
        arc,
        SketchArcEndpoint::Start,
        tangent,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_line_tangent2(
        "bad radial tangent",
        arc,
        SketchArcEndpoint::Start,
        radial,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_line_tangent2(
        "bad orientation tangent",
        arc,
        SketchArcEndpoint::Start,
        clockwise,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_line_tangent2(
        "clockwise tangent",
        arc,
        SketchArcEndpoint::Start,
        clockwise,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::Clockwise,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(valid.strategy, SketchResidualStrategy::ArcLineTangent);

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 24);
    assert_eq!(lowered.rows.len(), 24);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ArcLineTangent)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[9].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[16].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[22].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 6);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::ArcLineTangentEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ArcLineTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ArcLineTangentRadiusPerpendicularPolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ArcLineTangentOrientationPredicate
    );
    assert!(forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::ArcLineTangent)
    }));
}

/// Verify projected endpoint coincidence in a translated frame and the opposite-branch violation.
#[test]
fn sketch_projected_arc_line_tangent_replays_workplane_endpoint_and_orientation_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin3 = sketch.add_point3d("origin3", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin3, normal);
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let line_start = sketch.add_point3d("line start", real(6), real(2), real(-7));
    let line_end = sketch.add_point3d("line end", real(6), real(8), real(11));
    let line = sketch.add_line_segment3("projected line", line_start, line_end);
    let valid = sketch_tangency_builders::projected_arc_line_tangent3(
        &mut sketch,
        "projected arc line tangent",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_projected_arc_line_tangent3(
        "wrong projected tangent orientation",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::Clockwise,
    );
    let wrong = sketch.add_projected_arc_line_tangent3(
        "wrong projected tangent line kind",
        workplane,
        arc,
        SketchArcEndpoint::Start,
        start,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedArcLineTangent
    );
    assert_eq!(lowered.problem.constraints.len(), 14);
    assert!(lowered.rows[..14].iter().all(|row| row.strategy
        == Some(SketchResidualStrategy::ProjectedArcLineTangent)
        || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion)));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: start,
            expected: "3D line segment",
        }
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(certification.rows[..7].iter().all(|row| {
        matches!(
            row.status,
            CertifiedCandidateStatus::CertifiedZero { .. }
                | CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
        )
    }));
    assert!(matches!(
        certification.rows[12].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 7);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedArcLineTangentEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedArcLineTangentEndpointIncidencePolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedArcLineTangentRadiusPerpendicularPolynomial
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedArcLineTangentOrientationPredicate
    );
    assert!(
        forms
            .forms
            .iter()
            .all(|form| form.role == SketchResidualFormRole::ExactProof)
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// At the selected line end the tangent points toward the line start.
#[test]
fn sketch_arc_line_tangent_supports_end_endpoint_and_line_end_orientation() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let tangent_start = sketch.add_point2d("tangent start", real(-3), real(5));
    let tangent = sketch.add_line_segment2("tangent", tangent_start, end);
    let handle = sketch.add_arc_line_tangent2(
        "arc end to line end tangent",
        arc,
        SketchArcEndpoint::End,
        tangent,
        SketchLineEndpoint::End,
        SketchTangentOrientation::CounterClockwise,
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(handle);

    assert_eq!(lowered.rows.len(), 6);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ArcLineTangent)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(certification.all_satisfied());
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 6);
}

/// Invalid references report their source while the valid contact still emits its six proof rows.
#[test]
fn sketch_arc_line_tangent_relations_report_stale_wrong_and_non_2d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let line_end = sketch.add_point2d("line end", real(5), real(3));
    let line = sketch.add_line_segment2("line", start, line_end);
    let point3 = sketch.add_point3d("point3", real(5), real(0), real(0));
    let non_2d_line = sketch.add_line_segment2("non 2d line", point3, line_end);
    sketch.add_arc_line_tangent2(
        "missing arc",
        SketchEntityHandle(999),
        SketchArcEndpoint::Start,
        line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_line_tangent2(
        "wrong arc family",
        start,
        SketchArcEndpoint::Start,
        line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_line_tangent2(
        "wrong line family",
        arc,
        SketchArcEndpoint::Start,
        start,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_line_tangent2(
        "non 2d line",
        arc,
        SketchArcEndpoint::Start,
        non_2d_line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );
    sketch.add_arc_line_tangent2(
        "valid control",
        arc,
        SketchArcEndpoint::Start,
        line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 10);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: start,
            expected: "2D circular arc"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: start,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: non_2d_line,
            expected: "2D line segment"
        }
    );
    assert!(lowered.rows[4..].iter().all(|row| {
        row.status == SketchGeneratedRowStatus::Generated
            && row.strategy == Some(SketchResidualStrategy::ArcLineTangent)
    }));
}

/// A perpendicular line still fails contact when the selected endpoint lies off the retained circle.
#[test]
fn sketch_arc_line_tangent_rejects_inconsistent_arc_radius() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(6), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("inconsistent arc", center, start, end, radius);
    let line_end = sketch.add_point2d("line end", real(6), real(3));
    let line = sketch.add_line_segment2("line", start, line_end);
    sketch.add_arc_line_tangent2(
        "inconsistent arc tangent",
        arc,
        SketchArcEndpoint::Start,
        line,
        SketchLineEndpoint::Start,
        SketchTangentOrientation::CounterClockwise,
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.rows.len(), 6);
    assert_eq!(certification.rows[0].signed_residual, Some(real(11)));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
}

/// Scaled 3–4–5 directions preserve the acute angle. A right angle violates the cleared cosine equation.
#[test]
fn sketch_equal_angle_relations_lower_to_exact_squared_cosine_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let x = sketch.add_point2d("x", real(5), real(0));
    let diag = sketch.add_point2d("diag", real(3), real(4));
    let other_origin = sketch.add_point2d("other origin", real(10), real(2));
    let other_x = sketch.add_point2d("other x", real(20), real(2));
    let other_diag = sketch.add_point2d("other diag", real(16), real(10));
    let y = sketch.add_point2d("y", real(0), real(5));
    let line_x = sketch.add_line_segment2("x axis", origin, x);
    let line_diag = sketch.add_line_segment2("diag", origin, diag);
    let line_other_x = sketch.add_line_segment2("other x", other_origin, other_x);
    let line_other_diag = sketch.add_line_segment2("other diag", other_origin, other_diag);
    let line_y = sketch.add_line_segment2("y", origin, y);
    let equal_angle = sketch_angle_builders::equal_angle_lines2(
        &mut sketch,
        "equal angle",
        line_x,
        line_diag,
        line_other_x,
        line_other_diag,
    );
    sketch.add_equal_angle_lines2("violated angle", line_x, line_diag, line_x, line_y);

    assert_eq!(
        equal_angle.family,
        hypersolve::SketchConstraintFamily::Angle
    );
    assert_eq!(
        equal_angle.strategy,
        SketchResidualStrategy::SquaredCosineAngleEquality
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 12);
    assert_eq!(lowered.rows.len(), 12);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::SquaredCosineAngleEquality)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    // The first pair has dot product 15. Its scaled copy has dot product 60.
    // Against perpendicular directions the surviving squared term is 15² × 25².
    // Certification negates the nonnegative dot product and positive length guards.
    let expected = [0, -900, -25, -25, -100, -100, 140625, 0, -25, -25, -25, -25];
    assert_eq!(certification.rows.len(), expected.len());
    for (row, value) in certification.rows.iter().zip(expected) {
        assert_eq!(row.signed_residual, Some(real(value)));
    }
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[6].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// Replay the determinant and dot product for a quarter turn, its reversal and an unequal acute turn.
#[test]
fn sketch_oriented_angle_relations_lower_to_exact_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let x = sketch.add_point2d("x", real(4), real(0));
    let y = sketch.add_point2d("y", real(0), real(4));
    let shifted_origin = sketch.add_point2d("shifted origin", real(10), real(2));
    let shifted_x = sketch.add_point2d("shifted x", real(16), real(2));
    let shifted_y = sketch.add_point2d("shifted y", real(10), real(8));
    let shifted_neg_y = sketch.add_point2d("shifted neg y", real(10), real(-4));
    let diagonal = sketch.add_point2d("diagonal", real(4), real(4));
    let first_a = sketch.add_line_segment2("first a", origin, x);
    let first_b = sketch.add_line_segment2("first b", origin, y);
    let second_a = sketch.add_line_segment2("second a", shifted_origin, shifted_x);
    let second_b = sketch.add_line_segment2("second b", shifted_origin, shifted_y);
    let reversed_b = sketch.add_line_segment2("reversed b", shifted_origin, shifted_neg_y);
    let diagonal_b = sketch.add_line_segment2("diagonal b", origin, diagonal);
    let valid = sketch_angle_builders::equal_oriented_angle_lines2(
        &mut sketch,
        "oriented angle",
        first_a,
        first_b,
        second_a,
        second_b,
    );
    sketch.add_equal_oriented_angle_lines2(
        "unsigned only violation",
        first_a,
        first_b,
        second_a,
        reversed_b,
    );
    sketch.add_equal_oriented_angle_lines2(
        "angle magnitude violation",
        first_a,
        first_b,
        first_a,
        diagonal_b,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Angle);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::OrientedAngleEquality
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 6);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::OrientedAngleEquality)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    // The initial turn has angle vector (0, 16). The compared turns have
    // vectors (0, 36), (0, -36) and (16, 16), respectively.
    // The strictly positive branch guard has a negated signed residual.
    let expected = [0, -576, 0, 576, -256, -256];
    assert_eq!(certification.rows.len(), expected.len());
    for (row, value) in certification.rows.iter().zip(expected) {
        assert_eq!(row.signed_residual, Some(real(value)));
    }
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert!(forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::OrientedAngleEquality)
    }));
}

/// Unsigned angle lowering names the first missing or nonplanar line and emits no solver constraint.
#[test]
fn sketch_equal_angle_relations_report_stale_wrong_and_non_2d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let r = sketch.add_point2d("r", real(0), real(1));
    let point3 = sketch.add_point3d("point3", real(0), real(0), real(1));
    let line = sketch.add_line_segment2("line", p, q);
    let other = sketch.add_line_segment2("other", p, r);
    let not_2d = sketch.add_line_segment2("not 2d", p, point3);
    sketch.add_equal_angle_lines2("missing", line, other, line, SketchEntityHandle(999));
    sketch.add_equal_angle_lines2("wrong family", line, other, line, p);
    sketch.add_equal_angle_lines2("not 2d", line, other, line, not_2d);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 3);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: not_2d,
            expected: "2D line segment"
        }
    );
}

/// A missing line, point handle or spatial endpoint prevents both oriented-angle proof rows.
#[test]
fn sketch_oriented_angle_relations_report_stale_wrong_and_non_2d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let r = sketch.add_point2d("r", real(0), real(1));
    let point3 = sketch.add_point3d("point3", real(0), real(0), real(1));
    let line = sketch.add_line_segment2("line", p, q);
    let other = sketch.add_line_segment2("other", p, r);
    let not_2d = sketch.add_line_segment2("not 2d", p, point3);
    sketch.add_equal_oriented_angle_lines2("missing", line, other, line, SketchEntityHandle(999));
    sketch.add_equal_oriented_angle_lines2("wrong family", line, other, line, p);
    sketch.add_equal_oriented_angle_lines2("not 2d", line, other, line, not_2d);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 3);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: not_2d,
            expected: "2D line segment"
        }
    );
}

/// The y-coordinate of the displaced midpoint misses by one, giving a doubled residual of two.
#[test]
fn sketch_midpoint_relations_lower_to_exact_linear_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(4), real(6));
    let midpoint = sketch.add_point2d("midpoint", real(2), real(3));
    let wrong = sketch.add_point2d("wrong", real(2), real(4));
    let midpoint_report =
        sketch_symmetry_builders::at_midpoint2(&mut sketch, "midpoint", midpoint, a, b);
    sketch.add_at_midpoint2("violated midpoint", wrong, a, b);

    assert_eq!(
        midpoint_report.family,
        hypersolve::SketchConstraintFamily::Symmetry
    );
    assert_eq!(
        midpoint_report.strategy,
        SketchResidualStrategy::MidpointCoordinateEquality
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(lowered.rows.len(), 4);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::MidpointCoordinateEquality)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    let expected = [0, 0, 0, 2];
    assert_eq!(certification.rows.len(), expected.len());
    for (row, value) in certification.rows.iter().zip(expected) {
        assert_eq!(row.signed_residual, Some(real(value)));
    }
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// An absent endpoint, a distance and a spatial point each prevent generation of both midpoint equations.
#[test]
fn sketch_midpoint_relations_report_stale_wrong_and_non_2d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(2), real(2));
    let point3 = sketch.add_point3d("point3", real(1), real(1), real(1));
    let distance = sketch.add_distance("distance", real(1));
    sketch.add_at_midpoint2("missing endpoint", p, q, SketchEntityHandle(999));
    sketch.add_at_midpoint2("wrong family", p, q, distance);
    sketch.add_at_midpoint2("not 2d", p, q, point3);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 3);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: distance,
            expected: "point"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: point3,
            expected: "2D point"
        }
    );
}

/// Reflect about translated horizontal and vertical axes and isolate an x mismatch with the correct y sum.
#[test]
fn sketch_axis_symmetry_relations_lower_to_exact_linear_rows() {
    let mut sketch = SketchSolveProblem::new();
    let top = sketch.add_point2d("top", real(2), real(7));
    let bottom = sketch.add_point2d("bottom", real(2), real(1));
    let left = sketch.add_point2d("left", real(-4), real(3));
    let right = sketch.add_point2d("right", real(6), real(3));
    let wrong = sketch.add_point2d("wrong", real(3), real(1));
    let horizontal = sketch_symmetry_builders::symmetric_horizontal2(
        &mut sketch,
        "horizontal symmetry",
        top,
        bottom,
        real(4),
    );
    let vertical = sketch_symmetry_builders::symmetric_vertical2(
        &mut sketch,
        "vertical symmetry",
        left,
        right,
        real(1),
    );
    sketch.add_symmetric_horizontal2("violated symmetry", top, wrong, real(4));

    assert_eq!(
        horizontal.family,
        hypersolve::SketchConstraintFamily::Symmetry
    );
    assert_eq!(
        horizontal.strategy,
        SketchResidualStrategy::AxisSymmetryCoordinateEquality
    );
    assert_eq!(
        vertical.strategy,
        SketchResidualStrategy::AxisSymmetryCoordinateEquality
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 6);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::AxisSymmetryCoordinateEquality)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    let expected = [0, 0, 0, 0, -1, 0];
    assert_eq!(certification.rows.len(), expected.len());
    for (row, value) in certification.rows.iter().zip(expected) {
        assert_eq!(row.signed_residual, Some(real(value)));
    }
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// After three source diagnostics the well-typed vertical reflection still
/// emits both equations, even though (0, 0) and (1, 1) fail the reflection.
#[test]
fn sketch_axis_symmetry_relations_report_stale_wrong_and_non_2d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(1));
    let point3 = sketch.add_point3d("point3", real(1), real(1), real(1));
    let distance = sketch.add_distance("distance", real(1));
    sketch.add_symmetric_horizontal2("missing", p, SketchEntityHandle(999), real(0));
    sketch.add_symmetric_vertical2("wrong family", p, distance, real(0));
    sketch.add_symmetric_horizontal2("not 2d", p, point3, real(0));
    sketch.add_symmetric_vertical2("valid control", p, q, real(0));

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 2);
    assert_eq!(lowered.rows.len(), 5);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: distance,
            expected: "point"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: point3,
            expected: "2D point"
        }
    );
    assert_eq!(lowered.rows[3].status, SketchGeneratedRowStatus::Generated);
    assert_eq!(lowered.rows[4].status, SketchGeneratedRowStatus::Generated);
}

/// Moving the reflected point along the mirror keeps the midpoint on the axis but violates perpendicularity.
#[test]
fn sketch_line_symmetry_relations_lower_to_exact_polynomial_rows() {
    let mut sketch = SketchSolveProblem::new();
    let axis_start = sketch.add_point2d("axis start", real(0), real(0));
    let axis_end = sketch.add_point2d("axis end", real(5), real(0));
    let axis = sketch.add_line_segment2("axis", axis_start, axis_end);
    let top = sketch.add_point2d("top", real(2), real(3));
    let bottom = sketch.add_point2d("bottom", real(2), real(-3));
    let wrong = sketch.add_point2d("wrong", real(3), real(-3));
    let valid =
        sketch_symmetry_builders::symmetric_line2(&mut sketch, "line symmetry", top, bottom, axis);
    sketch.add_symmetric_line2("violated line symmetry", top, wrong, axis);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Symmetry);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::LineSymmetryPolynomial
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 6);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::LineSymmetryPolynomial)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(certification.rows[4].signed_residual, Some(real(-5)));
    assert_eq!(certification.rows[5].signed_residual, Some(real(-25)));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// A well-typed axis allows lowering even when the supplied points fail
/// the reflection. Preserve each preceding invalid-axis diagnostic.
#[test]
fn sketch_line_symmetry_relations_report_stale_wrong_and_non_2d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(1));
    let axis_start = sketch.add_point2d("axis start", real(0), real(0));
    let axis_end = sketch.add_point2d("axis end", real(1), real(0));
    let axis = sketch.add_line_segment2("axis", axis_start, axis_end);
    let point3 = sketch.add_point3d("point3", real(1), real(1), real(1));
    let non_2d_axis = sketch.add_line_segment2("non 2d axis", point3, axis_end);
    sketch.add_symmetric_line2("missing axis", p, q, SketchEntityHandle(999));
    sketch.add_symmetric_line2("wrong axis family", p, q, p);
    sketch.add_symmetric_line2("non 2d axis", p, q, non_2d_axis);
    sketch.add_symmetric_line2("valid control", p, q, axis);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 3);
    assert_eq!(lowered.rows.len(), 6);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: non_2d_axis,
            expected: "2D line segment"
        }
    );
    assert_eq!(lowered.rows[3].status, SketchGeneratedRowStatus::Generated);
    assert_eq!(lowered.rows[4].status, SketchGeneratedRowStatus::Generated);
    assert_eq!(lowered.rows[5].status, SketchGeneratedRowStatus::Generated);
}

/// Project a spatial axis and reflected points to the translated plane, then test both mirror equations and the projected axis length.
#[test]
fn sketch_projected_line_symmetry_replays_workplane_midpoint_and_perpendicular_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(10), real(-2), real(7));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let axis_start = sketch.add_point3d("axis start", real(11), real(0), real(-3));
    let axis_end = sketch.add_point3d("axis end", real(16), real(0), real(13));
    let axis = sketch.add_line_segment3("projected axis", axis_start, axis_end);
    let top = sketch.add_point3d("top", real(14), real(5), real(19));
    let bottom = sketch.add_point3d("bottom", real(14), real(-5), real(-11));
    let wrong = sketch.add_point3d("wrong", real(15), real(-5), real(-11));
    let point2 = sketch.add_point2d("point2", real(0), real(0));
    let valid = sketch_symmetry_builders::projected_symmetric_line3(
        &mut sketch,
        "projected line symmetry",
        workplane,
        top,
        bottom,
        axis,
    );
    sketch.add_projected_symmetric_line3(
        "violated projected line symmetry",
        workplane,
        top,
        wrong,
        axis,
    );
    let wrong_handle = sketch.add_projected_symmetric_line3(
        "wrong projected line axis kind",
        workplane,
        top,
        bottom,
        point2,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Symmetry);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedLineSymmetryPolynomial
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 8);
    assert_eq!(lowered.rows.len(), 9);
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: point2,
            expected: "3D line segment",
        }
    );
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..4].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::ProjectedLineSymmetryPolynomial)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(
        certification.rows[..3]
            .iter()
            .all(|row| { matches!(row.status, CertifiedCandidateStatus::CertifiedZero { .. }) })
    );
    assert_eq!(certification.rows[6].signed_residual, Some(real(-5)));
    assert_eq!(certification.rows[7].signed_residual, Some(real(-25)));
    assert!(matches!(
        certification.rows[6].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedLineSymmetryMidpointOnAxisPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedLineSymmetryPerpendicularOffsetPolynomial
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong_handle);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Reflecting across z = 0 preserves x and y and negates z. Perturb the midpoint height and the displacement direction separately.
#[test]
fn sketch_workplane_symmetry_relations_lower_to_exact_polynomial_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("xy workplane", origin, normal);
    let top = sketch.add_point3d("top", real(2), real(3), real(5));
    let bottom = sketch.add_point3d("bottom", real(2), real(3), real(-5));
    let wrong_midpoint = sketch.add_point3d("wrong midpoint", real(2), real(3), real(-4));
    let wrong_normal = sketch.add_point3d("wrong normal", real(3), real(3), real(-5));
    let valid = sketch_symmetry_builders::symmetric_workplane3(
        &mut sketch,
        "workplane symmetry",
        top,
        bottom,
        workplane,
    );
    sketch.add_symmetric_workplane3("violated midpoint", top, wrong_midpoint, workplane);
    sketch.add_symmetric_workplane3("violated normal", top, wrong_normal, workplane);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Symmetry);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::WorkplaneSymmetryPolynomial
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 15);
    assert_eq!(lowered.rows.len(), 15);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(lowered.rows[1..5].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::WorkplaneSymmetryPolynomial)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert_eq!(certification.rows[6].signed_residual, Some(real(1)));
    assert_eq!(certification.rows[13].signed_residual, Some(real(1)));
    assert!(matches!(
        certification.rows[6].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[13].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 5);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::WorkplaneSymmetryMidpointPlanePolynomial
    );
    assert!(forms.forms[2..].iter().all(|form| {
        form.kind == SketchResidualFormKind::WorkplaneSymmetryNormalOffsetPolynomial
            && form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::WorkplaneSymmetryPolynomial)
    }));
}

/// Invalid handles retain their own diagnostics while the valid reflection still emits its quaternion guard and four incidence equations.
#[test]
fn sketch_workplane_symmetry_relations_report_stale_wrong_and_non_3d_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("xy workplane", origin, normal);
    let a = sketch.add_point3d("a", real(0), real(0), real(1));
    let b = sketch.add_point3d("b", real(0), real(0), real(-1));
    let point2 = sketch.add_point2d("point2", real(0), real(0));
    sketch.add_symmetric_workplane3("missing workplane", a, b, SketchEntityHandle(999));
    sketch.add_symmetric_workplane3("wrong workplane family", a, b, a);
    sketch.add_symmetric_workplane3("non 3d point", point2, b, workplane);
    sketch.add_symmetric_workplane3("valid control", a, b, workplane);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 5);
    assert_eq!(lowered.rows.len(), 8);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: a,
            expected: "workplane"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: point2,
            expected: "3D point"
        }
    );
    assert!(lowered.rows[3..].iter().all(|row| {
        row.status == SketchGeneratedRowStatus::Generated
            && matches!(
                row.strategy,
                Some(
                    SketchResidualStrategy::WorkplaneUnitQuaternion
                        | SketchResidualStrategy::WorkplaneSymmetryPolynomial
                )
            )
    }));
}

/// The quaternion (2, 0, 0, 0) has squared norm four. Its failed unit guard invalidates a pair with otherwise symmetric heights.
#[test]
fn sketch_workplane_symmetry_keeps_nonunit_frame_as_proof_row() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let nonunit = sketch.add_normal3d("nonunit", real(2), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("bad workplane", origin, nonunit);
    let a = sketch.add_point3d("a", real(0), real(0), real(3));
    let b = sketch.add_point3d("b", real(0), real(0), real(-3));
    sketch.add_symmetric_workplane3("nonunit symmetry", a, b, workplane);

    let lowered = lower_and_check_forms(&sketch);
    assert!(lowered.all_generated());
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert_eq!(certification.rows[0].signed_residual, Some(real(3)));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// A 3–4–5 displacement in the closed window [4, 6] gives signed squared
/// residuals 16 − 25 and 25 − 36 in the certification report.
#[test]
fn sketch_point_distance_ranges_lower_to_exact_squared_inequalities() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(3), real(4));
    let range = sketch_distance_builders::point_point_distance_range(
        &mut sketch,
        "clearance window",
        a,
        b,
        Some(real(4)),
        Some(real(6)),
    );

    assert_eq!(range.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        range.strategy,
        SketchResidualStrategy::BoundedSquaredDistance
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 2);
    assert_eq!(lowered.rows.len(), 2);
    assert_eq!(
        lowered.problem.constraints[0].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(
        lowered.problem.constraints[1].kind,
        ConstraintKind::LessOrEqual
    );
    assert!(lowered.rows.iter().all(|row| {
        row.status == SketchGeneratedRowStatus::Generated
            && row.strategy == Some(SketchResidualStrategy::BoundedSquaredDistance)
    }));

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert!(certification.all_satisfied());
    assert_eq!(certification.rows[0].signed_residual, Some(real(-9)));
    assert_eq!(certification.rows[1].signed_residual, Some(real(-11)));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
}

/// Negative or inverted bounds, an unbounded measurement, and a stale point
/// each produce their own diagnostic row with no executable constraint.
#[test]
fn sketch_point_distance_ranges_report_invalid_empty_and_stale_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(1), real(0));
    sketch.add_point_point_distance_range("negative lower", a, b, Some(real(-1)), None);
    sketch.add_point_point_distance_range("inverted", a, b, Some(real(6)), Some(real(4)));
    sketch.add_point_point_distance_range("empty", a, b, None, None);
    sketch.add_point_point_distance_range(
        "stale",
        a,
        SketchEntityHandle(999),
        Some(real(0)),
        Some(real(2)),
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 4);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
}

/// Two translated 3–4–5 segments and equal radii certify equality. A segment
/// of length two and a radius of seven violate their respective rows.
#[test]
fn sketch_equal_length_and_radius_relations_lower_to_exact_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a0 = sketch.add_point2d("a0", real(0), real(0));
    let a1 = sketch.add_point2d("a1", real(3), real(4));
    let b0 = sketch.add_point2d("b0", real(10), real(1));
    let b1 = sketch.add_point2d("b1", real(13), real(5));
    let c1 = sketch.add_point2d("c1", real(12), real(1));
    let line_a = sketch.add_line_segment2("line a", a0, a1);
    let line_b = sketch.add_line_segment2("line b", b0, b1);
    let short = sketch.add_line_segment2("short", b0, c1);
    let radius = sketch.add_distance("radius", real(5));
    let other_radius = sketch.add_distance("other radius", real(5));
    let wrong_radius = sketch.add_distance("wrong radius", real(7));
    let circle = sketch.add_circle2("circle", a0, radius);
    let same_circle = sketch.add_circle2("same circle", b0, other_radius);
    let wrong_circle = sketch.add_circle2("wrong circle", b0, wrong_radius);

    let length_report =
        sketch_distance_builders::equal_length_lines2(&mut sketch, "equal length", line_a, line_b);
    let radius_report =
        sketch_distance_builders::equal_radius2(&mut sketch, "equal radius", circle, same_circle);
    sketch.add_equal_length_lines2("violated length", line_a, short);
    sketch.add_equal_radius2("violated radius", circle, wrong_circle);

    assert_eq!(
        length_report.family,
        hypersolve::SketchConstraintFamily::Distance
    );
    assert_eq!(
        length_report.strategy,
        SketchResidualStrategy::SquaredLineLengthEquality
    );
    assert_eq!(
        radius_report.strategy,
        SketchResidualStrategy::RadiusEquality
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(lowered.rows.len(), 4);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::SquaredLineLengthEquality)
    );
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::RadiusEquality)
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// Shared centers satisfy both coordinate rows. Moving one center horizontally violates only
/// the x row, and a distance entity cannot supply a center.
#[test]
fn sketch_concentric_relations_lower_to_exact_center_rows() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(2), real(3));
    let other = sketch.add_point2d("other", real(7), real(3));
    let start = sketch.add_point2d("start", real(6), real(3));
    let end = sketch.add_point2d("end", real(2), real(7));
    let radius = sketch.add_distance("radius", real(4));
    let circle = sketch.add_circle2("circle", center, radius);
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let bad = sketch.add_circle2("bad circle", other, radius);

    let valid = sketch_distance_builders::concentric2(&mut sketch, "concentric", circle, arc);
    sketch.add_concentric2("bad concentric", circle, bad);
    let wrong = sketch.add_concentric2("wrong concentric", circle, radius);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(valid.strategy, SketchResidualStrategy::Concentricity);

    let lowered = lower_and_check_forms(&sketch);
    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    let forms = sketch.residual_forms_for_constraint(valid.handle);

    assert_eq!(lowered.problem.constraints.len(), 4);
    assert_eq!(lowered.rows.len(), 5);
    assert!(lowered.rows[..4].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::Concentricity)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "circle or circular arc",
        }
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));

    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    for form in forms.forms {
        assert_eq!(
            form.kind,
            SketchResidualFormKind::ConcentricCenterCoordinatePolynomial
        );
        assert_eq!(form.role, SketchResidualFormRole::ExactProof);
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::zero()
        );
    }
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Missing entities, wrong primitive kinds and a malformed radius carrier keep their operand
/// diagnostics through lowering and produce no executable equality.
#[test]
fn sketch_equal_length_and_radius_relations_report_bad_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let line = sketch.add_line_segment2("line", p, q);
    let radius = sketch.add_distance("radius", real(1));
    let circle = sketch.add_circle2("circle", p, radius);
    let bad_circle = sketch.add_circle2("bad circle", p, line);
    sketch.add_equal_length_lines2("missing line", line, SketchEntityHandle(999));
    sketch.add_equal_length_lines2("wrong length input", line, p);
    sketch.add_equal_radius2("missing radius object", circle, SketchEntityHandle(999));
    sketch.add_equal_radius2("wrong radius object", circle, line);
    sketch.add_equal_radius2("wrong radius carrier", circle, bad_circle);
    sketch.add_concentric2("missing concentric", circle, SketchEntityHandle(999));
    sketch.add_concentric2("wrong concentric", circle, line);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 7);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "circle or circular arc"
        }
    );
    assert_eq!(
        lowered.rows[4].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "distance"
        }
    );
    assert_eq!(
        lowered.rows[5].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[6].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "circle or circular arc"
        }
    );
}

/// Combine a 10:5 segment ratio with independent supporting-line distances and check the source
/// strategy and status of each original metric row.
#[test]
fn sketch_length_ratio_and_point_line_distance_lower_to_exact_rows() {
    let mut sketch = SketchSolveProblem::new();
    let a0 = sketch.add_point2d("a0", real(0), real(0));
    let a1 = sketch.add_point2d("a1", real(6), real(8));
    let b0 = sketch.add_point2d("b0", real(10), real(0));
    let b1 = sketch.add_point2d("b1", real(13), real(4));
    let short = sketch.add_line_segment2("short", b0, b1);
    let long = sketch.add_line_segment2("long", a0, a1);
    let near = sketch.add_point2d("near", real(2), real(3));
    let wrong = sketch.add_point2d("wrong", real(2), real(4));
    let x = sketch.add_point2d("x", real(5), real(0));
    let line = sketch.add_line_segment2("x axis", a0, x);
    let three = sketch.add_distance("three", real(3));

    let ratio_report = sketch_distance_builders::length_ratio_lines2(
        &mut sketch,
        "two to one",
        long,
        short,
        real(2),
        real(1),
    );
    let point_line_report = sketch_distance_builders::point_line_distance2(
        &mut sketch,
        "point line",
        near,
        line,
        three,
    );
    sketch.add_length_ratio_lines2("violated ratio", short, long, real(2), real(1));
    sketch.add_point_line_distance2("violated point line", wrong, line, three);

    assert_eq!(
        ratio_report.strategy,
        SketchResidualStrategy::SquaredLineLengthRatio
    );
    assert_eq!(
        point_line_report.strategy,
        SketchResidualStrategy::SquaredPointLineDistance
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 10);
    assert_eq!(lowered.rows.len(), 10);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::SquaredLineLengthRatio)
    );
    assert_eq!(
        lowered.rows[2].strategy,
        Some(SketchResidualStrategy::SquaredPointLineDistance)
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[7].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    // Reversing the 2:1 ratio gives 5² − 4·10². The point at y = 4
    // has squared-distance excess (4² − 3²) times the line's length squared.
    assert_eq!(certification.rows[5].signed_residual, Some(real(-375)));
    assert_eq!(certification.rows[7].signed_residual, Some(real(175)));
}

/// Reject a negative ratio numerator or zero scalar denominator before evaluating line lengths.
/// Missing and wrongly typed metric operands retain their source handles.
#[test]
fn sketch_length_ratio_and_point_line_distance_report_bad_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let line = sketch.add_line_segment2("line", p, q);
    let distance = sketch.add_distance("distance", real(1));
    sketch.add_length_ratio_lines2("negative ratio", line, line, real(-1), real(1));
    sketch.add_length_ratio_lines2("zero denominator", line, line, real(1), real(0));
    sketch.add_length_ratio_lines2(
        "missing line",
        line,
        SketchEntityHandle(999),
        real(1),
        real(1),
    );
    sketch.add_length_ratio_lines2("wrong line", line, p, real(1), real(1));
    sketch.add_point_line_distance2("missing point", SketchEntityHandle(999), line, distance);
    sketch.add_point_line_distance2("wrong point", line, line, distance);
    sketch.add_point_line_distance2("wrong distance", p, line, line);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 7);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[4].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[5].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "point"
        }
    );
    assert_eq!(
        lowered.rows[6].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "distance"
        }
    );
}

/// Check the 7 − 4 = 3 branch, its reversal and two wrong distance parameters against the planar
/// residual rows.
#[test]
fn sketch_length_difference_relations_lower_to_exact_polynomial_and_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let long_end = sketch.add_point2d("long end", real(7), real(0));
    let short_end = sketch.add_point2d("short end", real(4), real(0));
    let wrong_end = sketch.add_point2d("wrong end", real(6), real(0));
    let longer = sketch.add_line_segment2("longer", origin, long_end);
    let shorter = sketch.add_line_segment2("shorter", origin, short_end);
    let wrong = sketch.add_line_segment2("wrong", origin, wrong_end);
    let three = sketch.add_distance("three", real(3));
    let two = sketch.add_distance("two", real(2));
    let length_difference = sketch_distance_builders::length_difference_lines2(
        &mut sketch,
        "length difference",
        longer,
        shorter,
        three,
    );
    sketch.add_length_difference_lines2("swapped branch", shorter, longer, three);
    sketch.add_length_difference_lines2("wrong difference", longer, wrong, three);
    sketch.add_length_difference_lines2("different distance", longer, wrong, two);

    assert_eq!(
        length_difference.strategy,
        SketchResidualStrategy::SquaredLineLengthDifference
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 12);
    assert_eq!(lowered.rows.len(), 12);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::SquaredLineLengthDifference)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[6].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[9].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    // The squared row factors as ((L − S)² − d²)((L + S)² − d²).
    // The two normalized guards are S² + d² − L² and −d.
    let expected = [0, -24, -3, 0, 42, -3, -1280, -4, -3, -495, -9, -2];
    for (row, value) in certification.rows.iter().zip(expected) {
        assert_eq!(row.signed_residual, Some(real(value)));
    }
}

/// Report the missing longer line, wrongly typed shorter line and invalid distance carrier
/// on their respective constraints before generating difference or branch rows.
#[test]
fn sketch_length_difference_relations_report_bad_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let line = sketch.add_line_segment2("line", p, q);
    let distance = sketch.add_distance("distance", real(1));
    sketch.add_length_difference_lines2("missing longer", SketchEntityHandle(999), line, distance);
    sketch.add_length_difference_lines2("wrong shorter", line, p, distance);
    sketch.add_length_difference_lines2("wrong distance", line, line, line);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 3);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "distance"
        }
    );
}

/// Replay matching and violated length-to-line and line-distance comparisons and track their source rows.
#[test]
fn sketch_equal_point_line_distance_relations_lower_to_exact_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let x_axis_end = sketch.add_point2d("x axis end", real(5), real(0));
    let three_line_end = sketch.add_point2d("three line end", real(3), real(0));
    let x_axis = sketch.add_line_segment2("x axis", origin, x_axis_end);
    let length_three = sketch.add_line_segment2("length three", origin, three_line_end);
    let distance_point = sketch.add_point2d("distance point", real(2), real(3));
    let other_line_start = sketch.add_point2d("other line start", real(0), real(10));
    let other_line_end = sketch.add_point2d("other line end", real(5), real(10));
    let other_line = sketch.add_line_segment2("other line", other_line_start, other_line_end);
    let equal_point = sketch.add_point2d("equal point", real(2), real(13));
    let wrong_point = sketch.add_point2d("wrong point", real(2), real(14));

    let length_report = sketch_distance_builders::equal_length_point_line_distance2(
        &mut sketch,
        "length equals distance",
        length_three,
        distance_point,
        x_axis,
    );
    let equal_distance_report = sketch_distance_builders::equal_point_line_distances2(
        &mut sketch,
        "equal point-line distances",
        distance_point,
        x_axis,
        equal_point,
        other_line,
    );
    sketch.add_equal_length_point_line_distance2(
        "violated length distance",
        x_axis,
        distance_point,
        other_line,
    );
    sketch.add_equal_point_line_distances2(
        "violated point-line distances",
        distance_point,
        x_axis,
        wrong_point,
        other_line,
    );

    assert_eq!(
        length_report.strategy,
        SketchResidualStrategy::SquaredLineLengthPointLineDistance
    );
    assert_eq!(
        equal_distance_report.strategy,
        SketchResidualStrategy::SquaredEqualPointLineDistances
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 10);
    assert_eq!(lowered.rows.len(), 10);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::SquaredLineLengthPointLineDistance)
    );
    assert_eq!(
        lowered.rows[2].strategy,
        Some(SketchResidualStrategy::SquaredEqualPointLineDistances)
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[7].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    // Both supports have squared length 25. The violated distances are 7
    // versus a length of 5, and 3 versus 4 on their respective supports.
    let expected = [0, -25, 0, -25, -25, -600, -25, -4375, -25, -25];
    for (row, value) in certification.rows.iter().zip(expected) {
        assert_eq!(row.signed_residual, Some(real(value)));
    }
}

/// Both executable lowering and form extraction must diagnose the same invalid point or line
/// in either argument position without publishing partial comparison expressions.
#[test]
fn sketch_equal_point_line_distance_relations_report_bad_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let p = sketch.add_point2d("p", real(0), real(0));
    let q = sketch.add_point2d("q", real(1), real(0));
    let line = sketch.add_line_segment2("line", p, q);
    sketch.add_equal_length_point_line_distance2(
        "missing length line",
        SketchEntityHandle(999),
        p,
        line,
    );
    sketch.add_equal_length_point_line_distance2("wrong point", line, line, line);
    sketch.add_equal_length_point_line_distance2("wrong distance line", line, p, p);
    sketch.add_equal_point_line_distances2(
        "missing first point",
        SketchEntityHandle(999),
        line,
        p,
        line,
    );
    sketch.add_equal_point_line_distances2("wrong first line", p, p, q, line);
    sketch.add_equal_point_line_distances2("wrong second point", p, line, line, line);
    sketch.add_equal_point_line_distances2("wrong second line", p, line, q, q);

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 7);
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "point"
        }
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
    assert_eq!(
        lowered.rows[4].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: p,
            expected: "2D line segment"
        }
    );
    assert_eq!(
        lowered.rows[5].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: line,
            expected: "point"
        }
    );
    assert_eq!(
        lowered.rows[6].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: q,
            expected: "2D line segment"
        }
    );
    for diagnostic in &lowered.rows {
        let forms = sketch.residual_forms_for_constraint(diagnostic.constraint);
        assert_eq!(forms.status, SketchResidualFormsStatus::InvalidInputs);
        assert!(forms.forms.is_empty());
        assert_eq!(
            forms.diagnostics.as_slice(),
            std::slice::from_ref(diagnostic)
        );
    }
}

/// Check each domain in parameter and declaration order, including an empty
/// closed interval, a zero period and a value beyond its angular upper bound.
#[test]
fn sketch_parameter_domain_preflight_certifies_valid_invalid_and_empty_bounds() {
    let mut sketch = SketchSolveProblem::new();
    let positive = sketch.add_parameter("positive radius", real(3));
    let negative = sketch.add_parameter("negative distance", real(-1));
    let zero = sketch.add_parameter("zero length", real(0));
    let angle = sketch.add_parameter("angle", real(5));
    let periodic = sketch.add_parameter("periodic", real(17));

    assert!(sketch.add_parameter_domain(positive, SketchParameterDomain::Positive));
    assert!(sketch.add_parameter_domain(negative, SketchParameterDomain::Nonnegative));
    assert!(sketch.add_parameter_domain(zero, SketchParameterDomain::Nonzero));
    assert!(sketch.add_parameter_domain(
        angle,
        SketchParameterDomain::AngularRange {
            lower: real(0),
            upper: real(4),
        },
    ));
    assert!(sketch.add_parameter_domain(
        periodic,
        SketchParameterDomain::Periodic { period: real(0) },
    ));
    assert!(sketch.add_parameter_domain(
        positive,
        SketchParameterDomain::Bounded {
            lower: Some(real(5)),
            upper: Some(real(4)),
        },
    ));

    let report = preflight_sketch_parameter_domains(&sketch);

    assert_eq!(report.parameter_count, 5);
    assert_eq!(report.checks.len(), 6);
    assert_eq!(report.certified_valid_checks, 1);
    assert_eq!(report.certified_invalid_checks, 5);
    assert_eq!(report.unknown_checks, 0);
    assert!(report.has_certified_invalid_domain());
    assert!(!report.all_certified_valid());
    assert_eq!(report.checks[0].kind, SketchParameterDomainKind::Positive);
    assert_eq!(
        report.checks[0].status,
        SketchParameterDomainStatus::CertifiedValid
    );
    assert_eq!(
        report.checks[1].status,
        SketchParameterDomainStatus::CertifiedInvalid
    );
    use SketchParameterDomainKind::{
        AngularRange, Bounded, Nonnegative, Nonzero, Periodic, Positive,
    };
    let expected = [
        (positive, 0, Positive, 3),
        (positive, 1, Bounded, 3),
        (negative, 0, Nonnegative, -1),
        (zero, 0, Nonzero, 0),
        (angle, 0, AngularRange, 5),
        (periodic, 0, Periodic, 17),
    ];
    for (row, (parameter, ordinal, kind, value)) in report.checks.iter().zip(expected) {
        assert_eq!(
            (row.parameter, row.domain_index, row.kind),
            (parameter, ordinal, kind)
        );
        assert_eq!(row.value, real(value));
    }
}

/// Locking a known parameter fixes the lowered variable and retains its exact
/// value in preflight. An unknown handle cannot acquire a lock.
#[test]
fn sketch_parameter_domain_lock_marks_lowered_variable_fixed() {
    let mut sketch = SketchSolveProblem::new();
    let parameter = sketch.add_parameter("locked", real(11));

    assert!(sketch.lock_parameter(parameter));
    assert!(!sketch.lock_parameter(hypersolve::SketchParameterHandle(999)));
    let report = preflight_sketch_parameter_domains(&sketch);
    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(report.checks.len(), 1);
    assert_eq!(report.checks[0].kind, SketchParameterDomainKind::Locked);
    assert_eq!(
        report.checks[0].status,
        SketchParameterDomainStatus::CertifiedValid
    );
    assert_eq!(report.checks[0].parameter, parameter);
    assert_eq!(report.checks[0].value, real(11));
    assert!(lowered.problem.variables[0].fixed);
}

/// Check the squared witnesses for coincident endpoints, zero radius, and
/// normal length. Each workplane inherits its normal's squared length.
#[test]
fn sketch_degeneracy_preflight_explains_entity_level_degeneracies() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let same = sketch.add_point2d("same", real(0), real(0));
    let unit_x = sketch.add_point2d("unit x", real(1), real(0));
    let zero_distance = sketch.add_distance("zero radius", real(0));
    let unit_normal = sketch.add_normal2d("unit normal", real(1), real(0));
    let nonunit_normal = sketch.add_normal3d("bad normal", real(2), real(0), real(0), real(0));
    let zero_line = sketch.add_line_segment2("zero line", origin, same);
    let good_line = sketch.add_line_segment2("good line", origin, unit_x);
    let zero_circle = sketch.add_circle2("zero circle", origin, zero_distance);
    let full_arc = sketch.add_arc_of_circle2("full arc", origin, same, same, zero_distance);
    let singular_workplane = sketch.add_workplane("singular wp", origin, nonunit_normal);
    let good_workplane = sketch.add_workplane("good wp", origin, unit_normal);

    let report = preflight_sketch_degeneracies(&sketch);

    assert_eq!(report.entity_count, sketch.entities().len());
    assert_eq!(report.certified_degenerate_checks, 5);
    assert_eq!(report.invalid_reference_checks, 0);
    assert!(report.has_certified_degeneracy());
    for (entity, witness, related) in [
        (zero_line, 0, &[origin, same][..]),
        (good_line, 1, &[origin, unit_x]),
        (zero_circle, 0, &[origin, zero_distance]),
        (full_arc, 0, &[origin, same, same, zero_distance]),
        (unit_normal, 1, &[]),
        (nonunit_normal, 4, &[]),
        (singular_workplane, 4, &[origin, nonunit_normal]),
        (good_workplane, 1, &[origin, unit_normal]),
    ] {
        let row = report
            .checks
            .iter()
            .find(|row| row.entity == entity)
            .unwrap();
        assert_eq!(row.witness, Some(real(witness)));
        assert_eq!(row.related_entities, related);
    }
    assert!(report.checks.iter().any(|check| {
        check.entity == zero_line
            && check.kind == SketchDegeneracyKind::ZeroLengthLineSegment2
            && check.status == SketchDegeneracyStatus::CertifiedDegenerate
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == good_line
            && check.kind == SketchDegeneracyKind::ZeroLengthLineSegment2
            && check.status == SketchDegeneracyStatus::CertifiedNondegenerate
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == zero_circle
            && check.kind == SketchDegeneracyKind::ZeroRadiusCircle2
            && check.status == SketchDegeneracyStatus::CertifiedDegenerate
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == full_arc
            && check.kind == SketchDegeneracyKind::FullCircleArc2
            && check.status == SketchDegeneracyStatus::CertifiedDegenerate
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == nonunit_normal
            && check.kind == SketchDegeneracyKind::NonunitNormal3
            && check.status == SketchDegeneracyStatus::CertifiedDegenerate
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == singular_workplane
            && check.kind == SketchDegeneracyKind::SingularWorkplane
            && check.status == SketchDegeneracyStatus::CertifiedDegenerate
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == good_workplane
            && check.kind == SketchDegeneracyKind::SingularWorkplane
            && check.status == SketchDegeneracyStatus::CertifiedNondegenerate
    }));
}

/// Missing endpoints and ill-typed radius or normal handles keep their source
/// references in the diagnostic. None of these rows can supply a scalar witness.
#[test]
fn sketch_degeneracy_preflight_reports_stale_and_wrong_references() {
    let mut sketch = SketchSolveProblem::new();
    let point = sketch.add_point2d("p", real(0), real(0));
    let distance = sketch.add_distance("d", real(1));
    let stale_line = sketch.add_line_segment2("stale line", point, SketchEntityHandle(999));
    let wrong_circle = sketch.add_circle2("wrong circle", point, point);
    let wrong_workplane = sketch.add_workplane("wrong wp", point, distance);

    let report = preflight_sketch_degeneracies(&sketch);

    assert_eq!(report.invalid_reference_checks, 3);
    for (entity, related) in [
        (stale_line, [point, SketchEntityHandle(999)]),
        (wrong_circle, [point, point]),
        (wrong_workplane, [point, distance]),
    ] {
        let row = report
            .checks
            .iter()
            .find(|row| row.entity == entity)
            .unwrap();
        assert_eq!(row.related_entities, related);
        assert_eq!(row.witness, None);
    }
    assert!(report.checks.iter().any(|check| {
        check.entity == stale_line
            && matches!(
                check.status,
                SketchDegeneracyStatus::MissingEntity {
                    handle: SketchEntityHandle(999)
                }
            )
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == wrong_circle
            && matches!(
                check.status,
                SketchDegeneracyStatus::WrongEntityKind {
                    handle,
                    expected: "distance"
                } if handle == point
            )
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == wrong_workplane
            && matches!(
                check.status,
                SketchDegeneracyStatus::WrongEntityKind {
                    handle,
                    expected: "normal"
                } if handle == distance
            )
    }));
}

/// Lift (3, 4) to (13, 24, 30) through a translated identity frame and project it back,
/// checking all three basis axes.
#[test]
fn sketch_workplane_frame_reports_exact_quaternion_axes_and_lift_project() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(10), real(20), real(30));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let point2 = sketch.add_point2d("uv", real(3), real(4));
    let point3 = sketch.add_point3d("xyz", real(13), real(24), real(30));

    let frame = sketch_workplane_frame(&sketch, workplane);

    assert_eq!(frame.status, SketchWorkplaneFrameStatus::Certified);
    assert_eq!(
        frame.origin_coordinates,
        Some([real(10), real(20), real(30)])
    );
    assert_eq!(frame.u_axis, Some([real(1), real(0), real(0)]));
    assert_eq!(frame.v_axis, Some([real(0), real(1), real(0)]));
    assert_eq!(frame.n_axis, Some([real(0), real(0), real(1)]));

    let lift = lift_sketch_point2_to_workplane3(&sketch, workplane, point2);
    assert_eq!(lift.status, SketchWorkplaneFrameStatus::Certified);
    assert_eq!(
        lift.lifted_coordinates,
        Some([real(13), real(24), real(30)])
    );

    let project = project_sketch_point3_to_workplane2(&sketch, workplane, point3);
    assert_eq!(project.status, SketchWorkplaneFrameStatus::Certified);
    assert_eq!(project.projected_coordinates, Some([real(3), real(4)]));
}

/// Replay the unit-quaternion and squared-distance equations for a projected distance of five.
/// The true-distance expression carries a proposal-only role.
#[test]
fn sketch_projected_distance_lowers_unit_guard_and_exact_projection_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(10), real(20), real(30));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", real(10), real(20), real(30));
    let b = sketch.add_point3d("b", real(13), real(24), real(99));
    let distance = sketch.add_distance("projected five", real(5));
    let constraint =
        sketch.add_projected_point_point_distance("projected distance", workplane, a, b, distance);

    let report = lower_and_check_forms(&sketch);

    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 2);
    assert_eq!(
        report
            .rows
            .iter()
            .map(|row| row.constraint)
            .collect::<Vec<_>>(),
        vec![constraint, constraint]
    );
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedDistance)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(certification.all_satisfied());
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(constraint);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedDistancePolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::TrueProjectedDistanceProposal
    );
    assert_eq!(forms.forms[2].role, SketchResidualFormRole::ProposalOnly);
}

/// Compare two pairs of spatial points in workplane coordinates. Check satisfied and violated
/// squared equalities and the diagnostic for a planar point operand.
#[test]
fn sketch_projected_equal_point_point_distances3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(10), real(20), real(30));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", real(10), real(20), real(30));
    let b = sketch.add_point3d("b", real(13), real(24), real(99));
    let c = sketch.add_point3d("c", real(-10), real(7), real(-88));
    let d = sketch.add_point3d("d", real(-7), real(11), real(12));
    let bad = sketch.add_point3d("bad", real(-6), real(11), real(12));
    let valid = sketch_distance_builders::projected_equal_point_point_distances3(
        &mut sketch,
        "projected equal point distances",
        workplane,
        a,
        b,
        c,
        d,
    );
    sketch.add_projected_equal_point_point_distances3(
        "violated projected equal point distances",
        workplane,
        a,
        b,
        c,
        bad,
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedEqualPointPointDistances
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 4);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedEqualPointPointDistances)
    );
    assert_eq!(
        report.rows[3].strategy,
        Some(SketchResidualStrategy::SquaredProjectedEqualPointPointDistances)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedEqualPointPointDistancesPolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);

    let wrong_2d = sketch.add_point2d("wrong 2d", real(0), real(0));
    let wrong = sketch.add_projected_equal_point_point_distances3(
        "wrong point",
        workplane,
        a,
        wrong_2d,
        c,
        d,
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert!(!wrong_forms.diagnostics.is_empty());
}

/// Compare projected point separation with a retained arc radius. Check the frame guard, the
/// violated candidate and the wrong-family radius reference.
#[test]
fn sketch_projected_point_radius_equality_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(10), real(20), real(30));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", real(10), real(20), real(30));
    let b = sketch.add_point3d("b", real(13), real(24), real(99));
    let bad = sketch.add_point3d("bad", real(16), real(20), real(99));
    let center = sketch.add_point2d("center", real(2), real(3));
    let start = sketch.add_point2d("start", real(5), real(7));
    let end = sketch.add_point2d("end", real(-2), real(6));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);

    let valid = sketch_distance_builders::projected_point_radius_equality3(
        &mut sketch,
        "projected point radius equality",
        workplane,
        a,
        b,
        arc,
    );
    sketch.add_projected_point_radius_equality3(
        "bad projected point radius equality",
        workplane,
        a,
        bad,
        arc,
    );
    let wrong = sketch.add_projected_point_radius_equality3(
        "wrong projected point radius equality",
        workplane,
        a,
        b,
        radius,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedPointRadiusEquality
    );
    assert_eq!(
        valid.kind,
        SketchConstraintKind::ProjectedPointRadiusEquality3 {
            workplane,
            a,
            b,
            curve: arc,
        }
    );

    let report = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );

    assert_eq!(report.problem.constraints.len(), 4);
    assert_eq!(report.rows.len(), 5);
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointRadiusEquality)
    );
    assert_eq!(
        report.rows[3].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointRadiusEquality)
    );
    assert_eq!(
        report.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "circle or circular arc",
        }
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointRadiusEqualityPolynomial
    );
    assert_eq!(
        forms.forms[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointRadiusEquality)
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Replay lower and upper bounds on squared projected point separation, checking the sign of
/// each inequality for an accepted and a violating candidate.
#[test]
fn sketch_projected_distance_ranges_lower_to_exact_squared_inequalities() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(10), real(20), real(30));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", real(10), real(20), real(30));
    let b = sketch.add_point3d("b", real(13), real(24), real(99));
    let bad = sketch.add_point3d("bad", real(20), real(20), real(-7));
    let range = sketch_distance_builders::projected_point_point_distance_range(
        &mut sketch,
        "projected clearance window",
        workplane,
        a,
        b,
        Some(real(4)),
        Some(real(6)),
    );
    sketch.add_projected_point_point_distance_range(
        "violated projected clearance window",
        workplane,
        a,
        bad,
        Some(real(0)),
        Some(real(6)),
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(range.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        range.strategy,
        SketchResidualStrategy::BoundedSquaredProjectedDistance
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(
        report.problem.constraints[1].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(
        report.problem.constraints[2].kind,
        ConstraintKind::LessOrEqual
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedDistance)
    );
    assert_eq!(
        report.rows[5].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedDistance)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(range.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedDistanceLowerBound
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::SquaredProjectedDistanceUpperBound
    );
}

/// Check source diagnostics for negative and inverted projected-distance bounds, a range with
/// neither bound and a stale point handle.
#[test]
fn sketch_projected_distance_ranges_report_invalid_empty_and_stale_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", real(0), real(0), real(0));
    let b = sketch.add_point3d("b", real(1), real(0), real(5));
    sketch.add_projected_point_point_distance_range(
        "negative lower",
        workplane,
        a,
        b,
        Some(real(-1)),
        None,
    );
    sketch.add_projected_point_point_distance_range(
        "inverted",
        workplane,
        a,
        b,
        Some(real(6)),
        Some(real(4)),
    );
    sketch.add_projected_point_point_distance_range("empty", workplane, a, b, None, None);
    sketch.add_projected_point_point_distance_range(
        "stale",
        workplane,
        a,
        SketchEntityHandle(999),
        Some(real(0)),
        Some(real(2)),
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 4);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedDistance)
    );
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
}

/// A nonunit quaternion violates the projected-distance frame guard. A point supplied as the
/// workplane yields a typed reference diagnostic.
#[test]
fn sketch_projected_distance_reports_bad_workplanes_and_nonunit_frames() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let nonunit = sketch.add_normal3d("nonunit", real(2), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, nonunit);
    let a = sketch.add_point3d("a", real(0), real(0), real(0));
    let b = sketch.add_point3d("b", real(3), real(0), real(7));
    let distance = sketch.add_distance("d", real(3));
    sketch.add_projected_point_point_distance("nonunit projected", workplane, a, b, distance);

    let report = lower_and_check_forms(&sketch);
    assert!(report.all_generated());
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let wrong_workplane = sketch.add_point2d("not a workplane", real(0), real(0));
    sketch.add_projected_point_point_distance(
        "wrong workplane projected",
        wrong_workplane,
        a,
        b,
        distance,
    );
    let wrong = lower_and_check_forms(&sketch);
    assert!(wrong.rows.iter().any(|row| {
        matches!(
            row.status,
            SketchGeneratedRowStatus::WrongEntityKind {
                handle,
                expected: "workplane"
            } if handle == wrong_workplane
        )
    }));
}

/// Check unsigned distance and proposal forms under projection, including a wrong line type.
#[test]
fn sketch_projected_point_line_distance_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(10));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let point = sketch.add_point3d("point", real(2), real(3), real(17));
    let line_start = sketch.add_point3d("line start", real(0), real(0), real(-5));
    let line_end = sketch.add_point3d("line end", real(4), real(0), real(99));
    let bad_point = sketch.add_point3d("bad point", real(2), real(4), real(17));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let distance = sketch.add_distance("distance three", real(3));
    let valid = sketch_distance_builders::projected_point_line_distance(
        &mut sketch,
        "projected point-line",
        workplane,
        point,
        line,
        distance,
    );
    sketch.add_projected_point_line_distance(
        "bad projected point-line",
        workplane,
        bad_point,
        line,
        distance,
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.family,
        hypersolve::sketch_builders::SketchConstraintFamily::Distance
    );
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedPointLineDistance
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 8);
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointLineDistance)
    );
    assert_eq!(
        report.rows[5].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointLineDistance)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 6);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointLineDistancePolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedPointLineSignedDistancePositiveProposal
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ProjectedPointLineSignedDistanceNegativeProposal
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
    assert_eq!(forms.forms[2].role, SketchResidualFormRole::ProposalOnly);

    let wrong_line = sketch.add_line_segment2("wrong 2d line", line_start, line_end);
    let bad = sketch.add_projected_point_line_distance(
        "wrong line family",
        workplane,
        point,
        wrong_line,
        distance,
    );
    let bad_forms = sketch.residual_forms_for_constraint(bad);
    assert_eq!(bad_forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert!(!bad_forms.diagnostics.is_empty());
}

/// Check the radius comparison and a wrong curve reference in the same lowering report.
#[test]
fn sketch_projected_point_line_radius_equality_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(10));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let point = sketch.add_point3d("point", real(2), real(3), real(17));
    let bad_point = sketch.add_point3d("bad point", real(2), real(4), real(17));
    let line_start = sketch.add_point3d("line start", real(0), real(0), real(-5));
    let line_end = sketch.add_point3d("line end", real(4), real(0), real(99));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let center = sketch.add_point2d("center", real(2), real(3));
    let start = sketch.add_point2d("start", real(5), real(3));
    let end = sketch.add_point2d("end", real(2), real(6));
    let radius = sketch.add_distance("radius", real(3));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);

    let valid = sketch_distance_builders::projected_point_line_radius_equality3(
        &mut sketch,
        "projected point-line radius equality",
        workplane,
        point,
        line,
        arc,
    );
    sketch.add_projected_point_line_radius_equality3(
        "bad projected point-line radius equality",
        workplane,
        bad_point,
        line,
        arc,
    );
    let wrong = sketch.add_projected_point_line_radius_equality3(
        "wrong projected point-line radius equality",
        workplane,
        point,
        line,
        radius,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality
    );
    assert_eq!(
        valid.kind,
        SketchConstraintKind::ProjectedPointLineRadiusEquality3 {
            workplane,
            point,
            line,
            curve: arc,
        }
    );

    let report = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );

    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(report.rows.len(), 7);
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality)
    );
    assert_eq!(
        report.rows[4].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality)
    );
    assert_eq!(
        report.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "circle or circular arc",
        }
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointLineRadiusEqualityPolynomial
    );
    assert_eq!(
        forms.forms[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality)
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Replay inclusive projected bounds and identify the violated upper row by source order.
#[test]
fn sketch_projected_point_line_distance_ranges_lower_to_exact_inequalities() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(10));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let point = sketch.add_point3d("point", real(2), real(3), real(17));
    let line_start = sketch.add_point3d("line start", real(0), real(0), real(-5));
    let line_end = sketch.add_point3d("line end", real(4), real(0), real(99));
    let bad_point = sketch.add_point3d("bad point", real(2), real(8), real(17));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let valid = sketch_distance_builders::projected_point_line_distance_range(
        &mut sketch,
        "projected point-line clearance window",
        workplane,
        point,
        line,
        Some(real(2)),
        Some(real(4)),
    );
    sketch.add_projected_point_line_distance_range(
        "violated projected point-line clearance window",
        workplane,
        bad_point,
        line,
        Some(real(0)),
        Some(real(4)),
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 8);
    assert_eq!(
        report.problem.constraints[1].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(
        report.problem.constraints[2].kind,
        ConstraintKind::LessOrEqual
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance)
    );
    assert_eq!(
        report.rows[6].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[6].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointLineDistanceLowerBound
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::SquaredProjectedPointLineDistanceUpperBound
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
}

/// For projected point-to-line distance, check negative and inverted bounds, a reference-only
/// unbounded declaration and a missing operand.
#[test]
fn sketch_projected_point_line_distance_ranges_report_invalid_empty_and_stale_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let point = sketch.add_point3d("point", real(0), real(3), real(9));
    let line_start = sketch.add_point3d("line start", real(0), real(0), real(0));
    let line_end = sketch.add_point3d("line end", real(4), real(0), real(7));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    sketch.add_projected_point_line_distance_range(
        "negative lower",
        workplane,
        point,
        line,
        Some(real(-1)),
        None,
    );
    sketch.add_projected_point_line_distance_range(
        "inverted",
        workplane,
        point,
        line,
        Some(real(6)),
        Some(real(4)),
    );
    sketch.add_projected_point_line_distance_range("empty", workplane, point, line, None, None);
    sketch.add_projected_point_line_distance_range(
        "stale",
        workplane,
        point,
        SketchEntityHandle(999),
        Some(real(0)),
        Some(real(2)),
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 4);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance)
    );
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
}

/// Compare squared lengths of projected spatial lines. Replay equal and unequal examples and
/// reject a planar line used as a spatial operand.
#[test]
fn sketch_projected_equal_length_lines3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a0 = sketch.add_point3d("a0", real(0), real(0), real(7));
    let a1 = sketch.add_point3d("a1", real(3), real(4), real(11));
    let b0 = sketch.add_point3d("b0", real(10), real(10), real(-2));
    let b1 = sketch.add_point3d("b1", real(15), real(10), real(99));
    let bad0 = sketch.add_point3d("bad0", real(0), real(0), real(0));
    let bad1 = sketch.add_point3d("bad1", real(6), real(0), real(0));
    let a = sketch.add_line_segment3("a", a0, a1);
    let b = sketch.add_line_segment3("b", b0, b1);
    let bad = sketch.add_line_segment3("bad", bad0, bad1);
    let valid = sketch_distance_builders::projected_equal_length_lines3(
        &mut sketch,
        "projected equal length",
        workplane,
        a,
        b,
    );
    sketch.add_projected_equal_length_lines3("projected unequal length", workplane, a, bad);

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedLineLengthEquality
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 4);
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthEquality)
    );
    assert_eq!(
        report.rows[3].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthEquality)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthEqualityPolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);

    let p2a = sketch.add_point2d("wrong 2d a", real(0), real(0));
    let p2b = sketch.add_point2d("wrong 2d b", real(1), real(0));
    let wrong_line = sketch.add_line_segment2("wrong 2d line", p2a, p2b);
    let wrong = sketch.add_projected_equal_length_lines3("wrong family", workplane, wrong_line, b);
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert!(!wrong_forms.diagnostics.is_empty());
}

/// Compare the squared length of a projected spatial line with a circular arc’s squared radius.
/// Check the violated equation and wrong-family diagnostic.
#[test]
fn sketch_projected_line_radius_equality_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let line0 = sketch.add_point3d("line0", real(2), real(3), real(17));
    let line1 = sketch.add_point3d("line1", real(5), real(7), real(29));
    let bad1 = sketch.add_point3d("bad1", real(8), real(3), real(29));
    let line = sketch.add_line_segment3("line", line0, line1);
    let bad_line = sketch.add_line_segment3("bad line", line0, bad1);
    let center = sketch.add_point2d("center", real(10), real(10));
    let start = sketch.add_point2d("start", real(13), real(14));
    let end = sketch.add_point2d("end", real(6), real(13));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);

    let valid = sketch_distance_builders::projected_line_radius_equality3(
        &mut sketch,
        "projected line radius equality",
        workplane,
        line,
        arc,
    );
    sketch.add_projected_line_radius_equality3(
        "bad projected line radius equality",
        workplane,
        bad_line,
        arc,
    );
    let wrong = sketch.add_projected_line_radius_equality3(
        "wrong projected line radius equality",
        workplane,
        line,
        radius,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedLineRadiusEquality
    );
    assert_eq!(
        valid.kind,
        SketchConstraintKind::ProjectedLineRadiusEquality3 {
            workplane,
            line,
            curve: arc,
        }
    );

    let report = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );

    assert_eq!(report.problem.constraints.len(), 4);
    assert_eq!(report.rows.len(), 5);
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineRadiusEquality)
    );
    assert_eq!(
        report.rows[3].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineRadiusEquality)
    );
    assert_eq!(
        report.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "circle or circular arc",
        }
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 2);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineRadiusEqualityPolynomial
    );
    assert_eq!(
        forms.forms[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineRadiusEquality)
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Lower the two ends of a projected line-length window to signed inequalities and replay an
/// in-range line and a line outside the window.
#[test]
fn sketch_projected_line_length_ranges_lower_to_exact_inequalities() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let line_start = sketch.add_point3d("line start", real(0), real(0), real(-5));
    let line_end = sketch.add_point3d("line end", real(3), real(4), real(99));
    let bad_start = sketch.add_point3d("bad start", real(0), real(0), real(0));
    let bad_end = sketch.add_point3d("bad end", real(9), real(0), real(17));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    let bad_line = sketch.add_line_segment3("bad line", bad_start, bad_end);
    let valid = sketch_distance_builders::projected_line_length_range3(
        &mut sketch,
        "projected line length window",
        workplane,
        line,
        Some(real(4)),
        Some(real(6)),
    );
    sketch.add_projected_line_length_range3(
        "violated projected line length window",
        workplane,
        bad_line,
        Some(real(0)),
        Some(real(6)),
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::BoundedSquaredProjectedLineLength
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(
        report.problem.constraints[1].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(
        report.problem.constraints[2].kind,
        ConstraintKind::LessOrEqual
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedLineLength)
    );
    assert_eq!(
        report.rows[5].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedLineLength)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthLowerBound
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthUpperBound
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
}

/// Check projected line-length windows with a negative or inverted bound, neither bound, or a
/// stale line handle. None contributes an equation.
#[test]
fn sketch_projected_line_length_ranges_report_invalid_empty_and_stale_inputs() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let line_start = sketch.add_point3d("line start", real(0), real(0), real(0));
    let line_end = sketch.add_point3d("line end", real(3), real(4), real(7));
    let line = sketch.add_line_segment3("line", line_start, line_end);
    sketch.add_projected_line_length_range3(
        "negative lower",
        workplane,
        line,
        Some(real(-1)),
        None,
    );
    sketch.add_projected_line_length_range3(
        "inverted",
        workplane,
        line,
        Some(real(6)),
        Some(real(4)),
    );
    sketch.add_projected_line_length_range3("empty", workplane, line, None, None);
    sketch.add_projected_line_length_range3(
        "stale",
        workplane,
        SketchEntityHandle(999),
        Some(real(0)),
        Some(real(2)),
    );

    let lowered = lower_and_check_forms(&sketch);

    assert_eq!(lowered.problem.constraints.len(), 0);
    assert_eq!(lowered.rows.len(), 4);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::BoundedSquaredProjectedLineLength)
    );
    assert_eq!(
        lowered.rows[0].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[1].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        lowered.rows[2].status,
        SketchGeneratedRowStatus::ReferenceOnly
    );
    assert_eq!(
        lowered.rows[3].status,
        SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
    );
}

/// Compare projected lengths ten and five, then five and six, at ratio
/// two to one. A negative numerator fails before any solver row is built.
#[test]
fn sketch_projected_length_ratio_lines3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a0 = sketch.add_point3d("a0", real(0), real(0), real(7));
    let a1 = sketch.add_point3d("a1", real(6), real(8), real(11));
    let b0 = sketch.add_point3d("b0", real(10), real(10), real(-2));
    let b1 = sketch.add_point3d("b1", real(13), real(14), real(99));
    let bad0 = sketch.add_point3d("bad0", real(0), real(0), real(0));
    let bad1 = sketch.add_point3d("bad1", real(6), real(0), real(0));
    let a = sketch.add_line_segment3("a", a0, a1);
    let b = sketch.add_line_segment3("b", b0, b1);
    let bad = sketch.add_line_segment3("bad", bad0, bad1);
    let valid = sketch_distance_builders::projected_length_ratio_lines3(
        &mut sketch,
        "projected ratio",
        workplane,
        a,
        b,
        real(2),
        real(1),
    );
    sketch.add_projected_length_ratio_lines3(
        "violated projected ratio",
        workplane,
        b,
        bad,
        real(2),
        real(1),
    );
    sketch.add_projected_length_ratio_lines3(
        "invalid projected ratio",
        workplane,
        a,
        b,
        real(-1),
        real(1),
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedLineLengthRatio
    );
    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthRatio)
    );
    assert_eq!(
        report.rows[4].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthRatio)
    );
    assert_eq!(
        report.rows[6].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(
        report.rows[6].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthRatio)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthRatioPolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
}

/// Separate a wrong projected length from an invalid scalar ratio and a point reference of the
/// wrong family.
#[test]
fn sketch_projected_point_distance_ratio3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", real(0), real(0), real(7));
    let b = sketch.add_point3d("b", real(6), real(8), real(12));
    let c = sketch.add_point3d("c", real(20), real(20), real(-3));
    let d = sketch.add_point3d("d", real(23), real(24), real(50));
    let bad_b = sketch.add_point3d("bad-b", real(8), real(0), real(0));
    let wrong_line = sketch.add_line_segment3("wrong line", a, b);
    let valid = sketch_distance_builders::projected_point_distance_ratio3(
        &mut sketch,
        "projected point distance ratio",
        workplane,
        (a, b),
        (c, d),
        real(2),
        real(1),
    );
    sketch.add_projected_point_distance_ratio3(
        "violated projected point distance ratio",
        workplane,
        (a, bad_b),
        (c, d),
        real(2),
        real(1),
    );
    let invalid = sketch.add_projected_point_distance_ratio3(
        "invalid projected point distance ratio",
        workplane,
        (a, b),
        (c, d),
        real(-1),
        real(1),
    );
    let wrong = sketch.add_projected_point_distance_ratio3(
        "wrong projected point distance ratio endpoint",
        workplane,
        (a, wrong_line),
        (c, d),
        real(2),
        real(1),
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedPointDistanceRatio
    );
    assert!(matches!(
        valid.kind,
        SketchConstraintKind::ProjectedPointDistanceRatio3 { .. }
    ));
    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistanceRatio)
    );
    assert_eq!(
        report.rows[4].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistanceRatio)
    );
    assert_eq!(
        report.rows[6].status,
        SketchGeneratedRowStatus::InvalidExactBound
    );
    assert_eq!(report.rows[6].constraint, invalid);
    assert_eq!(
        report.rows[6].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistanceRatio)
    );
    assert!(matches!(
        report.rows[7].status,
        SketchGeneratedRowStatus::WrongEntityKind { .. }
    ));
    assert_eq!(report.rows[7].constraint, wrong);

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointDistanceRatioPolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Compare projected lengths ten and five with their expected difference and a second segment of
/// the wrong length.
#[test]
fn sketch_projected_length_difference_lines3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let long0 = sketch.add_point3d("long0", real(0), real(0), real(7));
    let long1 = sketch.add_point3d("long1", real(6), real(8), real(12));
    let short0 = sketch.add_point3d("short0", real(20), real(20), real(-3));
    let short1 = sketch.add_point3d("short1", real(23), real(24), real(50));
    let bad0 = sketch.add_point3d("bad0", real(0), real(0), real(0));
    let bad1 = sketch.add_point3d("bad1", real(8), real(0), real(0));
    let longer = sketch.add_line_segment3("longer", long0, long1);
    let shorter = sketch.add_line_segment3("shorter", short0, short1);
    let bad = sketch.add_line_segment3("bad", bad0, bad1);
    let difference = sketch.add_distance("difference", real(5));
    let valid = sketch_distance_builders::projected_length_difference_lines3(
        &mut sketch,
        "projected difference",
        workplane,
        longer,
        shorter,
        difference,
    );
    sketch.add_projected_length_difference_lines3(
        "violated projected difference",
        workplane,
        bad,
        shorter,
        difference,
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedLineLengthDifference
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 8);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthDifference)
    );
    assert_eq!(
        report.problem.constraints[2].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(
        report.rows[5].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthDifference)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthDifferencePolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedLineLengthDifferenceBranchPredicate
    );
    assert_eq!(forms.forms[2].role, SketchResidualFormRole::ExactProof);
}

/// Check projected point-pair difference provenance, ordering evidence, violation and wrong
/// point type.
#[test]
fn sketch_projected_point_distance_difference3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let long0 = sketch.add_point3d("long0", real(0), real(0), real(7));
    let long1 = sketch.add_point3d("long1", real(6), real(8), real(12));
    let short0 = sketch.add_point3d("short0", real(20), real(20), real(-3));
    let short1 = sketch.add_point3d("short1", real(23), real(24), real(50));
    let bad0 = sketch.add_point3d("bad0", real(0), real(0), real(0));
    let bad1 = sketch.add_point3d("bad1", real(8), real(0), real(0));
    let difference = sketch.add_distance("difference", real(5));
    let valid = sketch_distance_builders::projected_point_distance_difference3(
        &mut sketch,
        "projected point difference",
        workplane,
        (long0, long1),
        (short0, short1),
        difference,
    );
    sketch.add_projected_point_distance_difference3(
        "violated projected point difference",
        workplane,
        (bad0, bad1),
        (short0, short1),
        difference,
    );
    let wrong_line = sketch.add_line_segment3("wrong line", long0, long1);
    let wrong = sketch.add_projected_point_distance_difference3(
        "wrong projected point difference",
        workplane,
        (long0, wrong_line),
        (short0, short1),
        difference,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedPointDistanceDifference
    );
    assert_eq!(
        valid.kind,
        SketchConstraintKind::ProjectedPointDistanceDifference3 {
            workplane,
            longer_a: long0,
            longer_b: long1,
            shorter_a: short0,
            shorter_b: short1,
            difference,
        }
    );

    let report = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );

    assert_eq!(report.problem.constraints.len(), 8);
    assert_eq!(report.rows.len(), 9);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistanceDifference)
    );
    assert_eq!(
        report.problem.constraints[2].kind,
        ConstraintKind::GreaterOrEqual
    );
    assert_eq!(
        report.rows[5].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistanceDifference)
    );
    assert_eq!(
        report.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: wrong_line,
            expected: "point",
        }
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointDistanceDifferencePolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedPointDistanceDifferenceBranchPredicate
    );
    assert_eq!(forms.forms[2].role, SketchResidualFormRole::ExactProof);
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Replay supporting-line distance against projected segment length for one matching and one violated equality.
#[test]
fn sketch_projected_equal_length_point_line_distance3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let len0 = sketch.add_point3d("len0", real(0), real(20), real(-7));
    let len1 = sketch.add_point3d("len1", real(5), real(20), real(13));
    let bad_len0 = sketch.add_point3d("bad_len0", real(0), real(30), real(7));
    let bad_len1 = sketch.add_point3d("bad_len1", real(4), real(30), real(13));
    let distance_point = sketch.add_point3d("distance_point", real(0), real(5), real(99));
    let distance0 = sketch.add_point3d("distance0", real(-10), real(0), real(-3));
    let distance1 = sketch.add_point3d("distance1", real(10), real(0), real(21));
    let length_line = sketch.add_line_segment3("length_line", len0, len1);
    let bad_length_line = sketch.add_line_segment3("bad_length_line", bad_len0, bad_len1);
    let distance_line = sketch.add_line_segment3("distance_line", distance0, distance1);
    let valid = sketch_distance_builders::projected_equal_length_point_line_distance3(
        &mut sketch,
        "projected length equals point-line distance",
        workplane,
        length_line,
        distance_point,
        distance_line,
    );
    sketch.add_projected_equal_length_point_line_distance3(
        "violated projected length equals point-line distance",
        workplane,
        bad_length_line,
        distance_point,
        distance_line,
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance)
    );
    assert_eq!(
        report.rows[4].strategy,
        Some(SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedLineLengthPointLineDistancePolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
}

/// Compare a projected point-pair displacement with a supporting-line offset, including invalid input.
#[test]
fn sketch_projected_equal_point_distance_point_line_distance3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a = sketch.add_point3d("a", real(0), real(20), real(-7));
    let b = sketch.add_point3d("b", real(0), real(25), real(13));
    let bad_b = sketch.add_point3d("bad b", real(0), real(24), real(13));
    let distance_point = sketch.add_point3d("distance point", real(0), real(5), real(99));
    let distance0 = sketch.add_point3d("distance0", real(-10), real(0), real(-3));
    let distance1 = sketch.add_point3d("distance1", real(10), real(0), real(21));
    let distance_line = sketch.add_line_segment3("distance line", distance0, distance1);
    let valid = sketch_distance_builders::projected_equal_point_distance_point_line_distance3(
        &mut sketch,
        "projected point distance equals point-line distance",
        workplane,
        a,
        b,
        distance_point,
        distance_line,
    );
    sketch.add_projected_equal_point_distance_point_line_distance3(
        "violated projected point distance equals point-line distance",
        workplane,
        a,
        bad_b,
        distance_point,
        distance_line,
    );
    let wrong = sketch.add_projected_equal_point_distance_point_line_distance3(
        "wrong projected point distance equals point-line distance",
        workplane,
        a,
        distance_line,
        distance_point,
        distance_line,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance
    );
    assert_eq!(
        valid.kind,
        SketchConstraintKind::ProjectedEqualPointDistancePointLineDistance3 {
            workplane,
            a,
            b,
            point: distance_point,
            line: distance_line,
        }
    );

    let report = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );

    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(report.rows.len(), 7);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance)
    );
    assert_eq!(
        report.rows[4].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance)
    );
    assert_eq!(
        report.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: distance_line,
            expected: "point",
        }
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedPointDistancePointLineDistancePolynomial
    );
    assert_eq!(
        forms.forms[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance)
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Exercise a satisfied and a violated projected comparison using both supporting directions.
#[test]
fn sketch_projected_equal_point_line_distances3_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let a_point = sketch.add_point3d("a_point", real(0), real(5), real(77));
    let a0 = sketch.add_point3d("a0", real(-10), real(0), real(-2));
    let a1 = sketch.add_point3d("a1", real(10), real(0), real(9));
    let b_point = sketch.add_point3d("b_point", real(1), real(25), real(-99));
    let b0 = sketch.add_point3d("b0", real(-8), real(20), real(12));
    let b1 = sketch.add_point3d("b1", real(8), real(20), real(30));
    let bad_point = sketch.add_point3d("bad_point", real(1), real(26), real(-99));
    let a_line = sketch.add_line_segment3("a_line", a0, a1);
    let b_line = sketch.add_line_segment3("b_line", b0, b1);
    let valid = sketch_distance_builders::projected_equal_point_line_distances3(
        &mut sketch,
        "projected equal point-line distances",
        workplane,
        a_point,
        a_line,
        b_point,
        b_line,
    );
    sketch.add_projected_equal_point_line_distances3(
        "violated projected equal point-line distances",
        workplane,
        a_point,
        a_line,
        bad_point,
        b_line,
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::SquaredProjectedEqualPointLineDistances
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 8);
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::SquaredProjectedEqualPointLineDistances)
    );
    assert_eq!(
        report.rows[5].strategy,
        Some(SketchResidualStrategy::SquaredProjectedEqualPointLineDistances)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::SquaredProjectedEqualPointLineDistancesPolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);
}

/// Compare projected oriented angles using collinearity and same-branch conditions. The branch
/// inequality distinguishes the opposite orientation.
#[test]
fn sketch_projected_oriented_angle_lowers_exact_workplane_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(10));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point3d("p0", real(0), real(0), real(0));
    let x = sketch.add_point3d("x", real(3), real(0), real(7));
    let y = sketch.add_point3d("y", real(0), real(4), real(-9));
    let sx = sketch.add_point3d("sx", real(6), real(0), real(11));
    let sy = sketch.add_point3d("sy", real(0), real(8), real(-3));
    let neg_y = sketch.add_point3d("neg y", real(0), real(-8), real(5));
    let a = sketch.add_line_segment3("a", p0, x);
    let b = sketch.add_line_segment3("b", p0, y);
    let c = sketch.add_line_segment3("c", p0, sx);
    let d = sketch.add_line_segment3("d", p0, sy);
    let bad_d = sketch.add_line_segment3("bad d", p0, neg_y);
    let valid = sketch_angle_builders::projected_equal_oriented_angle_lines3(
        &mut sketch,
        "projected oriented angle",
        workplane,
        a,
        b,
        c,
        d,
    );
    sketch.add_projected_equal_oriented_angle_lines3(
        "bad projected oriented angle",
        workplane,
        a,
        b,
        c,
        bad_d,
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        valid.family,
        hypersolve::sketch_builders::SketchConstraintFamily::Angle
    );
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedOrientedAngleEquality
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 6);
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::ProjectedOrientedAngleEquality)
    );
    assert_eq!(
        report.rows[2].strategy,
        Some(SketchResidualStrategy::ProjectedOrientedAngleEquality)
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedOrientedAngleVectorCollinearityPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ProjectedOrientedAngleSameBranchPredicate
    );
    assert_eq!(forms.forms[2].role, SketchResidualFormRole::ExactProof);

    let wrong_2d_line = sketch.add_line_segment2("wrong 2d line", p0, x);
    let bad = sketch.add_projected_equal_oriented_angle_lines3(
        "wrong projected angle",
        workplane,
        wrong_2d_line,
        b,
        c,
        d,
    );
    let bad_forms = sketch.residual_forms_for_constraint(bad);
    assert_eq!(bad_forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert!(!bad_forms.diagnostics.is_empty());
}

/// Check source strategies, strict orientation and retained projected forms in the identity frame.
#[test]
fn sketch_projected_line_orientation_lowers_exact_workplane_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let p0 = sketch.add_point3d("p0", real(0), real(0), real(0));
    let px = sketch.add_point3d("px", real(5), real(0), real(11));
    let p2 = sketch.add_point3d("p2", real(1), real(2), real(-7));
    let p2x = sketch.add_point3d("p2x", real(11), real(2), real(17));
    let p2negx = sketch.add_point3d("p2negx", real(-9), real(2), real(19));
    let py = sketch.add_point3d("py", real(0), real(7), real(23));
    let p2y = sketch.add_point3d("p2y", real(1), real(9), real(31));
    let x = sketch.add_line_segment3("x", p0, px);
    let shifted_x = sketch.add_line_segment3("shifted x", p2, p2x);
    let reversed_x = sketch.add_line_segment3("reversed x", p2, p2negx);
    let y = sketch.add_line_segment3("y", p0, py);
    let shifted_y = sketch.add_line_segment3("shifted y", p2, p2y);
    let parallel = hypersolve::sketch_orientation_builders::projected_parallel_lines3(
        &mut sketch,
        "projected parallel",
        workplane,
        x,
        shifted_x,
    );
    sketch.add_projected_parallel_lines3("violated projected parallel", workplane, x, y);
    let perpendicular = hypersolve::sketch_orientation_builders::projected_perpendicular_lines3(
        &mut sketch,
        "projected perpendicular",
        workplane,
        x,
        shifted_y,
    );
    sketch.add_projected_perpendicular_lines3(
        "violated projected perpendicular",
        workplane,
        x,
        shifted_x,
    );
    let same_direction = hypersolve::sketch_orientation_builders::projected_same_direction_lines3(
        &mut sketch,
        "projected same direction",
        workplane,
        x,
        shifted_x,
    );
    sketch.add_projected_same_direction_lines3(
        "violated projected same direction",
        workplane,
        x,
        reversed_x,
    );

    let report = lower_and_check_forms(&sketch);

    assert_eq!(
        parallel.family,
        hypersolve::sketch_builders::SketchConstraintFamily::Orientation
    );
    assert_eq!(
        parallel.strategy,
        SketchResidualStrategy::ProjectedDirectionCrossProduct
    );
    assert_eq!(
        perpendicular.strategy,
        SketchResidualStrategy::ProjectedDirectionDotProduct
    );
    assert_eq!(
        same_direction.strategy,
        SketchResidualStrategy::ProjectedDirectionSameOrientation
    );
    assert!(report.all_generated());
    assert_eq!(report.problem.constraints.len(), 22);
    assert_eq!(
        report.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        report.rows[1].strategy,
        Some(SketchResidualStrategy::ProjectedDirectionCrossProduct)
    );
    assert_eq!(
        report.rows[9].strategy,
        Some(SketchResidualStrategy::ProjectedDirectionDotProduct)
    );
    assert_eq!(
        report.rows[17].strategy,
        Some(SketchResidualStrategy::ProjectedDirectionSameOrientation)
    );
    assert_eq!(
        report.problem.constraints[18].kind,
        ConstraintKind::GreaterThan
    );

    let certification = certify_candidate(
        &report.problem.analyze(),
        &context_from_problem(&report.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[9].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[13].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[17].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[18].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        certification.rows[20].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[21].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let parallel_forms = sketch.residual_forms_for_constraint(parallel.handle);
    assert_eq!(parallel_forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(parallel_forms.forms.len(), 4);
    assert_eq!(
        parallel_forms.forms[1].kind,
        SketchResidualFormKind::ProjectedDirectionCrossProductPolynomial
    );
    assert_eq!(
        parallel_forms.forms[1].role,
        SketchResidualFormRole::ExactProof
    );

    let perpendicular_forms = sketch.residual_forms_for_constraint(perpendicular.handle);
    assert_eq!(
        perpendicular_forms.forms[1].kind,
        SketchResidualFormKind::ProjectedDirectionDotProductPolynomial
    );

    let same_direction_forms = sketch.residual_forms_for_constraint(same_direction.handle);
    assert_eq!(
        same_direction_forms.status,
        SketchResidualFormsStatus::Generated
    );
    assert_eq!(same_direction_forms.forms.len(), 3);
    assert_eq!(
        same_direction_forms.forms[1].kind,
        SketchResidualFormKind::ProjectedDirectionCrossProductPolynomial
    );
    assert_eq!(
        same_direction_forms.forms[2].kind,
        SketchResidualFormKind::ProjectedDirectionSameOrientationPredicate
    );
    assert_eq!(
        same_direction_forms.forms[2].role,
        SketchResidualFormRole::ExactProof
    );

    let p2a = sketch.add_point2d("wrong 2d a", real(0), real(0));
    let p2b = sketch.add_point2d("wrong 2d b", real(1), real(0));
    let wrong_line = sketch.add_line_segment2("wrong 2d line", p2a, p2b);
    let wrong =
        sketch.add_projected_parallel_lines3("wrong projected parallel", workplane, wrong_line, x);
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert!(!wrong_forms.diagnostics.is_empty());
}

/// Check the radius equations and principal semicircle length against π, a shorter segment and the wrong entity family.
#[test]
fn sketch_line_arc_length_replays_endpoint_radius_and_transcendental_length() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let start = sketch.add_point2d("start", real(1), real(0));
    let end = sketch.add_point2d("end", real(-1), real(0));
    let radius = sketch.add_distance("radius", real(1));
    let arc = sketch.add_arc_of_circle2("half arc", origin, start, end, radius);
    let line_start = sketch.add_point2d("line start", real(0), real(0));
    let line_end = sketch.add_point2d("line end", Real::pi(), real(0));
    let valid_line = sketch.add_line_segment2("pi line", line_start, line_end);
    let short_end = sketch.add_point2d("short end", real(2), real(0));
    let short_line = sketch.add_line_segment2("short line", line_start, short_end);
    let valid = sketch.add_equal_line_arc_length2("line equals half arc", valid_line, arc);
    sketch.add_equal_line_arc_length2("short line rejects half arc", short_line, arc);
    let wrong = sketch.add_constraint(
        "wrong arc kind",
        SketchConstraintKind::EqualLineArcLength2 {
            line: valid_line,
            arc: valid_line,
        },
        false,
        true,
    );

    let lowered = lower_and_check_forms(&sketch);
    assert_eq!(lowered.problem.constraints.len(), 8);
    assert_eq!(
        lowered
            .rows
            .iter()
            .filter(|row| row.strategy == Some(SketchResidualStrategy::LineArcLength))
            .count(),
        8
    );
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: valid_line,
            expected: "2D circular arc",
        }
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[6].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::LineArcLengthEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::LineArcLengthTranscendentalEquality
    );
    assert!(forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::LineArcLength)
    }));

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
    assert_eq!(
        wrong_forms.diagnostics[0].status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: valid_line,
            expected: "2D circular arc",
        }
    );
}

/// Compare the counterclockwise quarter turn and clockwise three-quarter turn.
/// Choosing clockwise minor violates both orientation and the supplied full-turn length.
#[test]
fn sketch_line_arc_sweep_length_replays_major_minor_orientation_branches() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let start = sketch.add_point2d("start", real(1), real(0));
    let end = sketch.add_point2d("end", real(0), real(1));
    let radius = sketch.add_distance("radius", real(1));
    let arc = sketch.add_arc_of_circle2("quarter arc", origin, start, end, radius);
    let line_start = sketch.add_point2d("line start", real(0), real(0));
    let half = Real::new(Rational::fraction(1, 2).unwrap());
    let three_halves = Real::new(Rational::fraction(3, 2).unwrap());
    let minor_end = sketch.add_point2d("minor end", Real::pi() * half, real(0));
    let major_end = sketch.add_point2d("major end", Real::pi() * three_halves, real(0));
    let invalid_end = sketch.add_point2d("invalid branch end", Real::pi() * real(2), real(0));
    let minor_line = sketch.add_line_segment2("minor line", line_start, minor_end);
    let major_line = sketch.add_line_segment2("major line", line_start, major_end);
    let invalid_line = sketch.add_line_segment2("invalid branch line", line_start, invalid_end);
    let minor = sketch.add_equal_line_arc_sweep_length2(
        "ccw minor quarter",
        minor_line,
        arc,
        SketchArcLengthSweep::CounterClockwiseMinor,
    );
    let major = sketch.add_equal_line_arc_sweep_length2(
        "cw major quarter",
        major_line,
        arc,
        SketchArcLengthSweep::ClockwiseMajor,
    );
    sketch.add_equal_line_arc_sweep_length2(
        "wrong cw minor branch",
        invalid_line,
        arc,
        SketchArcLengthSweep::ClockwiseMinor,
    );

    let lowered = lower_and_check_forms(&sketch);
    assert!(lowered.all_generated());
    assert_eq!(lowered.problem.constraints.len(), 15);
    assert!(lowered.rows.iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::LineArcSweepLength)
            && row.status == SketchGeneratedRowStatus::Generated
    }));

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[8].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[12].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[13].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let minor_forms = sketch.residual_forms_for_constraint(minor);
    assert_eq!(minor_forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(minor_forms.forms.len(), 5);
    assert_eq!(
        minor_forms.forms[2].kind,
        SketchResidualFormKind::LineArcSweepLengthBranchPredicate
    );
    assert_eq!(
        minor_forms.forms[3].kind,
        SketchResidualFormKind::LineArcSweepLengthTranscendentalEquality
    );
    assert!(minor_forms.forms.iter().all(|form| {
        form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::LineArcSweepLength)
    }));

    let major_forms = sketch.residual_forms_for_constraint(major);
    assert_eq!(
        major_forms.forms[3].kind,
        SketchResidualFormKind::LineArcSweepLengthTranscendentalEquality
    );
}

/// Include the workplane unit row when checking projected sweep lengths, wrong branches and invalid spatial operands.
#[test]
fn sketch_projected_line_arc_sweep_length_replays_workplane_and_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin3 = sketch.add_point3d("origin3", real(0), real(0), real(0));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin3, normal);
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let start = sketch.add_point2d("start", real(1), real(0));
    let end = sketch.add_point2d("end", real(0), real(1));
    let radius = sketch.add_distance("radius", real(1));
    let arc = sketch.add_arc_of_circle2("quarter arc", origin, start, end, radius);
    let three_halves = Real::new(Rational::fraction(3, 2).unwrap());
    let line_start = sketch.add_point3d("line start", real(0), real(0), real(5));
    let line_end = sketch.add_point3d("line end", Real::pi() * three_halves, real(0), real(7));
    let line = sketch.add_line_segment3("projected major line", line_start, line_end);
    let bad_line_end = sketch.add_point3d("bad line end", Real::pi(), real(0), real(7));
    let bad_line = sketch.add_line_segment3("bad projected line", line_start, bad_line_end);
    let valid = sketch.add_projected_equal_line_arc_sweep_length3(
        "projected line equals cw major arc",
        workplane,
        line,
        arc,
        SketchArcLengthSweep::ClockwiseMajor,
    );
    sketch.add_projected_equal_line_arc_sweep_length3(
        "projected line wrong branch and length",
        workplane,
        bad_line,
        arc,
        SketchArcLengthSweep::ClockwiseMinor,
    );
    let wrong = sketch.add_constraint(
        "wrong projected line kind",
        SketchConstraintKind::ProjectedEqualLineArcSweepLength3 {
            workplane,
            line: start,
            arc,
            sweep: SketchArcLengthSweep::ClockwiseMajor,
        },
        false,
        true,
    );

    let lowered = lower_and_check_forms(&sketch);
    assert_eq!(lowered.problem.constraints.len(), 12);
    assert_eq!(
        lowered
            .rows
            .iter()
            .filter(|row| {
                row.strategy == Some(SketchResidualStrategy::ProjectedLineArcSweepLength)
                    || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
            })
            .count(),
        12
    );
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: start,
            expected: "3D line segment",
        }
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[9].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[10].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 6);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::LineArcSweepLengthBranchPredicate
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedLineArcSweepLengthTranscendentalEquality
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Translate the XY frame to (1, 2, 3). The projected points (3, 4) and
/// (6, 0) distinguish incidence from a miss on a radius-five circle.
/// A distance handle in the circle slot must produce a diagnostic.
#[test]
fn sketch_projected_point_on_circle_replays_workplane_and_incidence_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin3 = sketch.add_point3d("origin3", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin3, normal);
    let center = sketch.add_point2d("center", real(0), real(0));
    let radius = sketch.add_distance("radius", real(5));
    let circle = sketch.add_circle2("circle", center, radius);
    let valid_point = sketch.add_point3d("valid projected point", real(4), real(6), real(11));
    let invalid_point = sketch.add_point3d("invalid projected point", real(7), real(2), real(11));
    let valid = sketch.add_projected_point_on_circle3(
        "projected point on circle",
        workplane,
        valid_point,
        circle,
    );
    sketch.add_projected_point_on_circle3(
        "bad projected point on circle",
        workplane,
        invalid_point,
        circle,
    );
    let wrong = sketch.add_constraint(
        "wrong projected circle kind",
        SketchConstraintKind::ProjectedPointOnCircle3 {
            workplane,
            point: valid_point,
            circle: radius,
        },
        false,
        true,
    );

    let lowered = lower_and_check_forms(&sketch);
    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(
        lowered
            .rows
            .iter()
            .filter(|row| {
                row.strategy == Some(SketchResidualStrategy::ProjectedSquaredIncidence)
                    || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
            })
            .count(),
        6
    );
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "circle",
        }
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedCircleIncidencePolynomial
    );
    assert!(
        forms
            .forms
            .iter()
            .all(|form| form.role == SketchResidualFormRole::ExactProof)
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Compare a projected spatial point with a retained arc or circle center by coordinate. A
/// shifted center violates one equation and preserves the other.
#[test]
fn sketch_projected_point_concentric_replays_workplane_and_center_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin3 = sketch.add_point3d("origin3", real(10), real(20), real(30));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin3, normal);
    let center = sketch.add_point2d("center", real(2), real(3));
    let shifted_center = sketch.add_point2d("shifted center", real(7), real(3));
    let start = sketch.add_point2d("start", real(6), real(3));
    let end = sketch.add_point2d("end", real(2), real(7));
    let radius = sketch.add_distance("radius", real(4));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let shifted_circle = sketch.add_circle2("shifted circle", shifted_center, radius);
    let projected_center = sketch.add_point3d("projected center", real(12), real(23), real(99));

    let valid = sketch_distance_builders::projected_point_concentric3(
        &mut sketch,
        "projected point concentric",
        workplane,
        projected_center,
        arc,
    );
    sketch.add_projected_point_concentric3(
        "bad projected point concentric",
        workplane,
        projected_center,
        shifted_circle,
    );
    let wrong = sketch.add_projected_point_concentric3(
        "wrong projected point concentric",
        workplane,
        projected_center,
        radius,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Distance);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedConcentricity
    );
    assert_eq!(
        valid.kind,
        SketchConstraintKind::ProjectedPointConcentric3 {
            workplane,
            point: projected_center,
            curve: arc,
        }
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 7);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert!(
        lowered.rows[1..3]
            .iter()
            .all(|row| row.strategy == Some(SketchResidualStrategy::ProjectedConcentricity))
    );
    assert!(
        lowered.rows[4..6]
            .iter()
            .all(|row| row.strategy == Some(SketchResidualStrategy::ProjectedConcentricity))
    );
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "circle or circular arc",
        }
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert!(forms.forms[1..].iter().all(|form| {
        form.kind == SketchResidualFormKind::ProjectedConcentricCenterCoordinatePolynomial
            && form.role == SketchResidualFormRole::ExactProof
            && form.strategy == Some(SketchResidualStrategy::ProjectedConcentricity)
    }));
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Project away the different heights. The displaced point still gives
/// determinant −6 and the projected direction has squared length 45.
#[test]
fn sketch_projected_point_on_line_replays_workplane_and_collinearity_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin3 = sketch.add_point3d("origin3", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin3, normal);
    let start = sketch.add_point3d("start", real(2), real(4), real(-11));
    let end = sketch.add_point3d("end", real(8), real(7), real(19));
    let line = sketch.add_line_segment3("line", start, end);
    let point = sketch.add_point3d("point", real(6), real(6), real(99));
    let off_line = sketch.add_point3d("off line", real(6), real(7), real(99));
    let point2 = sketch.add_point2d("not a 3D line", real(0), real(0));
    let valid = sketch_incidence_builders::projected_point_on_line3(
        &mut sketch,
        "projected point on line",
        workplane,
        point,
        line,
    );
    sketch.add_projected_point_on_line3("off projected line", workplane, off_line, line);
    let wrong =
        sketch.add_projected_point_on_line3("wrong projected line kind", workplane, point, point2);

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Incidence);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedPointLineIncidence
    );

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );

    assert_eq!(lowered.problem.constraints.len(), 6);
    assert_eq!(lowered.rows.len(), 7);
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: point2,
            expected: "3D line segment",
        }
    );
    assert_eq!(
        lowered.rows[0].strategy,
        Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
    );
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::ProjectedPointLineIncidence)
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[4].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    assert_eq!(certification.rows[4].signed_residual, Some(real(-6)));
    assert_eq!(certification.rows[5].signed_residual, Some(real(-45)));
    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedPointLineIncidencePolynomial
    );
    assert!(
        forms
            .forms
            .iter()
            .all(|form| form.role == SketchResidualFormRole::ExactProof)
    );

    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::PositiveDirectionLengthSquared
    );
    assert_eq!(
        forms.forms[2].strategy,
        Some(SketchResidualStrategy::ProjectedPointLineIncidence)
    );
    assert_eq!(forms.forms[2].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[2].residual,
        lowered.problem.constraints[2].residual
    );
    assert_eq!(
        lowered.problem.constraints[2].kind,
        hypersolve::ConstraintKind::GreaterThan
    );
    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Check the projected supporting-line equation, guard count and wrong-circle diagnostic.
#[test]
fn sketch_projected_line_circle_tangent_replays_workplane_and_tangency_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin3 = sketch.add_point3d("origin3", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin3, normal);
    let center = sketch.add_point2d("center", real(0), real(0));
    let radius = sketch.add_distance("radius", real(5));
    let circle = sketch.add_circle2("circle", center, radius);
    let valid_start = sketch.add_point3d("valid start", real(-9), real(7), real(-11));
    let valid_end = sketch.add_point3d("valid end", real(11), real(7), real(23));
    let bad_start = sketch.add_point3d("bad start", real(-9), real(8), real(-11));
    let bad_end = sketch.add_point3d("bad end", real(11), real(8), real(23));
    let valid_line = sketch.add_line_segment3("valid line", valid_start, valid_end);
    let bad_line = sketch.add_line_segment3("bad line", bad_start, bad_end);
    let valid = sketch_tangency_builders::projected_line_circle_tangent3(
        &mut sketch,
        "projected line circle tangent",
        workplane,
        valid_line,
        circle,
    );
    sketch.add_projected_line_circle_tangent3("bad projected tangent", workplane, bad_line, circle);
    let wrong = sketch.add_constraint(
        "wrong projected tangent circle kind",
        SketchConstraintKind::ProjectedLineCircleTangent3 {
            workplane,
            line: valid_line,
            circle: radius,
        },
        false,
        true,
    );

    let lowered = lower_and_check_forms(&sketch);
    assert_eq!(
        valid.strategy,
        SketchResidualStrategy::ProjectedLineCircleTangency
    );
    assert_eq!(lowered.problem.constraints.len(), 8);
    assert_eq!(
        lowered.rows[1].strategy,
        Some(SketchResidualStrategy::ProjectedLineCircleTangency)
    );
    assert_eq!(
        lowered.rows[5].strategy,
        Some(SketchResidualStrategy::ProjectedLineCircleTangency)
    );
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "circle",
        }
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[1].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[5].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 4);
    assert_eq!(
        forms.forms[1].kind,
        SketchResidualFormKind::ProjectedLineCircleTangencyPolynomial
    );
    assert_eq!(forms.forms[1].role, SketchResidualFormRole::ExactProof);

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// For radii five and three, center distances eight and two give external
/// and internal tangency. Moving the third comparison from distance seven
/// to nine crosses from two intersections to separation. Both violate the
/// external equation, with opposite signs. A distance cannot supply a circle.
#[test]
fn sketch_circle_circle_tangent_replays_internal_external_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let left_center = sketch.add_point2d("left center", real(0), real(0));
    let external_center = sketch.add_point2d("external center", real(8), real(0));
    let internal_center = sketch.add_point2d("internal center", real(2), real(0));
    let bad_center = sketch.add_point2d("bad center", real(7), real(0));
    let radius5 = sketch.add_distance("radius five", real(5));
    let radius3 = sketch.add_distance("radius three", real(3));
    let left = sketch.add_circle2("left circle", left_center, radius5);
    let external = sketch.add_circle2("external circle", external_center, radius3);
    let internal = sketch.add_circle2("internal circle", internal_center, radius3);
    let bad = sketch.add_circle2("bad circle", bad_center, radius3);
    let valid = sketch_tangency_builders::circle_circle_tangent2(
        &mut sketch,
        "external circle tangent",
        left,
        external,
        SketchCircleTangencyBranch::External,
    );
    sketch.add_circle_circle_tangent2(
        "internal circle tangent",
        left,
        internal,
        SketchCircleTangencyBranch::Internal,
    );
    sketch.add_circle_circle_tangent2(
        "bad external circle tangent",
        left,
        bad,
        SketchCircleTangencyBranch::External,
    );
    let wrong = sketch.add_circle_circle_tangent2(
        "wrong circle tangent kind",
        left,
        radius3,
        SketchCircleTangencyBranch::External,
    );

    assert_eq!(valid.family, hypersolve::SketchConstraintFamily::Tangency);
    assert_eq!(valid.strategy, SketchResidualStrategy::CircleCircleTangency);

    let lowered = lower_and_check_forms(&sketch);
    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert_eq!(lowered.problem.constraints.len(), 10);
    assert_eq!(lowered.rows.len(), 11);
    assert!(lowered.rows[..10].iter().all(|row| {
        row.strategy == Some(SketchResidualStrategy::CircleCircleTangency)
            && row.status == SketchGeneratedRowStatus::Generated
    }));
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius3,
            expected: "circle",
        }
    );
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[7].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let context = context_from_problem(&lowered.problem);
    let center_x = lowered
        .problem
        .variables
        .iter()
        .find(|variable| variable.name == "bad center.x")
        .unwrap()
        .symbol;
    let mut separated = context.clone();
    separated.bind(center_x, real(9));
    let replay = certify_candidate(&lowered.problem.analyze(), &separated);
    // d² − (5 + 3)² changes sign across external tangency.
    assert_eq!(certification.rows[7].signed_residual, Some(real(-15)));
    assert_eq!(replay.rows[7].signed_residual, Some(real(17)));
    assert!(replay.rows[7].status.is_certified_violation());
    assert_eq!(certification.certified_satisfied_rows, 9);
    assert_eq!(replay.certified_satisfied_rows, 9);

    let forms = sketch.residual_forms_for_constraint(valid.handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 3);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::CircleCircleTangencyPolynomial
    );
    assert_eq!(forms.forms[0].role, SketchResidualFormRole::ExactProof);
    assert_eq!(
        forms.forms[0]
            .residual
            .eval_real(context.bindings())
            .unwrap(),
        Real::zero()
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Check planar quarter-arc membership, rejection outside its sector and diagnostics for a distance used as an arc.
#[test]
fn sketch_point_on_arc_replays_radius_and_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let valid_point = sketch.add_point2d("valid point", real(3), real(4));
    let outside_point = sketch.add_point2d("outside point", real(-3), real(4));
    let valid = sketch.add_point_on_arc2(
        "point on ccw minor arc",
        valid_point,
        arc,
        SketchArcPointSweep::CounterClockwiseMinor,
    );
    sketch.add_point_on_arc2(
        "point on wrong arc branch",
        outside_point,
        arc,
        SketchArcPointSweep::CounterClockwiseMinor,
    );
    let wrong = sketch.add_constraint(
        "wrong arc kind",
        SketchConstraintKind::PointOnArc2 {
            point: valid_point,
            arc: radius,
            sweep: SketchArcPointSweep::CounterClockwiseMinor,
        },
        false,
        true,
    );

    let lowered = lower_and_check_forms(&sketch);
    assert_eq!(lowered.problem.constraints.len(), 16);
    assert_eq!(
        lowered
            .rows
            .iter()
            .filter(|row| row.strategy == Some(SketchResidualStrategy::PointArcIncidence))
            .count(),
        16
    );
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "2D circular arc",
        }
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[2].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[13].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 8);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::ArcIncidenceEndpointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[2].kind,
        SketchResidualFormKind::ArcIncidencePointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ArcIncidenceSweepBranchPredicate
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ArcIncidencePointBranchPredicate
    );
    assert!(
        forms
            .forms
            .iter()
            .all(|form| form.role == SketchResidualFormRole::ExactProof)
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// Project two spatial queries into a translated XY plane and check their branch rows and the malformed-arc diagnostic.
#[test]
fn sketch_projected_point_on_arc_replays_radius_and_branch_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin3 = sketch.add_point3d("origin3", real(1), real(2), real(3));
    let normal = sketch.add_normal3d("identity normal", real(1), real(0), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin3, normal);
    let center = sketch.add_point2d("center", real(0), real(0));
    let start = sketch.add_point2d("start", real(5), real(0));
    let end = sketch.add_point2d("end", real(0), real(5));
    let radius = sketch.add_distance("radius", real(5));
    let arc = sketch.add_arc_of_circle2("arc", center, start, end, radius);
    let valid_point = sketch.add_point3d("valid projected point", real(4), real(6), real(11));
    let outside_point = sketch.add_point3d("outside projected point", real(-2), real(6), real(11));
    let valid = sketch.add_projected_point_on_arc3(
        "projected point on ccw minor arc",
        workplane,
        valid_point,
        arc,
        SketchArcPointSweep::CounterClockwiseMinor,
    );
    sketch.add_projected_point_on_arc3(
        "projected point on wrong arc branch",
        workplane,
        outside_point,
        arc,
        SketchArcPointSweep::CounterClockwiseMinor,
    );
    let wrong = sketch.add_constraint(
        "wrong projected arc kind",
        SketchConstraintKind::ProjectedPointOnArc3 {
            workplane,
            point: valid_point,
            arc: radius,
            sweep: SketchArcPointSweep::CounterClockwiseMinor,
        },
        false,
        true,
    );

    let lowered = lower_and_check_forms(&sketch);
    assert_eq!(lowered.problem.constraints.len(), 18);
    assert_eq!(
        lowered
            .rows
            .iter()
            .filter(|row| {
                row.strategy == Some(SketchResidualStrategy::ProjectedPointArcIncidence)
                    || row.strategy == Some(SketchResidualStrategy::WorkplaneUnitQuaternion)
            })
            .count(),
        18
    );
    assert_eq!(
        lowered.rows.last().unwrap().status,
        SketchGeneratedRowStatus::WrongEntityKind {
            handle: radius,
            expected: "2D circular arc",
        }
    );

    let certification = certify_candidate(
        &lowered.problem.analyze(),
        &context_from_problem(&lowered.problem),
    );
    assert!(matches!(
        certification.rows[3].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        certification.rows[15].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));

    let forms = sketch.residual_forms_for_constraint(valid);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), 9);
    assert_eq!(
        forms.forms[0].kind,
        SketchResidualFormKind::WorkplaneUnitQuaternionPolynomial
    );
    assert_eq!(
        forms.forms[3].kind,
        SketchResidualFormKind::ProjectedArcIncidencePointRadiusPolynomial
    );
    assert_eq!(
        forms.forms[4].kind,
        SketchResidualFormKind::ProjectedArcIncidenceSweepBranchPredicate
    );
    assert_eq!(
        forms.forms[5].kind,
        SketchResidualFormKind::ProjectedArcIncidencePointBranchPredicate
    );
    assert_eq!(
        forms.forms[6].kind,
        SketchResidualFormKind::ProjectedArcIncidencePointBranchPredicate
    );
    assert!(
        forms
            .forms
            .iter()
            .all(|form| form.role == SketchResidualFormRole::ExactProof)
    );

    let wrong_forms = sketch.residual_forms_for_constraint(wrong);
    assert_eq!(wrong_forms.status, SketchResidualFormsStatus::InvalidInputs);
}

/// A half-turn about X negates the V and normal axes. Lifting (2, 3) from the translated origin must give (2, −3, 5).
#[test]
fn sketch_workplane_frame_respects_rotated_unit_quaternion_basis() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(5));
    let normal = sketch.add_normal3d("flip z", real(0), real(1), real(0), real(0));
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let point2 = sketch.add_point2d("uv", real(2), real(3));

    let frame = sketch_workplane_frame(&sketch, workplane);
    let lift = lift_sketch_point2_to_workplane3(&sketch, workplane, point2);

    assert_eq!(frame.status, SketchWorkplaneFrameStatus::Certified);
    assert_eq!(frame.u_axis, Some([real(1), real(0), real(0)]));
    assert_eq!(frame.v_axis, Some([real(0), real(-1), real(0)]));
    assert_eq!(frame.n_axis, Some([real(0), real(0), real(-1)]));
    assert_eq!(lift.lifted_coordinates, Some([real(2), real(-3), real(5)]));
}

/// The quaternion with all components 1/2 cycles X to Y to Z. Lift and projection retain their input handles and the translated basis.
#[test]
fn sketch_workplane_frame_preserves_mixed_quaternion_handedness() {
    let mut sketch = SketchSolveProblem::new();
    let half = Real::new(Rational::fraction(1, 2).unwrap());
    let origin = sketch.add_point3d("origin", real(10), real(20), real(30));
    let normal = sketch.add_normal3d(
        "cyclic frame",
        half.clone(),
        half.clone(),
        half.clone(),
        half,
    );
    let workplane = sketch.add_workplane("workplane", origin, normal);
    let point2 = sketch.add_point2d("uv", real(2), real(3));
    let point3 = sketch.add_point3d("xyz", real(10), real(24), real(35));

    let frame = sketch_workplane_frame(&sketch, workplane);
    let lift = lift_sketch_point2_to_workplane3(&sketch, workplane, point2);
    let project = project_sketch_point3_to_workplane2(&sketch, workplane, point3);

    assert_eq!(
        (frame.workplane, frame.origin, frame.normal),
        (workplane, Some(origin), Some(normal))
    );
    assert_eq!(frame.squared_norm, Some(real(1)));
    assert_eq!((lift.workplane, lift.point), (workplane, point2));
    assert_eq!((project.workplane, project.point), (workplane, point3));
    assert_eq!(frame.status, SketchWorkplaneFrameStatus::Certified);
    assert_eq!(frame.u_axis, Some([real(0), real(1), real(0)]));
    assert_eq!(frame.v_axis, Some([real(0), real(0), real(1)]));
    assert_eq!(frame.n_axis, Some([real(1), real(0), real(0)]));
    assert_eq!(
        lift.lifted_coordinates,
        Some([real(10), real(22), real(33)])
    );
    assert_eq!(project.projected_coordinates, Some([real(4), real(5)]));
}

/// Distinguish a squared norm of four, two wrong entity kinds and an absent workplane handle.
#[test]
fn sketch_workplane_frame_reports_nonunit_and_invalid_references() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", real(0), real(0), real(0));
    let point2 = sketch.add_point2d("point2", real(0), real(0));
    let distance = sketch.add_distance("distance", real(1));
    let bad_normal = sketch.add_normal3d("bad normal", real(2), real(0), real(0), real(0));
    let nonunit_workplane = sketch.add_workplane("nonunit", origin, bad_normal);
    let wrong_origin_workplane = sketch.add_workplane("wrong origin", point2, bad_normal);
    let wrong_normal_workplane = sketch.add_workplane("wrong normal", origin, distance);

    let nonunit = sketch_workplane_frame(&sketch, nonunit_workplane);
    assert_eq!(
        nonunit.status,
        SketchWorkplaneFrameStatus::NonunitNormal {
            squared_norm: real(4)
        }
    );

    let wrong_origin = sketch_workplane_frame(&sketch, wrong_origin_workplane);
    assert_eq!(
        wrong_origin.status,
        SketchWorkplaneFrameStatus::WrongEntityKind {
            handle: point2,
            expected: "3D point"
        }
    );

    let wrong_normal = sketch_workplane_frame(&sketch, wrong_normal_workplane);
    assert_eq!(
        wrong_normal.status,
        SketchWorkplaneFrameStatus::WrongEntityKind {
            handle: distance,
            expected: "3D normal"
        }
    );

    let missing = sketch_workplane_frame(&sketch, SketchEntityHandle(999));
    assert_eq!(
        missing.status,
        SketchWorkplaneFrameStatus::MissingEntity {
            handle: SketchEntityHandle(999)
        }
    );
}

/// Check ten domain rows against their exact scalar witnesses and referenced handles.
/// Distinct arc endpoints satisfy this particular check independently of their radius.
#[test]
fn sketch_entity_domains_certify_unit_normals_radii_tangents_and_arcs() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", real(0), real(0));
    let same = sketch.add_point2d("same", real(0), real(0));
    let unit_x = sketch.add_point2d("unit x", real(1), real(0));
    let radius = sketch.add_distance("radius", real(2));
    let zero_radius = sketch.add_distance("zero radius", real(0));
    let unit_normal = sketch.add_normal2d("unit normal", real(0), real(1));
    let nonunit_normal = sketch.add_normal3d("bad normal", real(2), real(0), real(0), real(0));
    let line = sketch.add_line_segment2("line", origin, unit_x);
    let zero_tangent = sketch.add_line_segment2("zero tangent", origin, same);
    let origin3 = sketch.add_point3d("origin3", real(0), real(0), real(0));
    let unit_z = sketch.add_point3d("unit z", real(0), real(0), real(1));
    let same3 = sketch.add_point3d("same3", real(0), real(0), real(0));
    let line3 = sketch.add_line_segment3("line3", origin3, unit_z);
    let zero_line3 = sketch.add_line_segment3("zero line3", origin3, same3);
    let arc = sketch.add_arc_of_circle2("arc", origin, origin, unit_x, radius);
    let full_arc = sketch.add_arc_of_circle2("full arc", origin, same, same, radius);
    let circle = sketch.add_circle2("circle", origin, zero_radius);

    assert!(sketch.add_entity_domain(unit_normal, SketchEntityDomain::UnitNormal));
    assert!(sketch.add_entity_domain(nonunit_normal, SketchEntityDomain::UnitNormal));
    assert!(sketch.add_entity_domain(radius, SketchEntityDomain::PositiveRadius));
    assert!(sketch.add_entity_domain(circle, SketchEntityDomain::PositiveRadius));
    assert!(sketch.add_entity_domain(line, SketchEntityDomain::NonzeroLengthLineSegment2));
    assert!(sketch.add_entity_domain(line3, SketchEntityDomain::NonzeroLengthLineSegment3));
    assert!(sketch.add_entity_domain(zero_line3, SketchEntityDomain::NonzeroLengthLineSegment3));
    assert!(
        sketch.add_entity_domain(zero_tangent, SketchEntityDomain::NonzeroTangentLineSegment2,)
    );
    assert!(sketch.add_entity_domain(arc, SketchEntityDomain::NondegenerateArc2));
    assert!(sketch.add_entity_domain(full_arc, SketchEntityDomain::NondegenerateArc2));

    let report = preflight_sketch_entity_domains(&sketch);

    assert_eq!(report.entity_count, sketch.entities().len());
    assert_eq!(report.checks.len(), 10);
    assert_eq!(report.certified_valid_checks, 5);
    assert_eq!(report.certified_invalid_checks, 5);
    assert_eq!(report.unknown_checks, 0);
    assert_eq!(report.invalid_reference_checks, 0);
    assert!(report.has_certified_invalid_domain());
    assert!(!report.all_certified_valid());
    use SketchEntityDomainKind as Kind;
    use SketchEntityDomainStatus::{CertifiedInvalid, CertifiedValid};
    for (entity, kind, status, witness, related) in [
        (unit_normal, Kind::UnitNormal, CertifiedValid, 0, &[][..]),
        (nonunit_normal, Kind::UnitNormal, CertifiedInvalid, 3, &[]),
        (radius, Kind::PositiveRadius, CertifiedValid, 2, &[]),
        (
            circle,
            Kind::PositiveRadius,
            CertifiedInvalid,
            0,
            &[zero_radius],
        ),
        (
            line,
            Kind::NonzeroLengthLineSegment2,
            CertifiedValid,
            1,
            &[origin, unit_x],
        ),
        (
            line3,
            Kind::NonzeroLengthLineSegment3,
            CertifiedValid,
            1,
            &[origin3, unit_z],
        ),
        (
            zero_line3,
            Kind::NonzeroLengthLineSegment3,
            CertifiedInvalid,
            0,
            &[origin3, same3],
        ),
        (
            zero_tangent,
            Kind::NonzeroTangentLineSegment2,
            CertifiedInvalid,
            0,
            &[origin, same],
        ),
        (
            arc,
            Kind::NondegenerateArc2,
            CertifiedValid,
            1,
            &[origin, unit_x],
        ),
        (
            full_arc,
            Kind::NondegenerateArc2,
            CertifiedInvalid,
            0,
            &[same, same],
        ),
    ] {
        let check = report
            .checks
            .iter()
            .find(|row| row.entity == entity)
            .unwrap();
        assert_eq!(check.kind, kind);
        assert_eq!(check.status, status);
        assert_eq!(check.witness, Some(real(witness)));
        assert_eq!(check.related_entities, related);
    }
}

/// Require four typed reference failures without scalar witnesses. The two domains
/// attached to the same point retain separate expected families.
#[test]
fn sketch_entity_domains_report_stale_and_wrong_references() {
    let mut sketch = SketchSolveProblem::new();
    let point = sketch.add_point2d("p", real(0), real(0));
    let distance = sketch.add_distance("d", real(1));
    let wrong_unit = point;
    let wrong_radius = point;
    let stale_line = sketch.add_line_segment2("stale tangent", point, SketchEntityHandle(999));
    let circle_with_wrong_radius = sketch.add_circle2("wrong circle", point, point);

    assert!(sketch.add_entity_domain(wrong_unit, SketchEntityDomain::UnitNormal));
    assert!(sketch.add_entity_domain(wrong_radius, SketchEntityDomain::PositiveRadius));
    assert!(sketch.add_entity_domain(stale_line, SketchEntityDomain::NonzeroTangentLineSegment2,));
    assert!(
        sketch.add_entity_domain(circle_with_wrong_radius, SketchEntityDomain::PositiveRadius,)
    );
    assert!(
        !sketch.add_entity_domain(SketchEntityHandle(999), SketchEntityDomain::PositiveRadius,)
    );

    let report = preflight_sketch_entity_domains(&sketch);

    assert_eq!(report.invalid_reference_checks, 4);
    assert_eq!(report.checks.len(), 4);
    assert!(report.checks.iter().all(|check| check.witness.is_none()));
    assert!(report.checks.iter().any(|check| {
        check.entity == wrong_radius
            && check.domain_index == 1
            && check.kind == SketchEntityDomainKind::PositiveRadius
            && check.status
                == SketchEntityDomainStatus::WrongEntityKind {
                    handle: point,
                    expected: "distance, circle, or arc",
                }
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == wrong_unit
            && matches!(
                check.status,
                SketchEntityDomainStatus::WrongEntityKind {
                    handle,
                    expected: "normal"
                } if handle == point
            )
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == stale_line
            && matches!(
                check.status,
                SketchEntityDomainStatus::MissingEntity {
                    handle: SketchEntityHandle(999)
                }
            )
    }));
    assert!(report.checks.iter().any(|check| {
        check.entity == circle_with_wrong_radius
            && matches!(
                check.status,
                SketchEntityDomainStatus::WrongEntityKind {
                    handle,
                    expected: "distance"
                } if handle == point
            )
    }));
    assert_eq!(
        sketch.entities()[distance.0 as usize].domains.len(),
        0,
        "stale-domain attempts must not mutate unrelated entities"
    );
}

/// Replay a 3–4–5 distance and trace its retained constraint label, unit and importer
/// metadata through a certified construction.
#[test]
fn sketch_construction_certificate_bundles_replay_preflight_and_provenance() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(3), real(4));
    let distance = sketch.add_distance("distance", real(5));
    let constraint =
        sketch_distance_builders::point_point_distance(&mut sketch, "five", a, b, distance);
    assert!(sketch.set_constraint_metadata(
        constraint.handle,
        SketchRoundTripMetadata {
            source_unit: Some("mm".to_owned()),
            display_label: Some("five".to_owned()),
            role: SketchRoundTripRole::Construction,
            lossy_adapter_label: Some("importer".to_owned()),
            ..SketchRoundTripMetadata::default()
        },
    ));

    let certificate = certify_sketch_construction(&sketch);

    assert!(certificate.is_certified());
    assert_eq!(
        certificate.status(),
        SketchConstructionCertificateStatus::Certified
    );
    assert!(certificate.lowering().all_generated());
    assert!(certificate.parameter_domains().all_certified_valid());
    assert!(certificate.entity_domains().all_certified_valid());
    assert!(!certificate.degeneracies().has_certified_degeneracy());
    assert!(certificate.residual_replay().all_satisfied());
    assert_eq!(certificate.traces().lossy_adapter_metadata_rows, 1);
    assert_eq!(certificate.traces().predicate_replay_rows, 0);
    assert_eq!(certificate.traces().interval_uniqueness_reports, 0);
    assert_eq!(certificate.traces().algebraic_root_references, 0);
    assert!(certificate.provenance().iter().any(|row| {
        row.constraint == Some(constraint.handle)
            && row.metadata.display_label.as_deref() == Some("five")
            && row.metadata.source_unit.as_deref() == Some("mm")
    }));
}

/// Distinguish a degenerate sketch, a missing constraint operand and a fully
/// lowered 3–4–5 distance whose authored target is six.
#[test]
fn sketch_construction_certificate_reports_preflight_lowering_and_replay_failures() {
    let mut invalid = SketchSolveProblem::new();
    let p = invalid.add_point2d("p", real(0), real(0));
    invalid.add_line_segment2("zero line", p, p);
    let bad_normal = invalid.add_normal2d("bad normal", real(2), real(0));
    assert!(invalid.add_entity_domain(bad_normal, SketchEntityDomain::UnitNormal));
    let invalid_certificate = certify_sketch_construction(&invalid);
    assert_eq!(
        invalid_certificate.status(),
        SketchConstructionCertificateStatus::InvalidPreflight
    );
    assert!(
        invalid_certificate
            .degeneracies()
            .has_certified_degeneracy()
    );
    assert!(
        invalid_certificate
            .entity_domains()
            .has_certified_invalid_domain()
    );

    let mut incomplete = SketchSolveProblem::new();
    let q = incomplete.add_point2d("q", real(0), real(0));
    let distance = incomplete.add_distance("d", real(1));
    sketch_distance_builders::point_point_distance(
        &mut incomplete,
        "missing point",
        q,
        SketchEntityHandle(999),
        distance,
    );
    let incomplete_certificate = certify_sketch_construction(&incomplete);
    assert_eq!(
        incomplete_certificate.status(),
        SketchConstructionCertificateStatus::LoweringIncomplete
    );
    assert!(!incomplete_certificate.lowering().all_generated());

    let mut rejected = SketchSolveProblem::new();
    let a = rejected.add_point2d("a", real(0), real(0));
    let b = rejected.add_point2d("b", real(3), real(4));
    let distance = rejected.add_distance("wrong distance", real(6));
    sketch_distance_builders::point_point_distance(&mut rejected, "six", a, b, distance);
    let rejected_certificate = certify_sketch_construction(&rejected);
    assert_eq!(
        rejected_certificate.status(),
        SketchConstructionCertificateStatus::ReplayRejected
    );
    assert!(
        rejected_certificate
            .residual_replay()
            .has_certified_violation()
    );
}

/// Bind x to three through the problem context and evaluate the single residual x² − 9
/// exactly.
#[test]
fn expression_evaluates_with_symbol_binding() {
    let x = Expr::symbol(SymbolId(0), "x");
    let expr = (x.clone() * x) - Expr::int(9);
    let mut problem = Problem::default();
    problem.add_variable("x", real(3));
    problem.add_constraint(Constraint::equality("x squared minus nine", expr));

    let context = context_from_problem(&problem);
    let residuals = evaluate_residuals(&problem, &context).unwrap();

    assert_eq!(residuals.len(), 1);
    assert_eq!(residuals[0].value, Real::zero());
}

/// Start the damped solver at zero for x − 2. Accept either numerical stopping condition and
/// require the diagnostics to identify the dense binary64 steps.
#[test]
fn symbolic_derivative_solves_one_variable_linear_equation() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("x minus two", x - Expr::int(2)));

    let report = run_proposal(SolverState {
        problem,
        config: SolverConfig {
            max_iterations: 8,
            residual_tolerance: edge_real(1.0e-6),
            step_tolerance: edge_real(1.0e-12),
            damping: edge_real(1.0e-9),
            proposal_engine: ProposalEngineKind::DampedLeastSquares,
            dragged_parameters: Vec::new(),
        },
    });

    assert!(matches!(
        report.reason,
        ConvergenceReason::Converged | ConvergenceReason::StepTooSmall
    ));
    assert!(
        !report.linear_reports.is_empty(),
        "top-level solve reports should expose dense adapter diagnostics"
    );
    assert!(report.linear_reports.iter().all(|row| row.is_lossy()));
    assert_eq!(
        report.proposal_engine,
        ProposalEngineKind::DampedLeastSquares
    );
    assert_eq!(
        report.proposal_engine.precision(),
        LinearAdapterPrecision::LossyF64
    );
    assert!(
        report
            .linear_reports
            .iter()
            .all(|row| row.precision() == LinearAdapterPrecision::LossyF64)
    );
}

/// Request a dogleg step for x − 2 and check that the report identifies the dogleg route,
/// binary64 precision and a completed linear solve.
#[test]
fn dogleg_proposal_route_reports_named_lossy_adapter() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("x minus two", x - Expr::int(2)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::Dogleg,
        damping: real(1),
        max_iterations: 4,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.proposal_engine, ProposalEngineKind::Dogleg);
    assert_eq!(
        report.proposal_engine.precision(),
        LinearAdapterPrecision::LossyF64
    );
    assert!(!report.linear_reports.is_empty());
}

/// Use BFGS on x − 2 and require a nonempty history of linear reports, each marked as lossy.
#[test]
fn bfgs_proposal_route_reports_named_lossy_adapter() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("x minus two", x - Expr::int(2)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::Bfgs,
        damping: real(1),
        max_iterations: 4,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.proposal_engine, ProposalEngineKind::Bfgs);
    assert_eq!(
        report.proposal_engine.precision(),
        LinearAdapterPrecision::LossyF64
    );
    assert!(!report.linear_reports.is_empty());
    assert!(report.linear_reports.iter().all(|row| row.is_lossy()));
}

/// With damping one the first normal step halves the error on x − 2.
/// The final evaluation precedes the fourth update.
#[test]
fn damped_proposal_reports_last_evaluation_before_exhaustion() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("x minus two", x - Expr::int(2)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::DampedLeastSquares,
        damping: real(1),
        max_iterations: 4,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(report.iterations, 4);
    assert_eq!(report.linear_reports.len(), 4);
    assert_eq!(report.residuals[0].value, edge_real(-0.25));
    assert_eq!(
        report.proposal_engine,
        ProposalEngineKind::DampedLeastSquares
    );
    assert_eq!(
        report.proposal_engine.precision(),
        LinearAdapterPrecision::LossyF64
    );
    assert!(!report.linear_reports.is_empty());
}

/// Give the seeded solver a directly solvable affine row. The engine reports binary64 proposal
/// precision while its exact preprocessing seed avoids a linear step.
#[test]
fn seeded_least_squares_route_reports_named_lossy_adapter() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("x minus two", x - Expr::int(2)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 4,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(
        report.proposal_engine,
        ProposalEngineKind::SeededDampedLeastSquares
    );
    assert_eq!(
        report.proposal_engine.precision(),
        LinearAdapterPrecision::LossyF64
    );
    assert!(report.preprocessing.requested);
    assert!(report.preprocessing.completed());
    assert_eq!(report.preprocessing.affine_seed_assignments, 1);
    assert!(report.linear_reports.is_empty());
}

/// Disable iteration and inspect preprocessing for x − y = 3, y = 2 and z² = 9. The last
/// equation has two admissible roots.
#[test]
fn seeded_preprocessing_reports_substitution_and_soluble_alone_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let z = Expr::symbol(SymbolId(2), "z");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_variable("z", real(0));
    problem.add_constraint(Constraint::equality(
        "substitute x from y",
        x.clone() - y.clone() - Expr::int(3),
    ));
    problem.add_constraint(Constraint::equality("solve y alone", y - Expr::int(2)));
    problem.add_constraint(Constraint::equality(
        "quadratic soluble alone",
        z.clone() * z - Expr::int(9),
    ));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert!(report.preprocessing.requested);
    assert!(report.preprocessing.completed());
    assert_eq!(report.preprocessing.equality_substitutions, 1);
    assert_eq!(report.preprocessing.substitution_seed_classes, 1);
    assert_eq!(report.preprocessing.rejected_substitution_seed_classes, 0);
    assert_eq!(report.preprocessing.substitution_seed_assignments, 2);
    assert_eq!(report.preprocessing.affine_soluble_alone_rows, 1);
    assert_eq!(report.preprocessing.quadratic_soluble_alone_rows, 1);
    assert_eq!(report.preprocessing.affine_seed_assignments, 1);
    assert_eq!(report.preprocessing.rejected_affine_seed_assignments, 0);
    assert_eq!(report.preprocessing.quadratic_seed_assignments, 0);
    assert_eq!(report.preprocessing.rejected_quadratic_seed_assignments, 1);
    assert_eq!(report.preprocessing.dragged_parameter_weights, 0);
    assert_eq!(report.preprocessing.invalid_dragged_parameter_weights, 0);
}

/// Anchor y at two. Propagate the offset of three to x and require convergence at the seeded
/// candidate before iteration.
#[test]
fn substitution_classes_seed_from_affine_anchor() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "substitute x from y",
        x - y.clone() - Expr::int(3),
    ));
    problem.add_constraint(Constraint::equality("solve y alone", y - Expr::int(2)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 1,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 0);
    assert_eq!(report.preprocessing.equality_substitutions, 1);
    assert_eq!(report.preprocessing.affine_seed_assignments, 1);
    assert_eq!(report.preprocessing.substitution_seed_classes, 1);
    assert_eq!(report.preprocessing.rejected_substitution_seed_classes, 0);
    assert_eq!(report.preprocessing.substitution_seed_assignments, 2);
    assert!(report.linear_reports.is_empty());
}

/// Give x an upper bound of four when the y anchor would place x at five. The substitution
/// class must report a rejected seed.
#[test]
fn substitution_seed_rejects_out_of_bounds_class() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    let x_id = problem.add_variable("x", real(0));
    problem.variables[x_id.0 as usize].upper = Some(real(4));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "substitute x from y",
        x - y.clone() - Expr::int(3),
    ));
    problem.add_constraint(Constraint::equality("solve y alone", y - Expr::int(2)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(report.preprocessing.equality_substitutions, 1);
    assert_eq!(report.preprocessing.affine_seed_assignments, 1);
    assert_eq!(report.preprocessing.substitution_seed_classes, 0);
    assert_eq!(report.preprocessing.rejected_substitution_seed_classes, 1);
    assert_eq!(report.preprocessing.substitution_seed_assignments, 0);
}

/// Intersect x ≤ 4 and y ≥ 0 under x − y = 3. Verify that an unanchored class can seed both
/// coordinates despite initial values outside the feasible range.
#[test]
fn unanchored_substitution_seed_uses_exact_bound_intersection() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    let x_id = problem.add_variable("x", real(100));
    problem.variables[x_id.0 as usize].upper = Some(real(4));
    let y_id = problem.add_variable("y", real(100));
    problem.variables[y_id.0 as usize].lower = Some(real(0));
    problem.add_constraint(Constraint::equality(
        "substitute x from y",
        x - y - Expr::int(3),
    ));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 1,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 0);
    assert_eq!(report.preprocessing.equality_substitutions, 1);
    assert_eq!(report.preprocessing.affine_seed_assignments, 0);
    assert_eq!(report.preprocessing.substitution_seed_classes, 1);
    assert_eq!(report.preprocessing.rejected_substitution_seed_classes, 0);
    assert_eq!(report.preprocessing.substitution_seed_assignments, 2);
    assert!(report.linear_reports.is_empty());
}

/// Tighten the upper bound to x ≤ 2 with y ≥ 0 and x − y = 3. Check rejection of the empty
/// class interval.
#[test]
fn unanchored_substitution_seed_rejects_empty_bound_intersection() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    let x_id = problem.add_variable("x", real(100));
    problem.variables[x_id.0 as usize].upper = Some(real(2));
    let y_id = problem.add_variable("y", real(100));
    problem.variables[y_id.0 as usize].lower = Some(real(0));
    problem.add_constraint(Constraint::equality(
        "substitute x from y",
        x - y - Expr::int(3),
    ));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(report.preprocessing.equality_substitutions, 1);
    assert_eq!(report.preprocessing.substitution_seed_classes, 0);
    assert_eq!(report.preprocessing.rejected_substitution_seed_classes, 1);
    assert_eq!(report.preprocessing.substitution_seed_assignments, 0);
}

/// Seed x = 7 from its affine equality and check zero proposal iterations.
#[test]
fn affine_soluble_alone_rows_seed_initial_candidate() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("solve x alone", x - Expr::int(7)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 1,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 0);
    assert_eq!(report.preprocessing.affine_soluble_alone_rows, 1);
    assert_eq!(report.preprocessing.affine_seed_assignments, 1);
    assert_eq!(report.preprocessing.rejected_affine_seed_assignments, 0);
    assert!(report.linear_reports.is_empty());
}

/// Set x ≤ 3 before preprocessing the equality x = 7. Count the rejected affine assignment.
#[test]
fn affine_seed_rejects_out_of_bounds_assignments() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", real(0));
    problem.variables[variable.0 as usize].upper = Some(real(3));
    problem.add_constraint(Constraint::equality("solve x alone", x - Expr::int(7)));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(report.preprocessing.affine_soluble_alone_rows, 1);
    assert_eq!(report.preprocessing.affine_seed_assignments, 0);
    assert_eq!(report.preprocessing.rejected_affine_seed_assignments, 1);
}

/// For (x − 3)² = 0, accept the repeated root as a single preprocessing assignment.
#[test]
fn unique_quadratic_root_seeds_initial_candidate() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "double root",
        x.clone() * x.clone() - Expr::int(6) * x + Expr::int(9),
    ));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 1,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 0);
    assert_eq!(report.preprocessing.quadratic_soluble_alone_rows, 1);
    assert_eq!(report.preprocessing.quadratic_seed_assignments, 1);
    assert_eq!(report.preprocessing.rejected_quadratic_seed_assignments, 0);
}

/// Leave the two roots of x² − 5x + 6 admissible. Check that preprocessing declines to
/// choose either.
#[test]
fn quadratic_seed_rejects_ambiguous_roots() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "two roots",
        x.clone() * x.clone() - Expr::int(5) * x + Expr::int(6),
    ));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(report.preprocessing.quadratic_soluble_alone_rows, 1);
    assert_eq!(report.preprocessing.quadratic_seed_assignments, 0);
    assert_eq!(report.preprocessing.rejected_quadratic_seed_assignments, 1);
}

/// Use x ≥ 3 to select the larger root of x² − 5x + 6 and check that preprocessing reaches
/// convergence.
#[test]
fn quadratic_seed_uses_bounds_to_choose_branch() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    let variable = problem.add_variable("x", real(0));
    problem.variables[variable.0 as usize].lower = Some(real(3));
    problem.add_constraint(Constraint::equality(
        "bounded two roots",
        x.clone() * x.clone() - Expr::int(5) * x + Expr::int(6),
    ));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 1,
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert_eq!(report.iterations, 0);
    assert_eq!(report.preprocessing.quadratic_soluble_alone_rows, 1);
    assert_eq!(report.preprocessing.quadratic_seed_assignments, 1);
    assert_eq!(report.preprocessing.rejected_quadratic_seed_assignments, 0);
}

/// Exercise bounds admitting both roots and bounds admitting neither. Each case must report
/// one rejected quadratic assignment.
#[test]
fn quadratic_seed_rejects_bounds_that_do_not_choose_one_branch() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut both_in_bounds = Problem::default();
    let both_variable = both_in_bounds.add_variable("x", real(0));
    both_in_bounds.variables[both_variable.0 as usize].lower = Some(real(2));
    both_in_bounds.variables[both_variable.0 as usize].upper = Some(real(3));
    both_in_bounds.add_constraint(Constraint::equality(
        "both roots retained",
        x.clone() * x.clone() - Expr::int(5) * x.clone() + Expr::int(6),
    ));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        ..SolverConfig::default()
    };

    let both_report = run_proposal(SolverState {
        problem: both_in_bounds,
        config: config.clone(),
    });

    assert_eq!(both_report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(both_report.preprocessing.quadratic_seed_assignments, 0);
    assert_eq!(
        both_report
            .preprocessing
            .rejected_quadratic_seed_assignments,
        1
    );

    let mut neither_in_bounds = Problem::default();
    let neither_variable = neither_in_bounds.add_variable("x", real(0));
    neither_in_bounds.variables[neither_variable.0 as usize].upper = Some(real(1));
    neither_in_bounds.add_constraint(Constraint::equality(
        "no retained root",
        x.clone() * x.clone() - Expr::int(5) * x + Expr::int(6),
    ));

    let neither_report = run_proposal(SolverState {
        problem: neither_in_bounds,
        config,
    });

    assert_eq!(neither_report.reason, ConvergenceReason::MaxIterations);
    assert_eq!(neither_report.preprocessing.quadratic_seed_assignments, 0);
    assert_eq!(
        neither_report
            .preprocessing
            .rejected_quadratic_seed_assignments,
        1
    );
}

/// Drag a free coordinate toward ten with unit weight and zero damping. A successful
/// numerical step leaves the hard-constraint residual list empty.
#[test]
fn seeded_dragged_parameter_weights_bias_proposal_only() {
    let mut problem = Problem::default();
    let x = problem.add_variable("x", real(0));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 4,
        damping: real(0),
        dragged_parameters: vec![DraggedParameterWeight {
            variable: x,
            target: real(10),
            weight: real(1),
        }],
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::Converged);
    assert!(report.preprocessing.requested);
    assert_eq!(report.preprocessing.dragged_parameter_weights, 1);
    assert_eq!(report.preprocessing.invalid_dragged_parameter_weights, 0);
    assert!(!report.linear_reports.is_empty());
    assert!(report.residuals.is_empty());
}

/// Count invalid requests for a fixed coordinate, an absent variable and nonpositive
/// weights. Exercise the weight check separately on a free coordinate.
#[test]
fn seeded_dragged_parameter_weights_report_invalid_inputs() {
    let mut problem = Problem::default();
    let fixed = problem.add_variable("fixed", real(0));
    problem.variables[fixed.0 as usize].fixed = true;
    let free = problem.add_variable("free", real(0));
    let config = SolverConfig {
        proposal_engine: ProposalEngineKind::SeededDampedLeastSquares,
        max_iterations: 0,
        dragged_parameters: vec![
            DraggedParameterWeight {
                variable: fixed,
                target: real(1),
                weight: real(1),
            },
            DraggedParameterWeight {
                variable: hypersolve::VariableId(999),
                target: real(1),
                weight: real(1),
            },
            DraggedParameterWeight {
                variable: fixed,
                target: real(1),
                weight: real(0),
            },
            DraggedParameterWeight {
                variable: free,
                target: real(1),
                weight: real(0),
            },
            DraggedParameterWeight {
                variable: free,
                target: real(1),
                weight: real(-1),
            },
        ],
        ..SolverConfig::default()
    };

    let report = run_proposal(SolverState { problem, config });

    assert_eq!(report.reason, ConvergenceReason::MaxIterations);
    assert!(report.preprocessing.requested);
    assert_eq!(report.preprocessing.dragged_parameter_weights, 0);
    assert_eq!(report.preprocessing.invalid_dragged_parameter_weights, 5);
}

/// Build a proposal-only replay report with one active and one inactive equality. Only the
/// active row contributes an unknown, lossy receipt.
#[test]
fn lossy_adapter_only_report_preserves_proposal_boundary_without_exact_replay() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(2));
    problem.add_constraint(Constraint::equality(
        "x squared",
        x.clone().powi(2) - Expr::int(4),
    ));
    problem.add_constraint(Constraint::equality("inactive", x - Expr::int(2)));
    problem.constraints[1].active = false;
    let prepared = problem.analyze();

    let report =
        report_lossy_adapter_only_candidate(&prepared, ProposalEngineKind::DampedLeastSquares);

    assert_eq!(report.rows.len(), 1);
    assert_eq!(report.certified_satisfied_rows, 0);
    assert_eq!(report.certified_violation_rows, 0);
    assert_eq!(report.bounded_unknown_rows, 1);
    assert_eq!(report.lossy_adapter_only_rows, 1);
    assert!(report.has_only_uncertainty());
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::LossyAdapterOnly {
            engine: ProposalEngineKind::DampedLeastSquares,
        }
    ));
}

/// Separate an impossible constant equality from a candidate-specific miss, then identify
/// both redundant rows of a consistent dependent affine system.
#[test]
fn failed_constraint_diagnostics_classify_contradictions_violations_and_redundancy() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut failed = Problem::default();
    failed.add_variable("x", real(0));
    failed.add_constraint(Constraint::equality("constant contradiction", Expr::int(1)));
    failed.add_constraint(Constraint::equality(
        "candidate miss",
        x.clone() - Expr::int(1),
    ));

    let failed_report =
        diagnose_failed_constraints(&failed.analyze(), &context_from_problem(&failed));

    assert!(failed_report.has_blocking_rows());
    assert_eq!(failed_report.blocking_rows, 2);
    assert_eq!(failed_report.certified_contradictions, 1);
    assert_eq!(failed_report.certified_candidate_violations, 1);
    assert!(failed_report.rows.iter().any(|row| {
        row.name == "constant contradiction"
            && row.status == FailedConstraintStatus::CertifiedContradiction
    }));
    assert!(failed_report.rows.iter().any(|row| {
        row.name == "candidate miss"
            && row.status == FailedConstraintStatus::CertifiedCandidateViolation
    }));

    let mut redundant = Problem::default();
    let rx = Expr::symbol(SymbolId(0), "x");
    redundant.add_variable("x", real(2));
    redundant.add_constraint(Constraint::equality(
        "x equals two",
        rx.clone() - Expr::int(2),
    ));
    redundant.add_constraint(Constraint::equality(
        "twice x equals four",
        rx * Expr::int(2) - Expr::int(4),
    ));

    let redundant_report =
        diagnose_failed_constraints(&redundant.analyze(), &context_from_problem(&redundant));

    assert!(!redundant_report.has_blocking_rows());
    assert!(redundant_report.only_rank_redundancy());
    assert_eq!(redundant_report.rank_redundant_rows, 2);
    assert!(redundant_report.rows.iter().all(|row| {
        row.status == FailedConstraintStatus::RankRedundant && row.rank_without_row.is_some()
    }));
}

/// Feed a proposal-only certificate to failed-constraint diagnostics and preserve its lack
/// of an exact candidate decision.
#[test]
fn failed_constraint_diagnostics_preserve_lossy_proposal_only_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(2));
    problem.add_constraint(Constraint::equality("x squared", x.powi(2) - Expr::int(4)));
    let prepared = problem.analyze();
    let proposal_only = report_lossy_adapter_only_candidate(
        &prepared,
        ProposalEngineKind::SeededDampedLeastSquares,
    );

    let diagnostics = diagnose_failed_constraints_from_certification(&prepared, proposal_only, -64);

    assert_eq!(diagnostics.blocking_rows, 1);
    assert_eq!(diagnostics.did_not_converge_only_rows, 1);
    assert_eq!(
        diagnostics.rows[0].status,
        FailedConstraintStatus::DidNotConvergeOnly
    );
}

/// At a fixed candidate, one violated equality clears after removal. With two violated
/// equalities each single removal leaves one blocker.
#[test]
fn failed_constraint_single_removal_search_reports_clearing_and_still_blocking_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut single = Problem::default();
    single.add_variable("x", real(0));
    single.add_constraint(Constraint::equality(
        "single candidate miss",
        x.clone() - Expr::int(1),
    ));

    let single_search =
        search_failed_constraint_single_removals(&single.analyze(), &context_from_problem(&single));

    assert!(single_search.has_single_removal_resolution());
    assert_eq!(single_search.original.blocking_rows, 1);
    assert_eq!(single_search.probes.len(), 1);
    assert_eq!(single_search.clearing_single_removals, 1);
    assert_eq!(
        single_search.probes[0].removal_status,
        FailedConstraintRemovalStatus::ClearsAllBlockingRows
    );

    let y = Expr::symbol(SymbolId(0), "y");
    let mut paired = Problem::default();
    paired.add_variable("y", real(0));
    paired.add_constraint(Constraint::equality(
        "first candidate miss",
        y.clone() - Expr::int(1),
    ));
    paired.add_constraint(Constraint::equality(
        "second candidate miss",
        y - Expr::int(2),
    ));

    let paired_search =
        search_failed_constraint_single_removals(&paired.analyze(), &context_from_problem(&paired));

    assert!(!paired_search.has_single_removal_resolution());
    assert_eq!(paired_search.original.blocking_rows, 2);
    assert_eq!(paired_search.probes.len(), 2);
    assert!(paired_search.probes.iter().all(|probe| {
        probe.original_status == FailedConstraintStatus::CertifiedCandidateViolation
            && probe.removal_status
                == FailedConstraintRemovalStatus::StillBlocking { blocking_rows: 1 }
    }));
}

/// Removing both violated rows clears a two-row problem. All three pair probes of a
/// three-row problem still leave a blocker.
#[test]
fn failed_constraint_pair_removal_search_reports_bounded_two_row_resolutions() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut paired = Problem::default();
    paired.add_variable("x", real(0));
    paired.add_constraint(Constraint::equality(
        "first candidate miss",
        x.clone() - Expr::int(1),
    ));
    paired.add_constraint(Constraint::equality(
        "second candidate miss",
        x.clone() - Expr::int(2),
    ));

    let paired_search =
        search_failed_constraint_pair_removals(&paired.analyze(), &context_from_problem(&paired));

    assert!(paired_search.has_pair_removal_resolution());
    assert_eq!(paired_search.original.blocking_rows, 2);
    assert_eq!(paired_search.probes.len(), 1);
    assert_eq!(paired_search.clearing_pair_removals, 1);
    assert_eq!(
        paired_search.probes[0].removal_status,
        FailedConstraintRemovalStatus::ClearsAllBlockingRows
    );

    let y = Expr::symbol(SymbolId(0), "y");
    let mut triple = Problem::default();
    triple.add_variable("y", real(0));
    triple.add_constraint(Constraint::equality(
        "first triple miss",
        y.clone() - Expr::int(1),
    ));
    triple.add_constraint(Constraint::equality(
        "second triple miss",
        y.clone() - Expr::int(2),
    ));
    triple.add_constraint(Constraint::equality("third triple miss", y - Expr::int(3)));

    let triple_search =
        search_failed_constraint_pair_removals(&triple.analyze(), &context_from_problem(&triple));

    assert!(!triple_search.has_pair_removal_resolution());
    assert_eq!(triple_search.original.blocking_rows, 3);
    assert_eq!(triple_search.probes.len(), 3);
    assert!(triple_search.probes.iter().all(|probe| {
        probe.removal_status == FailedConstraintRemovalStatus::StillBlocking { blocking_rows: 1 }
    }));
}

/// Enumerate the singletons and pairs of three misses before admitting a triple removal.
/// Check the source indices on the clearing probe.
#[test]
fn failed_constraint_set_removal_search_reports_bounded_cardinality_resolutions() {
    let y = Expr::symbol(SymbolId(0), "y");
    let mut triple = Problem::default();
    triple.add_variable("y", real(0));
    triple.add_constraint(Constraint::equality(
        "first triple miss",
        y.clone() - Expr::int(1),
    ));
    triple.add_constraint(Constraint::equality(
        "second triple miss",
        y.clone() - Expr::int(2),
    ));
    triple.add_constraint(Constraint::equality("third triple miss", y - Expr::int(3)));

    let zero_search =
        search_failed_constraint_set_removals(&triple.analyze(), &context_from_problem(&triple), 0);
    assert_eq!(zero_search.original.blocking_rows, 3);
    assert!(zero_search.probes.is_empty());
    assert!(!zero_search.has_removal_resolution());

    let pair_bounded_search =
        search_failed_constraint_set_removals(&triple.analyze(), &context_from_problem(&triple), 2);
    assert_eq!(pair_bounded_search.original.blocking_rows, 3);
    assert_eq!(pair_bounded_search.probes.len(), 6);
    assert_eq!(pair_bounded_search.clearing_removals, 0);
    assert!(!pair_bounded_search.has_removal_resolution());

    let triple_search =
        search_failed_constraint_set_removals(&triple.analyze(), &context_from_problem(&triple), 3);
    assert_eq!(triple_search.original.blocking_rows, 3);
    assert_eq!(triple_search.max_cardinality, 3);
    assert_eq!(triple_search.probes.len(), 7);
    assert_eq!(triple_search.clearing_removals, 1);
    assert_eq!(triple_search.probes[6].constraint_indices, vec![0, 1, 2]);
    assert!(triple_search.has_removal_resolution());
    assert_eq!(
        triple_search
            .probes
            .last()
            .expect("triple combination should be probed")
            .removal_status,
        FailedConstraintRemovalStatus::ClearsAllBlockingRows
    );
}

/// Stop at the first clearing cardinality. A bound of two returns all six unsuccessful
/// probes and a bound of three retains the clearing triple.
#[test]
fn failed_constraint_minimal_removal_search_reports_first_clearing_cardinality() {
    let y = Expr::symbol(SymbolId(0), "y");
    let mut triple = Problem::default();
    triple.add_variable("y", real(0));
    triple.add_constraint(Constraint::equality(
        "first triple miss",
        y.clone() - Expr::int(1),
    ));
    triple.add_constraint(Constraint::equality(
        "second triple miss",
        y.clone() - Expr::int(2),
    ));
    triple.add_constraint(Constraint::equality("third triple miss", y - Expr::int(3)));

    let pair_bound = search_failed_constraint_minimal_removals(
        &triple.analyze(),
        &context_from_problem(&triple),
        2,
    );
    assert_eq!(pair_bound.original.blocking_rows, 3);
    assert_eq!(pair_bound.max_cardinality, 2);
    assert_eq!(pair_bound.minimal_cardinality, None);
    assert_eq!(pair_bound.probes.len(), 6);
    assert_eq!(pair_bound.clearing_removals, 0);
    assert!(!pair_bound.has_minimal_removal_resolution());

    let triple_bound = search_failed_constraint_minimal_removals(
        &triple.analyze(),
        &context_from_problem(&triple),
        3,
    );
    assert_eq!(triple_bound.original.blocking_rows, 3);
    assert_eq!(triple_bound.minimal_cardinality, Some(3));
    assert_eq!(triple_bound.probes.len(), 1);
    assert_eq!(triple_bound.clearing_removals, 1);
    assert!(triple_bound.has_minimal_removal_resolution());
    assert_eq!(triple_bound.probes[0].constraint_indices, vec![0, 1, 2]);
    assert_eq!(
        triple_bound.probes[0].removal_status,
        FailedConstraintRemovalStatus::ClearsAllBlockingRows
    );
}

/// Map a failed 3–4–5 distance and a stale point reference back to their retained sketch
/// constraints and distinguish replay from lowering diagnostics.
#[test]
fn sketch_failed_constraint_report_maps_exact_rows_to_retained_constraints() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(3), real(4));
    let too_short = sketch.add_distance("too short", real(4));
    let valid_distance = sketch.add_distance("valid distance", real(5));
    let failed = sketch.add_point_point_distance("failed sketch distance", a, b, too_short);
    let valid = sketch.add_point_point_distance("valid sketch distance", a, b, valid_distance);
    let stale = sketch.add_point_point_distance(
        "stale sketch distance",
        a,
        SketchEntityHandle(999),
        valid_distance,
    );

    let report = diagnose_sketch_failed_constraints(&sketch);

    assert!(report.has_blocking_rows());
    assert_eq!(report.lowering_failure_rows, 1);
    assert_eq!(report.exact_failure_rows, 1);
    assert_eq!(report.rank_redundant_rows, 0);
    assert_eq!(report.blocking_rows, 2);
    assert!(report.rows.iter().any(|row| {
        row.constraint == failed
            && row.constraint_name == "failed sketch distance"
            && matches!(
                row.status,
                SketchFailedConstraintStatus::ExactFailure(
                    FailedConstraintStatus::CertifiedCandidateViolation
                )
            )
            && row
                .failed
                .as_ref()
                .is_some_and(|failed| failed.name == "failed sketch distance")
    }));
    assert!(report.rows.iter().any(|row| {
        row.constraint == stale
            && matches!(
                row.status,
                SketchFailedConstraintStatus::LoweringFailure(
                    SketchGeneratedRowStatus::MissingEntity(SketchEntityHandle(999))
                )
            )
            && row.failed.is_none()
    }));
    assert!(!report.rows.iter().any(|row| row.constraint == valid));
}

/// Duplicate a point coincidence and recover two rank-redundant coordinate equations for
/// each source constraint.
#[test]
fn sketch_failed_constraint_report_maps_affine_rank_redundancy_to_sources() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", real(0), real(0));
    let b = sketch.add_point2d("b", real(0), real(0));
    let redundant_a = sketch.add_points_coincident("redundant coincidence a", a, b);
    let redundant_b = sketch.add_points_coincident("redundant coincidence b", a, b);

    let report = diagnose_sketch_failed_constraints(&sketch);

    assert!(!report.has_blocking_rows());
    assert!(report.only_rank_redundancy());
    assert_eq!(report.blocking_rows, 0);
    assert_eq!(report.lowering_failure_rows, 0);
    assert_eq!(report.exact_failure_rows, 0);
    assert_eq!(report.rank_redundant_rows, 4);
    assert_eq!(report.rows.len(), 4);
    assert!(report.rows.iter().all(|row| {
        row.status == SketchFailedConstraintStatus::RankRedundant
            && row
                .failed
                .as_ref()
                .is_some_and(|failed| failed.rank_without_row.is_some())
    }));
    assert_eq!(
        report
            .rows
            .iter()
            .filter(|row| row.constraint == redundant_a)
            .count(),
        2
    );
    assert_eq!(
        report
            .rows
            .iter()
            .filter(|row| row.constraint == redundant_b)
            .count(),
        2
    );
}

/// Replay three bindings against an equality and an inequality. Check the original candidate
/// order and row indices for violation and missing bindings.
#[test]
fn candidate_batch_certification_reports_deterministic_failed_row_probes() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "x equals two",
        x.clone() - Expr::int(2),
    ));
    problem.add_constraint(Constraint {
        name: "x at most three".to_owned(),
        kind: ConstraintKind::LessOrEqual,
        residual: x - Expr::int(3),
        weight: real(1),
        active: true,
    });
    let prepared = problem.analyze();
    let mut certified = context_from_problem(&problem);
    certified.bind(SymbolId(0), real(2));
    let mut rejected = context_from_problem(&problem);
    rejected.bind(SymbolId(0), real(4));
    let missing = hypersolve::EvaluationContext::default();

    let report = certify_candidate_batch(&prepared, &[rejected, certified, missing]);

    assert_eq!(report.candidate_count, 3);
    assert_eq!(report.certified_candidates, 1);
    assert_eq!(report.rejected_candidates, 1);
    assert_eq!(report.replay_failure_candidates, 1);
    assert!(report.has_certified_candidate());
    assert_eq!(report.candidates[0].candidate_index, 0);
    assert_eq!(report.candidates[0].status, BatchCandidateStatus::Rejected);
    assert_eq!(report.candidates[0].first_failed_constraint, Some(0));
    assert_eq!(report.candidates[0].violated_constraints, vec![0, 1]);
    assert_eq!(report.candidates[1].candidate_index, 1);
    assert_eq!(report.candidates[1].status, BatchCandidateStatus::Certified);
    assert!(report.candidates[1].certification.all_satisfied());
    assert_eq!(report.candidates[2].candidate_index, 2);
    assert_eq!(
        report.candidates[2].status,
        BatchCandidateStatus::ReplayFailure
    );
    assert_eq!(report.candidates[2].replay_failure_constraints, vec![0, 1]);
}

/// Split three active rows around an inactive source row into batches of two. Check the
/// source indices, candidate ordering and invalid chunk-size diagnostic.
#[test]
fn candidate_batch_predicate_schedule_chunks_active_rows_deterministically() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("active 0", x.clone()));
    let mut inactive = Constraint::equality("inactive", x.clone());
    inactive.active = false;
    problem.add_constraint(inactive);
    problem.add_constraint(Constraint::equality("active 2", x.clone()));
    problem.add_constraint(Constraint::equality("active 3", x));
    let prepared = problem.analyze();

    let schedule = schedule_candidate_batch_predicates(
        &prepared,
        2,
        BatchPredicateScheduleConfig {
            max_rows_per_work_item: 2,
        },
    )
    .unwrap();

    assert_eq!(schedule.candidate_count, 2);
    assert_eq!(schedule.active_row_count, 3);
    assert_eq!(schedule.work_item_count(), 4);
    assert_eq!(schedule.work_items[0].source_constraints, vec![0, 2]);
    assert_eq!(schedule.work_items[1].source_constraints, vec![3]);
    assert_eq!(schedule.work_items[2].candidate_index, 1);
    assert_eq!(schedule.work_items[2].source_constraints, vec![0, 2]);
    assert_eq!(
        schedule_candidate_batch_predicates(
            &prepared,
            1,
            BatchPredicateScheduleConfig {
                max_rows_per_work_item: 0,
            },
        )
        .unwrap_err(),
        BatchPredicateScheduleError::ZeroRowsPerWorkItem
    );
}

/// Merge duplicate coefficients and replay two vectors against the sparse system. Check the
/// first nonzero row and agreement with the public wrapper.
#[test]
fn sparse_linear_batch_replay_is_public_and_deterministic() {
    let terms = vec![
        SparseResidualTerm {
            row: 0,
            column: 0,
            coefficient: real(1),
        },
        SparseResidualTerm {
            row: 0,
            column: 0,
            coefficient: real(1),
        },
        SparseResidualTerm {
            row: 1,
            column: 1,
            coefficient: real(3),
        },
    ];
    let rhs = vec![real(4), real(9)];
    let system = SparseLinearSystem::from_terms(2, 2, &terms, &rhs).unwrap();

    assert_eq!(system.row_terms()[0], vec![(0, real(2))]);

    let report = system
        .replay_batch(&[vec![real(2), real(3)], vec![real(1), real(3)]], -64)
        .unwrap();
    let wrapper_report = replay_sparse_linear_residual_batch(
        2,
        2,
        &terms,
        &rhs,
        &[vec![real(2), real(3)], vec![real(1), real(3)]],
        -64,
    )
    .unwrap();

    assert_eq!(report, wrapper_report);
    assert_eq!(report.candidate_count, 2);
    assert_eq!(report.accepted_candidates, 1);
    assert_eq!(report.rejected_candidates, 1);
    assert_eq!(report.candidates[0].candidate_index, 0);
    assert_eq!(
        report.candidates[0].status,
        SparseResidualBatchStatus::Accepted
    );
    assert_eq!(report.candidates[1].candidate_index, 1);
    assert_eq!(report.candidates[1].first_nonzero_row, Some(0));
    assert_eq!(report.candidates[1].nonzero_rows, vec![0]);
}

/// Compare degree and symbol dependencies for an affine expression, a quadratic product and
/// a sine of a quotient.
#[test]
fn expression_facts_classify_affine_polynomial_and_transcendental_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");

    let affine = (x.clone() * Expr::int(3)) + Expr::int(7);
    let affine_facts = affine.structural_facts();
    assert_eq!(affine_facts.degree, ExprDegree::Polynomial(1));
    assert!(affine_facts.is_affine());
    assert!(affine_facts.dependencies.contains(&SymbolId(0)));

    let quadratic = x.clone() * y.clone();
    let quadratic_facts = quadratic.structural_facts();
    assert_eq!(quadratic_facts.degree, ExprDegree::Polynomial(2));
    assert!(quadratic_facts.dependencies.contains(&SymbolId(0)));
    assert!(quadratic_facts.dependencies.contains(&SymbolId(1)));

    let non_polynomial = (x.clone() / (y + Expr::int(1))).sin();
    let facts = non_polynomial.structural_facts();
    assert_eq!(facts.degree, ExprDegree::NonPolynomial);
    assert!(facts.dependencies.contains(&SymbolId(0)));
    assert!(facts.dependencies.contains(&SymbolId(1)));
}

/// Classify π + x as degree one in x while retaining the symbolic constant’s dependency
/// family.
#[test]
fn expression_facts_preserve_real_symbolic_dependency_families() {
    let x = Expr::symbol(SymbolId(0), "x");
    let expression = Expr::real(Real::pi()) + x;
    let facts = expression.structural_facts();

    assert_eq!(facts.degree, ExprDegree::Polynomial(1));
    assert!(facts.dependencies.contains(&SymbolId(0)));
    assert!(
        facts
            .real_symbolic_dependencies
            .contains(SymbolicDependencyMask::PI)
    );
}

/// Fold unary operations at exact special values and retain out-of-domain expressions for
/// subsequent diagnosis.
#[test]
fn simplify_folds_exact_unary_endpoints_without_hiding_invalid_domains() {
    assert_eq!(Expr::zero().sin().simplify(), Expr::zero());
    assert_eq!(Expr::zero().cos().simplify(), Expr::int(1));
    assert_eq!(Expr::int(1).sqrt().simplify(), Expr::int(1));
    assert_eq!(Expr::int(1).log10().simplify(), Expr::zero());
    assert_eq!(Expr::int(1).ln().simplify(), Expr::zero());
    assert_eq!(Expr::zero().asin().simplify(), Expr::zero());
    assert_eq!(Expr::int(1).acosh().simplify(), Expr::zero());
    assert_eq!(Expr::zero().atanh().simplify(), Expr::zero());

    let invalid_sqrt = Expr::int(-1).sqrt().simplify();
    assert!(matches!(invalid_sqrt, Expr::Sqrt(_)));
    let invalid_log = Expr::zero().log10().simplify();
    assert!(matches!(invalid_log, Expr::Log10(_)));
    assert!(matches!(Expr::zero().ln().simplify(), Expr::Ln(_)));
    assert!(matches!(Expr::int(2).asin().simplify(), Expr::Asin(_)));
    assert!(matches!(Expr::int(-2).acos().simplify(), Expr::Acos(_)));
    assert!(matches!(Expr::zero().acosh().simplify(), Expr::Acosh(_)));
    assert!(matches!(Expr::int(1).atanh().simplify(), Expr::Atanh(_)));
}

/// Simplify expressions involving a zero numerator or exponent while preserving undefined
/// operations at zero.
#[test]
fn simplify_preserves_zero_division_and_zero_power_domains() {
    let x = Expr::symbol(SymbolId(0), "x");
    assert!(matches!((Expr::zero() / x).simplify(), Expr::Div(_, _)));

    let zero_power = Expr::zero().powi(0).simplify();
    assert!(matches!(zero_power, Expr::PowI(_, 0)));
    assert!(
        zero_power
            .eval_real(&std::collections::HashMap::new())
            .is_err()
    );
    assert_eq!(Expr::int(2).powi(0).simplify(), Expr::int(1));
    assert!(matches!(
        (Expr::zero() * (Expr::int(1) / Expr::symbol(SymbolId(1), "y"))).simplify(),
        Expr::Mul(_, _)
    ));
}

/// Inspect affine, coupled and constant rows in one prepared problem. Check their dependency
/// columns, Jacobian sparsity and extracted residual forms.
#[test]
fn problem_analysis_caches_residual_dependency_and_sparsity_facts() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "affine x row",
        x.clone() * Expr::int(2) + Expr::int(1),
    ));
    problem.add_constraint(Constraint::equality(
        "quadratic coupling",
        x.clone() * y.clone(),
    ));
    problem.add_constraint(Constraint::equality("constant", Expr::int(7)));

    let prepared = problem.analyze();
    let facts = prepared.facts();

    assert_eq!(facts.variable_count, 2);
    assert_eq!(facts.constraint_count, 3);
    assert_eq!(facts.active_constraint_count, 3);
    assert_eq!(facts.affine_active_rows, 1);
    assert_eq!(facts.affine_form_active_rows, 2);
    assert_eq!(facts.polynomial_active_rows, 3);
    assert_eq!(facts.quadratic_form_active_rows, 1);
    assert_eq!(facts.non_polynomial_active_rows, 0);
    assert_eq!(facts.known_zero_constant_active_rows, 0);
    assert_eq!(facts.known_nonzero_constant_active_rows, 1);
    assert_eq!(facts.unknown_sign_constant_active_rows, 0);
    assert!(facts.has_known_nonzero_constant_residual());
    assert_eq!(facts.structural_jacobian_nonzeros, 3);
    assert!(!facts.all_active_rows_have_affine_forms());

    assert_eq!(prepared.constraints()[0].dependent_columns, vec![0]);
    assert_eq!(prepared.constraints()[1].dependent_columns, vec![0, 1]);
    assert_eq!(
        prepared.constraints()[2].dependent_columns,
        Vec::<usize>::new()
    );
    assert_eq!(
        prepared.constraints()[2].residual_constant_sign,
        Some(hyperreal::RealSign::Positive)
    );
    assert!(prepared.constraints()[2].is_known_nonzero_constant_row());
    assert_eq!(prepared.jacobian_sparsity()[0], vec![true, false]);
    assert_eq!(prepared.jacobian_sparsity()[1], vec![true, true]);
    assert_eq!(prepared.jacobian_sparsity()[2], vec![false, false]);
    assert!(prepared.affine_residuals()[0].is_some());
    assert!(prepared.affine_residuals()[1].is_none());
    assert!(prepared.affine_residuals()[2].is_some());
    assert!(prepared.quadratic_residuals()[1].is_some());
    assert!(facts_depend_on_symbol(
        &prepared.constraints()[1].residual,
        SymbolId(1)
    ));
}

/// Extract the linear, mixed and squared terms of 5xy + 2x² − 7y + 11 and evaluate the
/// prepared quadratic at the supplied point.
#[test]
fn problem_analysis_extracts_multivariate_quadratic_residuals() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(2));
    problem.add_variable("y", real(3));
    problem.add_constraint(Constraint::equality(
        "mixed quadratic",
        x.clone() * y.clone() * Expr::int(5) + x.clone().powi(2) * Expr::int(2)
            - y.clone() * Expr::int(7)
            + Expr::int(11),
    ));
    let prepared = problem.analyze();
    let block = SolverBlock::new(&prepared);
    let quadratic = prepared.quadratic_residuals()[0]
        .as_ref()
        .expect("mixed quadratic row should be prepared");

    assert_eq!(prepared.facts().quadratic_form_active_rows, 1);
    assert_eq!(block.facts().quadratic_form_row_count, 1);
    assert_eq!(block.facts().univariate_quadratic_form_row_count, 0);
    assert_eq!(quadratic.constant(), &real(11));
    assert_eq!(quadratic.linear_terms().len(), 1);
    assert_eq!(quadratic.linear_terms()[0].symbol, SymbolId(1));
    assert_eq!(quadratic.linear_terms()[0].coefficient, real(-7));
    assert_eq!(quadratic.quadratic_terms().len(), 2);
    assert_eq!(
        quadratic
            .eval_real(
                problem.variables.as_slice(),
                context_from_problem(&problem).bindings()
            )
            .unwrap(),
        real(28)
    );
}

/// Evaluate (x + y)² − 49 at (3, 4) through the prepared quadratic and verify its candidate
/// certificate.
#[test]
fn candidate_replay_uses_quadratic_residual_forms() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(3));
    problem.add_variable("y", real(4));
    problem.add_constraint(Constraint::equality(
        "quadratic replay block",
        x.clone().powi(2) + x.clone() * y.clone() * Expr::int(2) + y.clone().powi(2)
            - Expr::int(49),
    ));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    assert!(prepared.quadratic_residuals()[0].is_some());
    assert_eq!(
        prepared
            .evaluate_constraint_residual(0, &context)
            .expect("quadratic-form replay should succeed"),
        Real::zero()
    );
    assert!(
        certify_candidate(&prepared, &context).all_satisfied(),
        "candidate certification should use the retained quadratic replay route"
    );
}

/// Build squared-distance and tangent equations from planar coordinates. Exercise the
/// direction inequality with a reversed tangent.
#[test]
fn geometry_domain_builds_exact_distance_and_tangent_residuals() {
    let mut problem = Problem::default();
    let ax = problem.add_variable("ax", real(0));
    let ay = problem.add_variable("ay", real(0));
    let bx = problem.add_variable("bx", real(3));
    let by = problem.add_variable("by", real(4));
    let a = SolverPoint2::new(ax, ay);
    let b = SolverPoint2::new(bx, by);

    problem.add_constraint(squared_distance_equation("3-4-5 distance", a, b, real(25)));
    problem.add_constraint(tangent_parallel_equation("parallel tangent", a, b));
    problem.add_constraint(tangent_nonnegative_dot_constraint(
        "same direction tangent",
        b,
        b,
    ));

    let prepared = problem.analyze();
    assert_eq!(prepared.facts().polynomial_active_rows, 3);
    assert_eq!(prepared.facts().non_polynomial_active_rows, 0);
    assert!(certify_candidate(&prepared, &context_from_problem(&problem)).all_satisfied());

    let mut reversed = Problem::default();
    let cx = reversed.add_variable("cx", real(3));
    let cy = reversed.add_variable("cy", real(4));
    let dx = reversed.add_variable("dx", real(-6));
    let dy = reversed.add_variable("dy", real(-8));
    reversed.add_constraint(tangent_nonnegative_dot_constraint(
        "opposite tangent rejected",
        SolverPoint2::new(cx, cy),
        SolverPoint2::new(dx, dy),
    ));
    assert!(
        certify_candidate(&reversed.analyze(), &context_from_problem(&reversed))
            .has_certified_violation()
    );
}

/// Building the dot inequality records the variables symbolically.
/// Only its unit weight requires a scalar constructor.
#[cfg(feature = "dispatch-trace")]
#[test]
fn geometry_domain_dot_row_defers_scalar_evaluation() {
    use hyperreal::dispatch_trace;
    use hypersolve::VariableId;
    let a = SolverPoint2::new(VariableId(0), VariableId(1));
    let b = SolverPoint2::new(VariableId(2), VariableId(3));
    dispatch_trace::reset();
    let row = dispatch_trace::with_recording(|| tangent_nonnegative_dot_constraint("dot", a, b));
    let counts = dispatch_trace::take();
    assert_eq!(counts.len(), 1);
    let entry = &counts[0];
    assert_eq!(
        (entry.layer, entry.operation, entry.path, entry.count),
        ("real", "constructor", "one", 1)
    );
    assert_eq!(row.name, "dot");
    assert_eq!(row.kind, ConstraintKind::GreaterOrEqual);
    assert_eq!(row.weight, Real::one());
    assert!(row.active);
}

/// Against the positive x tangent, the cross row tests y = 0 and the dot
/// row tests x ≥ 0. Check their independent truth values at the axes and
/// at acute and obtuse angles. Include the degenerate zero vector.
#[test]
fn geometry_domain_tangent_rows_certify_their_individual_residuals() {
    for ((x, y), parallel, forward) in [
        ((1, 0), true, true),
        ((-1, 0), true, false),
        ((0, 1), false, true),
        ((1, 1), false, true),
        ((-1, 1), false, false),
        ((0, 0), true, true),
    ] {
        for (cross, expected) in [(true, parallel), (false, forward)] {
            let mut problem = Problem::default();
            let a = SolverPoint2::new(
                problem.add_variable("ax", real(1)),
                problem.add_variable("ay", real(0)),
            );
            let b = SolverPoint2::new(
                problem.add_variable("bx", real(x)),
                problem.add_variable("by", real(y)),
            );
            problem.add_constraint(if cross {
                tangent_parallel_equation("cross", a, b)
            } else {
                tangent_nonnegative_dot_constraint("dot", a, b)
            });
            let result = certify_candidate(&problem.analyze(), &context_from_problem(&problem));
            assert_eq!(result.all_satisfied(), expected);
            assert_eq!(result.has_certified_violation(), !expected);
        }
    }
}

/// Represent coincidence at (7, −2) by two independently replayable affine coordinate
/// equalities.
#[test]
fn geometry_domain_keeps_point_coincidence_affine_rows_split() {
    let mut problem = Problem::default();
    let ax = problem.add_variable("ax", real(7));
    let ay = problem.add_variable("ay", real(-2));
    let bx = problem.add_variable("bx", real(7));
    let by = problem.add_variable("by", real(-2));

    for constraint in point_coincidence_equations(
        "join endpoint",
        SolverPoint2::new(ax, ay),
        SolverPoint2::new(bx, by),
    ) {
        problem.add_constraint(constraint);
    }

    let prepared = problem.analyze();
    assert_eq!(prepared.facts().affine_active_rows, 2);
    assert_eq!(prepared.affine_residuals().len(), 2);
    assert!(prepared.affine_residuals().iter().all(Option::is_some));
    assert!(certify_candidate(&prepared, &context_from_problem(&problem)).all_satisfied());
}

/// Compare evaluation of 2x − 3y + 11 by its expression tree and prepared affine
/// coefficients, including their exact rational metadata.
#[test]
fn affine_residual_preserves_coefficients_and_exact_product_sum_eval() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(5));
    problem.add_variable("y", real(7));
    problem.add_constraint(Constraint::equality(
        "affine block",
        x.clone() * Expr::int(2) - y.clone() * Expr::int(3) + Expr::int(11),
    ));
    let context = context_from_problem(&problem);
    let prepared = problem.analyze();
    let affine = prepared.affine_residuals()[0]
        .as_ref()
        .expect("affine row should be prepared");

    assert!(prepared.facts().all_active_rows_have_affine_forms());
    assert_eq!(affine.coefficients(), &[real(2), real(-3)]);
    assert_eq!(affine.constant(), &real(11));
    assert_eq!(affine.nonzero_coefficient_count(), 2);
    assert!(affine.coefficient_exact().all_exact_rational);
    assert!(affine.is_exact_rational());

    let prepared_value = affine
        .eval_real(&problem.variables, context.bindings())
        .expect("affine-form evaluation should succeed");
    let ordinary_value = problem.constraints[0]
        .residual
        .eval_real(context.bindings())
        .expect("ordinary expression eval should succeed");

    assert_eq!(prepared_value, ordinary_value);
    assert_eq!(
        prepared.evaluate_residuals(&context).unwrap()[0].value,
        real(0)
    );
}

/// Evaluate a one-column affine form against an empty variable list. Check both dimensions
/// in the typed shape error.
#[test]
fn affine_residual_rejects_stale_model_shape() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(5));
    problem.add_constraint(Constraint::equality("affine block", x + Expr::int(1)));
    let prepared = problem.analyze();
    let affine = prepared.affine_residuals()[0]
        .as_ref()
        .expect("affine row should be prepared");

    let error = affine
        .eval_real(&[], context_from_problem(&problem).bindings())
        .expect_err("a stale affine form must not evaluate against a different model shape");

    match error {
        hypersolve::ExprEvalError::ResidualShapeMismatch {
            expected_coefficients,
            actual_variables,
        } => {
            assert_eq!(expected_coefficients, 1);
            assert_eq!(actual_variables, 0);
        }
        other => panic!("unexpected eval error: {other:?}"),
    }
}

/// Classify literal zero and negative constant rows, an unevaluated constant expression and
/// a variable row. Check the sign evidence available during analysis.
#[test]
fn problem_analysis_classifies_constant_residual_signs_without_evaluation() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("known zero", Expr::zero()));
    problem.add_constraint(Constraint::equality("known negative", Expr::int(-5)));
    problem.add_constraint(Constraint::equality(
        "constant expression tree",
        Expr::int(2) - Expr::int(2),
    ));
    problem.add_constraint(Constraint::equality("variable row", x - Expr::int(1)));

    let prepared = problem.analyze();
    let facts = prepared.facts();

    assert_eq!(facts.active_constraint_count, 4);
    assert_eq!(facts.known_zero_constant_active_rows, 1);
    assert_eq!(facts.known_nonzero_constant_active_rows, 1);
    assert_eq!(facts.unknown_sign_constant_active_rows, 1);
    assert!(facts.has_known_nonzero_constant_residual());

    assert!(prepared.constraints()[0].is_known_zero_constant_row());
    assert_eq!(
        prepared.constraints()[1].residual_constant_sign,
        Some(hyperreal::RealSign::Negative)
    );
    assert!(prepared.constraints()[1].is_known_nonzero_constant_row());
    assert!(prepared.constraints()[2].is_constant_row());
    assert_eq!(prepared.constraints()[2].residual_constant_sign, None);
    assert!(!prepared.constraints()[3].is_constant_row());
    assert_eq!(prepared.constraints()[3].residual_constant_sign, None);
}

/// Partition five active rows into constant zero, contradiction, affine, polynomial and
/// nonpolynomial cases and verify the block counts.
#[test]
fn solver_block_analysis_partitions_direct_affine_and_nonlinear_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(1));
    problem.add_variable("y", real(2));
    problem.add_constraint(Constraint::equality("zero", Expr::zero()));
    problem.add_constraint(Constraint::equality("contradiction", Expr::int(1)));
    problem.add_constraint(Constraint::equality("affine", x.clone() + Expr::int(3)));
    problem.add_constraint(Constraint::equality("quadratic", x.clone() * y.clone()));
    problem.add_constraint(Constraint {
        name: "trig".to_string(),
        kind: ConstraintKind::Equality,
        residual: x.sin(),
        weight: Real::one(),
        active: true,
    });

    let prepared = problem.analyze();
    let block = SolverBlock::new(&prepared);
    let facts = block.facts();

    assert_eq!(facts.row_count, 5);
    assert_eq!(facts.active_row_count, 5);
    assert_eq!(facts.constant_row_count, 2);
    assert_eq!(facts.constant_contradiction_count, 1);
    assert_eq!(facts.affine_form_row_count, 1);
    assert_eq!(facts.polynomial_nonlinear_row_count, 1);
    assert_eq!(facts.univariate_quadratic_form_row_count, 0);
    assert_eq!(facts.non_polynomial_row_count, 1);
    assert_eq!(facts.nonlinear_proposal_row_count, 2);
    assert!(facts.has_exact_constant_contradiction());
    assert!(!facts.all_active_rows_affine_or_constant());

    assert_eq!(
        block.rows()[0].kind,
        SolverBlockRowKind::ConstantCertifiedZero
    );
    assert_eq!(
        block.rows()[1].kind,
        SolverBlockRowKind::ConstantCertifiedContradiction
    );
    assert_eq!(block.rows()[2].kind, SolverBlockRowKind::AffineForm);
    assert_eq!(block.rows()[3].kind, SolverBlockRowKind::Polynomial);
    assert_eq!(block.rows()[4].kind, SolverBlockRowKind::NonPolynomial);
}

/// Extract univariate quadratic coefficients from products and powers while keeping a
/// two-variable cross term outside that specialization.
#[test]
fn problem_analysis_extracts_univariate_quadratic_residuals() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(3));
    problem.add_variable("y", real(5));
    problem.add_constraint(Constraint::equality(
        "univariate quadratic",
        x.clone() * x.clone() * Expr::int(2) - x.clone() * Expr::int(7) + Expr::int(4),
    ));
    problem.add_constraint(Constraint::equality("cross term", x.clone() * y));
    problem.add_constraint(Constraint::equality(
        "prepared from pow",
        x.clone().powi(2) - Expr::int(9),
    ));

    let prepared = problem.analyze();
    let block = SolverBlock::new(&prepared);
    let first = prepared.univariate_quadratic_residuals()[0]
        .as_ref()
        .expect("univariate quadratic row should be prepared");
    let third = prepared.univariate_quadratic_residuals()[2]
        .as_ref()
        .expect("powi(2) row should be prepared");

    assert_eq!(prepared.facts().polynomial_active_rows, 3);
    assert_eq!(prepared.facts().univariate_quadratic_form_active_rows, 2);
    assert_eq!(block.facts().univariate_quadratic_form_row_count, 2);
    assert_eq!(first.symbol(), SymbolId(0));
    assert_eq!(first.quadratic(), &real(2));
    assert_eq!(first.linear(), &real(-7));
    assert_eq!(first.constant(), &real(4));
    assert_eq!(
        first
            .eval_real(
                problem.variables.as_slice(),
                context_from_problem(&problem).bindings()
            )
            .unwrap(),
        real(1)
    );
    assert!(prepared.univariate_quadratic_residuals()[1].is_none());
    assert_eq!(
        third
            .eval_real(
                problem.variables.as_slice(),
                context_from_problem(&problem).bindings()
            )
            .unwrap(),
        Real::zero()
    );
}

/// Check a simple root at x = 2 and an alpha certificate of 1/100 for x² − 24 at x = 5.
#[test]
fn univariate_quadratic_alpha_certifies_exact_simple_root_and_nearby_basin() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut exact_root = Problem::default();
    exact_root.add_variable("x", real(2));
    exact_root.add_constraint(Constraint::equality(
        "simple root",
        x.clone().powi(2) - Expr::int(4),
    ));
    let exact_report = certify_univariate_quadratic_alpha(
        &exact_root.analyze(),
        &context_from_problem(&exact_root),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert_eq!(exact_report.rows().len(), 1);
    assert_eq!(
        exact_report.rows()[0].status,
        hypersolve::UnivariateQuadraticAlphaStatus::ExactSimpleRoot
    );
    assert!(exact_report.all_examined_rows_certified());

    let mut near = Problem::default();
    near.add_variable("x", real(5));
    near.add_constraint(Constraint::equality(
        "near root",
        x.clone().powi(2) - Expr::int(24),
    ));
    let near_report = certify_univariate_quadratic_alpha(
        &near.analyze(),
        &context_from_problem(&near),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert_eq!(
        near_report.rows()[0].status,
        hypersolve::UnivariateQuadraticAlphaStatus::Threshold {
            scaled_order: Ok(std::cmp::Ordering::Less),
            residual_request: None,
            derivative_request: None
        }
    );
    assert_eq!(near_report.rows()[0].alpha_numerator, Some(real(1)));
    assert_eq!(near_report.rows()[0].alpha_denominator, Some(real(100)));
    assert!(near_report.all_examined_rows_certified());
}

/// Exercise a multiple root and a candidate outside the alpha bound. Neither supplies the
/// simple-root certificate.
#[test]
fn univariate_quadratic_alpha_reports_multiple_root_and_failed_bound() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut multiple = Problem::default();
    multiple.add_variable("x", real(0));
    multiple.add_constraint(Constraint::equality("multiple root", x.clone().powi(2)));
    let multiple_report = certify_univariate_quadratic_alpha(
        &multiple.analyze(),
        &context_from_problem(&multiple),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    assert_eq!(
        multiple_report.rows()[0].status,
        hypersolve::UnivariateQuadraticAlphaStatus::ExactMultipleRoot
    );
    assert!(!multiple_report.all_examined_rows_certified());

    let mut far = Problem::default();
    far.add_variable("x", real(1));
    far.add_constraint(Constraint::equality(
        "far from roots",
        x.clone().powi(2) - Expr::int(100),
    ));
    let far_report = certify_univariate_quadratic_alpha(
        &far.analyze(),
        &context_from_problem(&far),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    assert_eq!(
        far_report.rows()[0].status,
        hypersolve::UnivariateQuadraticAlphaStatus::Threshold {
            scaled_order: Ok(std::cmp::Ordering::Greater),
            residual_request: None,
            derivative_request: None
        }
    );
}

/// Check a certified one-variable Krawczyk image and zero step at the root, a singular
/// derivative and an image bound exceeding the box radius.
#[test]
fn univariate_quadratic_krawczyk_certifies_unique_root_and_reports_failures() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(2));
    problem.add_constraint(Constraint::equality(
        "quadratic root",
        x.clone().powi(2) - Expr::int(4),
    ));

    let report = certify_univariate_quadratic_krawczyk_box(
        &problem.analyze(),
        &context_from_problem(&problem),
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert_eq!(report.rows().len(), 1);
    assert_eq!(report.certified_rows(), 1);
    assert_eq!(
        report.rows()[0].status,
        hypersolve::QuadraticKrawczykStatus::CertifiedUniqueRoot
    );
    assert_eq!(report.rows()[0].step, Some(Real::zero()));
    assert_eq!(
        report.rows()[0].remainder_radius,
        Some(Real::new(Rational::fraction(1, 2).unwrap()))
    );
    assert!(report.all_examined_rows_certified());

    let mut singular = Problem::default();
    singular.add_variable("x", real(0));
    singular.add_constraint(Constraint::equality("singular center", x.clone().powi(2)));
    let singular_report = certify_univariate_quadratic_krawczyk_box(
        &singular.analyze(),
        &context_from_problem(&singular),
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    assert_eq!(
        singular_report.rows()[0].status,
        hypersolve::QuadraticKrawczykStatus::ZeroDerivative
    );

    let mut far = Problem::default();
    far.add_variable("x", real(5));
    far.add_constraint(Constraint::equality(
        "far center",
        x.clone().powi(2) - Expr::int(4),
    ));
    let far_report = certify_univariate_quadratic_krawczyk_box(
        &far.analyze(),
        &context_from_problem(&far),
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    assert_eq!(
        far_report.rows()[0].status,
        hypersolve::QuadraticKrawczykStatus::ImageBoundExceedsRadius
    );
}

/// Certify a coupled quadratic system around (1, 2) with radius one tenth and again with
/// zero radii. Check the singular-pivot diagnostic on a separate system.
#[test]
fn multivariate_quadratic_krawczyk_certifies_coupled_square_system() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(1));
    problem.add_variable("y", real(2));
    problem.add_constraint(Constraint::equality(
        "x squared plus y minus three",
        x.clone().powi(2) + y.clone() - Expr::int(3),
    ));
    problem.add_constraint(Constraint::equality(
        "x plus y squared minus five",
        x.clone() + y.clone().powi(2) - Expr::int(5),
    ));

    let report = certify_multivariate_quadratic_krawczyk_box(
        &problem.analyze(),
        &context_from_problem(&problem),
        &[
            VariableBall {
                symbol: SymbolId(0),
                radius: Real::new(Rational::fraction(1, 10).unwrap()),
            },
            VariableBall {
                symbol: SymbolId(1),
                radius: Real::new(Rational::fraction(1, 10).unwrap()),
            },
        ],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status(),
        MultivariateQuadraticKrawczykStatus::CertifiedUniqueRoot
    );
    assert!(report.certified_unique_root());
    assert_eq!(report.variable_count(), 2);
    assert_eq!(report.assembled_row_count(), 2);
    assert_eq!(report.residuals().len(), 2);
    assert_eq!(report.variables().len(), 2);
    assert!(report.variables().iter().all(|variable| {
        variable.step == Real::zero()
            && real_order(&variable.image_radius, &variable.radius).is_le()
            && real_order(&variable.contraction_bound, &Real::from(1)).is_lt()
    }));

    let tiny_box = certify_multivariate_quadratic_krawczyk_box(
        &problem.analyze(),
        &context_from_problem(&problem),
        &[
            VariableBall {
                symbol: SymbolId(0),
                radius: real(0),
            },
            VariableBall {
                symbol: SymbolId(1),
                radius: real(0),
            },
        ],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        tiny_box.status(),
        MultivariateQuadraticKrawczykStatus::CertifiedUniqueRoot
    );

    let mut singular = Problem::default();
    singular.add_variable("x", real(0));
    singular.add_variable("y", real(0));
    singular.add_constraint(Constraint::equality("x squared", x.clone().powi(2)));
    singular.add_constraint(Constraint::equality("y squared", y.clone().powi(2)));
    let singular_report = certify_multivariate_quadratic_krawczyk_box(
        &singular.analyze(),
        &context_from_problem(&singular),
        &[
            VariableBall {
                symbol: SymbolId(0),
                radius: real(1),
            },
            VariableBall {
                symbol: SymbolId(1),
                radius: real(1),
            },
        ],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        singular_report.status(),
        MultivariateQuadraticKrawczykStatus::SystemError(
            hypersolve::KrawczykSystemError::Singular { pivot: 0 }
        )
    );
}

/// Recover roots three and two, one double root and a row with no real roots from three
/// quadratic equalities.
#[test]
fn direct_quadratic_solver_returns_exact_root_candidates() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "two roots",
        x.clone().powi(2) - Expr::int(5) * x.clone() + Expr::int(6),
    ));
    problem.add_constraint(Constraint::equality(
        "double root",
        x.clone().powi(2) - Expr::int(4) * x.clone() + Expr::int(4),
    ));
    problem.add_constraint(Constraint::equality(
        "no real roots",
        x.clone().powi(2) + Expr::int(1),
    ));

    let prepared = problem.analyze();
    let solutions = solve_direct_univariate_quadratic_equalities(&prepared).unwrap();

    assert_eq!(solutions.len(), 3);
    assert_eq!(solutions[0].symbol, SymbolId(0));
    assert_eq!(solutions[0].roots, vec![real(3), real(2)]);
    assert_eq!(solutions[1].roots, vec![real(2)]);
    assert!(solutions[2].roots.is_empty());
}

/// Replay both candidates of a quadratic against an additional equality. Only the root at
/// two satisfies the complete problem.
#[test]
fn direct_quadratic_root_candidates_replay_full_problem_exactly() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "two roots",
        x.clone().powi(2) - Expr::int(5) * x.clone() + Expr::int(6),
    ));
    problem.add_constraint(Constraint::equality("select root two", x - Expr::int(2)));
    let prepared = problem.analyze();
    let base = context_from_problem(&problem);

    let reports = certify_direct_univariate_quadratic_roots(&prepared, &base).unwrap();

    assert_eq!(reports.len(), 2);
    assert_eq!(reports[0].constraint_index, 0);
    assert_eq!(reports[0].symbol, SymbolId(0));
    assert_eq!(reports[0].root, Some(real(3)));
    assert_eq!(reports[1].root, Some(real(2)));
    let rejected = reports[0]
        .certification
        .as_ref()
        .expect("root candidate should replay");
    assert!(rejected.has_certified_violation());
    assert_eq!(
        reports[0].status,
        hypersolve::DirectQuadraticCandidateStatus::ReplayRejected
    );
    assert_eq!(
        reports[1].status,
        hypersolve::DirectQuadraticCandidateStatus::ReplayCertified
    );
    assert!(reports[1].certification.as_ref().unwrap().all_satisfied());
}

/// Enumerate branches across supported, unsupported and rootless rows. Keep replay rejection
/// separate from absence of a real root.
#[test]
fn exact_quadratic_branch_enumeration_reports_rejected_empty_and_unsupported_branches() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "two branches",
        x.clone().powi(2) - Expr::int(1),
    ));
    problem.add_constraint(Constraint::equality(
        "select positive branch",
        x.clone() - Expr::int(1),
    ));
    problem.add_constraint(Constraint::equality(
        "empty branch",
        y.clone().powi(2) + Expr::int(1),
    ));
    problem.add_constraint(Constraint::equality(
        "unsupported affine row",
        y - Expr::int(2),
    ));
    let prepared = problem.analyze();
    let report =
        enumerate_direct_univariate_quadratic_branches(&prepared, &context_from_problem(&problem));

    assert_eq!(report.certified_branches, 0);
    assert_eq!(report.rejected_branches, 2);
    assert_eq!(report.no_real_root_rows, 1);
    assert_eq!(report.unsupported_rows, 2);
    assert!(!report.has_certified_branch());
    assert_eq!(report.branches[0].status, ExactBranchStatus::ReplayRejected);
    assert_eq!(report.branches[0].root, Some(real(1)));
    assert!(
        report.branches[0]
            .certification
            .as_ref()
            .unwrap()
            .has_certified_violation()
    );
    assert_eq!(report.branches[1].status, ExactBranchStatus::ReplayRejected);
    assert_eq!(report.branches[1].root, Some(real(-1)));
    assert_eq!(report.branches[2].status, ExactBranchStatus::UnsupportedRow);
    assert_eq!(report.branches[3].status, ExactBranchStatus::NoRealRoots);
    assert_eq!(report.branches[4].status, ExactBranchStatus::UnsupportedRow);
}

/// Require one certified branch with root index zero for the repeated root at two.
#[test]
fn exact_quadratic_branch_enumeration_keeps_double_roots_as_one_branch() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(7));
    problem.add_constraint(Constraint::equality(
        "double branch",
        x.clone().powi(2) - Expr::int(4) * x + Expr::int(4),
    ));
    let prepared = problem.analyze();
    let report =
        enumerate_direct_univariate_quadratic_branches(&prepared, &context_from_problem(&problem));

    assert_eq!(report.branches.len(), 1);
    assert_eq!(report.certified_branches, 1);
    assert_eq!(report.rejected_branches, 0);
    assert_eq!(report.branches[0].root, Some(real(2)));
    assert_eq!(report.branches[0].root_index, Some(0));
    assert_eq!(
        report.branches[0].status,
        ExactBranchStatus::ReplayCertified
    );
}

/// Check Sturm isolation and multiplicity for square-free and repeated roots, a polynomial
/// with no real roots and an unsupported input.
#[test]
fn root_isolation_sturm_reports_distinct_repeated_and_unsupported_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "three integer roots",
        x.clone().powi(3) - Expr::int(6) * x.clone().powi(2) + Expr::int(11) * x.clone()
            - Expr::int(6),
    ));
    problem.add_constraint(Constraint::equality(
        "repeated root package",
        (x.clone() - Expr::int(2)).powi(2) * (x.clone() + Expr::int(1)),
    ));
    problem.add_constraint(Constraint::equality(
        "no real roots",
        x.clone().powi(2) + Expr::int(1),
    ));
    problem.add_constraint(Constraint::equality("multivariate unsupported", x * y));

    let reports = isolate_univariate_polynomial_roots(
        &problem.analyze(),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(reports.len(), 4);
    assert_eq!(reports[0].status, RootIsolationStatus::Isolated);
    assert_eq!(reports[0].symbol, Some(SymbolId(0)));
    assert_eq!(reports[0].degree, Some(3));
    assert_eq!(
        reports[0].multiplicity,
        Some(RootMultiplicityStatus::SquareFree)
    );
    assert_eq!(reports[0].intervals.len(), 3);
    assert!(
        reports[0]
            .intervals
            .iter()
            .all(|interval| interval.distinct_root_count == 1)
    );

    assert_eq!(reports[1].status, RootIsolationStatus::MultipleRoot);
    assert_eq!(
        reports[1].multiplicity,
        Some(RootMultiplicityStatus::RepeatedRootsDetected { gcd_degree: 1 })
    );
    assert_eq!(reports[1].intervals.len(), 2);

    assert_eq!(reports[2].status, RootIsolationStatus::NoRealRoots);
    assert!(reports[2].intervals.is_empty());

    assert_eq!(
        reports[3].status,
        RootIsolationStatus::UnsupportedCoefficient
    );
    assert!(reports[3].message.is_some());
}

/// Isolate the sparse quartic and its unit translation. Each must have degree four,
/// square-free multiplicity and two single-root intervals.
#[test]
fn sparse_quartic_and_its_translation_isolate_two_distinct_real_roots() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "sparse quartic with zero linear coefficient",
        Expr::int(544) * x.clone().powi(4) - Expr::int(224) * x.clone().powi(3)
            + Expr::int(80) * x.clone().powi(2)
            - Expr::int(62),
    ));
    problem.add_constraint(Constraint::equality(
        "unit-translated dense quartic",
        Expr::int(544) * x.clone().powi(4)
            + Expr::int(1952) * x.clone().powi(3)
            + Expr::int(2672) * x.clone().powi(2)
            + Expr::int(1664) * x
            + Expr::int(338),
    ));

    let reports = isolate_univariate_polynomial_roots(
        &problem.analyze(),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(reports.len(), 2);
    for report in reports {
        assert_eq!(report.status, RootIsolationStatus::Isolated);
        assert_eq!(report.degree, Some(4));
        assert_eq!(
            report.multiplicity,
            Some(RootMultiplicityStatus::SquareFree)
        );
        assert_eq!(report.intervals.len(), 2);
        assert!(
            report
                .intervals
                .iter()
                .all(|interval| interval.distinct_root_count == 1)
        );
    }
}

/// At x = 2, certify x − 2 = 0 and diagnose the violation of x − 3 = 0.
#[test]
fn candidate_certification_replays_affine_rows_exactly() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(2));
    problem.add_constraint(Constraint::equality(
        "x minus two",
        x.clone() - Expr::int(2),
    ));
    problem.add_constraint(Constraint::equality("x minus three", x - Expr::int(3)));

    let prepared = problem.analyze();
    let report = certify_candidate(&prepared, &context_from_problem(&problem));

    assert_eq!(report.rows.len(), 2);
    assert_eq!(report.certified_satisfied_rows, 1);
    assert_eq!(report.certified_violation_rows, 1);
    assert!(!report.all_satisfied());
    assert!(report.has_certified_violation());
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    assert!(matches!(
        report.rows[1].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// At x = 2, distinguish satisfaction of x ≤ 3 from violation of x ≥ 5 after inequality
/// normalization.
#[test]
fn candidate_certification_handles_inequality_active_sets_exactly() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(2));
    problem.add_constraint(Constraint {
        name: "x <= 3".to_string(),
        kind: ConstraintKind::LessOrEqual,
        residual: x.clone() - Expr::int(3),
        weight: Real::one(),
        active: true,
    });
    problem.add_constraint(Constraint {
        name: "x >= 5".to_string(),
        kind: ConstraintKind::GreaterOrEqual,
        residual: x - Expr::int(5),
        weight: Real::one(),
        active: true,
    });

    let prepared = problem.analyze();
    let report = certify_candidate_with_config(
        &prepared,
        &context_from_problem(&problem),
        CandidateCertificationConfig {
            min_precision: -128,
        },
    );

    assert_eq!(report.certified_satisfied_rows, 1);
    assert_eq!(report.certified_violation_rows, 1);
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        report.rows[1].status,
        CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
}

/// Refine the sign of 103993/33102 − π. Certification retains the negative
/// difference while the satisfied upper bound contributes zero proposal error.
#[test]
fn candidate_certification_refines_nonstructural_satisfied_inequality_signs() {
    let unresolved_negative = Real::new(Rational::fraction(103_993, 33_102).unwrap()) - Real::pi();
    assert_eq!(unresolved_negative.structural_facts().sign, None);

    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", unresolved_negative.clone());
    problem.add_constraint(Constraint {
        name: "103993/33102 <= pi".to_owned(),
        kind: ConstraintKind::LessOrEqual,
        residual: x,
        weight: Real::one(),
        active: true,
    });

    let prepared = problem.analyze();
    let context = context_from_problem(&problem);
    let report = certify_candidate(&prepared, &context);

    let row = &report.rows[0];
    assert_eq!(row.name.as_ref(), "103993/33102 <= pi");
    assert_eq!(row.signed_residual.as_ref(), Some(&unresolved_negative));
    assert!(matches!(
        unresolved_negative.certified_sign_until(-128),
        hyperreal::CertifiedRealSign::Known {
            sign: hyperreal::RealSign::Negative,
            ..
        }
    ));
    assert!(report.all_satisfied());
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::CertifiedSatisfiedInequality { .. }
    ));
    assert!(matches!(
        prepared.evaluate_residuals(&context).unwrap()[0]
            .value
            .certified_sign_until(-128),
        hyperreal::CertifiedRealSign::Known {
            sign: hyperreal::RealSign::Zero,
            ..
        }
    ));
}

/// Give x − 7 at x = 10 a residual radius of one. The ball stays positive and proves the
/// equality violated.
#[test]
fn residual_ball_certification_uses_hyperlimit_filter_boundary() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(10));
    problem.add_constraint(Constraint::equality("x minus seven", x - Expr::int(7)));

    let prepared = problem.analyze();
    let context = context_from_problem(&problem);
    let report = certify_candidate_with_residual_balls(
        &prepared,
        &context,
        &[CandidateResidualBall {
            active_row: 0,
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert_eq!(report.certified_violation_rows, 1);
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::BallSign {
            sign: hyperreal::RealSign::Positive,
            ..
        }
    ));
}

/// For x ≤ 0 at x = −10, require a negative residual ball of radius one to certify the
/// inequality.
#[test]
fn negative_residual_ball_certifies_inequality_satisfaction() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(-10));
    problem.add_constraint(Constraint {
        name: "x <= 0".to_owned(),
        kind: ConstraintKind::LessOrEqual,
        residual: x,
        weight: Real::one(),
        active: true,
    });

    let prepared = problem.analyze();
    let report = certify_candidate_with_residual_balls(
        &prepared,
        &context_from_problem(&problem),
        &[CandidateResidualBall {
            active_row: 0,
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert!(report.all_satisfied());
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::BallSign {
            sign: hyperreal::RealSign::Negative,
            satisfied: true,
            ..
        }
    ));
}

/// Exercise a trigonometric zero with a singleton residual ball. Its terminal result retains
/// approximate certainty.
#[test]
fn residual_ball_certification_preserves_approximate_policy_certainty() {
    let angle = Real::one();
    let sine = angle.clone().sin();
    let cosine = angle.cos();
    let undecidable = &sine * &sine + &cosine * &cosine - Real::one();
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "transcendental Pythagorean zero",
        Expr::real(undecidable),
    ));

    let report = certify_candidate_with_residual_balls(
        &problem.analyze(),
        &context_from_problem(&problem),
        &[CandidateResidualBall {
            active_row: 0,
            radius: Real::zero(),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::BallSign {
            sign: hyperreal::RealSign::Zero,
            certainty: hyperlimit::Certainty::Approximate,
            satisfied: true,
        }
    ));
}

/// Supply a negative residual radius and require the typed input error.
#[test]
fn residual_ball_certification_rejects_negative_radius() {
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("zero", Expr::zero()));

    let prepared = problem.analyze();
    let context = context_from_problem(&problem);
    let report = certify_candidate_with_residual_balls(
        &prepared,
        &context,
        &[CandidateResidualBall {
            active_row: 0,
            radius: real(-1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::InvalidBallRadius
    ));
    assert_eq!(report.replay_failure_rows, 1);
}

/// Propagate a variable radius through x − 7 at x = 10. Check that the resulting ball proves
/// a violation.
#[test]
fn affine_interval_candidate_certifies_box_away_from_zero() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(10));
    problem.add_constraint(Constraint::equality("x minus seven", x - Expr::int(7)));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let report = certify_affine_interval_candidate(
        &prepared,
        &context,
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect("affine interval certification should be valid");

    assert_eq!(report.certified_violation_rows, 1);
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::BallSign {
            sign: hyperreal::RealSign::Positive,
            ..
        }
    ));
}

/// Reject a negative radius attached to the bound affine variable and identify its symbol.
#[test]
fn affine_interval_candidate_rejects_negative_variable_radius() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(10));
    problem.add_constraint(Constraint::equality("x minus seven", x - Expr::int(7)));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let error = certify_affine_interval_candidate(
        &prepared,
        &context,
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(-1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect_err("negative variable radius must be rejected");

    assert_eq!(
        error,
        hypersolve::IntervalBoxError::NegativeVariableRadius {
            symbol: SymbolId(0)
        }
    );
}

/// Reject a provably negative affine radius whose sign requires refinement.
#[test]
fn affine_interval_candidate_refines_nonstructural_radius_sign() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("x", x));
    let unresolved_negative = Real::new(Rational::fraction(103_993, 33_102).unwrap()) - Real::pi();
    assert_eq!(unresolved_negative.structural_facts().sign, None);

    let error = certify_affine_interval_candidate(
        &problem.analyze(),
        &context_from_problem(&problem),
        &[VariableBall {
            symbol: SymbolId(0),
            radius: unresolved_negative,
        }],
        hyperlimit::PredicatePolicy::STRICT,
    )
    .expect_err("a refined negative radius must be rejected");

    assert_eq!(
        error,
        hypersolve::IntervalBoxError::NegativeVariableRadius {
            symbol: SymbolId(0)
        }
    );
}

/// Verify the affine Krawczyk corrections from (2, 2) to (3, 2) for the sum and difference
/// equations.
#[test]
fn affine_krawczyk_box_certifies_unique_root_inside_exact_box() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(2));
    problem.add_variable("y", real(2));
    problem.add_constraint(Constraint::equality(
        "x plus y minus five",
        x.clone() + y.clone() - Expr::int(5),
    ));
    problem.add_constraint(Constraint::equality(
        "x minus y minus one",
        x - y - Expr::int(1),
    ));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let report = certify_affine_krawczyk_box(
        &prepared,
        &context,
        &[
            VariableBall {
                symbol: SymbolId(0),
                radius: real(1),
            },
            VariableBall {
                symbol: SymbolId(1),
                radius: Real::zero(),
            },
        ],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(
        report.status(),
        hypersolve::AffineKrawczykStatus::CertifiedUniqueRoot
    );
    assert_eq!(report.variable_count(), 2);
    assert_eq!(report.assembled_row_count(), 2);
    assert_eq!(report.steps()[0].step, real(1));
    assert_eq!(report.steps()[0].certified_root, real(3));
    assert_eq!(report.steps()[1].step, Real::zero());
    assert_eq!(report.steps()[1].certified_root, real(2));
}

/// Separate an excluded root of a nonsingular system from the singular pivot of a system
/// with duplicate rows.
#[test]
fn affine_krawczyk_box_reports_outside_and_singular_cases() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut outside = Problem::default();
    outside.add_variable("x", real(2));
    outside.add_variable("y", real(2));
    outside.add_constraint(Constraint::equality(
        "x plus y minus five",
        x.clone() + y.clone() - Expr::int(5),
    ));
    outside.add_constraint(Constraint::equality(
        "x minus y minus one",
        x.clone() - y.clone() - Expr::int(1),
    ));
    let outside_report = certify_affine_krawczyk_box(
        &outside.analyze(),
        &context_from_problem(&outside),
        &[
            VariableBall {
                symbol: SymbolId(0),
                radius: Real::zero(),
            },
            VariableBall {
                symbol: SymbolId(1),
                radius: Real::zero(),
            },
        ],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        outside_report.status(),
        hypersolve::AffineKrawczykStatus::RootOutsideBox {
            symbol: SymbolId(0)
        }
    );

    let mut singular = Problem::default();
    singular.add_variable("x", real(0));
    singular.add_variable("y", real(0));
    singular.add_constraint(Constraint::equality("x plus y", x.clone() + y.clone()));
    singular.add_constraint(Constraint::equality("duplicate x plus y", x + y));
    let singular_report = certify_affine_krawczyk_box(
        &singular.analyze(),
        &context_from_problem(&singular),
        &[
            VariableBall {
                symbol: SymbolId(0),
                radius: real(1),
            },
            VariableBall {
                symbol: SymbolId(1),
                radius: real(1),
            },
        ],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );
    assert_eq!(
        singular_report.status(),
        hypersolve::AffineKrawczykStatus::SystemError(hypersolve::KrawczykSystemError::Singular {
            pivot: 1
        })
    );
}

/// Bound x² − 100 on a unit-radius interval around zero and certify its strictly negative
/// residual.
#[test]
fn quadratic_interval_candidate_certifies_taylor_ball_away_from_zero() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "unit quadratic below zero",
        (x.clone() * x) - Expr::int(100),
    ));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let report = certify_quadratic_interval_candidate(
        &prepared,
        &context,
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect("quadratic interval certification should be valid");

    assert_eq!(report.certified_violation_rows, 1);
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::BallSign {
            sign: hyperreal::RealSign::Negative,
            ..
        }
    ));
}

/// Evaluate a quadratic at its exact root with zero variable radius and certify equality on
/// that singleton.
#[test]
fn quadratic_interval_candidate_certifies_zero_radius_root() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(3));
    problem.add_constraint(Constraint::equality(
        "quadratic root",
        (x.clone() * x) - Expr::int(9),
    ));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let report = certify_quadratic_interval_candidate(
        &prepared,
        &context,
        &[VariableBall {
            symbol: SymbolId(0),
            radius: Real::zero(),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect("zero-radius quadratic interval certification should be valid");

    assert_eq!(report.certified_satisfied_rows, 1);
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::BallSign {
            sign: hyperreal::RealSign::Zero,
            ..
        }
    ));
}

/// Enclose xy − 50 with both coordinates in [9, 11]. The product is at
/// least 81, so the whole box violates the equality.
#[test]
fn multivariate_quadratic_interval_candidate_certifies_cross_term_ball() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(10));
    problem.add_variable("y", real(10));
    problem.add_constraint(Constraint::equality(
        "cross term positive",
        x.clone() * y.clone() - Expr::int(50),
    ));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let report = certify_multivariate_quadratic_interval_candidate(
        &prepared,
        &context,
        &[
            VariableBall {
                symbol: SymbolId(0),
                radius: real(1),
            },
            VariableBall {
                symbol: SymbolId(1),
                radius: real(1),
            },
        ],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect("multivariate quadratic interval certification should be valid");

    assert_eq!(report.rows[0].signed_residual, Some(real(50)));
    assert_eq!(report.certified_violation_rows, 1);
    assert!(matches!(
        report.rows[0].status,
        CertifiedCandidateStatus::BallSign {
            sign: hyperreal::RealSign::Positive,
            ..
        }
    ));
}

/// Attempt a cross-term enclosure without both coordinate bindings. Check the reported
/// missing symbol.
#[test]
fn multivariate_quadratic_interval_candidate_rejects_missing_binding() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(10));
    problem.add_variable("y", real(10));
    problem.add_constraint(Constraint::equality("cross term", x * y));
    let prepared = problem.analyze();
    let mut context = hypersolve::EvaluationContext::default();
    context.bind(SymbolId(0), real(10));

    let error = certify_multivariate_quadratic_interval_candidate(
        &prepared,
        &context,
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect_err("cross-term interval certification needs both candidate centers");

    assert_eq!(
        error,
        hypersolve::IntervalBoxError::UnboundCandidateSymbol {
            symbol: SymbolId(1)
        }
    );
}

/// Distinguish a negative variable radius from an unbound candidate when enclosing a
/// univariate quadratic.
#[test]
fn quadratic_interval_candidate_rejects_invalid_inputs() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(3));
    problem.add_constraint(Constraint::equality(
        "quadratic root",
        (x.clone() * x) - Expr::int(9),
    ));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let negative_radius = certify_quadratic_interval_candidate(
        &prepared,
        &context,
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(-1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect_err("negative variable radius must be rejected");
    assert_eq!(
        negative_radius,
        hypersolve::IntervalBoxError::NegativeVariableRadius {
            symbol: SymbolId(0)
        }
    );

    let missing_binding = certify_quadratic_interval_candidate(
        &prepared,
        &hypersolve::EvaluationContext::default(),
        &[VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .expect_err("quadratic interval certification needs the candidate center");
    assert_eq!(
        missing_binding,
        hypersolve::IntervalBoxError::UnboundCandidateSymbol {
            symbol: SymbolId(0)
        }
    );
}

/// Solve 2x − 10 directly beside a coupled x + y row. The assignment retains its source row
/// and symbol.
#[test]
fn direct_affine_solver_isolates_one_variable_exactly() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "2x - 10",
        x.clone() * Expr::int(2) - Expr::int(10),
    ));
    problem.add_constraint(Constraint::equality("coupled", x + y));

    let prepared = problem.analyze();
    let solutions = solve_direct_affine_equalities(&prepared).unwrap();

    assert_eq!(solutions.len(), 1);
    assert_eq!(solutions[0].constraint_index, 0);
    assert_eq!(solutions[0].symbol, SymbolId(0));
    assert_eq!(solutions[0].value, real(5));
}

/// Inspect the retained affine box, certification payload and violation status, then
/// exercise the invalid-radius report.
#[test]
fn interval_box_report_retains_payload_and_status() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(10));
    problem.add_constraint(Constraint::equality("x minus seven", x - Expr::int(7)));
    let prepared = problem.analyze();
    let context = context_from_problem(&problem);

    let report = certify_interval_box_candidate(
        &prepared,
        &context,
        vec![VariableBall {
            symbol: SymbolId(0),
            radius: real(1),
        }],
        IntervalBoxCertificationPackage::Affine,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );

    assert_eq!(report.status(), IntervalBoxCertificationStatus::Violation);
    assert_eq!(report.variable_balls().len(), 1);
    assert!(report.certification().unwrap().has_certified_violation());

    let invalid = certify_interval_box_candidate(
        &prepared,
        &context,
        vec![VariableBall {
            symbol: SymbolId(0),
            radius: real(-1),
        }],
        IntervalBoxCertificationPackage::Affine,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    );
    let error = hypersolve::IntervalBoxError::NegativeVariableRadius {
        symbol: SymbolId(0),
    };
    assert_eq!(
        invalid.status(),
        IntervalBoxCertificationStatus::Failed(error)
    );
    assert!(invalid.certification().is_none());
    assert!(error.to_string().contains("negative variable radius"));
}

/// Solve a two-row integer system for (2, 1) and replay the assignments. Check shape
/// mismatch and singular pivot on separate systems.
#[test]
fn direct_affine_system_solves_square_rows_and_replays_exactly() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "2x plus y minus five",
        x.clone() * Expr::int(2) + y.clone() - Expr::int(5),
    ));
    problem.add_constraint(Constraint::equality(
        "x minus y minus one",
        x - y - Expr::int(1),
    ));

    let report = solve_direct_affine_system(&problem.analyze());

    assert_eq!(report.status, DirectAffineSystemStatus::Solved);
    assert!(report.solved());
    assert_eq!(report.variable_count, 2);
    assert_eq!(report.equality_rows, 2);
    assert_eq!(report.constraint_indices, vec![0, 1]);
    assert_eq!(report.assignments.len(), 2);
    assert_eq!(report.assignments[0].symbol, SymbolId(0));
    assert_eq!(report.assignments[0].value, real(2));
    assert_eq!(report.assignments[1].symbol, SymbolId(1));
    assert_eq!(report.assignments[1].value, real(1));

    let mut candidate = context_from_problem(&problem);
    for assignment in &report.assignments {
        candidate.bind(assignment.symbol, assignment.value.clone());
    }
    let certification = certify_candidate(&problem.analyze(), &candidate);
    assert!(certification.all_satisfied());

    let mut underdetermined = Problem::default();
    underdetermined.add_variable("x", real(0));
    underdetermined.add_variable("y", real(0));
    underdetermined.add_constraint(Constraint::equality(
        "only one row",
        Expr::symbol(SymbolId(0), "x") - Expr::int(2),
    ));
    let shape = solve_direct_affine_system(&underdetermined.analyze());
    assert_eq!(
        shape.status,
        DirectAffineSystemStatus::ShapeMismatch {
            variables: 2,
            equality_rows: 1
        }
    );

    let mut singular = Problem::default();
    let sx = Expr::symbol(SymbolId(0), "x");
    let sy = Expr::symbol(SymbolId(1), "y");
    singular.add_variable("x", real(0));
    singular.add_variable("y", real(0));
    singular.add_constraint(Constraint::equality("x plus y", sx.clone() + sy.clone()));
    singular.add_constraint(Constraint::equality("duplicate", sx + sy));
    let singular_report = solve_direct_affine_system(&singular.analyze());
    assert_eq!(
        singular_report.status,
        DirectAffineSystemStatus::Singular { pivot: 1 }
    );
}

/// Regenerate the candidate from two selected equalities, then audit it against the source
/// problem including an inactive upper bound.
#[test]
fn affine_active_set_regeneration_solves_masked_rows_and_audits_source_problem() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "sum",
        x.clone() + y.clone() - Expr::int(7),
    ));
    problem.add_constraint(Constraint::equality(
        "difference",
        x.clone() - y.clone() - Expr::int(1),
    ));
    let mut inactive_bound = Constraint::equality("x upper", x - Expr::int(5));
    inactive_bound.kind = ConstraintKind::LessOrEqual;
    inactive_bound.active = false;
    problem.add_constraint(inactive_bound);

    let report = regenerate_active_set_affine_candidate(
        &problem.analyze(),
        &[true, true, false],
        CandidateCertificationConfig::default(),
    );

    assert_eq!(report.status, ActiveSetAffineRegenerationStatus::Certified);
    let candidate = report.candidate.as_ref().unwrap();
    assert_eq!(candidate.bindings().get(&SymbolId(0)), Some(&real(4)));
    assert_eq!(candidate.bindings().get(&SymbolId(1)), Some(&real(3)));
    assert!(report.audit.as_ref().unwrap().all_consistent());
}

/// Check coefficient and augmented rank on underconstrained, inconsistent and full-rank
/// affine equalities.
#[test]
fn exact_affine_rank_reports_dof_and_inconsistency_without_lossy_rank_hints() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut underconstrained = Problem::default();
    underconstrained.add_variable("x", real(0));
    underconstrained.add_variable("y", real(0));
    underconstrained.add_constraint(Constraint::equality("x", x.clone()));
    let rank = analyze_exact_affine_rank(&underconstrained.analyze(), -64);
    assert_eq!(rank.status, ExactAffineRankStatus::Certified);
    assert_eq!(rank.coefficient_rank, Some(1));
    assert_eq!(rank.augmented_rank, Some(1));
    assert_eq!(rank.degrees_of_freedom, Some(1));

    let mut inconsistent = Problem::default();
    inconsistent.add_variable("x", real(0));
    inconsistent.add_variable("y", real(0));
    inconsistent.add_constraint(Constraint::equality("x", x.clone()));
    inconsistent.add_constraint(Constraint::equality("x plus one", x.clone() + Expr::int(1)));
    let rank = analyze_exact_affine_rank(&inconsistent.analyze(), -64);
    assert_eq!(rank.status, ExactAffineRankStatus::Inconsistent);
    assert_eq!(rank.coefficient_rank, Some(1));
    assert_eq!(rank.augmented_rank, Some(2));
    assert_eq!(rank.degrees_of_freedom, Some(1));

    let mut square = Problem::default();
    square.add_variable("x", real(0));
    square.add_variable("y", real(0));
    square.add_constraint(Constraint::equality("x", x));
    square.add_constraint(Constraint::equality("y", y));
    let rank = analyze_exact_affine_rank(&square.analyze(), -64);
    assert_eq!(rank.status, ExactAffineRankStatus::Certified);
    assert_eq!(rank.coefficient_rank, Some(2));
    assert_eq!(rank.augmented_rank, Some(2));
    assert_eq!(rank.degrees_of_freedom, Some(0));
}

/// Analyze a nonlinear equality alongside an inequality. Report the unsupported nonlinear
/// row and skip the inequality for affine rank.
#[test]
fn exact_affine_rank_reports_unsupported_nonlinear_rows_and_skips_inequalities() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("nonlinear", x.clone() * x.clone()));
    let mut inequality = Constraint::equality("bound", x - Expr::int(1));
    inequality.kind = ConstraintKind::LessOrEqual;
    problem.add_constraint(inequality);

    let rank = analyze_exact_affine_rank(&problem.analyze(), -64);

    assert_eq!(rank.status, ExactAffineRankStatus::UnsupportedNonAffineRows);
    assert_eq!(rank.unsupported_rows, vec![0]);
    assert_eq!(rank.skipped_non_equality_rows, 1);
    assert_eq!(rank.coefficient_rank, None);
}

/// Extract x = y − 3 from a unit-difference equality and check both symbol identities and
/// the signed offset.
#[test]
fn equality_substitution_finds_unit_difference_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality("x - y + 3", x - y + Expr::int(3)));

    let prepared = problem.analyze();
    let substitutions = find_equality_substitutions(&prepared).unwrap();

    assert_eq!(substitutions.len(), 1);
    assert_eq!(substitutions[0].left, SymbolId(0));
    assert_eq!(substitutions[0].right, SymbolId(1));
    assert_eq!(substitutions[0].offset, real(-3));
}

/// Apply an offset substitution to a candidate context and check the reconstructed binding.
#[test]
fn equality_substitution_updates_candidate_context_exactly() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(10));
    problem.add_constraint(Constraint::equality("x - y + 3", x - y + Expr::int(3)));
    let prepared = problem.analyze();
    let substitutions = find_equality_substitutions(&prepared).unwrap();
    let mut context = context_from_problem(&problem);

    let applied = apply_ordered_substitutions(&mut context, &substitutions);

    assert_eq!(applied, 1);
    assert_eq!(context.bindings().get(&SymbolId(0)), Some(&real(7)));
}

/// Inspect diagnostics for a zero-sum directed cycle, a nonzero self-offset and repeated
/// left-hand symbols.
#[test]
fn equality_substitution_validation_reports_cycles_and_conflicts_exactly() {
    let substitutions = vec![
        hypersolve::EqualitySubstitution {
            constraint_index: 0,
            left: SymbolId(0),
            right: SymbolId(1),
            offset: real(2),
        },
        hypersolve::EqualitySubstitution {
            constraint_index: 1,
            left: SymbolId(1),
            right: SymbolId(0),
            offset: real(-2),
        },
        hypersolve::EqualitySubstitution {
            constraint_index: 2,
            left: SymbolId(2),
            right: SymbolId(2),
            offset: real(1),
        },
        hypersolve::EqualitySubstitution {
            constraint_index: 3,
            left: SymbolId(0),
            right: SymbolId(2),
            offset: real(0),
        },
    ];

    let report = validate_equality_substitutions(&substitutions);

    assert!(!report.is_acyclic_rewrite_graph());
    assert!(report.has_inconsistency());
    assert!(report.problems.iter().any(|problem| matches!(
        problem,
        hypersolve::EqualitySubstitutionProblem::DirectedCycle {
            symbols,
            net_offset,
            consistent: true,
        } if symbols == &vec![SymbolId(0), SymbolId(1)] && net_offset == &Real::zero()
    )));
    assert!(report.problems.iter().any(|problem| matches!(
        problem,
        hypersolve::EqualitySubstitutionProblem::SelfSubstitution {
            symbol: SymbolId(2),
            offset,
            consistent: false,
            ..
        } if offset == &real(1)
    )));
    assert!(report.problems.iter().any(|problem| matches!(
        problem,
        hypersolve::EqualitySubstitutionProblem::DuplicateLeft {
            left: SymbolId(0),
            same_rewrite: false,
            ..
        }
    )));
}

/// Group three symbols under representative zero and check signed offsets 0, −3 and 2.
#[test]
fn equality_substitution_classes_preserve_offsets_to_representative() {
    let substitutions = vec![
        hypersolve::EqualitySubstitution {
            constraint_index: 0,
            left: SymbolId(2),
            right: SymbolId(1),
            offset: real(5),
        },
        hypersolve::EqualitySubstitution {
            constraint_index: 1,
            left: SymbolId(1),
            right: SymbolId(0),
            offset: real(-3),
        },
    ];

    let classes = equality_substitution_classes(&substitutions).unwrap();

    let classes = classes.components();
    assert_eq!(classes.len(), 1);
    assert_eq!(classes[0].representative, SymbolId(0));
    assert_eq!(classes[0].members.len(), 3);
    assert_eq!(classes[0].members[0].symbol, SymbolId(0));
    assert_eq!(classes[0].members[0].offset_from_representative, real(0));
    assert_eq!(classes[0].members[1].symbol, SymbolId(1));
    assert_eq!(classes[0].members[1].offset_from_representative, real(-3));
    assert_eq!(classes[0].members[2].symbol, SymbolId(2));
    assert_eq!(classes[0].members[2].offset_from_representative, real(2));
}

/// Propagate a supplied binding across its offset class and check the conflict report when
/// supplied bindings disagree.
#[test]
fn equality_substitution_class_application_populates_candidate_or_reports_conflict() {
    let substitutions = vec![
        hypersolve::EqualitySubstitution {
            constraint_index: 0,
            left: SymbolId(1),
            right: SymbolId(0),
            offset: real(3),
        },
        hypersolve::EqualitySubstitution {
            constraint_index: 1,
            left: SymbolId(2),
            right: SymbolId(1),
            offset: real(-5),
        },
    ];
    let classes = equality_substitution_classes(&substitutions).unwrap();

    let mut context = hypersolve::EvaluationContext::default();
    context.bind(SymbolId(2), real(9));
    let report = apply_equality_substitution_classes(&mut context, &classes);

    assert!(report.all_consistent());
    assert_eq!(report.applied_bindings, 3);
    assert_eq!(report.skipped_classes, 0);
    assert_eq!(context.bindings().get(&SymbolId(0)), Some(&real(11)));
    assert_eq!(context.bindings().get(&SymbolId(1)), Some(&real(14)));
    assert_eq!(context.bindings().get(&SymbolId(2)), Some(&real(9)));
    assert!(matches!(
        report.rows[0].status,
        hypersolve::EqualitySubstitutionClassApplicationStatus::Applied {
            anchor_symbol: SymbolId(2)
        }
    ));

    let mut missing = hypersolve::EvaluationContext::default();
    let missing_report = apply_equality_substitution_classes(&mut missing, &classes);
    assert_eq!(missing_report.applied_bindings, 0);
    assert_eq!(missing_report.skipped_classes, 1);
    assert!(matches!(
        missing_report.rows[0].status,
        hypersolve::EqualitySubstitutionClassApplicationStatus::MissingBoundMember
    ));

    let mut conflict = hypersolve::EvaluationContext::default();
    conflict.bind(SymbolId(0), real(11));
    conflict.bind(SymbolId(1), real(13));
    let conflict_report = apply_equality_substitution_classes(&mut conflict, &classes);
    assert!(!conflict_report.all_consistent());
    assert_eq!(conflict_report.applied_bindings, 0);
    assert_eq!(conflict_report.inconsistent_classes, 1);
    assert!(matches!(
        &conflict_report.rows[0].status,
        hypersolve::EqualitySubstitutionClassApplicationStatus::InconsistentBoundMember {
            symbol: SymbolId(1),
            expected,
            actual,
        } if expected == &real(14) && actual == &real(13)
    ));
}

/// Eliminate offset-linked symbols from an affine equation and check the reduced coefficient
/// and constant against their translated values.
#[test]
fn equality_substitution_elimination_carries_exact_offsets_into_affine_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let z = Expr::symbol(SymbolId(2), "z");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_variable("z", real(0));
    problem.add_constraint(Constraint::equality(
        "x - y + 3",
        x.clone() - y.clone() + Expr::int(3),
    ));
    problem.add_constraint(Constraint::equality(
        "z - x - 2",
        z.clone() - x.clone() - Expr::int(2),
    ));
    problem.add_constraint(Constraint::equality(
        "2z + y + 5",
        z * Expr::int(2) + y + Expr::int(5),
    ));

    let prepared = problem.analyze();
    let substitutions = find_equality_substitutions(&prepared).unwrap();
    let classes = equality_substitution_classes(&substitutions).unwrap();
    let report = eliminate_affine_rows_with_substitution_classes(&prepared, &classes);

    assert_eq!(report.affine_rows_considered, 3);
    assert_eq!(report.reduced_variable_rows, 1);
    assert_eq!(report.reduced_zero_rows, 2);
    assert_eq!(report.reduced_contradiction_rows, 0);
    assert_eq!(report.reduced_unknown_constant_rows, 0);
    assert_eq!(report.rows.len(), 3);
    assert_eq!(classes.components()[0].representative, SymbolId(0));

    let reduced = &report.rows[2];
    assert_eq!(reduced.constraint_index, 2);
    assert_eq!(reduced.constant, real(12));
    assert_eq!(reduced.coefficients, vec![(SymbolId(0), real(3))]);
}

/// Reduce three affine rows under y = x + 3. Two become zero and the remaining contradiction
/// has constant −1.
#[test]
fn equality_substitution_elimination_classifies_reduced_constant_rows() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality(
        "y - x - 3",
        y.clone() - x.clone() - Expr::int(3),
    ));
    problem.add_constraint(Constraint::equality(
        "y - x - 3 again",
        y.clone() - x.clone() - Expr::int(3),
    ));
    problem.add_constraint(Constraint::equality(
        "y - x - 4 contradiction",
        y - x - Expr::int(4),
    ));

    let prepared = problem.analyze();
    let substitutions = vec![hypersolve::EqualitySubstitution {
        constraint_index: 0,
        left: SymbolId(1),
        right: SymbolId(0),
        offset: real(3),
    }];
    let classes = equality_substitution_classes(&substitutions).unwrap();
    let report = eliminate_affine_rows_with_substitution_classes(&prepared, &classes);

    assert_eq!(report.affine_rows_considered, 3);
    assert_eq!(report.reduced_variable_rows, 0);
    assert_eq!(report.reduced_zero_rows, 2);
    assert_eq!(report.reduced_contradiction_rows, 1);
    assert_eq!(report.reduced_unknown_constant_rows, 0);
    assert_eq!(report.rows[2].constant, real(-1));
    assert!(report.rows[2].coefficients.is_empty());
}

/// Evaluate a prepared x − 3 row at x = 3 and check its retained exact zero value and sign.
#[test]
fn problem_analysis_evaluates_through_source_problem_without_float_topology() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(3));
    problem.add_constraint(Constraint::equality("x minus three", x - Expr::int(3)));
    let context = context_from_problem(&problem);
    let prepared = problem.analyze();

    let residuals = prepared.evaluate_residuals(&context).unwrap();

    assert_eq!(residuals.len(), 1);
    assert_eq!(residuals[0].value, Real::zero());
    assert_eq!(residuals[0].sign, Some(hyperreal::RealSign::Zero));
}

/// Compare prepared and ordinary symbolic Jacobians and check the structural zero column and
/// affine coefficient.
#[test]
fn prepared_symbolic_jacobian_consumes_structural_sparsity() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(5));
    problem.add_variable("y", real(11));
    problem.add_constraint(Constraint::equality(
        "x-only affine row",
        x.clone() * Expr::int(3) - Expr::int(4),
    ));
    problem.add_constraint(Constraint::equality("coupled row", x.clone() * y.clone()));
    let context = context_from_problem(&problem);
    let prepared = problem.analyze();

    let plain = symbolic_jacobian(&problem, &context).unwrap();
    let sparse = symbolic_jacobian_with_analysis(&prepared, &context).unwrap();

    assert_eq!(sparse, plain);
    assert_eq!(prepared.jacobian_sparsity()[0], vec![true, false]);
    assert_eq!(sparse[0][1], 0.0);
    assert_eq!(sparse[0][0], 3.0);
}

/// Inspect the dense normal-equation adapter’s precision, pivot count, row swaps and
/// numerical rank hint.
#[test]
fn dense_linear_adapter_reports_lossy_pivot_diagnostics() {
    let backend = DenseLinearBackend;
    let jacobian = vec![vec![0.0, 2.0], vec![3.0, 0.0]];
    let residuals = vec![-4.0, -9.0];

    let (step, report) = backend
        .solve_damped_normal(&jacobian, &residuals, 0.0)
        .expect("nonsingular dense adapter solve should succeed");

    assert_eq!(report.adapter, LinearAdapterKind::DenseF64NormalEquations);
    assert_eq!(report.precision(), LinearAdapterPrecision::LossyF64);
    assert!(report.lossy);
    assert!(report.is_lossy());
    assert_eq!(report.rank_hint, Some(2));
    assert_eq!(report.pivot_count, 2);
    assert_eq!(report.row_swaps, 0);
    assert!(report.min_abs_pivot.unwrap() > 0.0);
    assert!(report.max_abs_pivot.unwrap() >= report.min_abs_pivot.unwrap());
    assert!((step[0] - 3.0).abs() < 1.0e-9);
    assert!((step[1] - 2.0).abs() < 1.0e-9);
}

/// Walk nested square-root, division and logarithm operands and attribute invalid domains to
/// their source constraints.
#[test]
fn candidate_domain_certification_reports_valid_invalid_and_nested_domains() {
    let x = Expr::symbol(SymbolId(0), "x");
    let y = Expr::symbol(SymbolId(1), "y");
    let mut problem = Problem::default();
    problem.add_variable("x", real(4));
    problem.add_variable("y", real(0));
    problem.add_constraint(Constraint::equality("sqrt valid", x.clone().sqrt()));
    problem.add_constraint(Constraint::equality("sqrt invalid", (-x.clone()).sqrt()));
    problem.add_constraint(Constraint::equality(
        "division invalid",
        x.clone() / y.clone(),
    ));
    problem.add_constraint(Constraint::equality(
        "nested log division",
        (x.clone() / Expr::int(2)).log10(),
    ));

    let report = certify_candidate_domains(
        &problem,
        &context_from_problem(&problem),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert_eq!(report.active_constraint_count, 4);
    assert_eq!(report.checks.len(), 5);
    assert_eq!(report.certified_valid_checks, 3);
    assert_eq!(report.certified_invalid_checks, 2);
    assert!(report.has_certified_invalid_domain());
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::SqrtOperandNonNegative
            && check.constraint_name == "sqrt invalid"
            && check.status.is_certified_invalid()
    }));
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::DivisionDenominatorNonZero
            && check.constraint_name == "division invalid"
            && check.status.is_certified_invalid()
    }));
}

/// Distinguish a negative power of zero from a square root whose symbol is absent from the
/// context.
#[test]
fn candidate_domain_certification_reports_negative_power_and_unbound_symbols() {
    let x = Expr::symbol(SymbolId(0), "x");
    let z = Expr::symbol(SymbolId(9), "z");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality("inverse invalid", x.powi(-1)));
    problem.add_constraint(Constraint::equality("unbound sqrt", z.sqrt()));

    let report = certify_candidate_domains(
        &problem,
        &context_from_problem(&problem),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert_eq!(report.checks.len(), 2);
    assert_eq!(report.certified_invalid_checks, 1);
    assert_eq!(report.evaluation_failure_checks, 1);
    assert!(report.checks[0].status.is_certified_invalid());
    assert_eq!(
        report.checks[1].status,
        DomainCheckStatus::EvaluationFailure(hypersolve::ExprEvalError::UnboundSymbol(
            hypersolve::SymbolRef::new(SymbolId(9), Some("z".into()))
        ))
    );
}

/// Replay domains after simplification for zero powers, zero numerators and zero products
/// containing a division.
#[test]
fn candidate_domain_certification_reports_zero_power_and_simplified_zero_division() {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", real(0));
    problem.add_constraint(Constraint::equality(
        "zero power invalid",
        x.clone().powi(0).simplify(),
    ));
    problem.add_constraint(Constraint::equality(
        "zero numerator still needs denominator",
        (Expr::zero() / x.clone()).simplify(),
    ));
    problem.add_constraint(Constraint::equality(
        "zero product still needs denominator",
        (Expr::zero() * (Expr::int(1) / x)).simplify(),
    ));

    let report = certify_candidate_domains(
        &problem,
        &context_from_problem(&problem),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    let analysis = problem.analyze();

    assert_eq!(report.checks.len(), 3);
    assert_eq!(report.certified_invalid_checks, 3);
    assert!(analysis.affine_residuals()[0].is_none());
    assert!(analysis.univariate_quadratic_residuals()[0].is_none());
    assert!(analysis.quadratic_residuals()[0].is_none());
    assert!(
        analysis
            .evaluate_constraint_residual(0, &context_from_problem(&problem))
            .is_err()
    );
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::ZeroPowerBaseNonZero && check.status.is_certified_invalid()
    }));
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::DivisionDenominatorNonZero
            && check.status.is_certified_invalid()
    }));
}

/// Check real operand boundaries for ln, asin, acos, acosh and atanh, including closed
/// endpoints and the excluded atanh endpoint.
#[test]
fn candidate_domain_certification_reports_inverse_function_boundaries() {
    let ln_value = Expr::symbol(SymbolId(0), "ln_value");
    let asin_value = Expr::symbol(SymbolId(1), "asin_value");
    let acos_value = Expr::symbol(SymbolId(2), "acos_value");
    let acosh_value = Expr::symbol(SymbolId(3), "acosh_value");
    let atanh_value = Expr::symbol(SymbolId(4), "atanh_value");
    let mut problem = Problem::default();
    problem.add_variable("ln_value", real(0));
    problem.add_variable("asin_value", real(2));
    problem.add_variable("acos_value", real(-1));
    problem.add_variable("acosh_value", real(1));
    problem.add_variable("atanh_value", real(1));
    problem.add_constraint(Constraint::equality("ln invalid", ln_value.ln()));
    problem.add_constraint(Constraint::equality("asin invalid", asin_value.asin()));
    problem.add_constraint(Constraint::equality(
        "acos valid boundary",
        acos_value.acos(),
    ));
    problem.add_constraint(Constraint::equality(
        "acosh valid boundary",
        acosh_value.acosh(),
    ));
    problem.add_constraint(Constraint::equality(
        "atanh invalid boundary",
        atanh_value.atanh(),
    ));

    let report = certify_candidate_domains(
        &problem,
        &context_from_problem(&problem),
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();

    assert_eq!(report.checks.len(), 5);
    assert_eq!(report.certified_valid_checks, 2);
    assert_eq!(report.certified_invalid_checks, 3);
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::LnOperandPositive && check.status.is_certified_invalid()
    }));
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::AsinOperandInClosedUnitInterval
            && check.status.is_certified_invalid()
    }));
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::AcosOperandInClosedUnitInterval
            && check.status.is_certified_valid()
    }));
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::AcoshOperandAtLeastOne && check.status.is_certified_valid()
    }));
    assert!(report.checks.iter().any(|check| {
        check.kind == DomainCheckKind::AtanhOperandInOpenUnitInterval
            && check.status.is_certified_invalid()
    }));
}

#[path = "support/linear_adapter_finite.rs"]
mod linear_adapter_finite;
