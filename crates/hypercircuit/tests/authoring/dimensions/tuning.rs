//! Admission, realization and retry of edited pair and tuning dimensions.

use super::super::{live_route, live_tuning};
use super::{
    admission_design, admission_refusal, builder_error, fit_error, refusal, rejected_edit,
    sign_error, symbolic::symbolic_zero,
};
use hypercircuit::{
    CircuitError, Design, DesignBuildError, DifferentialPairCheck, DifferentialPairId,
    DifferentialPairRule, LayoutDimension, LayoutDimensionError, LengthTuningIssue,
    LengthTuningPatternId, LengthTuningStatus, PhaseTuningGroupId, PhaseTuningGroupRule,
    PhaseTuningIssue, PhaseTuningStatus, PhaseTuningSynthesisIssue, PhaseTuningSynthesisPolicy,
    PhaseTuningSynthesisStatus, Real, TuningCheck,
};

/// Prepare two live patterns and one optional pair. The first net has
/// length six. The other request has no path yet and can still be declared.
fn ready() -> (Design, PhaseTuningGroupRule) {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let b = design.signal("B").unwrap();
    let route = design.route(&a, live_route()).unwrap();
    let first = design
        .length_tuning(live_tuning("a", &a).route(&route))
        .unwrap();
    let second = design.length_tuning(live_tuning("b", &b)).unwrap();
    let pair = design
        .differential_pair(DifferentialPairRule::new("pair", &a, &b, 1.into()))
        .unwrap();
    (
        design,
        PhaseTuningGroupRule::new("group", [first, second]).differential_pair(&pair),
    )
}

/// The missing proof names the exact nominal or reduced pair dimension.
fn pair_dimension(check: DifferentialPairCheck) -> LayoutDimension {
    LayoutDimension::DifferentialPair {
        pair: DifferentialPairId::new("pair").unwrap(),
        check,
    }
}

/// All positive pair fields retain the strict sign. In contrast to a group
/// limit, a specified pair skew bound must be positive.
#[test]
fn pair_signs() {
    use DifferentialPairCheck::*;
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let b = design.signal("B").unwrap();
    let rule = || DifferentialPairRule::new("pair", &a, &b, 2.into());
    for (field, request) in [
        (
            Spacing,
            DifferentialPairRule::new("pair", &a, &b, symbolic_zero()),
        ),
        (MaximumSkew, rule().max_skew(symbolic_zero())),
        (TargetImpedance, rule().impedance(symbolic_zero(), 1.into())),
        (
            ImpedanceTolerance,
            rule().impedance(1.into(), symbolic_zero()),
        ),
        (
            NeckdownWidth,
            rule().neckdown(symbolic_zero(), 1.into(), 1.into()),
        ),
        (
            NeckdownSpacing,
            rule().neckdown(1.into(), symbolic_zero(), 1.into()),
        ),
        (
            MaximumTransitionLength,
            rule().neckdown(1.into(), 1.into(), symbolic_zero()),
        ),
    ] {
        let error = sign_error(pair_dimension(field), &symbolic_zero());
        rejected_edit(&mut design, builder_error(error), |d| {
            d.differential_pair(request)
        });
    }
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidDifferentialPair("pair".into()),
        |d| d.differential_pair(rule().max_skew(Real::zero())),
    );
    design.differential_pair(rule().max_skew(1.into())).unwrap();
    assert!(design.finish().is_ok());
}

/// The two positive spacings need an independent strict order. Proved
/// equality fails and a smaller exact spacing succeeds under the same key.
#[test]
fn neckdown_order() {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let b = design.signal("B").unwrap();
    let rule = |spacing| {
        DifferentialPairRule::new("pair", &a, &b, 1.into()).neckdown(1.into(), spacing, 2.into())
    };
    let error = fit_error(pair_dimension(DifferentialPairCheck::SpacingReduction));
    rejected_edit(&mut design, builder_error(error.clone()), |d| {
        d.differential_pair(rule(Real::one() + symbolic_zero()))
    });
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidDifferentialPair("pair".into()),
        |d| d.differential_pair(rule(1.into())),
    );
    let declaration = line!() + 1;
    let request = DifferentialPairRule::new("pair", &a, &b, 1.into()).neckdown(
        1.into(),
        (Real::one() / Real::from(2)).unwrap(),
        2.into(),
    );
    design.differential_pair(request).unwrap();
    assert!(design.check().is_valid());
    let edit = line!() + 1;
    let layout = design.layout_mut();
    layout.rules.differential_pairs[0]
        .neckdown
        .as_mut()
        .unwrap()
        .spacing = Real::one() + symbolic_zero();
    refusal(&design, error, &[declaration, edit]);
}

/// A missing tolerance sign cannot silently discard a valid zero deviation.
#[test]
fn pattern_tolerance() {
    let mut design = admission_design();
    let a = design.signal("A").unwrap();
    let error = sign_error(
        LayoutDimension::LengthTuning {
            pattern: LengthTuningPatternId::new("a").unwrap(),
            check: TuningCheck::Tolerance,
        },
        &symbolic_zero(),
    );
    rejected_edit(&mut design, builder_error(error), |d| {
        d.length_tuning(live_tuning("a", &a).tolerance(symbolic_zero()))
    });
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidLengthTuningPattern("a".into()),
        |d| d.length_tuning(live_tuning("a", &a).tolerance(-Real::one())),
    );
    design.length_tuning(live_tuning("a", &a)).unwrap();
    assert!(design.finish().is_ok());
}

/// A live pattern key alone cannot establish valid signs. Check all four
/// fields on both the standalone and atomic paths before length search.
#[test]
fn edited_pattern_signs() {
    use TuningCheck::*;
    for check in [TargetLength, Tolerance, Amplitude, Pitch] {
        let (mut design, group) = ready();
        let edit = line!() + 1;
        let layout = design.layout_mut();
        let pattern = &mut layout.rules.length_tuning_patterns[0];
        let id = pattern.id.clone();
        let field = match check {
            TargetLength => &mut pattern.target_length,
            Tolerance => &mut pattern.tolerance,
            Amplitude => &mut pattern.amplitude,
            Pitch => &mut pattern.pitch,
            _ => unreachable!(),
        };
        *field = symbolic_zero();
        let error = sign_error(
            LayoutDimension::LengthTuning {
                pattern: id.clone(),
                check,
            },
            &symbolic_zero(),
        );
        refusal(&design, error.clone(), &[edit]);
        let report = design.layout().realize_length_tuning(&id);
        assert_eq!(report.status, LengthTuningStatus::Rejected);
        assert_eq!(report.issues, [LengthTuningIssue::Dimension(error.clone())]);
        assert!(report.apply_to(design.layout()).is_none());
        rejected_edit(&mut design, builder_error(error), |d| {
            d.phase_tuning_group(group)
        });
    }
}

/// A directly edited member must still have a region and a positive cycle cap.
#[test]
fn edited_pattern_bounds() {
    let (mut design, group) = ready();
    let apply = |d: &mut Design| d.phase_tuning_group(group.clone());
    let invalid = DesignBuildError::InvalidPhaseTuningGroup("group".into());
    design.layout_mut().rules.length_tuning_patterns[1].maximum_cycles = 0;
    rejected_edit(&mut design, invalid.clone(), apply);
    let p = &mut design.layout_mut().rules.length_tuning_patterns[1];
    p.maximum_cycles = 2;
    let region = std::mem::take(&mut p.region);
    rejected_edit(&mut design, invalid, apply);
    design.layout_mut().rules.length_tuning_patterns[1].region = region;
    apply(&mut design).unwrap();
    assert!(design.finish().is_ok());
}

/// Recheck an edited pair even when the two selected net IDs still match.
#[test]
fn edited_pair() {
    let (mut design, group) = ready();
    let apply = |d: &mut Design| d.phase_tuning_group(group.clone());
    design.layout_mut().rules.differential_pairs[0].spacing = Real::zero();
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidPhaseTuningGroup("group".into()),
        apply,
    );
    design.layout_mut().rules.differential_pairs[0].spacing = symbolic_zero();
    rejected_edit(
        &mut design,
        builder_error(sign_error(
            pair_dimension(DifferentialPairCheck::Spacing),
            &symbolic_zero(),
        )),
        apply,
    );
    design.layout_mut().rules.differential_pairs[0].spacing = Real::one();
    apply(&mut design).unwrap();
    assert!(design.finish().is_ok());
}

/// Meeting the target cannot validate a zero pitch or a stale route key.
#[test]
fn already_satisfied() {
    let (mut design, _) = ready();
    let p = &mut design.layout_mut().rules.length_tuning_patterns[0];
    p.target_length = 6.into();
    p.pitch = Real::zero();
    let id = p.id.clone();
    let invalid = |d: &Design| {
        let report = d.layout().realize_length_tuning(&id);
        assert_eq!(report.status, LengthTuningStatus::Rejected);
        assert_eq!(report.issues, [LengthTuningIssue::InvalidPattern]);
        assert!(report.realized_length.is_none());
        assert!(report.apply_to(d.layout()).is_none());
    };
    invalid(&design);
    let patterns = &mut design.layout_mut().rules.length_tuning_patterns;
    patterns[0].pitch = Real::one();
    patterns.push(patterns[0].clone());
    invalid(&design);
    design.layout_mut().rules.length_tuning_patterns.pop();
    let route = design.layout_mut().routes.pop().unwrap();
    invalid(&design);
    let routes = &mut design.layout_mut().routes;
    routes.extend([route.clone(), route.clone()]);
    invalid(&design);
    design.layout_mut().routes.pop();
    design.layout_mut().routes[0].net = design.layout().rules.length_tuning_patterns[1].net.clone();
    invalid(&design);
    design.layout_mut().routes[0] = route;
    let report = design.layout().realize_length_tuning(&id);
    assert_eq!(report.status, LengthTuningStatus::AlreadySatisfied);
    assert_eq!(report.realized_length, Some(6.into()));
}

/// A route chosen by capacity must also be addressable without ambiguity.
#[test]
fn automatic_route_identity() {
    let (mut design, _) = ready();
    let pattern = &mut design.layout_mut().rules.length_tuning_patterns[0];
    pattern.route = None;
    let id = pattern.id.clone();
    let mut other = design.layout().routes[0].clone();
    other.net = design.layout().rules.length_tuning_patterns[1].net.clone();
    design.layout_mut().routes.insert(0, other);
    let report = design.layout().realize_length_tuning(&id);
    assert_eq!(report.issues, [LengthTuningIssue::InvalidPattern]);
    assert!(report.apply_to(design.layout()).is_none());
    design.layout_mut().routes.remove(0);
    let report = design.layout().realize_length_tuning(&id);
    assert_eq!(report.status, LengthTuningStatus::Applied);
    assert_eq!(report.realized_length, Some(10.into()));
    let applied = report.apply_to(design.layout()).unwrap();
    assert_eq!(
        applied.realize_length_tuning(&id).status,
        LengthTuningStatus::AlreadySatisfied
    );
}

/// Both inclusive group limits require proof and accept exact zero.
#[test]
fn group_signs() {
    let (mut design, group) = ready();
    for (check, rule) in [
        (
            TuningCheck::MaximumSkew,
            group.clone().maximum_skew(symbolic_zero()),
        ),
        (
            TuningCheck::MinimumClearance,
            group.clone().minimum_clearance(symbolic_zero()),
        ),
    ] {
        let error = sign_error(
            LayoutDimension::PhaseTuning {
                group: PhaseTuningGroupId::new("group").unwrap(),
                check,
            },
            &symbolic_zero(),
        );
        rejected_edit(&mut design, builder_error(error), |d| {
            d.phase_tuning_group(rule)
        });
    }
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidPhaseTuningGroup("group".into()),
        |d| d.phase_tuning_group(group.clone().maximum_skew(-Real::one())),
    );
    design.phase_tuning_group(group).unwrap();
    assert!(design.finish().is_ok());
}

/// Build an independent synthesis request over the retained pattern nets.
fn synthesis(design: &Design) -> PhaseTuningSynthesisPolicy {
    PhaseTuningSynthesisPolicy::new(
        PhaseTuningGroupId::new("auto").unwrap(),
        design
            .layout()
            .rules
            .length_tuning_patterns
            .iter()
            .map(|p| p.net.clone()),
        1.into(),
        1.into(),
        2,
    )
}

/// A board-level refusal reaches both searches before either attempts a member.
#[test]
fn phase_issue() {
    let (mut design, group) = ready();
    let handle = design.phase_tuning_group(group).unwrap();
    let edit = line!() + 1;
    let board = design.layout_mut();
    board.rules.phase_tuning_groups[0].minimum_clearance = symbolic_zero();
    let error = sign_error(
        LayoutDimension::PhaseTuning {
            group: handle.id().clone(),
            check: TuningCheck::MinimumClearance,
        },
        &symbolic_zero(),
    );
    refusal(&design, error.clone(), &[edit]);
    let layout = design.layout();
    let report = layout.realize_phase_tuning(design.circuit(), handle.id());
    assert_eq!(report.status, PhaseTuningStatus::Rejected);
    assert_eq!(report.issues, [PhaseTuningIssue::Dimension(error.clone())]);
    assert!(report.members.is_empty() && report.tuned_routes.is_empty());
    assert!(report.apply_to(layout).is_none());
    let auto = layout.synthesize_phase_tuning(design.circuit(), synthesis(&design));
    assert_eq!(auto.issues, [PhaseTuningSynthesisIssue::Dimension(error)]);
    assert_eq!(auto.candidate_assemblies_considered, 0);
    assert!(auto.apply_intent_to(design.circuit(), layout).is_none());
}

/// Synthesis compares against zero. Preserve that receipt for each input
/// and reject proved nonpositive excursions as policy defects instead.
#[test]
fn synthesis_limits() {
    use TuningCheck::*;
    let (design, _) = ready();
    let layout = design.layout();
    let (needed, stage) = admission_refusal(symbolic_zero(), Real::zero());
    for check in [
        Amplitude,
        Pitch,
        Tolerance,
        RegionMargin,
        MaximumSkew,
        MinimumClearance,
        TargetLength,
    ] {
        let mut policy = synthesis(&design);
        let field = match check {
            Amplitude => &mut policy.amplitude,
            Pitch => &mut policy.pitch,
            Tolerance => &mut policy.tolerance,
            RegionMargin => &mut policy.region_margin,
            MaximumSkew => &mut policy.maximum_skew,
            MinimumClearance => &mut policy.minimum_clearance,
            TargetLength => policy.target_length.insert(Real::one()),
        };
        *field = symbolic_zero();
        let dimension = LayoutDimension::TuningSynthesis {
            group: policy.group.clone(),
            check,
        };
        let report = layout.synthesize_phase_tuning(design.circuit(), policy);
        assert_eq!(report.status, PhaseTuningSynthesisStatus::Rejected);
        assert_eq!(
            report.issues,
            [PhaseTuningSynthesisIssue::Dimension(
                LayoutDimensionError::Undecided {
                    dimension,
                    needed,
                    stage
                }
            )]
        );
        assert_eq!(report.candidate_assemblies_considered, 0);
        assert!(
            report.patterns.is_empty() && report.group.is_none() && report.realization.is_none()
        );
        assert!(report.apply_tuned_to(layout).is_none());
    }
    let mut policy = synthesis(&design);
    policy.amplitude = Real::zero();
    let report = layout.synthesize_phase_tuning(design.circuit(), policy);
    assert_eq!(report.issues, [PhaseTuningSynthesisIssue::InvalidPolicy]);
}

/// Cancellation is atomic for each builder. A denial remains typed on the
/// standalone and synthesis paths, with the same keys reusable on retry.
#[test]
fn cancellation_and_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, consume, with_cancellable_budget,
    };
    let (mut design, group) = ready();
    let a = design.signal("C").unwrap();
    let b = design.signal("D").unwrap();
    let pair =
        |d: &mut Design| d.differential_pair(DifferentialPairRule::new("new", &a, &b, 1.into()));
    let pattern = |d: &mut Design| d.length_tuning(live_tuning("new", &a));
    let phase = |d: &mut Design| d.phase_tuning_group(group.clone());
    let token = CancellationToken::new();
    let result = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        let traces = design.source_map().clone();
        let first = phase(&mut design).unwrap_err();
        let error = consume(WorkKind::Cancellation, 0).unwrap_err();
        let denied = DesignBuildError::Circuit(CircuitError::WorkDenied(error));
        assert_eq!(first, denied);
        assert_eq!(design.source_map(), &traces);
        assert!(design.layout().rules.phase_tuning_groups.is_empty());
        rejected_edit(&mut design, denied.clone(), pair);
        rejected_edit(&mut design, denied.clone(), pattern);
        rejected_edit(&mut design, denied, phase);
        let layout = design.layout();
        let id = &layout.rules.length_tuning_patterns[0].id;
        assert_eq!(
            layout.realize_length_tuning(id).issues,
            [LengthTuningIssue::Dimension(
                LayoutDimensionError::WorkDenied {
                    dimension: LayoutDimension::LengthTuning {
                        pattern: id.clone(),
                        check: TuningCheck::TargetLength
                    },
                    error
                }
            )]
        );
        let policy = synthesis(&design);
        let dimension = LayoutDimension::TuningSynthesis {
            group: policy.group.clone(),
            check: TuningCheck::Amplitude,
        };
        assert_eq!(
            layout
                .synthesize_phase_tuning(design.circuit(), policy)
                .issues,
            [PhaseTuningSynthesisIssue::Dimension(
                LayoutDimensionError::WorkDenied { dimension, error }
            )]
        );
    });
    assert_eq!(result.result.unwrap_err().kind(), WorkKind::Cancellation);
    pair(&mut design).unwrap();
    pattern(&mut design).unwrap();
    phase(&mut design).unwrap();
    assert!(design.finish().is_ok());
}
