//! Strict layout dimensions, authoring atomicity and downstream refusal evidence.

use super::{admission_design, admission_refusal, point, rejected_edit, symbolic};
use hypercircuit::{
    CircuitError, Design, DesignBuildError, DesignValidationIssue, LayoutDimension,
    LayoutDimensionError, LayoutValidationIssue, NetClassCheck, NetClassId, NetClassRule,
    PlacementResolutionIssue, PlacementSolveIssue, Real, RoutingAdapterError, RoutingProblemReport,
    Via, ViaCheck, ViaId, ViaMaskDisposition, ViaMaskIntent, ViaStyleId, ViaStyleRule,
};
use hyperpath::TraceLayer;
use std::error::Error;

/// Name a sign still open in the strict kernel and retain its direct receipt.
fn sign_error(dimension: LayoutDimension, value: &Real) -> LayoutDimensionError {
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        hyperlimit::classify_real_sign(value, hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("fixture needs an undecided strict sign")
    };
    LayoutDimensionError::Undecided {
        dimension,
        needed,
        stage,
    }
}

/// Compare equal dimensions expressed as one plus a sine identity and one.
fn fit_error(dimension: LayoutDimension) -> LayoutDimensionError {
    let (needed, stage) = admission_refusal(Real::one() + symbolic::symbolic_zero(), Real::one());
    LayoutDimensionError::Undecided {
        dimension,
        needed,
        stage,
    }
}

/// Compare a retained refusal to both its authoring sites and the cause at
/// each consuming boundary. Neither materialization policy may bypass it.
#[track_caller]
fn refusal(design: &Design, error: LayoutDimensionError, lines: &[u32]) {
    let file = std::panic::Location::caller().file();
    let report = design.check();
    let issue = LayoutValidationIssue::Dimension(error.clone());
    assert_eq!(report.layout.issues, std::slice::from_ref(&issue));
    assert_eq!(report.diagnostics.len(), 1);
    let diagnostic = &report.diagnostics[0];
    assert_eq!(diagnostic.issue, DesignValidationIssue::Layout(issue));
    for line in lines {
        assert!(
            diagnostic
                .sources
                .iter()
                .any(|site| site.line == *line && site.file == file),
            "{diagnostic:?}"
        );
    }
    consumers(design, error);
}

/// Check placement failure before moving any part and both conversion errors
/// before geometry can be returned. The typed cause survives error chaining.
fn consumers(design: &Design, error: LayoutDimensionError) {
    let layout = design.layout();
    let circuit = design.circuit();
    let issue = PlacementResolutionIssue::Dimension(error.clone());
    assert_eq!(
        layout.resolve_placement_constraints(circuit).issues,
        std::slice::from_ref(&issue)
    );
    let solved = layout.solve_placement(circuit, &Default::default());
    assert_eq!(
        solved.issues,
        [PlacementSolveIssue::ConstraintResolution(issue)]
    );
    assert!(solved.moves.is_empty());
    assert_eq!(solved.placements, layout.placements);
    let route = RoutingProblemReport::from_layout(circuit, layout).unwrap_err();
    assert_eq!(route, RoutingAdapterError::Dimension(error.clone()));
    assert_eq!(
        route
            .source()
            .unwrap()
            .downcast_ref::<LayoutDimensionError>(),
        Some(&error)
    );
    #[cfg(feature = "geometry")]
    for context in [
        hypercircuit::MaterializationContext::STRICT,
        hypercircuit::MaterializationContext::APPROXIMATE_512,
    ] {
        let failure = layout
            .materialize(circuit, &context, Default::default())
            .unwrap_err();
        assert_eq!(
            failure,
            hypercircuit::GeometryMaterializationError::Dimension(error.clone())
        );
        assert_eq!(
            failure
                .source()
                .unwrap()
                .downcast_ref::<LayoutDimensionError>(),
            Some(&error)
        );
    }
}

/// The exact arithmetic receipt remains accessible even on the fluent path.
fn builder_error(error: LayoutDimensionError) -> DesignBuildError {
    let failure =
        DesignBuildError::UndecidedLayout(LayoutValidationIssue::Dimension(error.clone()));
    assert_eq!(
        failure
            .source()
            .unwrap()
            .downcast_ref::<LayoutDimensionError>(),
        Some(&error)
    );
    failure
}

/// The physical stack position distinguishes repeated names. A decided
/// zero or negative thickness still has its original defect diagnostic.
#[test]
fn layer_thickness() {
    let mut design = admission_design();
    let edit = line!() + 1;
    let layout = design.layout_mut();
    let mut layer = layout.stackup.layers[0].clone();
    layer.kind = hypercircuit::StackupLayerKind::Dielectric;
    layer.thickness = symbolic::symbolic_zero();
    layout.stackup.layers.push(layer);
    let error = sign_error(
        LayoutDimension::LayerThickness {
            index: 1,
            name: "F.Cu".into(),
        },
        &symbolic::symbolic_zero(),
    );
    refusal(&design, error, &[edit]);
    for value in [Real::zero(), -Real::one()] {
        design.layout_mut().stackup.layers[1].thickness = value;
        assert_eq!(
            design.check().layout.issues,
            [LayoutValidationIssue::NonPositiveLayerThickness(
                "F.Cu".into()
            )]
        );
    }
    design.layout_mut().stackup.layers[1].thickness = Real::one();
    assert!(design.check().is_valid());
}

/// Use a valid single-conductor span so a missing layer cannot mask a sign or fit.
#[track_caller]
fn via(land: Real, drill: Real) -> Via {
    Via::new(
        "hole",
        TraceLayer(0),
        TraceLayer(0),
        point(4, 4),
        land,
        drill,
    )
}

/// Distinguish an unknown drill fit from both allowed equality and an oversize bore.
#[test]
fn via_drill_fit() {
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    let error = fit_error(LayoutDimension::Via {
        via: ViaId::new("hole").unwrap(),
        check: ViaCheck::DrillFit,
    });
    rejected_edit(&mut design, builder_error(error.clone()), |d| {
        d.via(&net, via(1.into(), Real::one() + symbolic::symbolic_zero()))
    });
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidVia("hole".into()),
        |d| d.via(&net, via(1.into(), 2.into())),
    );
    let declaration = line!() + 1;
    design.via(&net, via(1.into(), 1.into())).unwrap();
    assert!(design.check().is_valid());
    let edit = line!() + 1;
    design.layout_mut().vias[0].drill_diameter = Real::one() + symbolic::symbolic_zero();
    refusal(&design, error, &[declaration, edit]);
}

/// Each opening includes two radial margins. Evaluate the back only after
/// the front passed. An exact zero opening remains invalid.
#[test]
fn mask_openings() {
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    let margin = symbolic::symbolic_zero() - Real::one();
    let opening = Real::from(2) + &margin + &margin;
    let mask = ViaMaskIntent {
        front: ViaMaskDisposition::Tented,
        back: ViaMaskDisposition::Open {
            margin: margin.clone(),
        },
    };
    let back = sign_error(
        LayoutDimension::Via {
            via: ViaId::new("hole").unwrap(),
            check: ViaCheck::BackOpening,
        },
        &opening,
    );
    rejected_edit(&mut design, builder_error(back), |d| {
        d.via(&net, via(2.into(), 1.into()).mask(mask))
    });
    let front = sign_error(
        LayoutDimension::ViaStyle {
            style: ViaStyleId::new("s").unwrap(),
            check: ViaCheck::FrontOpening,
        },
        &opening,
    );
    rejected_edit(&mut design, builder_error(front), |d| {
        d.via_style(ViaStyleRule::new("s", 2.into(), 1.into()).mask(ViaMaskIntent::open(margin)))
    });
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidViaStyle("s".into()),
        |d| {
            d.via_style(
                ViaStyleRule::new("s", 2.into(), 1.into()).mask(ViaMaskIntent::open(-Real::one())),
            )
        },
    );
}

/// A style's drill can lose its sign proof both before and after admission.
#[test]
fn style_drill_sign() {
    let mut design = admission_design();
    let error = sign_error(
        LayoutDimension::ViaStyle {
            style: ViaStyleId::new("s").unwrap(),
            check: ViaCheck::DrillDiameter,
        },
        &symbolic::symbolic_zero(),
    );
    rejected_edit(&mut design, builder_error(error.clone()), |d| {
        d.via_style(ViaStyleRule::new("s", 1.into(), symbolic::symbolic_zero()))
    });
    let declaration = line!() + 2;
    let style = design
        .via_style(ViaStyleRule::new("s", 2.into(), 1.into()))
        .unwrap();
    let edit = line!() + 1;
    design.layout_mut().rules.via_styles[0].drill_diameter = symbolic::symbolic_zero();
    refusal(&design, error.clone(), &[declaration, edit]);
    rejected_edit(&mut design, builder_error(error), |d| {
        d.net_class(NetClassRule::new("direct", []).preferred_via_style(&style))
    });
}

/// A net class consumes its nearest style, including direct edits to that
/// style. Overriding the reference is independent of the old definition.
#[test]
fn inherited_style() {
    let mut design = admission_design();
    let style = design
        .via_style(ViaStyleRule::new("s", 2.into(), 1.into()))
        .unwrap();
    let other = design
        .via_style(ViaStyleRule::new("t", 2.into(), 1.into()))
        .unwrap();
    let base = design
        .net_class(NetClassRule::new("base", []).preferred_via_style(&style))
        .unwrap();
    let child = |d: &mut Design| d.net_class(NetClassRule::new("child", []).parent(&base));
    design.layout_mut().rules.via_styles[0].drill_diameter = 3.into();
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidViaStyle("s".into()),
        child,
    );
    design
        .net_class(
            NetClassRule::new("override", [])
                .parent(&base)
                .preferred_via_style(&other),
        )
        .unwrap();
    let via = &mut design.layout_mut().rules.via_styles[0];
    via.land_diameter = Real::one();
    via.drill_diameter = Real::one() + symbolic::symbolic_zero();
    let error = fit_error(LayoutDimension::ViaStyle {
        style: style.id().clone(),
        check: ViaCheck::DrillFit,
    });
    rejected_edit(&mut design, builder_error(error), child);
    design.layout_mut().rules.via_styles[0].drill_diameter = Real::one();
    child(&mut design).unwrap();
    assert!(design.finish().is_ok());
}

/// Report the declaration supplying an unproved sign. Resolved children
/// must not publish a new use of the dimension.
#[test]
fn class_sign() {
    let mut design = admission_design();
    let error = |name: &str| {
        sign_error(
            LayoutDimension::NetClass {
                class: NetClassId::new(name).unwrap(),
                check: NetClassCheck::MinimumTraceWidth,
            },
            &symbolic::symbolic_zero(),
        )
    };
    rejected_edit(&mut design, builder_error(error("base")), |d| {
        d.net_class(NetClassRule::new("base", []).min_trace_width(symbolic::symbolic_zero()))
    });
    let declaration = line!() + 1;
    let rule = NetClassRule::new("base", []).min_trace_width(Real::one());
    let base = design.net_class(rule).unwrap();
    let edit = line!() + 1;
    design.layout_mut().rules.net_classes[0].min_trace_width = Some(symbolic::symbolic_zero());
    refusal(&design, error("base"), &[declaration, edit]);
    rejected_edit(&mut design, builder_error(error("child")), |d| {
        d.net_class(NetClassRule::new("child", []).parent(&base))
    });
}

/// Recompute signs only on the values surviving inheritance and overrides.
#[test]
fn inherited_value() {
    let mut design = admission_design();
    let base = design
        .net_class(NetClassRule::new("base", []).min_trace_width(Real::one()))
        .unwrap();
    let child = |d: &mut Design| d.net_class(NetClassRule::new("child", []).parent(&base));
    design.layout_mut().rules.net_classes[0].min_trace_width = Some(Real::zero());
    rejected_edit(
        &mut design,
        DesignBuildError::InvalidNetClass("child".into()),
        child,
    );
    design
        .net_class(
            NetClassRule::new("override", [])
                .parent(&base)
                .min_trace_width(2.into()),
        )
        .unwrap();
    design.layout_mut().rules.net_classes[0].min_trace_width = Some(Real::one());
    child(&mut design).unwrap();
    assert!(design.finish().is_ok());
}

/// Keep the historical layout issue while transporting its exact receipt
/// through placement, routing and materialization.
#[test]
fn effective_fit() {
    let mut design = admission_design();
    let class = design
        .net_class(NetClassRule::new("class", []).preferred_via_geometry(1.into(), 1.into()))
        .unwrap();
    let drill = Real::one() + symbolic::symbolic_zero();
    let (needed, stage) = admission_refusal(drill.clone(), Real::one());
    design.layout_mut().rules.net_classes[0].preferred_via_drill_diameter = Some(drill);
    assert_eq!(
        design.check().layout.issues,
        [LayoutValidationIssue::UndecidedViaDimensions {
            class: class.id().clone(),
            needed,
            stage
        }]
    );
    consumers(
        &design,
        fit_error(LayoutDimension::NetClass {
            class: class.id().clone(),
            check: NetClassCheck::ViaFit,
        }),
    );
}

/// Neither cancellation nor a prior denial can publish rational geometry.
/// A fresh scope can reuse the same names and successfully validate them.
#[test]
fn cancellation_and_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, consume, with_budget, with_cancellable_budget,
    };
    let mut design = admission_design();
    let net = design.signal("N").unwrap();
    let token = CancellationToken::new();
    let style = |d: &mut Design| d.via_style(ViaStyleRule::new("s", 2.into(), 1.into()));
    let class = |d: &mut Design| {
        d.net_class(NetClassRule::new("c", []).preferred_via_geometry(2.into(), 1.into()))
    };
    let hole = |d: &mut Design| d.via(&net, via(2.into(), 1.into()));
    let traces = design.source_map().clone();
    let result = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        let first = style(&mut design).unwrap_err();
        let error = consume(WorkKind::Cancellation, 0).unwrap_err();
        let denied = DesignBuildError::Circuit(CircuitError::WorkDenied(error));
        assert_eq!(first, denied);
        assert_eq!(design.source_map(), &traces);
        assert!(design.layout().rules.via_styles.is_empty());
        rejected_edit(&mut design, denied.clone(), style);
        rejected_edit(&mut design, denied.clone(), class);
        rejected_edit(&mut design, denied, hole);
    });
    assert_eq!(result.result.unwrap_err().kind(), WorkKind::Cancellation);
    style(&mut design).unwrap();
    class(&mut design).unwrap();
    let handle = hole(&mut design).unwrap();
    let stopped = with_budget(WorkBudget::ZERO, || {
        let error = consume(WorkKind::RootRefinement, 1).unwrap_err();
        let cause = LayoutDimensionError::WorkDenied {
            dimension: LayoutDimension::Via {
                via: handle.id().clone(),
                check: ViaCheck::LandDiameter,
            },
            error,
        };
        let report = design.check();
        assert!(
            report
                .layout
                .issues
                .contains(&LayoutValidationIssue::Dimension(cause.clone()))
        );
        assert_eq!(cause.source().unwrap().downcast_ref(), Some(&error));
        assert_eq!(
            report.layout.issues.first(),
            Some(&LayoutValidationIssue::Dimension(
                LayoutDimensionError::WorkDenied {
                    dimension: LayoutDimension::LayerThickness {
                        index: 0,
                        name: "F.Cu".into()
                    },
                    error,
                }
            ))
        );
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
    assert!(design.finish().is_ok());
}

#[path = "dimensions/tuning.rs"]
mod tuning;
