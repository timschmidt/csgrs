//! Check property resolution against exact source values, closed bounds and strict predicate receipts.

use hyperphysics::{
    ElasticDerivationReport, ExternalReplacementStatus, MaterialAssertion, MaterialPropertyGraph,
    MaterialPropertyKind, MaterialPropertyScope, MaterialState, PhysicsError,
    PropertyResolutionStatus, PropertyValue, Real, SourceSpec,
};
use hyperreal::Rational;
use proptest::prelude::*;

/// Construct a fixture integer without a floating-point conversion.
fn r(value: i32) -> Real {
    value.into()
}

/// Build a reduced exact ratio for the positive-denominator fixtures.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).unwrap())
}

/// Identify one row of the synthetic material datasheet.
fn source(locator: &str) -> SourceSpec {
    SourceSpec::new("test-datasheet", locator)
}

/// Create a solid-state assertion with no additional condition.
fn assertion(
    kind: MaterialPropertyKind,
    value: PropertyValue,
    unit: &str,
    locator: &str,
) -> MaterialAssertion {
    MaterialAssertion {
        kind,
        value,
        unit: unit.into(),
        state: MaterialState::Solid,
        condition: None,
        source: source(locator),
    }
}

/// Both sources remain visible when their density values agree.
#[test]
fn agreeing_exact_assertions_resolve_to_exact_known() {
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::Density,
        PropertyValue::exact_scalar(r(7850)),
        "kg/m^3",
        "density-a",
    ));
    graph.push(assertion(
        MaterialPropertyKind::Density,
        PropertyValue::exact_scalar(r(7850)),
        "kg/m^3",
        "density-b",
    ));

    let report = graph.resolve(&MaterialPropertyKind::Density);

    assert_eq!(report.status, PropertyResolutionStatus::ExactKnown);
    assert_eq!(report.value, Some(PropertyValue::exact_scalar(r(7850))));
    assert_eq!(report.sources.len(), 2);
}

/// Distinct exact conductivities give a certified conflict with no scalar.
#[test]
fn conflicting_exact_assertions_are_not_silently_averaged() {
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::ThermalConductivity,
        PropertyValue::exact_scalar(r(10)),
        "W/(m*K)",
        "conductivity-a",
    ));
    graph.push(assertion(
        MaterialPropertyKind::ThermalConductivity,
        PropertyValue::exact_scalar(r(11)),
        "W/(m*K)",
        "conductivity-b",
    ));

    let report = graph.resolve(&MaterialPropertyKind::ThermalConductivity);

    assert_eq!(report.status, PropertyResolutionStatus::Conflict);
    assert_eq!(report.scope, None);
    assert_eq!(report.value, None);
    assert!(
        report
            .evidence
            .iter()
            .any(|line| line.contains("conflicting"))
    );
}

/// A logarithm identity beyond the strict comparison retains its refinement request.
#[test]
fn structurally_distinct_unresolved_assertions_retain_the_predicate_receipt() {
    let mut graph = MaterialPropertyGraph::default();
    // ln(pi e) = ln(pi) + ln(e), but strict comparison cannot certify it:
    // hyperreal canonicalizes simpler identities such as pi + e = e + pi.
    let logarithm = (Real::pi() * Real::e()).ln().unwrap();
    let scaled_logarithm = Real::pi().ln().unwrap() + Real::e().ln().unwrap();
    assert_ne!(
        logarithm, scaled_logarithm,
        "fixture must use distinct structures"
    );

    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = hyperlimit::compare_reals(
        &logarithm,
        &scaled_logarithm,
        hyperlimit::PredicatePolicy::STRICT,
    ) else {
        panic!("fixture must exhaust strict comparison");
    };
    for (locator, value) in [
        ("logarithm", logarithm),
        ("scaled-logarithm", scaled_logarithm),
    ] {
        graph.push(assertion(
            MaterialPropertyKind::Custom("semantic-equality".into()),
            PropertyValue::exact_scalar(value),
            "1",
            locator,
        ));
    }

    let report = graph.resolve(&MaterialPropertyKind::Custom("semantic-equality".into()));
    assert_eq!(
        report.status,
        PropertyResolutionStatus::Undecided { needed, stage }
    );
    assert_eq!(report.value, None);
    assert!(
        report
            .evidence
            .iter()
            .any(|line| line.contains("could not be certified"))
    );

    // The unresolved first pair must not hide a later, independently disjoint assertion.
    graph.push(assertion(
        report.kind.clone(),
        PropertyValue::exact_scalar(r(0)),
        "1",
        "zero",
    ));
    let conflict = graph.resolve(&report.kind);
    assert_eq!(conflict.status, PropertyResolutionStatus::Conflict);
    assert_eq!(conflict.value, None);
}

/// A single closed band survives resolution and descending input fails admission.
#[test]
fn interval_values_are_validated_and_resolved_without_point_guessing() {
    let interval = PropertyValue::interval(r(3), r(5)).unwrap();
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::RefractiveIndex,
        interval.clone(),
        "1",
        "index-band",
    ));

    let report = graph.resolve(&MaterialPropertyKind::RefractiveIndex);

    assert_eq!(report.status, PropertyResolutionStatus::Interval);
    assert_eq!(report.scope.unwrap().unit, "1");
    assert_eq!(report.value, Some(interval));
    assert_eq!(
        PropertyValue::interval(r(6), r(5)),
        Err(PhysicsError::InvalidPropertyInterval)
    );
}

/// The fallback report preserves the proposed ratio and its replacement status.
#[test]
fn external_proposals_keep_replacement_status_visible() {
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::Viscosity,
        PropertyValue::external_proposal(q(3, 2), ExternalReplacementStatus::ReplacementPlanned),
        "Pa*s",
        "legacy-fit",
    ));

    let report = graph.resolve(&MaterialPropertyKind::Viscosity);

    assert_eq!(report.status, PropertyResolutionStatus::ExternalProposal);
    assert_eq!(report.scope.unwrap().unit, "Pa*s");
    assert_eq!(
        report.value,
        Some(PropertyValue::external_proposal(
            q(3, 2),
            ExternalReplacementStatus::ReplacementPlanned
        ))
    );
}

/// An inspected, empty datasheet cell supplies no value.
#[test]
fn unknown_assertions_do_not_create_defaults() {
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::ElectricalConductivity,
        PropertyValue::Unknown,
        "S/m",
        "missing-table-cell",
    ));

    let report = graph.resolve(&MaterialPropertyKind::ElectricalConductivity);

    assert_eq!(report.status, PropertyResolutionStatus::Unknown);
    assert_eq!(report.value, None);
}

/// Verify the exact isotropic result and attribution for both input constants.
#[test]
fn isotropic_shear_modulus_derivation_carries_sources_and_assumption() {
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::YoungModulus,
        PropertyValue::exact_scalar(r(200)),
        "GPa",
        "young",
    ));
    graph.push(assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::exact_scalar(q(1, 4)),
        "1",
        "poisson",
    ));

    let report: ElasticDerivationReport = graph.derive_isotropic_shear_modulus().unwrap().unwrap();

    assert_eq!(report.kind, MaterialPropertyKind::ShearModulus);
    assert_eq!(report.value, r(80));
    assert_eq!(report.sources, vec![source("young"), source("poisson")]);
    assert_eq!(
        report.scope,
        MaterialPropertyScope {
            unit: "GPa".into(),
            state: MaterialState::Solid,
            condition: None
        }
    );
    assert!(report.assumption.contains("isotropic"));
}

/// Check the positive modulus and nonsingular denominator requirements separately.
#[test]
fn invalid_elastic_constants_are_rejected() {
    let mut zero_young = MaterialPropertyGraph::default();
    zero_young.push(assertion(
        MaterialPropertyKind::YoungModulus,
        PropertyValue::exact_scalar(Real::zero()),
        "GPa",
        "zero-young",
    ));
    zero_young.push(assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::exact_scalar(q(1, 4)),
        "1",
        "poisson",
    ));

    assert_eq!(
        zero_young.derive_isotropic_shear_modulus(),
        Err(PhysicsError::InvalidElasticConstant)
    );

    let mut singular_poisson = MaterialPropertyGraph::default();
    singular_poisson.push(assertion(
        MaterialPropertyKind::YoungModulus,
        PropertyValue::exact_scalar(r(200)),
        "GPa",
        "young",
    ));
    singular_poisson.push(assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::exact_scalar(r(-1)),
        "1",
        "singular-poisson",
    ));

    assert_eq!(
        singular_poisson.derive_isotropic_shear_modulus(),
        Err(PhysicsError::InvalidElasticConstant)
    );
}

proptest! {
    /// Equal signed integer assertions share the exact value across the generated domain.
    #[test]
    fn generated_agreeing_exact_values_resolve(value in -10_000_i32..10_000_i32) {
        let mut graph = MaterialPropertyGraph::default();
        graph.push(assertion(
            MaterialPropertyKind::Custom("generated".into()),
            PropertyValue::exact_scalar(r(value)),
            "arb",
            "generated-a",
        ));
        graph.push(assertion(
            MaterialPropertyKind::Custom("generated".into()),
            PropertyValue::exact_scalar(r(value)),
            "arb",
            "generated-b",
        ));

        let report = graph.resolve(&MaterialPropertyKind::Custom("generated".into()));

        prop_assert_eq!(report.status, PropertyResolutionStatus::ExactKnown);
        prop_assert_eq!(report.value, Some(PropertyValue::exact_scalar(r(value))));
    }

    /// Every generated strictly positive bound inversion is invalid.
    #[test]
    fn generated_descending_intervals_are_rejected(lower in -10_000_i32..10_000_i32, gap in 1_i32..10_000_i32) {
        let upper = lower - gap;

        prop_assert_eq!(
            PropertyValue::interval(r(lower), r(upper)),
            Err(PhysicsError::InvalidPropertyInterval)
        );
    }
}

/// Reconcile both closed enclosures independently of insertion order.
#[test]
fn overlapping_intervals_resolve_to_the_common_enclosure() {
    for (a, b) in [((1, 5), (3, 7)), ((3, 7), (1, 5)), ((3, 8), (2, 3))] {
        let mut graph = MaterialPropertyGraph::default();
        for ((lo, hi), label) in [(a, "a"), (b, "b")] {
            graph.push(assertion(
                MaterialPropertyKind::Density,
                PropertyValue::interval(r(lo), r(hi)).unwrap(),
                "kg/m3",
                label,
            ));
        }
        let report = graph.resolve(&MaterialPropertyKind::Density);
        assert_eq!(report.status, PropertyResolutionStatus::Interval);
        assert_eq!(
            report.value,
            Some(PropertyValue::interval(r(a.0.max(b.0)), r(a.1.min(b.1))).unwrap())
        );
        assert_eq!(report.sources, vec![source("a"), source("b")]);
    }
}

/// Disjoint bands and an exact value outside a band contradict the combined assertions.
#[test]
fn disjoint_material_assertions_cannot_publish_a_value() {
    for other in [
        PropertyValue::interval(r(0), r(1)).unwrap(),
        PropertyValue::exact_scalar(r(1)),
    ] {
        for reverse in [false, true] {
            let mut values = [other.clone(), PropertyValue::interval(r(2), r(3)).unwrap()];
            if reverse {
                values.reverse();
            }
            let mut graph = MaterialPropertyGraph::default();
            for value in values {
                graph.push(assertion(
                    MaterialPropertyKind::Density,
                    value,
                    "u",
                    "source",
                ));
            }
            let report = graph.resolve(&MaterialPropertyKind::Density);
            assert_eq!(report.status, PropertyResolutionStatus::Conflict);
            assert!(report.value.is_none());
        }
    }
}

/// Direct public construction must undergo the same interval-order check as the constructor.
#[test]
fn a_reversed_public_interval_is_rejected_by_resolution() {
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::Density,
        PropertyValue::Interval {
            lower: Box::new(r(4)),
            upper: Box::new(r(3)),
        },
        "u",
        "edited",
    ));
    let report = graph.resolve(&MaterialPropertyKind::Density);
    assert_eq!(report.status, PropertyResolutionStatus::InvalidInterval);
    assert!(report.value.is_none());
}

/// Unit, material state and measurement condition independently delimit numeric consensus.
#[test]
fn incompatible_numeric_scopes_do_not_resolve() {
    let row = assertion(
        MaterialPropertyKind::Density,
        PropertyValue::exact_scalar(r(4)),
        "kg/m3",
        "one",
    );
    for other in [
        MaterialAssertion {
            unit: "g/cm3".into(),
            ..row.clone()
        },
        MaterialAssertion {
            state: MaterialState::Liquid,
            ..row.clone()
        },
        MaterialAssertion {
            condition: Some("boiling".into()),
            ..row.clone()
        },
    ] {
        let mut graph = MaterialPropertyGraph::default();
        graph.push(row.clone());
        graph.push(other);
        let report = graph.resolve(&row.kind);
        assert_eq!(report.status, PropertyResolutionStatus::IncompatibleScope);
        assert_eq!(report.value, None);
    }
}

/// A common endpoint admits an asserted scalar in either source order.
#[test]
fn exact_endpoint_satisfies_a_closed_band() {
    for reverse in [true, false] {
        let mut rows = [
            assertion(
                MaterialPropertyKind::Density,
                PropertyValue::exact_scalar(r(3)),
                " u ",
                "scalar",
            ),
            assertion(
                MaterialPropertyKind::Density,
                PropertyValue::interval(r(2), r(3)).unwrap(),
                "u",
                "band",
            ),
        ];
        if reverse {
            rows.reverse();
        }
        let mut graph = MaterialPropertyGraph::default();
        for row in rows {
            graph.push(row);
        }
        let report = graph.resolve(&MaterialPropertyKind::Density);
        assert_eq!(report.status, PropertyResolutionStatus::ExactKnown);
        assert_eq!(report.value, Some(PropertyValue::exact_scalar(r(3))));
    }
}

/// Unseparated lower bounds can share a tighter bound or coexist with a proved contradiction.
#[test]
fn a_decisive_later_source_survives_an_unresolved_comparison() {
    let a = (Real::pi() * Real::e()).ln().unwrap();
    let b = Real::pi().ln().unwrap() + Real::e().ln().unwrap();
    assert_eq!(
        hyperlimit::compare_reals(&a, &b, hyperlimit::PredicatePolicy::STRICT).value(),
        None
    );
    for (last, expected) in [
        (
            PropertyValue::interval(r(4), r(5)).unwrap(),
            Some(PropertyValue::interval(r(4), r(5)).unwrap()),
        ),
        (
            PropertyValue::exact_scalar(r(3)),
            Some(PropertyValue::exact_scalar(r(3))),
        ),
        (PropertyValue::interval(r(0), r(1)).unwrap(), None),
    ] {
        let mut graph = MaterialPropertyGraph::default();
        for value in [
            PropertyValue::interval(a.clone(), r(6)).unwrap(),
            PropertyValue::interval(b.clone(), r(6)).unwrap(),
            last,
        ] {
            graph.push(assertion(
                MaterialPropertyKind::Density,
                value,
                "u",
                "bound",
            ));
        }
        let report = graph.resolve(&MaterialPropertyKind::Density);
        if expected.is_none() {
            assert_eq!(report.status, PropertyResolutionStatus::Conflict);
        }
        assert_eq!(report.value, expected);
    }
}

/// A shear modulus can combine only measurements at the same state and condition,
/// and the Poisson ratio must be a dimensionless fraction.
#[test]
fn shear_requires_comparable_measurements() {
    let young = assertion(
        MaterialPropertyKind::YoungModulus,
        PropertyValue::exact_scalar(r(200)),
        "GPa",
        "young",
    );
    let poisson = assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::exact_scalar(q(1, 4)),
        "1",
        "poisson",
    );
    for other in [
        MaterialAssertion {
            state: MaterialState::Cured,
            ..poisson.clone()
        },
        MaterialAssertion {
            condition: Some("cold".into()),
            ..poisson.clone()
        },
        MaterialAssertion {
            unit: "%".into(),
            ..poisson
        },
    ] {
        let mut graph = MaterialPropertyGraph::default();
        graph.push(young.clone());
        graph.push(other.clone());
        let Err(PhysicsError::IncompatibleElasticScope {
            young_modulus,
            poisson_ratio,
        }) = graph.derive_isotropic_shear_modulus()
        else {
            panic!("expected incompatible measurement scopes");
        };
        assert_eq!(young_modulus.unit, "GPa");
        assert_eq!(young_modulus.state, MaterialState::Solid);
        assert_eq!(young_modulus.condition, None);
        assert_eq!(poisson_ratio.unit, other.unit);
        assert_eq!(poisson_ratio.state, other.state);
        assert_eq!(poisson_ratio.condition, other.condition);
    }
}

/// A conflicting input remains a diagnostic even when the other input is absent.
#[test]
fn shear_preserves_each_input_resolution() {
    let mut graph = MaterialPropertyGraph::default();
    for value in [r(10), r(20)] {
        graph.push(assertion(
            MaterialPropertyKind::YoungModulus,
            PropertyValue::exact_scalar(value),
            "GPa",
            "young",
        ));
    }
    assert_eq!(
        graph.derive_isotropic_shear_modulus(),
        Err(PhysicsError::UnresolvedElasticInputs {
            young_modulus: PropertyResolutionStatus::Conflict,
            poisson_ratio: PropertyResolutionStatus::Unknown,
        })
    );
    graph.push(assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::interval(r(0), r(1)).unwrap(),
        "1",
        "band",
    ));
    assert_eq!(
        graph.derive_isotropic_shear_modulus(),
        Err(PhysicsError::UnresolvedElasticInputs {
            young_modulus: PropertyResolutionStatus::Conflict,
            poisson_ratio: PropertyResolutionStatus::Interval,
        })
    );
}

/// A missing modulus is optional, but an unresolved order in the ratio must survive that absence.
#[test]
fn shear_separates_missing_data_from_an_undecided_ratio() {
    let mut graph = MaterialPropertyGraph::default();
    assert_eq!(graph.derive_isotropic_shear_modulus(), Ok(None));
    let a = (Real::pi() * Real::e()).ln().unwrap();
    let b = Real::pi().ln().unwrap() + Real::e().ln().unwrap();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        hyperlimit::compare_reals(&a, &b, hyperlimit::PredicatePolicy::STRICT)
    else {
        panic!("expected undecided equality")
    };
    graph.push(assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::exact_scalar(a),
        "1",
        "a",
    ));
    assert_eq!(graph.derive_isotropic_shear_modulus(), Ok(None));
    graph.push(assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::exact_scalar(b),
        "1",
        "b",
    ));
    assert_eq!(
        graph.derive_isotropic_shear_modulus(),
        Err(PhysicsError::UnresolvedElasticInputs {
            young_modulus: PropertyResolutionStatus::Unknown,
            poisson_ratio: PropertyResolutionStatus::Undecided { needed, stage },
        })
    );
}

/// Published metadata follows the numeric measurements even when unknown or proposed rows precede them.
#[test]
fn shear_preserves_the_scope_of_the_supporting_measurements() {
    let mut graph = MaterialPropertyGraph::default();
    graph.push(assertion(
        MaterialPropertyKind::YoungModulus,
        PropertyValue::external_proposal(r(5), ExternalReplacementStatus::Temporary),
        "bar",
        "fallback",
    ));
    graph.push(assertion(
        MaterialPropertyKind::PoissonRatio,
        PropertyValue::Unknown,
        "percent",
        "missing",
    ));
    for (kind, value, unit, name) in [
        (MaterialPropertyKind::YoungModulus, r(20), " MPa ", "E"),
        (MaterialPropertyKind::PoissonRatio, q(1, 4), " 1 ", "nu"),
    ] {
        let mut row = assertion(kind, PropertyValue::exact_scalar(value), unit, name);
        row.state = MaterialState::Cured;
        row.condition = Some("room temperature".into());
        graph.push(row);
    }
    let derived = graph.derive_isotropic_shear_modulus().unwrap().unwrap();
    assert_eq!(derived.value, r(8));
    assert_eq!(
        derived.scope,
        MaterialPropertyScope {
            unit: "MPa".into(),
            state: MaterialState::Cured,
            condition: Some("room temperature".into())
        }
    );
    assert_eq!(
        derived.sources,
        vec![
            source("fallback"),
            source("E"),
            source("missing"),
            source("nu")
        ]
    );
}
