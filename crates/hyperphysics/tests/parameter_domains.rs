//! Check public parameter admission against strict predicate receipts.

use hyperphysics::{
    ContactMaterial, ElectromagneticMaterial, FluidMaterial, PhotochemicalConcentrations,
    PhysicsError, ReactionDiffusionState, Real, ThermalMaterial,
};

/// A vanishing sine-addition identity plus an exact positive perturbation below
/// the strict refinement floor. It is mathematically inside both open bounds.
fn interior_near_zero() -> Real {
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    zero + Real::new("1e-700".parse().unwrap())
}

/// Both sign guards must distinguish unresolved positive inputs from invalid data.
#[test]
fn shared_material_sign_guards_preserve_uncertainty() {
    let x = interior_near_zero();
    let outcome = hyperlimit::classify_real_sign(&x, hyperlimit::PredicatePolicy::STRICT);
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } = outcome else {
        panic!("expected unresolved sign, got {outcome:?}")
    };
    for (actual, parameter) in [
        (
            ThermalMaterial::new("thermal", x.clone()).unwrap_err(),
            "conductivity",
        ),
        (
            ElectromagneticMaterial::new("EM", x.clone(), Real::one(), Real::zero()).unwrap_err(),
            "permittivity",
        ),
        (
            FluidMaterial::new("fluid", Real::one(), x).unwrap_err(),
            "viscosity",
        ),
    ] {
        assert_eq!(
            actual,
            PhysicsError::UndecidedParameter {
                parameter,
                needed,
                stage
            }
        );
    }
}

/// Fractions strictly inside either endpoint can still require refinement.
#[test]
fn fraction_bounds_preserve_uncertainty() {
    let near_zero = interior_near_zero();
    for (value, bound) in [
        (near_zero.clone(), Real::zero()),
        (Real::one() - near_zero, Real::one()),
    ] {
        let outcome =
            hyperlimit::compare_reals(&value, &bound, hyperlimit::PredicatePolicy::STRICT);
        let hyperlimit::PredicateOutcome::Unknown { needed, stage } = outcome else {
            panic!("expected unresolved endpoint, got {outcome:?}")
        };
        let concentrations =
            PhotochemicalConcentrations::new(Real::one(), Real::one(), Real::zero(), Real::zero())
                .unwrap();
        let state = ReactionDiffusionState::new(
            "process",
            concentrations,
            value.clone(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        );
        assert_eq!(
            state.unwrap_err(),
            PhysicsError::UndecidedParameter {
                parameter: "monomer_conversion",
                needed,
                stage
            }
        );
        assert_eq!(
            ContactMaterial::new("contact", Real::one(), value).unwrap_err(),
            PhysicsError::UndecidedParameter {
                parameter: "restitution",
                needed,
                stage
            }
        );
    }
}
