//! First-pass impedance estimates for stackup-aware readiness checks.
//!
//! This module intentionally implements only narrow, auditable subsets of
//! impedance review: single-ended outer-layer microstrip over the next copper
//! reference layer, centered single-ended stripline between adjacent copper
//! references, and equal-width edge-coupled differential forms over those two
//! geometries. It is a readiness screen for obvious width/stackup mismatch, not
//! a substitute for field solving, fabricator stackup tuning, or frequency-
//! dependent roughness/loss review.

use crate::Scalar;
use crate::constraint_policy::{StackupConfig, StackupLayerConfig, StackupLayerKind};
use crate::scalar::{scalar, try_compare, try_divide};

/// Missing or out-of-model data yields `Ok(None)`. An arithmetic refusal
/// or undecided STRICT predicate blocks the check with its diagnostic.
type Estimate<T> = Result<Option<T>, crate::PcbGeometryUncertainty>;

/// Keep the native error from a transcendental operation on the model inputs.
fn model_error(problem: hyperreal::Problem) -> crate::PcbGeometryUncertainty {
    crate::operations::failure("impedance-model", None, problem)
}

/// Summary of a supported trace impedance estimate.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct TraceImpedanceEstimate {
    /// Estimated characteristic impedance in ohms.
    pub(super) impedance_ohms: Scalar,
    /// Analytical model used for the estimate.
    pub(super) model: ImpedanceModel,
    /// Parsed conductor width in the same units as the stackup thickness.
    pub(super) trace_width: Scalar,
    /// Model dielectric height in stackup units.
    ///
    /// For outer microstrip this is the height to the adjacent reference
    /// copper. For centered stripline this is the total spacing between the two
    /// adjacent reference copper layers.
    pub(super) dielectric_height: Scalar,
    /// Relative dielectric constant used by the estimate.
    pub(super) dielectric_constant: Scalar,
}

/// Analytical model used by [`TraceImpedanceEstimate`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub(super) enum ImpedanceModel {
    /// Outer-layer single-ended microstrip over the next copper reference layer.
    OuterMicrostrip,
    /// Centered single-ended stripline between adjacent copper reference layers.
    CenteredStripline,
}

/// Summary of a supported equal-width differential-pair estimate.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct DifferentialImpedanceEstimate {
    /// Estimated odd-mode differential impedance in ohms.
    pub(super) impedance_ohms: Scalar,
    /// Analytical model used for the estimate.
    pub(super) model: DifferentialImpedanceModel,
    /// Equal parsed width of each member conductor.
    pub(super) trace_width: Scalar,
    /// Edge-to-edge spacing between member conductors.
    pub(super) pair_gap: Scalar,
    /// Reference dielectric height used to normalize width and gap.
    pub(super) dielectric_height: Scalar,
    /// Relative dielectric constant used by the estimate.
    pub(super) dielectric_constant: Scalar,
}

/// Analytical coupled-line model used by [`DifferentialImpedanceEstimate`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub(super) enum DifferentialImpedanceModel {
    /// Equal-width edge-coupled microstrip over the adjacent reference plane.
    EdgeCoupledOuterMicrostrip,
    /// Equal-width edge-coupled centered stripline between reference planes.
    EdgeCoupledCenteredStripline,
}

/// Estimate single-ended impedance for supported stackup/layer combinations.
///
/// Require positive width and Dk, a unique nonblank trimmed copper name
/// and positive dielectric spacings. Use the neighboring copper entries
/// as assumed reference planes without checking net or plane continuity.
/// A missing prerequisite or off-center internal trace has no estimate.
/// Undecided comparisons and arithmetic failures propagate to the caller.
pub(super) fn estimate_single_ended_impedance(
    stackup: &StackupConfig,
    layer_name: &str,
    trace_width: Scalar,
) -> Estimate<TraceImpedanceEstimate> {
    if try_compare(&trace_width, &Scalar::zero())?.is_le() {
        return Ok(None);
    }
    let Some(dielectric_constant) = stackup.material_dielectric_constant.as_ref() else {
        return Ok(None);
    };
    if try_compare(dielectric_constant, &Scalar::zero())?.is_le() || layer_name.trim().is_empty() {
        return Ok(None);
    }
    let copper = stackup
        .layers
        .iter()
        .enumerate()
        .filter_map(|(index, layer)| (layer.kind == StackupLayerKind::Copper).then_some(index))
        .collect::<Vec<_>>();
    let mut matches = copper
        .iter()
        .enumerate()
        .filter(|&(_, &index)| stackup.layers[index].name.trim() == layer_name.trim());
    let Some((order, &signal)) = matches.next() else {
        return Ok(None);
    };
    if matches.next().is_some() || copper.len() < 2 {
        return Ok(None);
    }
    let height = |reference| dielectric_height_between(&stackup.layers, signal, reference);
    let (model, dielectric_height, impedance) = if order == 0 || order + 1 == copper.len() {
        let reference = if order == 0 {
            copper[1]
        } else {
            copper[order - 1]
        };
        let Some(h) = height(reference)? else {
            return Ok(None);
        };
        let z = microstrip_ohms(&trace_width, &h, dielectric_constant)?;
        (ImpedanceModel::OuterMicrostrip, h, z)
    } else {
        let Some(upper) = height(copper[order - 1])? else {
            return Ok(None);
        };
        let Some(lower) = height(copper[order + 1])? else {
            return Ok(None);
        };
        if !approximately_centered_between_planes(&upper, &lower)? {
            return Ok(None);
        }
        let h = upper + lower;
        let z = wheeler_centered_stripline_ohms(&trace_width, &h, dielectric_constant)?;
        (ImpedanceModel::CenteredStripline, h, z)
    };
    Ok(impedance.map(|impedance_ohms| TraceImpedanceEstimate {
        impedance_ohms,
        model,
        trace_width,
        dielectric_height,
        dielectric_constant: dielectric_constant.clone(),
    }))
}

/// Estimate equal-width edge-coupled differential impedance.
///
/// The retained width/gap/height ratios are restricted to the normalized
/// geometry range used by coupled-line compact models (`0.1..=10`) and Dk is
/// restricted to `1..=18`. The zero-thickness single-line estimate supplies
/// the uncoupled impedance. The edge-coupling corrections are the differential
/// microstrip and stripline screening equations documented by Lattice in
/// *PCB Layout Recommendations for BGA Packages* (HB1011, equations 6 and 7)
/// and by Texas Instruments in *High-Speed Layout Guidelines* (SLLA311). For
/// centered stripline, their `H` is the trace-to-plane height rather than the
/// total reference-plane spacing retained by the single-ended model.
///
/// This remains a static release-readiness estimate; conductor thickness,
/// mask, roughness, frequency dispersion, weave, and fabricator tuning are
/// intentionally not inferred. Return no estimate for unsupported geometry
/// and propagate failures to decide a model bound or compute the correction.
pub(super) fn estimate_equal_width_differential_impedance(
    stackup: &StackupConfig,
    layer_name: &str,
    trace_width: Scalar,
    pair_gap: Scalar,
) -> Estimate<DifferentialImpedanceEstimate> {
    if try_compare(&pair_gap, &Scalar::zero())?.is_le() {
        return Ok(None);
    }
    let Some(single) = estimate_single_ended_impedance(stackup, layer_name, trace_width.clone())?
    else {
        return Ok(None);
    };
    let (model, dielectric_height, amplitude, decay) = match single.model {
        ImpedanceModel::OuterMicrostrip => (
            DifferentialImpedanceModel::EdgeCoupledOuterMicrostrip,
            single.dielectric_height.clone(),
            scalar("0.48"),
            scalar("0.96"),
        ),
        ImpedanceModel::CenteredStripline => (
            DifferentialImpedanceModel::EdgeCoupledCenteredStripline,
            crate::scalar::half(&single.dielectric_height),
            scalar("0.347"),
            scalar("2.9"),
        ),
    };
    let width_ratio = try_divide(&trace_width, &dielectric_height)?;
    let gap_ratio = try_divide(&pair_gap, &dielectric_height)?;
    if try_compare(&width_ratio, &scalar("0.1"))?.is_lt()
        || try_compare(&width_ratio, &scalar("10"))?.is_gt()
        || try_compare(&gap_ratio, &scalar("0.1"))?.is_lt()
        || try_compare(&gap_ratio, &scalar("10"))?.is_gt()
        || try_compare(&single.dielectric_constant, &Scalar::one())?.is_lt()
        || try_compare(&single.dielectric_constant, &scalar("18"))?.is_gt()
    {
        return Ok(None);
    }

    let coupling = Scalar::one() - amplitude * (-decay * gap_ratio).exp().map_err(model_error)?;
    if try_compare(&coupling, &Scalar::zero())?.is_le()
        || try_compare(&coupling, &Scalar::one())?.is_ge()
    {
        return Ok(None);
    }
    let impedance_ohms = scalar("2") * single.impedance_ohms * coupling;
    Ok(try_compare(&impedance_ohms, &Scalar::zero())?
        .is_gt()
        .then_some(DifferentialImpedanceEstimate {
            impedance_ohms,
            model,
            trace_width,
            pair_gap,
            dielectric_height,
            dielectric_constant: single.dielectric_constant,
        }))
}

/// Sum positive core, prepreg and dielectric thicknesses strictly between
/// distinct in-bounds copper indices, in either direction. Other layer kinds
/// do not contribute. Empty or incomplete intervals have no usable height.
fn dielectric_height_between(
    layers: &[StackupLayerConfig],
    signal_index: usize,
    reference_index: usize,
) -> Estimate<Scalar> {
    let (start, end) = if signal_index < reference_index {
        (signal_index + 1, reference_index)
    } else {
        (reference_index + 1, signal_index)
    };
    let mut height = Scalar::zero();
    for layer in &layers[start..end] {
        if !matches!(
            layer.kind,
            StackupLayerKind::Dielectric | StackupLayerKind::Core | StackupLayerKind::Prepreg
        ) {
            continue;
        }
        let Some(thickness) = layer.dielectric_thickness.as_ref() else {
            return Ok(None);
        };
        if try_compare(thickness, &Scalar::zero())?.is_le() {
            return Ok(None);
        }
        height += thickness;
    }

    Ok(try_compare(&height, &Scalar::zero())?
        .is_gt()
        .then_some(height))
}

/// Quasi-static zero-thickness microstrip screen for positive width, plane
/// distance and Dk. For `u = width / height < 1` the correction `0.04(1-u)²`
/// multiplies the same dielectric contrast as the inverse square root
/// ([Eq. 2.3](https://repository.gatech.edu/server/api/core/bitstreams/ef77525d-ace8-48bd-99c3-ed6bf35307b3/content#page=39)).
/// Use the logarithmic branch through unity, then the wide-strip expression.
fn microstrip_ohms(
    trace_width: &Scalar,
    dielectric_height: &Scalar,
    dielectric_constant: &Scalar,
) -> Estimate<Scalar> {
    if try_compare(trace_width, &Scalar::zero())?.is_le()
        || try_compare(dielectric_height, &Scalar::zero())?.is_le()
        || try_compare(dielectric_constant, &Scalar::zero())?.is_le()
    {
        return Ok(None);
    }

    let width_to_height = try_divide(trace_width, dielectric_height)?;
    if try_compare(&width_to_height, &Scalar::zero())?.is_le() {
        return Ok(None);
    }

    let correction = if try_compare(&width_to_height, &Scalar::one())?.is_lt() {
        let difference = Scalar::one() - &width_to_height;
        scalar("0.04") * (&difference * &difference)
    } else {
        Scalar::zero()
    };
    let mean_dielectric = crate::scalar::half(&(dielectric_constant + Scalar::one()));
    let contrast = crate::scalar::half(&(dielectric_constant - Scalar::one()));
    let reciprocal_term = try_divide(&scalar("12"), &width_to_height)?;
    let root_factor = (Scalar::one() + reciprocal_term)
        .pow(scalar("-0.5"))
        .map_err(model_error)?;
    let effective_dielectric_constant = mean_dielectric + contrast * (root_factor + correction);
    let dielectric_root = effective_dielectric_constant.sqrt().map_err(model_error)?;

    let impedance = if try_compare(&width_to_height, &Scalar::one())?.is_le() {
        let scale = try_divide(&scalar("60"), &dielectric_root)?;
        let reciprocal_width = try_divide(&scalar("8"), &width_to_height)?;
        let logarithm = (reciprocal_width + scalar("0.25") * &width_to_height)
            .ln()
            .map_err(model_error)?;
        scale * logarithm
    } else {
        let logarithm = (&width_to_height + scalar("1.444"))
            .ln()
            .map_err(model_error)?;
        let shape = &width_to_height + scalar("1.393") + scalar("0.667") * logarithm;
        try_divide(&(scalar("120") * Scalar::pi()), &(dielectric_root * shape))?
    };

    Ok(try_compare(&impedance, &Scalar::zero())?
        .is_gt()
        .then_some(impedance))
}

/// Accept positive side heights differing by at most 10% of their mean.
/// Propagate uncertainty at either the positivity or the centering boundary.
fn approximately_centered_between_planes(
    upper_height: &Scalar,
    lower_height: &Scalar,
) -> Result<bool, crate::PcbGeometryUncertainty> {
    if try_compare(upper_height, &Scalar::zero())?.is_le()
        || try_compare(lower_height, &Scalar::zero())?.is_le()
    {
        return Ok(false);
    }
    let average = crate::scalar::half(&(upper_height + lower_height));
    Ok(try_compare(
        &(upper_height - lower_height).abs(),
        &(average * scalar("0.10")),
    )?
    .is_le())
}

/// Estimate a centered, zero-thickness strip using full plane spacing `b`
/// and `30π / (√Dk (w/b + 0.441))`. Nonpositive data has no estimate.
fn wheeler_centered_stripline_ohms(
    trace_width: &Scalar,
    plane_spacing: &Scalar,
    dielectric_constant: &Scalar,
) -> Estimate<Scalar> {
    if try_compare(trace_width, &Scalar::zero())?.is_le()
        || try_compare(plane_spacing, &Scalar::zero())?.is_le()
        || try_compare(dielectric_constant, &Scalar::zero())?.is_le()
    {
        return Ok(None);
    }

    let width_to_spacing = try_divide(trace_width, plane_spacing)?;
    if try_compare(&width_to_spacing, &Scalar::zero())?.is_le() {
        return Ok(None);
    }

    // Cohn and Wheeler give the shielded stripline foundation that later CAD
    // tools refine with thickness and roughness corrections. This expression is
    // the common zero-thickness centered-strip first-pass form used here only to
    // flag obvious net-class/stackup mismatches before fabricator field solving.
    let numerator = scalar("30") * Scalar::pi();
    let dielectric_root = dielectric_constant.clone().sqrt().map_err(model_error)?;
    let denominator = dielectric_root * (width_to_spacing + scalar("0.441"));
    let impedance = try_divide(&numerator, &denominator)?;
    Ok(try_compare(&impedance, &Scalar::zero())?
        .is_gt()
        .then_some(impedance))
}

/// Model boundaries and independent numerical checks for both stack geometries.
#[cfg(test)]
mod tests {
    use super::*;

    /// Keep the chosen thickness and copper metadata independent in a test layer.
    fn layer(
        name: &str,
        kind: StackupLayerKind,
        copper_weight_oz: Option<Scalar>,
        dielectric_thickness: Option<Scalar>,
    ) -> StackupLayerConfig {
        StackupLayerConfig {
            name: name.to_string(),
            kind,
            copper_weight_oz,
            dielectric_thickness,
        }
    }

    /// At w/h = 1/2, εeff is 1 or 3.42. Bound 60 ln(129/8) / √εeff independently.
    #[test]
    fn narrow_microstrip_scales_the_correction_with_dielectric_contrast() {
        for (dk, low, high) in [
            ("1", "166.82225176", "166.82225177"),
            ("5", "90.20714252", "90.20714253"),
        ] {
            let stackup = StackupConfig {
                material_dielectric_constant: Some(scalar(dk)),
                layers: vec![
                    layer("F.Cu", StackupLayerKind::Copper, None, None),
                    layer("Core", StackupLayerKind::Core, None, Some(scalar("0.25"))),
                    layer("B.Cu", StackupLayerKind::Copper, None, None),
                ],
                ..Default::default()
            };
            let estimate = estimate_single_ended_impedance(&stackup, "F.Cu", scalar("0.125"))
                .unwrap()
                .expect("supported");
            assert!(crate::scalar::gt(&estimate.impedance_ohms, &scalar(low)));
            assert!(crate::scalar::lt(&estimate.impedance_ohms, &scalar(high)));
        }
    }

    /// Include exact endpoints of the gap range but reject a denied
    /// comparison there. Budget refusal must not poison the retry.
    #[test]
    fn pair_gap_boundary_requires_evidence_and_allows_retry() {
        let stackup = StackupConfig {
            material_dielectric_constant: Some(Scalar::one()),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, None, None),
                layer(
                    "core",
                    StackupLayerKind::Dielectric,
                    None,
                    Some(Scalar::one()),
                ),
                layer("B.Cu", StackupLayerKind::Copper, None, None),
            ],
            ..Default::default()
        };
        let estimate =
            |gap| estimate_equal_width_differential_impedance(&stackup, "F.Cu", Scalar::one(), gap);
        assert!(estimate(scalar("10")).unwrap().is_some());
        assert!(estimate(scalar("10.01")).unwrap().is_none());
        assert!(
            estimate(scalar("0.1") + crate::test_support::terminal_zero(Scalar::zero())).is_err()
        );
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                assert!(
                    estimate(scalar("0.1"))
                        .unwrap_err()
                        .detail
                        .contains("work budget exhausted")
                );
            },
        );
        assert!(denied.result.is_err());
        assert!(estimate(scalar("0.1")).unwrap().is_some());
    }

    /// Bracket the nominal outer trace and check the reported inputs.
    #[test]
    fn outer_microstrip_estimate_matches_expected_fr4_range() {
        let stackup = StackupConfig {
            material_dielectric_constant: Some(scalar("4.2")),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer(
                    "Prepreg",
                    StackupLayerKind::Prepreg,
                    None,
                    Some(scalar("0.18")),
                ),
                layer("B.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
            ],
            ..StackupConfig::default()
        };

        let estimate = estimate_single_ended_impedance(&stackup, "F.Cu", scalar("0.32"))
            .unwrap()
            .expect("two-layer FR-4 stackup should support outer microstrip");

        assert_eq!(estimate.model, ImpedanceModel::OuterMicrostrip);
        assert_eq!(estimate.trace_width, scalar("0.32"));
        assert_eq!(estimate.dielectric_height, scalar("0.18"));
        assert_eq!(estimate.dielectric_constant, scalar("4.2"));
        assert!(
            crate::scalar::ge(&estimate.impedance_ohms, &scalar("48"))
                && crate::scalar::le(&estimate.impedance_ohms, &scalar("58")),
            "estimated impedance {} should stay in a plausible FR-4 range",
            estimate.impedance_ohms
        );
    }

    /// Mirror a two-layer stack and require the same estimate from either side.
    #[test]
    fn bottom_outer_microstrip_uses_previous_copper_reference() {
        let stackup = StackupConfig {
            material_dielectric_constant: Some(scalar("4.2")),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer("Core", StackupLayerKind::Core, None, Some(scalar("0.18"))),
                layer("B.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
            ],
            ..StackupConfig::default()
        };

        let top = estimate_single_ended_impedance(&stackup, "F.Cu", scalar("0.32"))
            .unwrap()
            .expect("top layer should use the next copper reference");
        let bottom = estimate_single_ended_impedance(&stackup, "B.Cu", scalar("0.32"))
            .unwrap()
            .expect("bottom layer should use the previous copper reference");

        assert_eq!(top.impedance_ohms, bottom.impedance_ohms);
        assert_eq!(bottom.dielectric_height, scalar("0.18"));
        assert_eq!(bottom.model, ImpedanceModel::OuterMicrostrip);
    }

    /// Check the total reference spacing and the centered-stripline range.
    #[test]
    fn centered_stripline_estimate_matches_expected_fr4_range() {
        let stackup = StackupConfig {
            material_dielectric_constant: Some(scalar("4.2")),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer(
                    "Prepreg",
                    StackupLayerKind::Prepreg,
                    None,
                    Some(scalar("0.18")),
                ),
                layer(
                    "In1.Cu",
                    StackupLayerKind::Copper,
                    Some(scalar("1.0")),
                    None,
                ),
                layer("Core", StackupLayerKind::Core, None, Some(scalar("0.18"))),
                layer("B.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
            ],
            ..StackupConfig::default()
        };

        let estimate = estimate_single_ended_impedance(&stackup, "In1.Cu", scalar("0.17"))
            .unwrap()
            .expect("centered inner layer should support stripline estimate");

        assert_eq!(estimate.model, ImpedanceModel::CenteredStripline);
        assert_eq!(estimate.trace_width, scalar("0.17"));
        assert_eq!(estimate.dielectric_height, scalar("0.36"));
        assert!(
            crate::scalar::ge(&estimate.impedance_ohms, &scalar("48"))
                && crate::scalar::le(&estimate.impedance_ohms, &scalar("54")),
            "estimated stripline impedance {} should stay in a plausible FR-4 range",
            estimate.impedance_ohms
        );
    }

    /// Reject missing reference, missing Dk and an asymmetric internal stack.
    #[test]
    fn estimate_rejects_inner_or_underdefined_stackups() {
        let missing_reference = StackupConfig {
            material_dielectric_constant: Some(scalar("4.2")),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer("Core", StackupLayerKind::Core, None, Some(scalar("1.5"))),
            ],
            ..StackupConfig::default()
        };
        assert!(
            estimate_single_ended_impedance(&missing_reference, "F.Cu", scalar("0.3"))
                .unwrap()
                .is_none()
        );

        let missing_dielectric_constant = StackupConfig {
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer("Core", StackupLayerKind::Core, None, Some(scalar("0.18"))),
                layer("B.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
            ],
            ..StackupConfig::default()
        };
        assert!(
            estimate_single_ended_impedance(&missing_dielectric_constant, "F.Cu", scalar("0.3"))
                .unwrap()
                .is_none()
        );

        let inner_layer = StackupConfig {
            material_dielectric_constant: Some(scalar("4.2")),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer(
                    "Prepreg",
                    StackupLayerKind::Prepreg,
                    None,
                    Some(scalar("0.12")),
                ),
                layer(
                    "In1.Cu",
                    StackupLayerKind::Copper,
                    Some(scalar("1.0")),
                    None,
                ),
                layer("Core", StackupLayerKind::Core, None, Some(scalar("0.40"))),
                layer("B.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
            ],
            ..StackupConfig::default()
        };
        assert!(
            estimate_single_ended_impedance(&inner_layer, "In1.Cu", scalar("0.3"))
                .unwrap()
                .is_none()
        );
    }

    /// Check ordinary coupling and rejection below the normalized gap floor.
    #[test]
    fn equal_width_outer_microstrip_pair_estimate_tracks_gap_coupling() {
        let stackup = StackupConfig {
            material_dielectric_constant: Some(scalar("4.2")),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer(
                    "Prepreg",
                    StackupLayerKind::Prepreg,
                    None,
                    Some(scalar("0.18")),
                ),
                layer("B.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
            ],
            ..StackupConfig::default()
        };

        let estimate = estimate_equal_width_differential_impedance(
            &stackup,
            "F.Cu",
            scalar("0.32"),
            scalar("0.18"),
        )
        .unwrap()
        .expect("ordinary equal-width FR-4 pair should be supported");
        assert_eq!(
            estimate.model,
            DifferentialImpedanceModel::EdgeCoupledOuterMicrostrip
        );
        assert_eq!(estimate.pair_gap, scalar("0.18"));
        assert!(
            crate::scalar::ge(&estimate.impedance_ohms, &scalar("82"))
                && crate::scalar::le(&estimate.impedance_ohms, &scalar("92")),
            "estimated differential impedance {} should stay in a plausible USB range",
            estimate.impedance_ohms
        );

        assert!(
            estimate_equal_width_differential_impedance(
                &stackup,
                "F.Cu",
                scalar("0.32"),
                scalar("0.001"),
            )
            .unwrap()
            .is_none(),
            "geometry outside the declared normalized model range must remain unsupported"
        );
    }

    /// Normalize inner-pair coupling by half the plane spacing.
    #[test]
    fn equal_width_centered_stripline_pair_estimate_uses_trace_to_plane_height() {
        let stackup = StackupConfig {
            material_dielectric_constant: Some(scalar("4.2")),
            layers: vec![
                layer("F.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
                layer(
                    "Prepreg",
                    StackupLayerKind::Prepreg,
                    None,
                    Some(scalar("0.18")),
                ),
                layer(
                    "In1.Cu",
                    StackupLayerKind::Copper,
                    Some(scalar("1.0")),
                    None,
                ),
                layer("Core", StackupLayerKind::Core, None, Some(scalar("0.18"))),
                layer("B.Cu", StackupLayerKind::Copper, Some(scalar("1.0")), None),
            ],
            ..StackupConfig::default()
        };

        let estimate = estimate_equal_width_differential_impedance(
            &stackup,
            "In1.Cu",
            scalar("0.17"),
            scalar("0.18"),
        )
        .unwrap()
        .expect("centered equal-width stripline pair should be supported");
        assert_eq!(
            estimate.model,
            DifferentialImpedanceModel::EdgeCoupledCenteredStripline
        );
        assert_eq!(estimate.dielectric_height, scalar("0.18"));
        assert!(
            crate::scalar::ge(&estimate.impedance_ohms, &scalar("96"))
                && crate::scalar::le(&estimate.impedance_ohms, &scalar("105")),
            "estimated differential stripline impedance {} should stay plausible",
            estimate.impedance_ohms
        );
    }
}
