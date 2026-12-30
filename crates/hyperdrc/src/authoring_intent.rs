//! Typed readiness inputs from native PCB authoring systems.
//!
//! Parsed KiCad/Gerber models remain useful release evidence, but native CAD
//! callers can retain exact routed-slot, keepout, courtyard, and package-body
//! intent that those formats sometimes flatten. These carriers let authoring
//! crates hand that intent to HyperDRC without teaching geometry engines about
//! PCB semantics.

use std::cmp::Ordering;

use crate::checks::{geometry_uncertainty_violation, intersection_for_check};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::kicad::{BoardModel, CopperKind};
use crate::report::{FindingSubject, Severity, Violation};
use crate::scalar::try_compare;
use crate::{PcbRegion, PcbRegionExt, Scalar};

/// Refined electrical kind supplied by a native authoring system.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AuthoredNetKind {
    /// Unrefined electrical node.
    Generic,
    /// Supply rail with a source contract.
    PowerSupply,
    /// Ground or return net.
    Ground,
    /// Routed digital signal.
    DigitalSignal,
    /// Routed analog signal.
    AnalogSignal,
    /// One differential-pair member.
    DifferentialPairMember,
    /// Versioned authoring extension.
    Extension {
        /// Extension namespace.
        namespace: String,
        /// Stable kind name.
        name: String,
        /// Extension catalog version.
        version: String,
    },
}

/// Native authored net semantics available to role-aware DRC checks.
#[derive(Clone, Debug, PartialEq)]
pub struct AuthoredNetIntent {
    /// Stable logical net identity.
    pub net: String,
    /// Refined electrical kind.
    pub kind: AuthoredNetKind,
    /// Optional exact nominal voltage in volts.
    pub nominal_voltage: Option<Scalar>,
    /// Semantic source subject for diagnostics.
    pub subject: FindingSubject,
}

/// Curated functional role supplied by a native authoring system.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AuthoredFunctionalRoleKind {
    /// Passive or active low-pass filter block.
    LowpassFilter,
    /// Passive or active high-pass filter block.
    HighpassFilter,
    /// Passive or active band-pass filter block.
    BandpassFilter,
    /// Conducted-emissions filter block.
    EmiFilter,
    /// Buck regulator block.
    BuckRegulator,
    /// Linear regulator block.
    LdoRegulator,
    /// Resistive voltage-divider block.
    VoltageDivider,
    /// Crystal oscillator block.
    CrystalOscillator,
    /// Operational-amplifier stage.
    OpAmpStage,
    /// Supply-pin decoupling capacitor.
    DecouplingCapacitor,
    /// Rail bulk-energy capacitor.
    BulkCapacitor,
    /// Kelvin-aware current-sense resistor.
    CurrentSenseResistor,
    /// Pull-up resistor.
    PullupResistor,
    /// Pull-down resistor.
    PulldownResistor,
    /// Transmission-line termination resistor.
    TerminationResistor,
    /// Versioned authoring extension.
    Extension {
        /// Extension namespace.
        namespace: String,
        /// Stable role name.
        name: String,
        /// Extension catalog version.
        version: String,
    },
}

/// One physical endpoint participating in an authored function contract.
#[derive(Clone, Debug, PartialEq)]
pub struct AuthoredRoleEndpoint {
    /// Contract-local endpoint name.
    pub name: String,
    /// Optional logical net identity.
    pub net: Option<String>,
    /// Exact board-space anchors for pads, vias, pins, or component origins.
    pub locations: Vec<[Scalar; 2]>,
    /// Optional narrower semantic subject.
    pub subject: Option<FindingSubject>,
}

/// Native authored function contract and physical placement evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct AuthoredFunctionalRole {
    /// Component or subcircuit implementing the role.
    pub subject: FindingSubject,
    /// Curated or extension role.
    pub role: AuthoredFunctionalRoleKind,
    /// Named physical/electrical endpoints.
    pub endpoints: Vec<AuthoredRoleEndpoint>,
    /// Optional exact maximum endpoint separation in millimeters.
    pub maximum_distance: Option<Scalar>,
}

/// Run physical checks that depend on authoritative native functional intent.
///
/// Check the required endpoint pairs of decoupling capacitors, current-sense
/// resistors and terminations. Other roles have no distance rule here. Each
/// required pair needs at least one anchor pair within the positive maximum.
/// Missing evidence and certified violations are errors. A refused decision
/// with no independent witness yields an attributed geometry uncertainty.
pub fn authored_functional_role_readiness(roles: &[AuthoredFunctionalRole]) -> Vec<Violation> {
    let mut violations = Vec::new();
    for role in roles {
        let required: &[(&str, &str)] = match role.role {
            AuthoredFunctionalRoleKind::DecouplingCapacitor => {
                &[("supply", "target"), ("reference", "target")]
            }
            AuthoredFunctionalRoleKind::CurrentSenseResistor => &[
                ("sense-positive", "line-input"),
                ("sense-negative", "line-output"),
            ],
            AuthoredFunctionalRoleKind::TerminationResistor => &[("component", "target")],
            _ => &[],
        };
        for (left_name, right_name) in required {
            let left = endpoint(role, left_name);
            let right = endpoint(role, right_name);
            let mut subjects = vec![role.subject.clone()];
            subjects.extend(
                left.into_iter()
                    .chain(right)
                    .filter_map(|endpoint| endpoint.subject.clone()),
            );
            let Some(left) = left else {
                violations.push(missing_role_endpoint(role, left_name, subjects));
                continue;
            };
            let Some(right) = right else {
                violations.push(missing_role_endpoint(role, right_name, subjects));
                continue;
            };
            if left.locations.is_empty() || right.locations.is_empty() {
                violations.push(
                    Violation::new(
                        "authored-functional-role-readiness",
                        Severity::Error,
                        vec!["authoring-intent".into()],
                        None,
                        Vec::new(),
                        Vec::new(),
                        Some(format!(
                            "authored {:?} role {} has no physical location evidence for {} or {}",
                            role.role, role.subject.id, left_name, right_name
                        )),
                    )
                    .with_subjects(subjects),
                );
                continue;
            }
            let Some(maximum) = &role.maximum_distance else {
                violations.push(
                    Violation::new(
                        "authored-functional-role-readiness",
                        Severity::Error,
                        vec!["authoring-intent".into()],
                        None,
                        Vec::new(),
                        Vec::new(),
                        Some(format!(
                            "authored {:?} role {} has no maximum physical separation",
                            role.role, role.subject.id
                        )),
                    )
                    .with_subjects(subjects),
                );
                continue;
            };
            let within = try_compare(maximum, &Scalar::zero()).and_then(|order| {
                if order.is_gt() {
                    locations_within(&left.locations, &right.locations, maximum)
                } else {
                    Ok(false)
                }
            });
            match within {
                Err(uncertainty) => violations.push(
                    geometry_uncertainty_violation(
                        "authored-functional-role-readiness",
                        vec!["authoring-intent".into()],
                        uncertainty,
                    )
                    .with_subjects(subjects),
                ),
                Ok(true) => {}
                Ok(false) => {
                    let locations = left
                        .locations
                        .iter()
                        .chain(&right.locations)
                        .filter_map(|point| {
                            Some([point[0].to_f64_lossy()?, point[1].to_f64_lossy()?])
                        })
                        .collect();
                    violations.push(
                        Violation::new(
                            "authored-functional-role-readiness",
                            Severity::Error,
                            vec!["authoring-intent".into()],
                            None,
                            Vec::new(),
                            locations,
                            Some(format!(
                                "authored {:?} role {} endpoints {} and {} exceed maximum separation {maximum:#.6}",
                                role.role,
                                role.subject.id,
                                left_name,
                                right_name,
                                maximum = maximum.diagnostic_decimal(-256),
                            )),
                        )
                        .with_subjects(subjects),
                    );
                }
            }
        }
    }
    violations
}

/// Return the first binding with the requested canonical endpoint name.
fn endpoint<'a>(role: &'a AuthoredFunctionalRole, name: &str) -> Option<&'a AuthoredRoleEndpoint> {
    role.endpoints.iter().find(|endpoint| endpoint.name == name)
}

/// Attribute a missing required binding to its role and any known endpoint subjects.
fn missing_role_endpoint(
    role: &AuthoredFunctionalRole,
    endpoint: &str,
    subjects: Vec<FindingSubject>,
) -> Violation {
    Violation::new(
        "authored-functional-role-readiness",
        Severity::Error,
        vec!["authoring-intent".into()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "authored {:?} role {} is missing required endpoint {endpoint}",
            role.role, role.subject.id
        )),
    )
    .with_subjects(subjects)
}

/// A single certified pair within the positive radius suffices. Preserve the
/// first unresolved comparison if no pair proves proximity. Stop on work denial.
fn locations_within(
    left: &[[Scalar; 2]],
    right: &[[Scalar; 2]],
    maximum: &Scalar,
) -> Result<bool, crate::PcbGeometryUncertainty> {
    let maximum_squared = maximum * maximum;
    let mut unresolved = None;
    for left in left {
        for right in right {
            let dx = &left[0] - &right[0];
            let dy = &left[1] - &right[1];
            match try_compare(&(&dx * &dx + &dy * &dy), &maximum_squared) {
                Ok(Ordering::Less | Ordering::Equal) => return Ok(true),
                Ok(Ordering::Greater) => {}
                Err(error) if hypersolve::work_budget::exhaustion().is_some() => return Err(error),
                Err(error) => {
                    unresolved.get_or_insert(error);
                }
            }
        }
    }
    unresolved.map_or(Ok(false), Err)
}

/// Feature family excluded by an authored PCB keepout.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AuthoredKeepoutScope {
    /// Every copper feature, via and component envelope on either side.
    All,
    /// Copper restricted to named layers, including via lands.
    Copper(
        /// An empty list is the native wildcard for all copper layers.
        Vec<String>,
    ),
    /// Via copper only.
    Vias,
    /// Component envelopes on either board face, excluding copper checks.
    Components,
}

/// Source-addressable authored keepout geometry.
#[derive(Clone, Debug)]
pub struct AuthoredKeepout {
    /// Stable source identity from the authoring model.
    pub source: String,
    /// Exact-aware keepout profile.
    pub region: PcbRegion,
    /// Excluded feature family/layers.
    pub scope: AuthoredKeepoutScope,
}

/// Source-addressable routed-slot fabrication intent.
#[derive(Clone, Debug, PartialEq)]
pub struct AuthoredRoutedSlot {
    /// Stable pad/drill source identity.
    pub source: String,
    /// Exact slot centerline start.
    pub start: [Scalar; 2],
    /// Exact slot centerline end.
    pub end: [Scalar; 2],
    /// Exact cutter/finished slot width.
    pub width: Scalar,
    /// Whether the slot wall is intended to be plated.
    pub plated: bool,
}

/// Physical board side occupied by one authored component envelope.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AuthoredComponentSide {
    /// Component mounted on the front/top side.
    Front,
    /// Component mounted on the back/bottom side.
    Back,
}

/// Authoring geometry used to certify component placement.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AuthoredComponentEnvelopeKind {
    /// Explicit footprint courtyard supplied by the authoring model.
    Courtyard,
    /// Package-body plan envelope used when no usable courtyard exists.
    Body,
}

/// Source-addressable placed component envelope.
#[derive(Clone, Debug)]
pub struct AuthoredComponentEnvelope {
    /// Stable logical instance/source identity.
    pub source: String,
    /// Board side on which the envelope is mounted.
    pub side: AuthoredComponentSide,
    /// Exact-aware board-space envelope profile.
    pub region: PcbRegion,
    /// Whether the envelope came from courtyard or body intent.
    pub kind: AuthoredComponentEnvelopeKind,
}

/// Check native keepout profiles against source-addressable board copper.
///
/// Component-only keepouts are retained but skipped because [`BoardModel`]
/// currently contains copper and drills rather than component courtyard/body
/// geometry. Copper/via intersections are release-blocking errors.
pub fn authored_keepout_readiness(
    board: &BoardModel,
    keepouts: &[AuthoredKeepout],
    minimum_report_area: &Scalar,
) -> Vec<Violation> {
    crate::checks::run_geometry_check("authored-keepout-readiness", &[&board.source], || {
        let mut violations = Vec::new();
        for keepout in keepouts {
            if keepout.scope == AuthoredKeepoutScope::Components {
                continue;
            }
            for feature in &board.copper {
                if !feature_matches_scope(feature.kind, &feature.layer, &keepout.scope) {
                    continue;
                }
                let intersection = match intersection_for_check(
                    &keepout.region,
                    &feature.region,
                    "authored-keepout-readiness",
                    vec![feature.layer.clone(), format!("keepout:{}", keepout.source)],
                ) {
                    Ok(intersection) => intersection,
                    Err(uncertainty) => return Ok(vec![*uncertainty]),
                };
                if intersection.try_is_empty()? {
                    continue;
                }
                let polygons = multipolygon_to_shapes_scalar(
                    &intersection.try_to_multipolygon()?,
                    minimum_report_area,
                )?;
                if polygons.is_empty() {
                    continue;
                }
                violations.push(Violation::new(
                    "authored-keepout-readiness",
                    Severity::Error,
                    vec![feature.layer.clone(), format!("keepout:{}", keepout.source)],
                    None,
                    polygons,
                    vec![feature.try_location_f64()?],
                    Some(format!(
                        "authored keepout {} intersects {:?} copper on {}",
                        keepout.source, feature.kind, feature.layer
                    )),
                ));
            }
        }
        Ok(violations)
    })
}

/// Compare each slot width with zero and then the declared cutter minimum.
/// A nonpositive width is an error. A smaller positive width is a warning,
/// equality passes, and an undecided comparison yields geometry uncertainty.
pub fn authored_routed_slot_readiness(
    slots: &[AuthoredRoutedSlot],
    minimum_route_width: &Scalar,
) -> Vec<Violation> {
    slots
        .iter()
        .filter_map(|slot| {
            let order = try_compare(&slot.width, &Scalar::zero()).and_then(|sign| {
                if sign.is_gt() {
                    try_compare(&slot.width, minimum_route_width).map(Some)
                } else {
                    Ok(None)
                }
            });
            let (severity, message) = match order {
                Err(error) => {
                    return Some(geometry_uncertainty_violation(
                        "authored-routed-slot-readiness",
                        vec![format!("slot:{}", slot.source)],
                        error,
                    ));
                }
                Ok(None) => (
                    Severity::Error,
                    format!(
                        "authored routed slot {} has non-positive width",
                        slot.source
                    ),
                ),
                Ok(Some(Ordering::Less)) => (
                    Severity::Warning,
                    format!(
                        "authored routed slot {} width {:.6} is below minimum cutter width {:.6}",
                        slot.source, slot.width, minimum_route_width
                    ),
                ),
                Ok(Some(Ordering::Equal | Ordering::Greater)) => return None,
            };
            Some(Violation::new(
                "authored-routed-slot-readiness",
                severity,
                vec![format!("slot:{}", slot.source)],
                None,
                Vec::new(),
                slot_midpoint(slot).into_iter().collect(),
                Some(message),
            ))
        })
        .collect()
}

/// Check envelope coverage, same-side component collisions and applicable keepouts.
///
/// Opposite-side envelopes may overlap in XY and are therefore not compared.
/// Component and all-feature keepouts apply to both sides. Unresolved geometry
/// produces a blocking uncertainty finding. Reportable intersections are errors.
pub fn authored_component_readiness(
    expected_sources: &[String],
    components: &[AuthoredComponentEnvelope],
    keepouts: &[AuthoredKeepout],
    minimum_report_area: &Scalar,
) -> Vec<Violation> {
    let mut violations = Vec::new();
    for source in expected_sources {
        let count = components
            .iter()
            .filter(|component| component.source == *source)
            .count();
        if count == 1 {
            continue;
        }
        violations.push(Violation::new(
            "authored-component-readiness",
            Severity::Error,
            vec![format!("component:{source}")],
            None,
            Vec::new(),
            Vec::new(),
            Some(if count == 0 {
                format!("placed component {source} has no usable courtyard or body envelope")
            } else {
                format!("placed component {source} has {count} competing envelopes")
            }),
        ));
    }
    for (left_index, left) in components.iter().enumerate() {
        for right in components.iter().skip(left_index + 1) {
            if left.side != right.side {
                continue;
            }
            if let Err(uncertainty) = append_component_intersection(
                &mut violations,
                &left.region,
                &right.region,
                minimum_report_area,
                vec![
                    format!("component:{}", left.source),
                    format!("component:{}", right.source),
                ],
                format!(
                    "component envelopes {} ({:?}) and {} ({:?}) overlap on {:?}",
                    left.source, left.kind, right.source, right.kind, left.side
                ),
            ) {
                return vec![*uncertainty];
            }
        }
    }
    for keepout in keepouts.iter().filter(|keepout| {
        matches!(
            keepout.scope,
            AuthoredKeepoutScope::Components | AuthoredKeepoutScope::All
        )
    }) {
        for component in components {
            if let Err(uncertainty) = append_component_intersection(
                &mut violations,
                &keepout.region,
                &component.region,
                minimum_report_area,
                vec![
                    format!("keepout:{}", keepout.source),
                    format!("component:{}", component.source),
                ],
                format!(
                    "component envelope {} ({:?}) intersects component keepout {}",
                    component.source, component.kind, keepout.source
                ),
            ) {
                return vec![*uncertainty];
            }
        }
    }
    violations
}

/// Emit reportable overlap polygons or return the attributed uncertainty
/// that prevented intersection, emptiness or report geometry certification.
fn append_component_intersection(
    violations: &mut Vec<Violation>,
    left: &PcbRegion,
    right: &PcbRegion,
    minimum_report_area: &Scalar,
    layers: Vec<String>,
    message: String,
) -> Result<(), Box<Violation>> {
    let intersection =
        intersection_for_check(left, right, "authored-component-readiness", layers.clone())?;
    if crate::checks::is_empty_for_check(
        &intersection,
        "authored-component-readiness",
        layers.clone(),
    )? {
        return Ok(());
    }
    let polygons = crate::checks::required_geometry_for_check(
        multipolygon_to_shapes_scalar(
            &intersection.try_to_multipolygon().map_err(|uncertainty| {
                Box::new(crate::checks::geometry_uncertainty_violation(
                    "authored-component-readiness",
                    layers.clone(),
                    uncertainty,
                ))
            })?,
            minimum_report_area,
        ),
        "authored-component-readiness",
        layers.clone(),
    )?;
    if polygons.is_empty() {
        return Ok(());
    }
    violations.push(Violation::new(
        "authored-component-readiness",
        Severity::Error,
        layers,
        None,
        polygons,
        Vec::new(),
        Some(message),
    ));
    Ok(())
}

/// Select copper features by exact layer name or via kind. Component-only
/// restrictions are handled separately by [`authored_component_readiness`].
fn feature_matches_scope(kind: CopperKind, layer: &str, scope: &AuthoredKeepoutScope) -> bool {
    match scope {
        AuthoredKeepoutScope::All => true,
        AuthoredKeepoutScope::Copper(layers) => {
            layers.is_empty() || layers.iter().any(|candidate| candidate == layer)
        }
        AuthoredKeepoutScope::Vias => kind == CopperKind::Via,
        AuthoredKeepoutScope::Components => false,
    }
}

/// Average in the native scalar domain before projecting a diagnostic marker.
/// Width checks remain valid when the marker has no finite representation.
fn slot_midpoint(slot: &AuthoredRoutedSlot) -> Option<[f64; 2]> {
    let [x, y] = crate::kicad::midpoint_scalar(&slot.start, &slot.end);
    let point = [x.to_f64_lossy()?, y.to_f64_lossy()?];
    point.iter().all(|v| v.is_finite()).then_some(point)
}

/// Source-attributed copper, envelope, cutter and role readiness regressions.
#[cfg(test)]
mod tests {
    use csgrs::curve;

    use super::*;
    use crate::kicad::{CopperFeature, DrillFeature};
    use crate::{LayerMetadata, scalar::scalar};

    /// Use the same two-unit square with distinct source metadata for overlap checks.
    fn square(name: &str) -> PcbRegion {
        PcbRegion::new(
            curve::rectangle(
                Scalar::from(2),
                Scalar::from(2),
                csgrs::GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
            Some(LayerMetadata { name: name.into() }),
        )
    }

    /// Make a named native finding subject without a textual origin.
    fn subject(kind: &str, id: &str) -> FindingSubject {
        FindingSubject {
            kind: kind.into(),
            id: id.into(),
            source: None,
        }
    }

    /// Bind one exact decimal location to a named pin for a role distance check.
    fn endpoint_at(name: &str, x: &str, y: &str) -> AuthoredRoleEndpoint {
        AuthoredRoleEndpoint {
            name: name.into(),
            net: None,
            locations: vec![[scalar(x), scalar(y)]],
            subject: Some(subject("pin", name)),
        }
    }

    /// Check supply and return proximity independently, then move only the supply out of reach.
    #[test]
    fn authoritative_decoupling_role_checks_target_and_return_distance() {
        let compliant = AuthoredFunctionalRole {
            subject: subject("instance", "C1"),
            role: AuthoredFunctionalRoleKind::DecouplingCapacitor,
            endpoints: vec![
                endpoint_at("supply", "0", "0"),
                endpoint_at("target", "0.4", "0"),
                endpoint_at("reference", "0", "0.1"),
            ],
            maximum_distance: Some(scalar("0.5")),
        };
        assert!(authored_functional_role_readiness(std::slice::from_ref(&compliant)).is_empty());

        let mut distant = compliant;
        distant.endpoints[0].locations[0][0] = scalar("2");
        let findings = authored_functional_role_readiness(&[distant]);
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].severity(), Severity::Error);
        assert_eq!(findings[0].subjects()[0].id, "C1");
        assert_eq!(findings[0].check(), "authored-functional-role-readiness");
    }

    /// Both missing sense terminals must retain the responsible resistor subject.
    #[test]
    fn incomplete_authoritative_role_is_a_structured_error() {
        let role = AuthoredFunctionalRole {
            subject: subject("instance", "RSENSE"),
            role: AuthoredFunctionalRoleKind::CurrentSenseResistor,
            endpoints: vec![endpoint_at("line-input", "0", "0")],
            maximum_distance: Some(scalar("0.2")),
        };
        let findings = authored_functional_role_readiness(&[role]);

        assert_eq!(findings.len(), 2);
        assert!(
            findings
                .iter()
                .all(|finding| finding.subjects()[0].id == "RSENSE")
        );
    }

    /// An explicit layer and the copper wildcard both detect the route. A narrow slot names its source.
    #[test]
    fn native_keepouts_and_slots_produce_source_addressable_readiness_findings() {
        let board = BoardModel {
            source: "native".into(),
            copper: vec![CopperFeature {
                layer: "F.Cu".into(),
                net: Some("SIGNAL".into()),
                kind: CopperKind::Segment,
                region: square("route"),
                location: [Scalar::zero(), Scalar::zero()],
            }],
            drills: Vec::<DrillFeature>::new(),
            board_outline: None,
            panel_features: None,
        };
        let keepout = AuthoredKeepout {
            source: "antenna".into(),
            region: square("keepout"),
            scope: AuthoredKeepoutScope::Copper(vec!["F.Cu".into()]),
        };
        let findings =
            authored_keepout_readiness(&board, std::slice::from_ref(&keepout), &Scalar::zero());
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].severity(), Severity::Error);
        assert!(
            findings[0]
                .layers()
                .iter()
                .any(|layer| layer == "keepout:antenna")
        );

        let wildcard = AuthoredKeepout {
            scope: AuthoredKeepoutScope::Copper(Vec::new()),
            ..keepout
        };
        assert_eq!(
            authored_keepout_readiness(&board, &[wildcard], &Scalar::zero()).len(),
            1
        );

        let slot = AuthoredRoutedSlot {
            source: "J1:mount".into(),
            start: [Scalar::zero(), Scalar::zero()],
            end: [Scalar::one(), Scalar::zero()],
            width: scalar("0.1"),
            plated: false,
        };
        let findings = authored_routed_slot_readiness(&[slot], &scalar("0.2"));
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].severity(), Severity::Warning);
    }

    /// Check side-sensitive body overlap, both applicable keepout scopes and missing coverage.
    #[test]
    fn native_component_envelopes_check_side_and_component_keepouts() {
        let front_a = AuthoredComponentEnvelope {
            source: "U1".into(),
            side: AuthoredComponentSide::Front,
            region: square("U1-courtyard"),
            kind: AuthoredComponentEnvelopeKind::Courtyard,
        };
        let front_b = AuthoredComponentEnvelope {
            source: "U2".into(),
            side: AuthoredComponentSide::Front,
            region: square("U2-body"),
            kind: AuthoredComponentEnvelopeKind::Body,
        };
        let back = AuthoredComponentEnvelope {
            source: "U3".into(),
            side: AuthoredComponentSide::Back,
            region: square("U3-body"),
            kind: AuthoredComponentEnvelopeKind::Body,
        };
        let findings = authored_component_readiness(
            &["U1".into(), "U2".into(), "U3".into()],
            &[front_a.clone(), front_b, back],
            &[],
            &Scalar::zero(),
        );
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].severity(), Severity::Error);
        assert!(
            findings[0]
                .layers()
                .iter()
                .any(|layer| layer == "component:U1")
        );
        assert!(
            findings[0]
                .layers()
                .iter()
                .any(|layer| layer == "component:U2")
        );

        let keepout = AuthoredKeepout {
            source: "antenna-body".into(),
            region: square("component-keepout"),
            scope: AuthoredKeepoutScope::Components,
        };
        let findings = authored_component_readiness(
            &["U1".into()],
            std::slice::from_ref(&front_a),
            std::slice::from_ref(&keepout),
            &Scalar::zero(),
        );
        assert_eq!(findings.len(), 1);
        assert!(
            findings[0]
                .layers()
                .iter()
                .any(|layer| layer == "keepout:antenna-body")
        );

        let all = AuthoredKeepout {
            scope: AuthoredKeepoutScope::All,
            ..keepout
        };
        let findings =
            authored_component_readiness(&["U1".into()], &[front_a], &[all], &Scalar::zero());
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].severity(), Severity::Error);

        let findings = authored_component_readiness(&["missing".into()], &[], &[], &Scalar::zero());
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].severity(), Severity::Error);
    }

    /// Neither a certified width violation nor a passing slot follows from
    /// an unresolved comparison with the cutter diameter.
    #[test]
    fn slot_cutter_refusal_keeps_the_source() {
        let slot = AuthoredRoutedSlot {
            source: "plug".into(),
            start: [Scalar::zero(), Scalar::zero()],
            end: [Scalar::one(), Scalar::zero()],
            width: Scalar::one() + crate::test_support::terminal_zero(Scalar::zero()),
            plated: false,
        };
        let findings = authored_routed_slot_readiness(&[slot], &Scalar::one());
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].check(), "geometry-uncertainty");
        assert_eq!(findings[0].layers(), ["slot:plug"]);
    }

    /// Report exact midpoints with finite representations even when the
    /// intermediate sum overflows a binary64 coordinate.
    #[test]
    fn slot_midpoint_avoids_projected_overflow() {
        let x = Scalar::try_from(f64::MAX).unwrap();
        let slot = AuthoredRoutedSlot {
            source: "wide".into(),
            start: [x.clone(), Scalar::zero()],
            end: [x, Scalar::one()],
            width: Scalar::zero(),
            plated: false,
        };
        let findings = authored_routed_slot_readiness(&[slot], &Scalar::one());
        assert_eq!(findings[0].locations(), [[f64::MAX, 0.5]]);
    }

    /// A refused distance alone is inconclusive. A second certified pair
    /// can still establish proximity for the same two endpoint sets.
    #[test]
    fn role_distance_needs_a_decision_or_an_independent_witness() {
        let mut role = AuthoredFunctionalRole {
            subject: subject("instance", "R1"),
            role: AuthoredFunctionalRoleKind::TerminationResistor,
            endpoints: vec![
                endpoint_at("component", "0", "0"),
                endpoint_at("target", "1", "0"),
            ],
            maximum_distance: Some(Scalar::one()),
        };
        role.endpoints[1].locations[0][0] += crate::test_support::terminal_zero(Scalar::zero());
        let findings = authored_functional_role_readiness(std::slice::from_ref(&role));
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].check(), "geometry-uncertainty");
        assert_eq!(findings[0].subjects()[0].id, "R1");
        role.endpoints[1]
            .locations
            .push([Scalar::zero(), Scalar::zero()]);
        assert!(authored_functional_role_readiness(&[role]).is_empty());
    }
}
