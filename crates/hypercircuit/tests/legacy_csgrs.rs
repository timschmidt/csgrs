//! Verify version 1 migration captures without inferring circuit truth from a mesh.

#![cfg(feature = "geometry")]

use hypercircuit::{
    LEGACY_CSGRS_ELECTRONICS_REMOVAL_VERSION, LEGACY_CSGRS_ELECTRONICS_SCHEMA,
    LEGACY_CSGRS_ELECTRONICS_VERSION, LegacyCsgrsElectronicsImport,
    LegacyCsgrsElectronicsImportError, LegacyCsgrsElectronicsOmission, LegacyCsgrsTerminalClaim,
};

/// Capture one package, one electrical aspect and one free-form terminal with their review entries.
fn retired_handoff() -> LegacyCsgrsElectronicsImport {
    LegacyCsgrsElectronicsImport {
        schema: LEGACY_CSGRS_ELECTRONICS_SCHEMA.into(),
        version: LEGACY_CSGRS_ELECTRONICS_VERSION,
        source_handle: "mesh/qfn-16".into(),
        family_id: "legacy-qfn".into(),
        variant_id: "qfn-16".into(),
        package_aspects: vec!["package".into()],
        electrical_aspects: vec!["electrical".into()],
        terminal_claims: vec![LegacyCsgrsTerminalClaim {
            handle: "terminal-1".into(),
            name: "1".into(),
            role: "pin".into(),
        }],
        omissions: vec![
            LegacyCsgrsElectronicsOmission::LandPatternRequiresAuthoring {
                aspect: "package".into(),
            },
            LegacyCsgrsElectronicsOmission::DeviceModelRequiresAuthoring {
                aspect: "electrical".into(),
            },
            LegacyCsgrsElectronicsOmission::TerminalRequiresExplicitMapping {
                terminal: "terminal-1".into(),
                role: "pin".into(),
            },
        ],
    }
}

/// Preserve all claim and omission fields through v1 replay and reject a future revision.
#[test]
fn retired_csgrs_handoff_remains_readable_without_live_geometry_markers() {
    assert_eq!(LEGACY_CSGRS_ELECTRONICS_REMOVAL_VERSION, "0.4.0");
    let imported = retired_handoff();
    assert!(imported.requires_review());

    let json = imported.to_json().expect("migration handoff serializes");
    assert_eq!(
        LegacyCsgrsElectronicsImport::from_json(&json).expect("migration handoff round-trips"),
        imported
    );

    let future = json.replace(
        "\"version\": 1",
        &format!("\"version\": {}", LEGACY_CSGRS_ELECTRONICS_VERSION + 1),
    );
    assert_eq!(
        LegacyCsgrsElectronicsImport::from_json(&future),
        Err(LegacyCsgrsElectronicsImportError::Version(
            LEGACY_CSGRS_ELECTRONICS_VERSION + 1
        ))
    );
}

/// A compatible-looking shape from another schema cannot establish migration evidence.
#[test]
fn retired_handoff_rejects_other_schema_families() {
    let json = retired_handoff()
        .to_json()
        .unwrap()
        .replace(LEGACY_CSGRS_ELECTRONICS_SCHEMA, "other.schema");

    assert_eq!(
        LegacyCsgrsElectronicsImport::from_json(&json),
        Err(LegacyCsgrsElectronicsImportError::Schema(
            "other.schema".into()
        ))
    );
}

/// Resolve review only after all raw claims and omissions are gone.
/// Direct Serde creates malformed fixtures without using the checked writer.
#[test]
fn claims_cannot_lose_review_by_dropping_omissions() {
    let mut capture = retired_handoff();
    capture.omissions.clear();
    assert!(capture.requires_review());
    for index in 0..3 {
        let mut partial = retired_handoff();
        let missing = partial.omissions.remove(index);
        let bytes = serde_json::to_string(&partial).unwrap();
        let error = LegacyCsgrsElectronicsImportError::MissingOmission(missing);
        assert_eq!(
            LegacyCsgrsElectronicsImport::from_json(&bytes),
            Err(error.clone())
        );
        assert_eq!(partial.to_json(), Err(error));
    }
    capture.package_aspects.clear();
    capture.electrical_aspects.clear();
    capture.terminal_claims.clear();
    assert!(!capture.requires_review());
    assert_eq!(
        LegacyCsgrsElectronicsImport::from_json(&capture.to_json().unwrap()).unwrap(),
        capture
    );
}

/// The checked writer must not publish a revision the reader will reject.
#[test]
fn export_checks_schema_and_revision_before_writing() {
    let mut capture = retired_handoff();
    capture.version += 1;
    assert_eq!(
        capture.to_json(),
        Err(LegacyCsgrsElectronicsImportError::Version(capture.version))
    );
    capture.schema = "other.schema".into();
    assert_eq!(
        capture.to_json(),
        Err(LegacyCsgrsElectronicsImportError::Schema(
            capture.schema.clone()
        ))
    );
}

/// A repeated claim keeps its identity. A new role on the same handle
/// needs separate review, even if a warning names a different terminal.
#[test]
fn claim_roles_bind_to_the_exact_terminal_handle() {
    let mut capture = retired_handoff();
    capture
        .terminal_claims
        .push(capture.terminal_claims[0].clone());
    capture.omissions.reverse();
    capture.omissions.push(
        LegacyCsgrsElectronicsOmission::TerminalRequiresExplicitMapping {
            terminal: "terminal-2".into(),
            role: "pad".into(),
        },
    );
    assert_eq!(
        LegacyCsgrsElectronicsImport::from_json(&capture.to_json().unwrap()).unwrap(),
        capture
    );
    capture.terminal_claims[1].role = "pad".into();
    assert_eq!(
        capture.to_json(),
        Err(LegacyCsgrsElectronicsImportError::MissingOmission(
            LegacyCsgrsElectronicsOmission::TerminalRequiresExplicitMapping {
                terminal: "terminal-1".into(),
                role: "pad".into()
            }
        ))
    );
}
