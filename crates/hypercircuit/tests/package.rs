//! Catalog resolution, native lock replay and verification of content-addressed circuit and part libraries.

#[cfg(feature = "interchange")]
use hypercircuit::{
    AdapterKind, BoardOutline, Circuit, CircuitId, CircuitLibrary, CircuitLibraryArtifact,
    CircuitPackageExportKind, CircuitPackageLock, CircuitPackageStore, Design, DeviceModelKind,
    Footprint, PartDefinition, PartInstance, PartLibraryArtifact, PartSymbolUnit, PcbStackup, Real,
    SchematicPinSide, SchematicPoint, SignalBundleLibrary, SymbolPin, SymbolUnitPlacement,
    TransientPolicy, pin,
};
use hypercircuit::{
    CircuitPackageCatalog, CircuitPackageName, CircuitPackageRelease, PackageDigest,
    PackageRequirement, PackageResolutionError, PackageSource,
};
#[cfg(feature = "interchange")]
use hyperlattice::Point2;
#[cfg(feature = "interchange")]
use hyperpath::TraceLayer;
use semver::Version;
use std::fmt::Write as _;

/// Build a nonempty package identity for an authored fixture.
fn name(value: &str) -> CircuitPackageName {
    CircuitPackageName::new(value).unwrap()
}

/// Parse a version range with unrestricted source for a named package.
fn requirement(package: &str, version: &str) -> PackageRequirement {
    PackageRequirement::parse(name(package), version, None).unwrap()
}

/// Encode a short fixture label as a padded 64-digit hexadecimal value for catalog comparisons.
fn fixture_digest(label: &str) -> String {
    let mut digest = String::with_capacity(64);
    for byte in label.bytes() {
        write!(&mut digest, "{byte:02x}").unwrap();
    }
    digest.extend(std::iter::repeat_n(
        '0',
        64_usize.saturating_sub(digest.len()),
    ));
    digest.truncate(64);
    digest
}

/// Construct a registry release with a synthetic digest and the given dependency edges.
fn release(
    package: &str,
    version: &str,
    digest: &str,
    dependencies: Vec<PackageRequirement>,
) -> CircuitPackageRelease {
    CircuitPackageRelease {
        name: name(package),
        version: Version::parse(version).unwrap(),
        source: PackageSource::Registry("hyper.example".into()),
        digest: PackageDigest::new("sha256", fixture_digest(digest)).unwrap(),
        exports: Vec::new(),
        dependencies,
    }
}

/// A footprint constraint forces the older sensor release. Changing the locked digest invalidates it.
#[test]
fn resolver_backtracks_to_highest_mutually_compatible_release_and_verifies_lock() {
    let catalog = CircuitPackageCatalog {
        releases: vec![
            release("footprints", "1.5.0", "f15", Vec::new()),
            release("footprints", "2.0.0", "f20", Vec::new()),
            release(
                "sensor",
                "1.0.0",
                "s10",
                vec![requirement("footprints", ">=1.0, <2.0")],
            ),
            release(
                "sensor",
                "2.0.0",
                "s20",
                vec![requirement("footprints", ">=2.0")],
            ),
        ],
    };

    let lock = catalog
        .resolve(&[
            requirement("sensor", ">=1.0"),
            requirement("footprints", "<2.0"),
        ])
        .unwrap();
    assert_eq!(lock.packages.len(), 2);
    assert_eq!(lock.packages[0].name, name("footprints"));
    assert_eq!(lock.packages[0].version, Version::parse("1.5.0").unwrap());
    assert_eq!(lock.packages[1].version, Version::parse("1.0.0").unwrap());
    catalog.verify_lock(&lock).unwrap();

    let mut tampered = lock.clone();
    tampered.packages[0].digest = PackageDigest::new("sha256", fixture_digest("wrong")).unwrap();
    assert_eq!(
        catalog.verify_lock(&tampered),
        Err(PackageResolutionError::DigestMismatch(name("footprints")))
    );
}

/// Report the missing transitive package even when an unrelated root is first in the input.
#[test]
fn unsatisfied_dependency_identifies_the_failed_requirement() {
    let catalog = CircuitPackageCatalog {
        releases: vec![
            release("independent", "1.0.0", "a", vec![]),
            release("sensor", "1.0.0", "b", vec![requirement("pins", "^2")]),
            release("pins", "1.0.0", "c", vec![]),
        ],
    };
    let mut roots = [requirement("independent", "*"), requirement("sensor", "*")];
    for _ in 0..2 {
        assert_eq!(
            catalog.resolve(&roots),
            Err(PackageResolutionError::Unsatisfied(name("pins")))
        );
        roots.reverse();
    }
}

#[cfg(feature = "interchange")]
/// Preserve the selected source, exact version and canonical digest through the public lock reader.
#[test]
fn package_lock_json_round_trips_exact_coordinates_and_provenance() {
    let catalog = CircuitPackageCatalog {
        releases: vec![release("symbols", "3.2.1", "abc123", Vec::new())],
    };
    let lock = catalog.resolve(&[requirement("symbols", "^3")]).unwrap();
    let json = lock.to_json().unwrap();
    assert!(json.contains(&format!("\"sha256:{}\"", fixture_digest("abc123"))));
    assert!(!json.contains("\"algorithm\""));
    let restored = CircuitPackageLock::from_json(&json).unwrap();
    assert_eq!(restored, lock);
    catalog.verify_lock(&restored).unwrap();
    let mut wire = serde_json::to_value(&lock).unwrap();
    wire["packages"][0]["name"] = serde_json::json!("");
    assert!(matches!(CircuitPackageLock::from_json(&wire.to_string()),
        Err(PackageResolutionError::LockfileJson(message)) if message.contains("circuit identifier is empty")));
    wire["packages"][0]["name"] = serde_json::json!(" Ω/pkg ");
    let renamed = CircuitPackageLock::from_json(&wire.to_string()).unwrap();
    assert_eq!(renamed.packages[0].name.as_str(), " Ω/pkg ");
}

#[cfg(feature = "interchange")]
/// Publish a reusable resistor, verify the stored dependency graph, instantiate it twice, and detect changed bytes.
#[test]
fn portable_part_library_publishes_locks_loads_and_instantiates_without_duplication() {
    let mut source_design = Design::new(
        "library-source",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let symbol = PartSymbolUnit::new(1, Real::from(6), Real::from(3))
        .pin(SymbolPin::new(
            "1",
            SchematicPoint::new(Real::from(-4), Real::zero()),
            SchematicPinSide::Left,
        ))
        .pin(SymbolPin::new(
            "2",
            SchematicPoint::new(Real::from(4), Real::zero()),
            SchematicPinSide::Right,
        ))
        .rectangular_body(Real::one())
        .unwrap();
    let source = source_design
        .define_part(
            PartDefinition::new("resistor-0603", "0603 resistor")
                .model_kind(DeviceModelKind::Resistor)
                .part_ref("hyperparts:resistor-0603")
                .pin(pin("1").pad("1"))
                .pin(pin("2").pad("2"))
                .symbol_name("R")
                .symbol_unit(symbol)
                .footprint(Footprint::two_pad_smd(
                    Real::one(),
                    Real::one(),
                    Real::from(2),
                    vec![TraceLayer(0)],
                )),
        )
        .unwrap();
    let portable = source_design.export_part(&source).unwrap();
    let artifact = PartLibraryArtifact::new(
        name("passives"),
        Version::parse("1.2.3").unwrap(),
        vec![portable],
    )
    .unwrap();
    let json = artifact.to_json_pretty().unwrap();
    let decoded = PartLibraryArtifact::from_json(&json).unwrap();
    assert_eq!(decoded, artifact);
    assert_eq!(decoded.digest().unwrap(), artifact.digest().unwrap());

    let root = tempfile::tempdir().unwrap();
    let store = CircuitPackageStore::new(root.path());
    let published = store
        .publish(
            &artifact,
            PackageSource::Registry("registry.example".into()),
        )
        .unwrap();
    assert!(published.created);
    assert_eq!(
        published.release.exports[0].kind,
        CircuitPackageExportKind::PartDefinition
    );
    assert!(
        !store
            .publish(
                &artifact,
                PackageSource::Registry("registry.example".into())
            )
            .unwrap()
            .created
    );

    let mut dependent = artifact.clone();
    dependent.package = name("application");
    let mut dependency = requirement(artifact.package.as_str(), "=1.2.3");
    dependency.source = Some(published.release.source.clone());
    let dependent = dependent.with_dependencies(vec![dependency]).unwrap();
    let published_dependent = store
        .publish(&dependent, published.release.source.clone())
        .unwrap();
    let mut other = artifact.clone();
    other.version = Version::new(9, 0, 0);
    let other = store
        .publish(&other, published.release.source.clone())
        .unwrap();
    verify_stored_requirements(
        &published.release,
        other.release,
        published_dependent.release,
        |catalog, lock| {
            store.load_verified_lock(catalog, lock).map(|artifacts| {
                artifacts
                    .into_iter()
                    .map(|artifact| artifact.package)
                    .collect()
            })
        },
    );

    let catalog = CircuitPackageCatalog {
        releases: vec![published.release],
    };
    let lock = catalog.resolve(&[requirement("passives", "^1.2")]).unwrap();
    let loaded = store.load_verified_lock(&catalog, &lock).unwrap();
    assert_eq!(loaded, vec![artifact]);

    let mut design = Design::new(
        "library-consumer",
        BoardOutline::rectangle(Real::from(20), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let common = design.ground("GND").unwrap();
    let resistor = design
        .import_part(loaded[0].part("resistor-0603").unwrap())
        .unwrap();
    let first = design
        .instantiate(
            &resistor,
            PartInstance::new("R1")
                .parameter("resistance", Real::from(1_000), "ohm")
                .symbol(SymbolUnitPlacement::new(
                    1,
                    SchematicPoint::new(Real::from(4), Real::from(3)),
                ))
                .at(Point2::new(Real::from(5), Real::from(5))),
        )
        .unwrap();
    let second = design
        .instantiate(
            &resistor,
            PartInstance::new("R2")
                .parameter("resistance", Real::from(2_200), "ohm")
                .symbol(SymbolUnitPlacement::new(
                    1,
                    SchematicPoint::new(Real::from(14), Real::from(3)),
                ))
                .at(Point2::new(Real::from(14), Real::from(5))),
        )
        .unwrap();
    design
        .connect(
            &common,
            [
                first.pin("1").unwrap(),
                first.pin("2").unwrap(),
                second.pin("1").unwrap(),
                second.pin("2").unwrap(),
            ],
        )
        .unwrap();
    let checked = design.finish().unwrap();
    assert_eq!(checked.circuit.device_models.len(), 1);
    assert_eq!(checked.circuit.instances.len(), 2);
    assert_eq!(checked.schematic.symbol_definitions.len(), 1);
    assert_eq!(checked.layout.land_patterns.len(), 1);
    assert_eq!(checked.circuit.lower_linear_devices().stamps.len(), 2);

    std::fs::write(&published.path, b"tampered").unwrap();
    assert_eq!(
        store.load(&lock.packages[0]),
        Err(PackageResolutionError::DigestMismatch(name("passives")))
    );
}

#[cfg(feature = "interchange")]
/// Round-trip the root circuit, publish it and verify dependencies from the stored circuit library.
#[test]
fn reusable_circuit_library_artifact_round_trips_through_resolution_and_store() {
    let root_circuit = Circuit::new(
        CircuitId::new("control-loop").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    );
    let artifact = CircuitLibraryArtifact::new(
        name("control"),
        Version::parse("2.1.0").unwrap(),
        CircuitLibrary {
            root: root_circuit.id.clone(),
            circuits: vec![root_circuit],
        },
        SignalBundleLibrary::new(),
    )
    .unwrap();
    assert_eq!(
        CircuitLibraryArtifact::from_json(&artifact.to_json_pretty().unwrap()).unwrap(),
        artifact
    );

    let root = tempfile::tempdir().unwrap();
    let store = CircuitPackageStore::new(root.path());
    let published = store
        .publish_circuit_library(
            &artifact,
            PackageSource::Registry("registry.example".into()),
        )
        .unwrap();
    assert_eq!(
        published.release.exports[0].kind,
        CircuitPackageExportKind::Circuit
    );
    let mut dependent = artifact.clone();
    dependent.package = name("application");
    let mut dependency = requirement(artifact.package.as_str(), "=2.1.0");
    dependency.source = Some(published.release.source.clone());
    let dependent = dependent.with_dependencies(vec![dependency]).unwrap();
    let published_dependent = store
        .publish_circuit_library(&dependent, published.release.source.clone())
        .unwrap();
    let mut other = artifact.clone();
    other.version = Version::new(9, 0, 0);
    let other = store
        .publish_circuit_library(&other, published.release.source.clone())
        .unwrap();
    verify_stored_requirements(
        &published.release,
        other.release,
        published_dependent.release,
        |catalog, lock| {
            store
                .load_verified_circuit_lock(catalog, lock)
                .map(|artifacts| {
                    artifacts
                        .into_iter()
                        .map(|artifact| artifact.package)
                        .collect()
                })
        },
    );

    let catalog = CircuitPackageCatalog {
        releases: vec![published.release],
    };
    let lock = catalog.resolve(&[requirement("control", "^2")]).unwrap();
    let loaded = store.load_verified_circuit_lock(&catalog, &lock).unwrap();
    assert_eq!(loaded, vec![artifact]);
}

/// Verify canonical stored requirements even when the catalog omits a dependency.
#[cfg(feature = "interchange")]
fn verify_stored_requirements(
    base: &CircuitPackageRelease,
    other_version: CircuitPackageRelease,
    mut dependent: CircuitPackageRelease,
    load: impl Fn(
        &CircuitPackageCatalog,
        &CircuitPackageLock,
    ) -> Result<Vec<CircuitPackageName>, PackageResolutionError>,
) {
    let root = requirement(dependent.name.as_str(), "*");
    let catalog = CircuitPackageCatalog {
        releases: vec![base.clone(), dependent.clone()],
    };
    let complete = catalog.resolve(std::slice::from_ref(&root)).unwrap();
    assert_eq!(complete.packages.len(), 2);
    assert_eq!(
        load(&catalog, &complete).unwrap(),
        [dependent.name.clone(), base.name.clone()]
    );

    let mismatch = PackageResolutionError::LockedDependencyMismatch {
        package: dependent.name.clone(),
        dependency: base.name.clone(),
    };
    dependent.dependencies.clear();
    let mut incomplete_catalog = CircuitPackageCatalog {
        releases: vec![dependent],
    };
    let incomplete = incomplete_catalog
        .resolve(std::slice::from_ref(&root))
        .unwrap();
    assert_eq!(incomplete.packages.len(), 1);
    incomplete_catalog.verify_lock(&incomplete).unwrap();
    assert_eq!(
        load(&incomplete_catalog, &incomplete),
        Err(mismatch.clone())
    );

    let mut other_source = base.clone();
    other_source.source = PackageSource::Registry("second-registry".into());
    for alternate in [other_source, other_version] {
        incomplete_catalog.releases.truncate(1);
        incomplete_catalog.releases.push(alternate);
        let wrong = incomplete_catalog
            .resolve(&[root.clone(), requirement(base.name.as_str(), "*")])
            .unwrap();
        incomplete_catalog.verify_lock(&wrong).unwrap();
        assert_eq!(load(&incomplete_catalog, &wrong), Err(mismatch.clone()));
    }
}

/// The version-2 separator can occur in an opaque digest value only. A catalog
/// constructed from public fields must apply the same admission rule.
#[test]
fn digest_algorithm_preserves_the_wire_boundary() {
    assert_eq!(
        PackageDigest::new("vendor:hash", "abc"),
        Err(PackageResolutionError::InvalidDigest)
    );
    let mut malformed = release("core", "1.0.0", "core", vec![]);
    malformed.digest.algorithm = "vendor:hash".into();
    let catalog = CircuitPackageCatalog {
        releases: vec![malformed],
    };
    assert_eq!(
        catalog.resolve(&[requirement("core", "*")]),
        Err(PackageResolutionError::InvalidDigest)
    );
    #[cfg(feature = "interchange")]
    {
        let valid = PackageDigest::new(" Vendor ", " hash:AbC ").unwrap();
        let json = serde_json::to_string(&valid).unwrap();
        assert_eq!(json, r#""vendor:hash:AbC""#);
        assert_eq!(serde_json::from_str::<PackageDigest>(&json).unwrap(), valid);
        assert!(serde_json::to_string(&catalog.releases[0].digest).is_err());
    }
}

/// Check constraints introduced after a name was selected, including the last edge
/// of a cycle. Backtrack to the lower compatible release and verify the resulting lock.
#[test]
fn closing_a_dependency_cycle_rechecks_the_selected_release() {
    let mut catalog = CircuitPackageCatalog {
        releases: vec![
            release("a", "1.0.0", "a", vec![requirement("b", "*")]),
            release("b", "2.0.0", "b2", vec![requirement("a", "^2")]),
        ],
    };
    let roots = [requirement("a", "*")];
    assert_eq!(
        catalog.resolve(&roots),
        Err(PackageResolutionError::Unsatisfied(name("a")))
    );
    catalog
        .releases
        .push(release("b", "1.0.0", "b1", vec![requirement("a", "^1")]));
    let lock = catalog.resolve(&roots).unwrap();
    assert_eq!(lock.packages.len(), 2);
    assert_eq!(lock.packages[0].name, name("a"));
    assert_eq!(lock.packages[1].name, name("b"));
    assert_eq!(lock.packages[1].version, Version::new(1, 0, 0));
    catalog.verify_lock(&lock).unwrap();
}

/// Reject raw fields that would silently change on JSON replay. Constructors and readers
/// continue to accept padded and uppercase SHA-256 inputs and canonicalize them once.
#[test]
fn sha256_admission_preserves_digest_identity() {
    let digits = "AB".repeat(32);
    let expected = PackageDigest::new(" SHA256 ", &digits).unwrap();
    assert_eq!(expected.algorithm, "sha256");
    assert_eq!(expected.value, digits.to_ascii_lowercase());
    for (algorithm, value) in [
        ("SHA256", expected.value.as_str()),
        ("sha256", digits.as_str()),
        ("x", " "),
        ("", "opaque"),
        ("sha256", "bad"),
        ("sha256", "z".repeat(64).as_str()),
    ] {
        let raw = PackageDigest {
            algorithm: algorithm.into(),
            value: value.into(),
        };
        let mut entry = release("core", "1.0.0", "a", vec![]);
        entry.digest = raw.clone();
        let catalog = CircuitPackageCatalog {
            releases: vec![entry],
        };
        assert_eq!(
            catalog.resolve(&[]),
            Err(PackageResolutionError::InvalidDigest)
        );
        #[cfg(feature = "interchange")]
        assert!(serde_json::to_value(raw).is_err());
    }
    #[cfg(feature = "interchange")]
    {
        let wire = serde_json::json!(format!(" SHA256 : {digits} "));
        assert_eq!(
            serde_json::from_value::<PackageDigest>(wire).unwrap(),
            expected
        );
    }
}
