#!/usr/bin/env python3
"""Check matching Hypercircuit private Rustdoc JSON and HTML artifacts.

Pass hypercircuit.json and the directory containing its HTML index. Run for
each feature set so isolated and combined export gates are both exercised.
"""

import argparse
import json
import re
from pathlib import Path

from check_rustdoc_items import item_coverage


def public_methods(items, target):
    """Collect inherent public methods without counting trait implementations."""
    methods = {}
    for key in target["inner"]["struct"]["impls"]:
        impl = items[str(key)]["inner"]["impl"]
        if impl["trait"] is None:
            for item in impl["items"]:
                method = items[str(item)]
                if method["visibility"] == "public":
                    methods[method["name"]] = method
    return methods


def check_board_receipts(items, board, root, errors):
    """Require a documented receipt on every board query and reject parallel projections."""
    name = board["name"]
    required = ({"boundary_geometry"} if name == "BoardOutline" else {
        "classify_point", "inset", "contains_disc", "contains_segment", "contains_axis_aligned_box",
    })
    methods = public_methods(items, board)
    page = (root / "layout" / "board_boundary" / f"struct.{name}.html").read_text()
    for query in sorted(required):
        if query + "_outcome" in methods:
            errors.append(f"duplicate board query {name}::{query}_outcome")
        if query not in methods or f'id="method.{query}"' not in page:
            errors.append(f"missing documented board query {name}::{query}")
            continue
        output = methods[query]["inner"]["function"]["sig"]["output"] or {}
        path = output.get("resolved_path", {}).get("path", "")
        if path.split("::")[-1] != "Provisional":
            errors.append(f"missing certainty receipt on {name}::{query}")


def check_fabrication_issues(items, target, root, errors):
    """Keep one typed path from CAM replay through inventory and schema admission."""
    name = target["name"]
    variants = {items[str(k)]["name"]: items[str(k)] for k in target["inner"]["enum"]["variants"]}
    if name == "FabricationCamRoundTripIssue":
        case, payload = "Integrity", "FabricationIntegrityIssue"
        expected = {"ProfileInventory", "OutputUnit", "TestPointInventory"}
        if variants.keys() & {"MissingManifest", "DuplicateManifest", "Manifest"}:
            errors.append("CAM must route manifest failures through Integrity")
    else:
        case, payload = "Manifest", "FabricationManifestError"
        expected = {"MissingManifest", "DuplicateManifest", "ManifestBytesMismatch", "ManifestEncoding"}
    page = (root / "fabrication" / f"enum.{name}.html").read_text()
    for variant in sorted(expected | {case}):
        if variant not in variants or f'id="variant.{variant}"' not in page:
            errors.append(f"missing documented {name}::{variant}")
    if case in variants:
        kind = variants[case]["inner"]["variant"]["kind"]
        fields = kind.get("tuple", []) if isinstance(kind, dict) else []
        field = items.get(str(fields[0]), {}) if len(fields) == 1 else {}
        value = field.get("inner", {}).get("struct_field", {})
        if value.get("resolved_path", {}).get("path", "").split("::")[-1] != payload:
            errors.append(f"{name}::{case} must retain {payload}")


def check(inventory, root):
    """Check all emitted local declarations and the configured module and export contracts."""
    report = json.loads(inventory.read_text())
    items = report["index"]
    crate = items[str(report["root"])]
    if crate["name"] != "hypercircuit":
        raise ValueError("expected a Hypercircuit inventory")
    source = Path(crate["span"]["filename"])
    files = {str(source.with_name(name)) for name in (
        "lib.rs", "erc.rs", "identity.rs", "intent.rs", "package.rs", "sexp.rs", "schematic.rs", "schematic_auto.rs",
        "kicad_schematic.rs",
    )}
    modules = {items[str(key)]["name"] for key in crate["inner"]["module"]["items"]
               if "module" in items[str(key)]["inner"]}
    required = {"Real", "Circuit", "ErcIssue", "CopperTraceErcReport", "SupplySource"}
    required.update({
        "KiCadSchematicBookExportOptions", "KiCadSchematicBookExportReport", "KiCadSchematicBookFile",
        "KiCadSchematicBookImportReport", "KiCadSchematicExportError", "KiCadSchematicExportOmission",
        "KiCadSchematicExportOptions", "KiCadSchematicExportReport", "KiCadSchematicImportError",
        "KiCadSchematicImportOmission", "KiCadSchematicImportReport", "KiCadSchematicNumericImport",
        "KiCadSchematicNumericProjection", "KiCadSchematicSheetImport", "KiCadSchematicSheetProjection",
        "KiCadSchematicSymbolProjection", "KiCadSchematicWireProjection",
        "SchematicBlockPlacement", "SchematicBlockSize", "SchematicBookSvgReport", "SchematicCanvasSettings",
        "SchematicConnectionStyle", "SchematicEndpoint", "SchematicGraphic", "SchematicGraphicFill",
        "SchematicLabel", "SchematicLayout", "SchematicPaperOrientation", "SchematicPinPlacement",
        "SchematicPinSide", "SchematicPoint", "SchematicPortPlacement", "SchematicPresentation",
        "SchematicPresentationIssue", "SchematicSheet", "SchematicSheetLink", "SchematicSheetPort",
        "SchematicSheetSvgReport", "SchematicSvgError", "SchematicSvgOptions", "SchematicSvgProjection",
        "SchematicSvgReport", "SchematicSymbol", "SchematicSymbolDefinition", "SchematicSymbolUnit",
        "SchematicValidationIssue", "SchematicValidationReport", "SchematicWire", "SchematicWireMetadata",
        "SchematicWireStyle",
        "SchematicLabelId", "SchematicSheetId", "SchematicSheetLinkId", "SchematicSheetPortId",
        "SchematicSymbolDefinitionId", "SchematicSymbolId", "SchematicWireId",
        "SchematicAutoLayoutPolicy", "SchematicAutoLayoutError",
        "SchematicAutoLayoutReport", "SchematicAutoPlacementEvidence",
    })
    if "layout" in modules:
        files.update(str(source.with_name(name)) for name in (
            "authoring.rs", "placement.rs", "json.rs", "kicad_import.rs", "kicad.rs", "layout.rs", "routing.rs",
            "autoroute.rs", "route_constraints.rs", "tscircuit_routing.rs", "preview.rs", "layout_module.rs",
            "project.rs",
        ))
        files.add(str(source.parent / "layout" / "board_boundary.rs"))
        files.add(str(source.parent / "layout" / "route_validation.rs"))
        files.add(str(source.parent / "layout" / "dimension.rs"))
        files.add(str(source.parent / "route_constraints" / "search.rs"))
        files.add(str(source.parent / "layout" / "dimension" / "tuning.rs"))
        required.update({
            "BoardOutline", "BoardContour", "BoardContourSegment",
            "BoardBoundaryGeometry", "BoardBoundaryGeometryError",
            "TuningComparison", "TuningSearchError",
            "DifferentialPairCheck", "TuningCheck", "LengthTuningIssue", "PhaseTuningSynthesisIssue",
            "RouteCheck", "RouteGeometryError",
            "LayoutDimension", "LayoutDimensionError", "NetClassCheck", "ViaCheck",
            "PadDimension", "PadGeometryError", "PadGeometryIssue", "parts", "AuthoringAction",
            "AuthoringTarget", "AuthoringTrace", "BusHandle", "BusSliceHandle", "CheckedDesign", "Design",
            "DesignBuildError", "DesignCheckReport", "DesignDiagnostic", "DesignSourceMap",
            "CheckedProject", "DesignModule", "DesignModuleInstance", "ModuleBuildError",
            "DesignValidationIssue", "DifferentialPairHandle", "DifferentialPairRule", "Footprint",
            "InstanceHandle", "Keepout", "KeepoutHandle", "LengthTuningPatternHandle", "LengthTuningRule",
            "NetClassHandle", "NetClassRule", "NetHandle", "Part", "PartDefinition", "PartDefinitionHandle",
            "PartInstance", "PartPin", "PartSymbolUnit", "PhaseTuningGroupHandle", "PhaseTuningGroupRule",
            "PinHandle", "PlacementConstraintHandle", "PlacementRule", "PortHandle", "Route", "RouteHandle",
            "SourceLocation", "Symbol", "SymbolPin", "SymbolUnitPlacement", "Via", "ViaHandle",
            "ViaStyleHandle", "ViaStyleRule", "Zone", "ZoneHandle", "pin",
            "ComposedLayoutModule", "LayoutAssembly", "LayoutCompositionError",
            "LayoutCompositionReport", "LayoutModule", "LayoutModuleInstance",
            "LayoutModuleValidationIssue", "LayoutTransform", "PlacementGroup",
            "PcbStackup", "LandPatternPad", "RoutingProblemReport", "RoutingAdapterError",
            "NegotiatedRouteReport", "PhaseTuningIssue", "TscircuitRoutingError", "PcbSvgReport",
            "RoutingQualityStatus", "RoutingQualityIssue", "RoutingQualityNetEvidence", "RoutingQualityReport",
            "KiCadImportError", "KiCadImportOmission", "KiCadImportOptions",
            "KiCadImportReport", "KiCadNumericImport", "KiCadDesignRuleProjection",
            "KiCadExportError", "KiCadExportOmission", "KiCadExportOptions", "KiCadExportReport",
            "KiCadNumericProjection", "KiCadProjectNetClassProjection", "NetClassResolutionError",
        })
    if "materialize" in modules:
        files.add(str(source.with_name("materialize.rs")))
        required.update({
            "CopperFeatureKind", "DrillCutError", "DrillHit", "GeometryMaterializationError", "LayerImage", "LayerImageError",
            "MaterializationContext", "MaterializationOptions", "MaterializationProjection",
            "MaterializedCopperFeature", "MaterializedCopperIdentity",
            "MaterializedProcessFeature", "Pcb3dAssemblyOmission", "Pcb3dAssemblyReport",
            "Pcb3dComponentBody", "Pcb3dComponentBodyMetadata", "Pcb3dComponentModel",
            "Pcb3dComponentModelMetadata", "Pcb3dCoordinateEncoding", "Pcb3dGltfError",
            "Pcb3dGltfReport", "Pcb3dLayer", "Pcb3dLayerKind", "Pcb3dLayerMetadata",
            "Pcb3dModelResolutionEvidence", "Pcb3dModelResolver", "Pcb3dSceneObject",
            "Pcb3dSceneObjectKind", "Pcb3dSubtractionEvidence", "Pcb3dSubtractionKind",
            "PcbMaterializationReport", "ProcessFeatureKind", "ProcessLayerImage",
            "ProcessLayerRole", "ProcessMaterializationOmission", "ProductionTextEvidence",
            "ProductionTextPolicy", "ZoneMaterializationEvidence",
        })
    if "fabrication" in modules:
        files.add(str(source.with_name("fabrication.rs")))
        required.update({
            "FABRICATION_MANIFEST_SCHEMA", "FABRICATION_MANIFEST_VERSION",
            "FabricationContourProjectionPolicy", "FabricationExportOptions", "FabricationFile",
            "FabricationFileKind", "FabricationIntegrityIssue", "FabricationLengthUnit",
            "FabricationManifest", "FabricationManifestError", "FabricationManifestFile",
            "FabricationPackage", "FabricationPackageError", "FabricationTestPoint",
            "FabricationTestPointKind", "GERBER_JOB_FORMAT_REVISION",
            "GERBER_JOB_SCHEMA_REVISION", "GERBER_LAYER_FORMAT_REVISION",
        })
    if "drc" in modules:
        files.add(str(source.with_name("drc.rs")))
        files.add(str(source.with_name("workflow.rs")))
        required.update({
            "ReleaseBlocker", "ReleaseError", "ReleaseOptions", "ReleaseReport",
            "DrcCopperLayerImage", "DrcDielectricMaterialEvidence", "DrcHandoffOmission",
            "DrcProcessLayer", "DrcReadinessError", "DrcReadinessPolicy", "HyperDrcHandoff", "HyperDrcReadinessReport",
            "ImpedanceTargetPolicy", "PCB_LOSS_TANGENT_PROPERTY", "PCB_RELATIVE_PERMITTIVITY_PROPERTY",
            "PcbDielectricProperty", "PcbMaterialPropertyIssue", "PcbMaterialPropertyLibrary",
            "FabricationCamRoundTripIssue", "FabricationCamRoundTripReport",
            "FabricationExcellonRoundTripEvidence", "FabricationGerberRoundTripEvidence",
            "FabricationIpc356RoundTripEvidence",
        })
    if "manufacturing_release" in modules:
        # This module combines the geometry, DRC and interchange gates used
        # by the public names in the capability matrix.
        matrix = Path(__file__).resolve().parents[1] / "crates/hypercircuit/CAPABILITY_MATRIX.md"
        _, vocabulary = matrix.read_text().split("## Vocabulary placement\n")
        vocabulary, _ = vocabulary.split("## Completion gates\n")
        names_in_guide = set(re.findall(r"`([A-Z][A-Za-z0-9_]+)`", vocabulary))
        if not names_in_guide:
            raise ValueError("missing public vocabulary in capability matrix")
        required.update(names_in_guide)
        files.add(str(source.with_name("manufacturing_release.rs")))
        required.update({
            "Ed25519ReleaseSigner", "Ed25519ReleaseVerifier", "MANUFACTURING_RELEASE_JSON_SCHEMA_PATH",
            "MANUFACTURING_RELEASE_MANIFEST_PATH", "MANUFACTURING_RELEASE_SCHEMA",
            "MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH", "MANUFACTURING_RELEASE_VERSION",
            "ManufacturingReleaseBundle", "ManufacturingReleaseCore", "ManufacturingReleaseDifference",
            "ManufacturingReleaseError", "ManufacturingReleaseManifest", "ManufacturingReleaseOptions",
            "ManufacturingRequirement", "ManufacturingRequirementKind", "OptionalEvidenceStatus",
            "ReleaseArchiveLimits", "ReleaseSignatureVerifier", "ReleaseSigner", "SignatureEnvelope",
            "manufacturing_release_json_schema",
        })
    if "interchange" in modules:
        files.update(str(source.parent / name) for name in (
            "kicad_library.rs", "interchange.rs", "edit.rs", "edit/replay.rs",
            "intelligent_exchange.rs", "intelligent_exchange/subprocess.rs",
        ))
        required.update({
            "INTELLIGENT_EXCHANGE_SCHEMA", "INTELLIGENT_EXCHANGE_VERSION",
            "IntelligentPcbExchangeAdapter", "IntelligentPcbExchangeAdapterIdentity",
            "IntelligentPcbExchangeError", "IntelligentPcbExchangeFile",
            "IntelligentPcbExchangeFormat", "IntelligentPcbExchangeManifest",
            "IntelligentPcbExchangePackage", "IntelligentPcbExchangeRequest",
            "Ipc2581XmlInspection", "Ipc2581XmlPolicy", "SubprocessIntelligentPcbExchangeAdapter",
            "inspect_ipc2581_xml", "intelligent_exchange_adapter_available",
            "KiCadLibraryImportError", "KiCadLibraryImportOmission", "KiCadLibraryNumericImport",
            "KiCadPartLibraryImportOptions", "KiCadPartLibraryImportReport",
            "SEMANTIC_SCHEMA", "SEMANTIC_SCHEMA_VERSION", "SemanticDocument",
            "SemanticInterchangeError", "DESIGN_HISTORY_SCHEMA", "DESIGN_HISTORY_VERSION",
            "DesignHistory", "DesignHistoryError",
            "EditAddress", "EditTarget", "DesignEdit", "EditReplayReport",
        })
    if "lceda" in modules:
        files.add(str(source.with_name("lceda.rs")))
        required.update({
            "LCEDA_PRO_EXPORT_SCHEMA", "LCEDA_PRO_EXPORT_VERSION",
            "LcedaExportError", "LcedaExportOmission", "LcedaImportError",
            "LcedaImportOmission", "LcedaNumericImport", "LcedaNumericProjection",
            "LcedaProExportOptions", "LcedaProExportReport", "LcedaProImportReport",
            "LcedaSchematicImportReport", "LcedaSourceLengthUnit",
        })
    # New modules participate immediately. Keep the explicit paths above so
    # a missing module cannot turn a previously checked scope into an empty pass.
    coverage = item_coverage(report, set())
    seen = {item["span"]["filename"] for item in items.values()
            if item["crate_id"] == crate["crate_id"] and item.get("span")}
    errors = [f"absent source {name}" for name in sorted(files - seen)]
    if "legacy_csgrs" in modules:
        errors.append("retired electronics reader is still exposed")
    for row in coverage["missing"]:
        if row["role"] != "derived trait member":
            errors.append(f"{row['source']}:{row['line']} missing {row['role']} docs for {row['name']}")

    index = (root / "index.html").read_text()
    names = set()
    for key in crate["inner"]["module"]["items"]:
        entry = items[str(key)]
        binding = entry["inner"].get("use")
        if not binding or entry["visibility"] != "public":
            continue
        name = binding["name"]
        names.add(name)
        target = items.get(str(binding["id"]))
        if binding["source"] == "hyperreal::Real":
            # External targets are inlined and have no local definition in the JSON.
            if not (root / "struct.Real.html").is_file():
                errors.append("missing inlined Real documentation")
            continue
        if not target or not (target["docs"] or "").strip():
            errors.append(f"missing target documentation for {binding['source']}")
        if target and name in {"SemanticDocument", "DesignHistory", "FabricationManifest"}:
            methods = public_methods(items, target)
            if "from_json" not in methods or "from_json_migrating" in methods:
                errors.append(f"{name} must expose a single current-schema JSON reader")
        if target and name in {"FabricationIntegrityIssue", "FabricationCamRoundTripIssue"}:
            check_fabrication_issues(items, target, root, errors)
        if target and name in {"FabricationPackageError", "KiCadSchematicExportError"}:
            variants = {items[str(key)]["name"] for key in target["inner"]["enum"]["variants"]}
            if "Projection" not in variants or variants & {"NonFiniteDrill", "NonFiniteScalar"}:
                errors.append(f"{name} must expose the typed projection failure alone")
        if target and name in {"KiCadExportError", "LcedaExportError"}:
            variants = {items[str(key)]["name"] for key in target["inner"]["enum"]["variants"]}
            if "DecimalProjection" not in variants or "NonFiniteScalar" in variants:
                errors.append(f"{name} must preserve decimal projection errors")
            if name == "KiCadExportError":
                required_variants = {"ArcMidpoint", "ProjectedArc", "NetClassResolution"}
                if required_variants - variants or "InvalidDesign" in variants:
                    errors.append("KiCad PCB export must distinguish construction, rounding and class failures")
        if target and name in {"KiCadExportOmission", "LcedaExportOmission"}:
            variants = {items[str(key)]["name"] for key in target["inner"]["enum"]["variants"]}
            if ("CircularRouteArc" in variants) != (name == "LcedaExportOmission"):
                errors.append(f"unexpected circular route omission contract for {name}")
        if target and name in {"BoardOutline", "BoardBoundaryGeometry"}:
            check_board_receipts(items, target, root, errors)
        if f'id="reexport.{name}"' not in index:
            errors.append(f"missing rendered re-export of {name}")

    retired = {"SEMANTIC_SCHEMA_MIN_MIGRATABLE_VERSION", "DESIGN_HISTORY_MIN_MIGRATABLE_VERSION",
               "SemanticMigrationReport", "SemanticMigrationStep", "DesignHistoryMigrationReport"}
    for name in sorted(retired & names):
        errors.append(f"retired schema export {name}")
    for name in sorted(required - names):
        errors.append(f"missing public path for {name}")
    if errors:
        raise SystemExit("\n".join(errors))
    print(f"{len(names)} documented root re-exports and all emitted non-derived items passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inventory", type=Path)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    check(args.inventory, args.root)
